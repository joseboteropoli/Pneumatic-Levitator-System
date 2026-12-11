#include <Arduino.h>
#include <Preferences.h>
#include "transformer_pesos.h"   // mini-transformer entrenado en Python (percepcion temporal)

// =====================================================================
// HIBRIDO Q-TABLE + TRANSFORMER
//
//   sensor -> ventana de las ultimas 8 alturas -> TRANSFORMER (autoatencion)
//          -> clase de tendencia {cayendo, estable, subiendo}
//   estado = bin de error (7) x clase de tendencia (3) = 21 estados
//   Q-TABLE (aprende en linea en el ESP32) -> accion de PWM
//
// El transformer es fijo (entrenado en Python). Lo unico que aprende aqui es la Q-Table.
// =====================================================================

// ==========================================
// 1. PINES Y HARDWARE (ESP32)
// ==========================================
const int trigPin = 5;
const int echoPin = 18;
const int fanPin  = 25;

// ==========================================
// 2. CONFIGURACIÓN PWM (Core 3.x - 10 bits)
// ==========================================
const int freq       = 8000;
const int resolution = 10;
const int pwmMin     = 920;
const int pwmMax     = 1023;

// ==========================================
// 3. GEOMETRÍA Y OBJETIVO
// ==========================================
const float longitudTubo = 36.0; // cm (sensor a ventilador)
const float tamanoPelota = 3.0;  // cm (diámetro pelota)
const float targetHeight = 15.0; // cm (desde el ventilador)

// ==========================================
// 4. MUESTREO UNIFORME (debe coincidir con TF_TS = 0.06 s del entrenamiento)
// ==========================================
const unsigned long TS_MS = 60;
unsigned long ultimaMuestra = 0;
unsigned long startTime = 0;

// ==========================================
// 5. PARÁMETROS Q-LEARNING (Q-TABLE)
// ==========================================
const int NUM_ERR_BINS = 7;                          // 7 zonas de error de altura
const int NUM_CTX      = TF_C;                       // 3 clases de tendencia (salida del transformer)
const int NUM_STATES   = NUM_ERR_BINS * NUM_CTX;     // 21 estados totales
const int NUM_ACTIONS  = 5;                          // 5 niveles discretos de PWM

const int actions[NUM_ACTIONS] = {920, 945, 972, 998, 1023};

float Q[NUM_STATES][NUM_ACTIONS];

float alpha   = 0.20;
float gammaRL = 0.90;
float epsilon = 0.60;
const float epsilonMin   = 0.05;
const float epsilonDecay = 0.9992;

bool modoEntrenamiento = true;
unsigned long stepCount = 0;

int prevState  = -1;
int prevAction = -1;
float lastError = 0.0;
float lastAltura = 0.0;
float lastDistance = 20.0;       // ultima distancia valida (se reutiliza si falla un eco)

// ==========================================
// 6. VENTANA Y ESTADO DEL TRANSFORMER
// ==========================================
float ventana[TF_N + 1];         // alturas, de la mas antigua [0] a la mas reciente [N]
int   nMuestras = 0;
float tokens[TF_N][TF_DIN];
float attn[TF_N][TF_N];          // ultimo mapa de atencion
float probCtx[TF_C];             // ultimas probabilidades de cada clase
int   ctx = 1;                   // clase actual (1 = estable mientras la ventana no este llena)
const char* nombreCtx[TF_C] = {"cayendo", "estable", "subiendo"};

// Nombre del espacio en memoria Flash. Es DISTINTO al del sketch Q-Table puro, porque aqui los
// estados significan otra cosa (clase del transformer) y mezclar tablas daria politicas absurdas.
const char* NVS_NAMESPACE = "levit_hibrido";
Preferences prefs;

// ==========================================
// FUNCIONES AUXILIARES DE Q-LEARNING
// ==========================================

// Estado = bin de error x clase de tendencia que decide el transformer
int getState(float error, int contexto) {
  int errBin;
  if      (error < -6.0) errBin = 0; // Muy abajo
  else if (error < -2.5) errBin = 1; // Abajo
  else if (error < -0.8) errBin = 2; // Ligeramente abajo
  else if (error <= 0.8) errBin = 3; // En objetivo (zona ideal)
  else if (error <= 2.5) errBin = 4; // Ligeramente arriba
  else if (error <= 6.0) errBin = 5; // Arriba
  else                   errBin = 6; // Muy arriba

  return (errBin * NUM_CTX) + contexto;
}

// Selección de acción mediante política Epsilon-Greedy
int chooseAction(int state) {
  if (modoEntrenamiento && ((random(10000) / 10000.0) < epsilon)) {
    return random(NUM_ACTIONS); // Exploración
  }

  int bestAction = 0;
  float maxQ = Q[state][0];
  for (int a = 1; a < NUM_ACTIONS; a++) {
    if (Q[state][a] > maxQ) {
      maxQ = Q[state][a];
      bestAction = a;
    }
  }
  return bestAction;
}

// Recompensa inmediata. El bono de estabilidad usa la clase "estable" del transformer
// (antes usaba |dError| <= 4, una derivada de una sola muestra muy ruidosa).
float computeReward(float altura, float error, int contexto) {
  if (altura <= 0.5 || altura >= (longitudTubo - tamanoPelota - 1.0)) {
    return -20.0;
  }

  float reward = -fabs(error);

  if (fabs(error) <= 0.8 && contexto == 1) {
    reward += 10.0;
  }
  return reward;
}

void updateQTable(int s, int a, float reward, int sNext) {
  float maxQNext = Q[sNext][0];
  for (int i = 1; i < NUM_ACTIONS; i++) {
    if (Q[sNext][i] > maxQNext) {
      maxQNext = Q[sNext][i];
    }
  }
  Q[s][a] = Q[s][a] + alpha * (reward + gammaRL * maxQNext - Q[s][a]);
}

// ==========================================
// VENTANA DE ALTURAS
// ==========================================
void empujarAltura(float h) {
  for (int i = 0; i < TF_N; i++) ventana[i] = ventana[i + 1];
  ventana[TF_N] = h;
  if (nMuestras < TF_N + 1) nMuestras++;
}

void resetVentana() {
  nMuestras = 0;
  ctx = 1;
  for (int c = 0; c < TF_C; c++) probCtx[c] = (c == 1) ? 1.0 : 0.0;
}

// ==========================================
// GESTIÓN DE MEMORIA Y SERIAL
// ==========================================
void initQTable() {
  for (int s = 0; s < NUM_STATES; s++) {
    for (int a = 0; a < NUM_ACTIONS; a++) {
      Q[s][a] = 0.0;
    }
  }
}

void saveQTable() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putBytes("qtable", Q, sizeof(Q));
  prefs.putFloat("epsilon", epsilon);
  prefs.end();
  Serial.println(">> [OK] Q-Table guardada en memoria Flash.");
}

void loadQTable() {
  prefs.begin(NVS_NAMESPACE, false);   // lectura/escritura: crea el espacio si no existe
  if (prefs.isKey("qtable") && prefs.getBytesLength("qtable") == sizeof(Q)) {
    prefs.getBytes("qtable", Q, sizeof(Q));
    epsilon = prefs.getFloat("epsilon", 0.10);
    Serial.println(">> [OK] Q-Table cargada desde memoria Flash.");
  } else {
    initQTable();
    Serial.println(">> [INFO] Sin datos previos. Q-Table iniciada en ceros.");
  }
  prefs.end();
}

void printQTable() {
  Serial.println("\n================ Q-TABLE ACTUAL ================");
  Serial.println("Est (err,tend) | PWM920 | PWM945 | PWM972 | PWM998 | PWM1023");
  for (int s = 0; s < NUM_STATES; s++) {
    Serial.print(s < 10 ? " " : "");
    Serial.print(s);
    Serial.print(" (");
    Serial.print(s / NUM_CTX);
    Serial.print(",");
    Serial.print(nombreCtx[s % NUM_CTX]);
    Serial.print(") | ");
    for (int a = 0; a < NUM_ACTIONS; a++) {
      Serial.print(Q[s][a], 2);
      Serial.print("\t| ");
    }
    Serial.println();
  }
  Serial.println("================================================\n");
}

// Mapa de atencion de la ultima ventana (equivalente al "mapa de atencion" del ejemplo de clase)
void printAtencion() {
  Serial.println("\n=========== MAPA DE ATENCION (ultima ventana) ===========");
  Serial.println("Cada fila: cuanto mira ese paso a los demas, en %  (t-7 = mas antiguo, t-0 = actual)");
  for (int i = 0; i < TF_N; i++) {
    Serial.print("paso t-");
    Serial.print(TF_N - 1 - i);
    Serial.print(" mira a: ");
    for (int j = 0; j < TF_N; j++) {
      Serial.print(attn[i][j] * 100.0, 0);
      Serial.print(j < TF_N - 1 ? "  " : "");
    }
    Serial.println();
  }
  Serial.print("Clasificacion: ");
  for (int c = 0; c < TF_C; c++) {
    Serial.print(nombreCtx[c]);
    Serial.print(" ");
    Serial.print(probCtx[c] * 100.0, 1);
    Serial.print(c < TF_C - 1 ? "% | " : "%");
  }
  Serial.print("  => ");
  Serial.println(nombreCtx[ctx]);
  Serial.println("=========================================================\n");
}

void checkSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'p') {
      printQTable();
    } else if (cmd == 'a') {
      printAtencion();
    } else if (cmd == 's') {
      saveQTable();
    } else if (cmd == 'r') {
      initQTable();
      epsilon = 0.60;
      stepCount = 0;
      Serial.println(">> [RESET] Q-Table reiniciada a 0.");
    } else if (cmd == 'e') {
      modoEntrenamiento = false;
      Serial.println(">> [MODO] Explotacion pura (Epsilon = 0, sin aprendizaje).");
    } else if (cmd == 't') {
      modoEntrenamiento = true;
      Serial.println(">> [MODO] Entrenamiento activo.");
    }
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  randomSeed(esp_random());

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  ledcAttach(fanPin, freq, resolution);
  ledcWrite(fanPin, pwmMin);

  loadQTable();
  resetVentana();
  startTime = millis();
  ultimaMuestra = startTime;

  Serial.println("Comandos Serial: [p] Q-Table | [a] Mapa de atencion | [s] Guardar | [e] Explotar | [t] Entrenar | [r] Reset");
}

// ==========================================
// LOOP PRINCIPAL (muestreo uniforme cada 60 ms)
// ==========================================
void loop() {
  checkSerialCommands();

  unsigned long ahora = millis();
  if (ahora - ultimaMuestra < TS_MS) return;
  ultimaMuestra = ahora;

  // 1. Lectura HC-SR04. Si falla el eco se reutiliza la ultima distancia valida
  //    para no romper el muestreo uniforme que supone el transformer.
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration > 0) {
    lastDistance = duration * 0.0343 / 2.0;
  }
  float distanceCM = lastDistance;
  if (distanceCM > longitudTubo) distanceCM = longitudTubo;

  // 2. Conversión a altura desde el ventilador
  float alturaActual = longitudTubo - (distanceCM + tamanoPelota);
  if (alturaActual < 0.0) alturaActual = 0.0;

  // 3. Error y derivada de UN paso (solo para telemetria y comparacion; ya no decide el estado)
  float error = alturaActual - targetHeight;
  float dError = (error - lastError) / (TS_MS / 1000.0);
  lastError = error;

  // 4. TRANSFORMER: ventana de 8 pasos -> clase de tendencia
  empujarAltura(alturaActual);
  if (nMuestras >= TF_N + 1) {
    tfConstruirTokens(ventana, tokens);
    ctx = tfClasificar(tokens, attn, probCtx);
  } else {
    ctx = 1;   // mientras la ventana no esta llena se asume "estable"
  }

  // 5. Estado actual y actualización de la Q-Table del paso anterior
  int currentState = getState(error, ctx);

  if (modoEntrenamiento && prevState != -1 && prevAction != -1) {
    float reward = computeReward(alturaActual, error, ctx);
    updateQTable(prevState, prevAction, reward, currentState);

    if (epsilon > epsilonMin) {
      epsilon *= epsilonDecay;
    }
    stepCount++;
  }

  // 6. Elegir y ejecutar nueva acción
  int actionIdx = chooseAction(currentState);
  int pwmVal    = actions[actionIdx];
  ledcWrite(fanPin, pwmVal);

  prevState  = currentState;
  prevAction = actionIdx;

  // 7. Telemetría (mismas columnas que los sketches Fuzzy y red neuronal, mas Ctx/Est/Eps/Paso)
  float t = (ahora - startTime) / 1000.0;
  float porcentaje = (pwmVal / 1023.0) * 100.0;

  Serial.print("t: ");           Serial.print(t, 2);
  Serial.print("s\tTargetH: ");  Serial.print(targetHeight);
  Serial.print("\tAltura: ");    Serial.print(alturaActual, 1);
  Serial.print("\tErr: ");       Serial.print(error, 1);
  Serial.print("\tdErr: ");      Serial.print(dError, 1);
  Serial.print("\tPWM: ");       Serial.print(pwmVal);
  Serial.print("\tPot: ");       Serial.print(porcentaje, 1);
  Serial.print("%\tDist: ");     Serial.print(distanceCM);
  Serial.print("\tCtx: ");       Serial.print(ctx);
  Serial.print("\tEst: ");       Serial.print(currentState);
  Serial.print("\tEps: ");       Serial.print(epsilon, 2);
  Serial.print("\tPaso: ");      Serial.println(stepCount);
}
