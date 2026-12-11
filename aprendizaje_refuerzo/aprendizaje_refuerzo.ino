#include <Arduino.h>
#include <Preferences.h>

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
const float longitudTubo = 33.0; // cm (sensor a ventilador)
const float tamanoPelota = 3.0;  // cm (diámetro pelota)
const float targetHeight = 15.0; // cm (desde el ventilador)

// ==========================================
// 4. PARÁMETROS Q-LEARNING (Q-TABLE)
// ==========================================
const int NUM_ERR_BINS = 7;  // 7 zonas de error de altura
const int NUM_VEL_BINS = 3;  // 3 zonas de velocidad (cayendo, estable, subiendo)
const int NUM_STATES   = NUM_ERR_BINS * NUM_VEL_BINS; // 21 estados totales
const int NUM_ACTIONS  = 5;  // 5 niveles discretos de PWM

// Acciones discretas dentro del rango útil [920 - 1023]
const int actions[NUM_ACTIONS] = {920, 945, 972, 998, 1023};

// Matriz Q-Table
float Q[NUM_STATES][NUM_ACTIONS];

// Hiperparámetros de aprendizaje
float alpha   = 0.20;  // Tasa de aprendizaje (learning rate)
float gammaRL = 0.90;  // Factor de descuento (importancia del futuro)
float epsilon = 0.60;  // Exploración inicial (60% aleatorio, 40% Q-Table)
const float epsilonMin   = 0.05;
const float epsilonDecay = 0.9992; // Decaimiento gradual por paso

bool modoEntrenamiento = true;
unsigned long stepCount = 0;

// Variables de estado previo
int prevState  = -1;
int prevAction = -1;
float lastError = 0.0;
unsigned long lastTime = 0;

Preferences prefs;

// ==========================================
// FUNCIONES AUXILIARES DE Q-LEARNING
// ==========================================

// Discretiza el error y la velocidad en un índice de estado [0..20]
int getState(float error, float dError) {
  int errBin;
  if      (error < -6.0) errBin = 0; // Muy abajo
  else if (error < -2.5) errBin = 1; // Abajo
  else if (error < -0.8) errBin = 2; // Ligeramente abajo
  else if (error <= 0.8) errBin = 3; // En objetivo (zona ideal)
  else if (error <= 2.5) errBin = 4; // Ligeramente arriba
  else if (error <= 6.0) errBin = 5; // Arriba
  else                   errBin = 6; // Muy arriba

  int velBin;
  if      (dError < -4.0) velBin = 0; // Cayendo rápido
  else if (dError <= 4.0) velBin = 1; // Estable
  else                    velBin = 2; // Subiendo rápido

  return (errBin * NUM_VEL_BINS) + velBin;
}

// Selección de acción mediante política Epsilon-Greedy
int chooseAction(int state) {
  if (modoEntrenamiento && ((random(10000) / 10000.0) < epsilon)) {
    return random(NUM_ACTIONS); // Exploración
  }

  // Explotación: buscar la acción con mayor valor Q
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

// Calcula la recompensa inmediata según la física del levitador
float computeReward(float altura, float error, float dError) {
  // Penalización fuerte por tocar extremos del tubo
  if (altura <= 0.5 || altura >= (longitudTubo - tamanoPelota - 1.0)) {
    return -20.0;
  }

  // Recompensa base negativa proporcional al error absoluto
  float reward = -fabs(error);

  // Bono alto si está en el objetivo y estable
  if (fabs(error) <= 0.8 && fabs(dError) <= 4.0) {
    reward += 10.0;
  }
  return reward;
}

// Actualiza la celda Q(s, a)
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
  prefs.begin("levitador_rl", false);
  prefs.putBytes("qtable", Q, sizeof(Q));
  prefs.putFloat("epsilon", epsilon);
  prefs.end();
  Serial.println(">> [OK] Q-Table guardada en memoria Flash.");
}

void loadQTable() {
  prefs.begin("levitador_rl", true);
  if (prefs.isKey("qtable")) {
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
  Serial.println("Est | PWM920 | PWM945 | PWM972 | PWM998 | PWM1023");
  for (int s = 0; s < NUM_STATES; s++) {
    Serial.print(s < 10 ? " " : "");
    Serial.print(s);
    Serial.print("  | ");
    for (int a = 0; a < NUM_ACTIONS; a++) {
      Serial.print(Q[s][a], 2);
      Serial.print("\t| ");
    }
    Serial.println();
  }
  Serial.println("================================================\n");
}

void checkSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'p') {
      printQTable();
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
  lastTime = millis();

  Serial.println("Comandos Serial: [p] Ver Q-Table | [s] Guardar | [e] Solo Explotar | [t] Entrenar | [r] Reset");
}

// ==========================================
// LOOP PRINCIPAL (20 Hz -> 50 ms)
// ==========================================
void loop() {
  checkSerialCommands();

  // 1. Lectura HC-SR04
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) {
    delay(50);
    return;
  }

  float distanceCM = duration * 0.0343 / 2.0;
  if (distanceCM > longitudTubo) distanceCM = longitudTubo;

  // 2. Conversión a altura desde el ventilador
  float alturaActual = longitudTubo - (distanceCM + tamanoPelota);
  if (alturaActual < 0.0) alturaActual = 0.0;

  // 3. Error y Derivada (dt)
  float error = alturaActual - targetHeight;
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt < 0.02) dt = 0.02;

  float dError = (error - lastError) / dt;
  lastError = error;
  lastTime  = currentTime;

  // 4. Obtener estado actual y actualizar Q-Table del paso anterior
  int currentState = getState(error, dError);

  if (modoEntrenamiento && prevState != -1 && prevAction != -1) {
    float reward = computeReward(alturaActual, error, dError);
    updateQTable(prevState, prevAction, reward, currentState);

    // Reducir exploración progresivamente
    if (epsilon > epsilonMin) {
      epsilon *= epsilonDecay;
    }
    stepCount++;
  }

  // 5. Elegir y ejecutar nueva acción
  int actionIdx = chooseAction(currentState);
  int pwmVal    = actions[actionIdx];
  ledcWrite(fanPin, pwmVal);

  prevState  = currentState;
  prevAction = actionIdx;

  // 6. Telemetría
  Serial.print("Paso: ");     Serial.print(stepCount);
  Serial.print(" | Alt: ");   Serial.print(alturaActual, 1);
  Serial.print(" cm | Err: ");Serial.print(error, 1);
  Serial.print(" | Est: ");   Serial.print(currentState);
  Serial.print(" | PWM: ");   Serial.print(pwmVal);
  Serial.print(" | Eps: ");   Serial.println(epsilon, 2);

  delay(50);
}