#include <Fuzzy.h>

// -------- Pines (ESP32) --------
const int trigPin = 5;      // Trigger del HC-SR04
const int echoPin = 18;     // Echo del HC-SR04
const int fanPin  = 25;     // Pin PWM del ventilador

// -------- Configuración PWM ESP32 (10 bits) --------
const int freq = 8000;       // 8 kHz
const int resolution = 10;   // 10 bits: 0 - 1023

const int pwmMin = 920;
const int pwmMax = 1023;

// -------- Control de Posición --------
const float longitudTubo = 33.0;   // Distancia total del sensor hasta el ventilador
const float targetHeight = 15.0;   // Altura deseada desde el ventilador hacia arriba

// -------- Variables para la Derivada --------
float lastError = 0;
unsigned long lastTime = 0;

// -------- Tiempo de inicio --------
unsigned long startTime = 0;

// -------- Lógica difusa --------
Fuzzy *fuzzy = new Fuzzy();

FuzzySet *slow;
FuzzySet *average;
FuzzySet *fast;

void setup() {
  Serial.begin(115200);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(fanPin, OUTPUT);

  ledcAttach(fanPin, freq, resolution);
  ledcWrite(fanPin, pwmMin);

  // =========================================================
  // 1. ENTRADAS
  // =========================================================
  FuzzyInput *errorInput = new FuzzyInput(1);
  FuzzySet *negative = new FuzzySet(-15, -15, -1.5, 0);
  FuzzySet *zero     = new FuzzySet(-2, 0, 0, 2);
  FuzzySet *positive = new FuzzySet(0, 1.5, 15, 15);
  errorInput->addFuzzySet(negative);
  errorInput->addFuzzySet(zero);
  errorInput->addFuzzySet(positive);
  fuzzy->addFuzzyInput(errorInput);

  FuzzyInput *dErrorInput = new FuzzyInput(2);
  FuzzySet *dNegative = new FuzzySet(-50, -50, -10, 0);
  FuzzySet *dZero     = new FuzzySet(-15, 0, 0, 15);
  FuzzySet *dPositive = new FuzzySet(0, 10, 50, 50);
  dErrorInput->addFuzzySet(dNegative);
  dErrorInput->addFuzzySet(dZero);
  dErrorInput->addFuzzySet(dPositive);
  fuzzy->addFuzzyInput(dErrorInput);

  // =========================================================
  // 2. SALIDA
  // =========================================================
  FuzzyOutput *speed = new FuzzyOutput(1);
  slow     = new FuzzySet(920, 920, 940, 970);
  average  = new FuzzySet(970, 990, 1000, 1010);
  fast     = new FuzzySet(1010, 1023, 1035, 1035);
  speed->addFuzzySet(slow);
  speed->addFuzzySet(average);
  speed->addFuzzySet(fast);
  fuzzy->addFuzzyOutput(speed);

  // =========================================================
  // 3. BASE DE REGLAS (matriz 3x3 = 9 reglas)
  // =========================================================
  FuzzyRuleAntecedent *ifNeg_dNeg = new FuzzyRuleAntecedent();
  ifNeg_dNeg->joinWithAND(negative, dNegative);
  FuzzyRuleConsequent *thenFast1 = new FuzzyRuleConsequent();
  thenFast1->addOutput(fast);
  fuzzy->addFuzzyRule(new FuzzyRule(1, ifNeg_dNeg, thenFast1));

  FuzzyRuleAntecedent *ifNeg_dZero = new FuzzyRuleAntecedent();
  ifNeg_dZero->joinWithAND(negative, dZero);
  FuzzyRuleConsequent *thenFast2 = new FuzzyRuleConsequent();
  thenFast2->addOutput(fast);
  fuzzy->addFuzzyRule(new FuzzyRule(2, ifNeg_dZero, thenFast2));

  FuzzyRuleAntecedent *ifNeg_dPos = new FuzzyRuleAntecedent();
  ifNeg_dPos->joinWithAND(negative, dPositive);
  FuzzyRuleConsequent *thenAverage1 = new FuzzyRuleConsequent();
  thenAverage1->addOutput(average);
  fuzzy->addFuzzyRule(new FuzzyRule(3, ifNeg_dPos, thenAverage1));

  FuzzyRuleAntecedent *ifZero_dNeg = new FuzzyRuleAntecedent();
  ifZero_dNeg->joinWithAND(zero, dNegative);
  FuzzyRuleConsequent *thenFast3 = new FuzzyRuleConsequent();
  thenFast3->addOutput(fast);
  fuzzy->addFuzzyRule(new FuzzyRule(4, ifZero_dNeg, thenFast3));

  FuzzyRuleAntecedent *ifZero_dZero = new FuzzyRuleAntecedent();
  ifZero_dZero->joinWithAND(zero, dZero);
  FuzzyRuleConsequent *thenAverage2 = new FuzzyRuleConsequent();
  thenAverage2->addOutput(average);
  fuzzy->addFuzzyRule(new FuzzyRule(5, ifZero_dZero, thenAverage2));

  FuzzyRuleAntecedent *ifZero_dPos = new FuzzyRuleAntecedent();
  ifZero_dPos->joinWithAND(zero, dPositive);
  FuzzyRuleConsequent *thenSlow1 = new FuzzyRuleConsequent();
  thenSlow1->addOutput(slow);
  fuzzy->addFuzzyRule(new FuzzyRule(6, ifZero_dPos, thenSlow1));

  FuzzyRuleAntecedent *ifPos_dNeg = new FuzzyRuleAntecedent();
  ifPos_dNeg->joinWithAND(positive, dNegative);
  FuzzyRuleConsequent *thenAverage3 = new FuzzyRuleConsequent();
  thenAverage3->addOutput(average);
  fuzzy->addFuzzyRule(new FuzzyRule(7, ifPos_dNeg, thenAverage3));

  FuzzyRuleAntecedent *ifPos_dZero = new FuzzyRuleAntecedent();
  ifPos_dZero->joinWithAND(positive, dZero);
  FuzzyRuleConsequent *thenSlow2 = new FuzzyRuleConsequent();
  thenSlow2->addOutput(slow);
  fuzzy->addFuzzyRule(new FuzzyRule(8, ifPos_dZero, thenSlow2));

  FuzzyRuleAntecedent *ifPos_dPos = new FuzzyRuleAntecedent();
  ifPos_dPos->joinWithAND(positive, dPositive);
  FuzzyRuleConsequent *thenSlow3 = new FuzzyRuleConsequent();
  thenSlow3->addOutput(slow);
  fuzzy->addFuzzyRule(new FuzzyRule(9, ifPos_dPos, thenSlow3));

  lastTime  = millis();
  startTime = millis();
}

void loop() {
  // ---- Medir distancia con HC-SR04 ----
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return;

  float distanceCM = duration * 0.034 / 2.0;
  if (distanceCM > longitudTubo) distanceCM = longitudTubo;

  // ---- Altura y error ----
  float alturaActual = longitudTubo - distanceCM;
  float error = alturaActual - targetHeight;

  // ---- Tiempo y derivada del error ----
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt <= 0.0) dt = 0.001;

  float dError = (error - lastError) / dt;

  lastError = error;
  lastTime = currentTime;

  // ---- Lógica difusa ----
  fuzzy->setInput(1, error);
  fuzzy->setInput(2, dError);
  fuzzy->fuzzify();

  // =========================================================
  // MÉTODO: CENTRO DE SUMAS (Center of Sums - CoS)
  // =========================================================
  float pSlow = slow->getPertinence();
  float pAvg  = average->getPertinence();
  float pFast = fast->getPertinence();

  float sumatorio_X_por_Area = 0;
  float sumatorio_Area = 0;

  // Recorremos todo el rango posible de salida (PWM 920 a 1035)
  for (int x = 920; x <= 1035; x++) {
    float muSlow = 0, muAvg = 0, muFast = 0;

    // Trapecio 'slow' (920, 920, 940, 970)
    if (x >= 920 && x <= 970) {
      if (x <= 940) muSlow = 1.0;
      else muSlow = (970.0 - x) / 30.0;
    }

    // Trapecio 'average' (970, 990, 1000, 1010)
    if (x >= 970 && x <= 1010) {
      if (x >= 990 && x <= 1000) muAvg = 1.0;
      else if (x < 990) muAvg = (x - 970.0) / 20.0;
      else muAvg = (1010.0 - x) / 10.0;
    }

    // Trapecio 'fast' (1010, 1023, 1035, 1035)
    if (x >= 1010 && x <= 1035) {
      if (x >= 1023) muFast = 1.0;
      else muFast = (x - 1010.0) / 13.0;
    }

    // Se recorta cada figura a su nivel de activación (inferencia Mamdani)
    if (muSlow > pSlow) muSlow = pSlow;
    if (muAvg > pAvg) muAvg = pAvg;
    if (muFast > pFast) muFast = pFast;

    // Centro de sumas: las áreas se SUMAN (no se toma el máximo)
    float areaSumada = muSlow + muAvg + muFast;

    sumatorio_X_por_Area += (x * areaSumada);
    sumatorio_Area += areaSumada;
  }

  float output = pwmMin;
  if (sumatorio_Area > 0.0) {
    output = sumatorio_X_por_Area / sumatorio_Area;
  }

  int pwmVal = constrain((int)output, pwmMin, pwmMax);
  ledcWrite(fanPin, pwmVal);

  float porcentaje = (pwmVal / 1023.0) * 100.0;

  // Tiempo transcurrido desde el inicio en segundos
  float t = (currentTime - startTime) / 1000.0;

  Serial.print("t: ");           Serial.print(t, 2);
  Serial.print("s\tTargetH: ");  Serial.print(targetHeight);
  Serial.print("\tAltura: ");    Serial.print(alturaActual, 1);
  Serial.print("\tErr: ");       Serial.print(error, 1);
  Serial.print("\tdErr: ");      Serial.print(dError, 1);
  Serial.print("\tPWM: ");       Serial.print(pwmVal);
  Serial.print("\tPot: ");       Serial.print(porcentaje, 1);
  Serial.print("%\tDist: ");     Serial.println(distanceCM);
}
