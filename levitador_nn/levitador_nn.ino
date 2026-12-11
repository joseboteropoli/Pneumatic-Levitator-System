#include "red_neuronal.h"   // pesos entrenados + funcion redNeuronalPWM(err, derr)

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

void setup() {
  Serial.begin(115200);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(fanPin, OUTPUT);

  ledcAttach(fanPin, freq, resolution);
  ledcWrite(fanPin, pwmMin);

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

  // ---- Altura y error (misma definición que el Fuzzy CoS) ----
  float alturaActual = longitudTubo - distanceCM;
  float error = alturaActual - targetHeight;

  // ---- Tiempo y derivada del error ----
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt <= 0.0) dt = 0.001;

  float dError = (error - lastError) / dt;

  lastError = error;
  lastTime = currentTime;

  // ---- Red neuronal (reemplaza fuzzify + defuzzify del CoS) ----
  float output = redNeuronalPWM(error, dError);

  int pwmVal = constrain((int)output, pwmMin, pwmMax);
  ledcWrite(fanPin, pwmVal);

  float porcentaje = (pwmVal / 1023.0) * 100.0;
  float t = (currentTime - startTime) / 1000.0;

  // ---- Monitor serial (mismo formato que el log del CoS) ----
  Serial.print("t: ");           Serial.print(t, 2);
  Serial.print("s\tTargetH: ");  Serial.print(targetHeight);
  Serial.print("\tAltura: ");    Serial.print(alturaActual, 1);
  Serial.print("\tErr: ");       Serial.print(error, 1);
  Serial.print("\tdErr: ");      Serial.print(dError, 1);
  Serial.print("\tPWM: ");       Serial.print(pwmVal);
  Serial.print("\tPot: ");       Serial.print(porcentaje, 1);
  Serial.print("%\tDist: ");     Serial.println(distanceCM);
}
