// Archivo generado por entrenar_nn.py. No editar a mano.
// Red neuronal que imita al controlador Fuzzy Centro de Sumas. Activacion: relu
#pragma once
#include <math.h>

#define NN_ERR_MAX  15.0f
#define NN_DERR_MAX 50.0f
#define NN_PWM_MIN  920.0f
#define NN_PWM_MAX  1023.0f
#define NN_IN 2
#define NN_H1 8
#define NN_H2 8

static const float NN_W1[2][8] = {
  {3.0207614f, -6.5039763f, 0.915489554f, -2.66922414f, 0.00463714183f, -2.41645143f, -1.79739297f, 0.0130676032f},
  {-0.0733941199f, 1.99055033f, -0.0385417447f, -0.065683998f, -0.838518687f, -0.127814311f, -0.92361056f, -1.18602691f}
};
static const float NN_B1[8] = {0.429718806f, 0.0167846455f, 0.330481049f, 0.0612993241f, -0.275894593f, 0.308311432f, 0.159165236f, -0.00128075533f};
static const float NN_W2[8][8] = {
  {0.626757865f, -0.188468429f, 0.349807849f, -0.795310123f, -0.239232841f, 0.872043315f, 0.149591119f, -0.252614368f},
  {0.022760789f, 0.748515577f, 0.171813171f, -0.0466932771f, -0.12177934f, 0.976021665f, -0.161290768f, -0.276031878f},
  {0.350923604f, 0.73779377f, -0.280460557f, 0.921745344f, -1.63504481f, 0.85985827f, -0.503059443f, -0.834309921f},
  {0.258935011f, 0.0948902886f, -0.648525965f, -0.179617558f, 0.0130624168f, -1.3907026f, 1.80049159f, 0.276212389f},
  {-1.19183248f, 0.105945002f, -2.47127573f, 0.848151845f, 0.0770451015f, -0.388631542f, 0.336594875f, -0.391404289f},
  {-0.239211665f, -1.24766296f, 0.574729667f, -0.207921578f, -1.02147021f, -0.847407808f, -1.00477267f, 0.268467912f},
  {-0.0802499389f, -0.34391854f, 0.672233814f, 0.7030736f, -1.07900269f, 0.342431139f, -0.449107727f, -0.445639786f},
  {0.911753274f, -0.371302446f, 0.933139202f, -1.03340176f, 0.46306758f, -0.138344009f, -0.191631398f, -0.859092475f}
};
static const float NN_B2[8] = {-0.327660488f, -0.258874414f, 0.108910167f, 0.214166932f, -0.239008623f, -0.339770866f, 0.127884384f, -0.169339002f};
static const float NN_W3[8] = {0.846986681f, 0.743775583f, 0.391118149f, 1.01122865f, 0.146408786f, -0.644982927f, -1.88869701f, -0.400054769f};
static const float NN_B3 = 0.324802242f;

static inline float nnAct(float z) { return z > 0.0f ? z : 0.0f; }

// Recibe Err (cm) y dErr (cm/s) tal como los calcula el sketch.
// Devuelve el PWM (920..1023) como float.
static inline float redNeuronalPWM(float err, float derr) {
  if (err  >  NN_ERR_MAX)  err  =  NN_ERR_MAX;
  if (err  < -NN_ERR_MAX)  err  = -NN_ERR_MAX;
  if (derr >  NN_DERR_MAX) derr =  NN_DERR_MAX;
  if (derr < -NN_DERR_MAX) derr = -NN_DERR_MAX;

  float x[NN_IN] = { err / NN_ERR_MAX, derr / NN_DERR_MAX };
  float a1[NN_H1], a2[NN_H2];

  for (int j = 0; j < NN_H1; j++) {
    float z = NN_B1[j];
    for (int i = 0; i < NN_IN; i++) z += x[i] * NN_W1[i][j];
    a1[j] = nnAct(z);
  }
  for (int j = 0; j < NN_H2; j++) {
    float z = NN_B2[j];
    for (int i = 0; i < NN_H1; i++) z += a1[i] * NN_W2[i][j];
    a2[j] = nnAct(z);
  }
  float y = NN_B3;
  for (int i = 0; i < NN_H2; i++) y += a2[i] * NN_W3[i];

  float pwm = y * (NN_PWM_MAX - NN_PWM_MIN) + NN_PWM_MIN;
  if (pwm < NN_PWM_MIN) pwm = NN_PWM_MIN;
  if (pwm > NN_PWM_MAX) pwm = NN_PWM_MAX;
  return pwm;
}
