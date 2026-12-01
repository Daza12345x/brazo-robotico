#pragma once
#include <Arduino.h>

// Calibracion brazo robotico — topes mecanicos reales (no ideal 0-4095)
// Medido con promedio de 10 muestras, 12 bits, atenuacion 11 dB.
//
// Eje 39 (pote 360 sin tope, recalibrado 2026-12-01):
//   0% -> raw 1294, 100% -> raw 3463 (directo). Tramo 1294..3463.
// Eje 36 (base): 0% -> raw 4094 (3.30V), 100% -> raw 328 (0.26V)
//   Invertido. Rango util amplio: 328..4094.
// Eje 34 (recalibrado 2026-12-01): 0% -> raw 1004, 100% -> raw 320.
//   Invertido. Rango: 320..1004 (~6.8 cuentas/%).
// Eje 35: 0% -> raw 2697, 100% -> raw 1512. Invertido. Rango: 1512..2697.

struct JointCalib {
  int pin;
  int raw0;      // lectura en tope mecanico 0%
  int raw100;    // lectura en tope mecanico 100%
  const char *name;
};

constexpr JointCalib JOINT_34 = {34, 1004, 320, "eje34"};
constexpr JointCalib JOINT_35 = {35, 2697, 1512, "eje35"};
constexpr JointCalib JOINT_36 = {36, 4094, 328, "base"};
constexpr JointCalib JOINT_39 = {39, 1294, 3463, "eje39"};

// Convierte lectura cruda a 0-100% usando la calibracion.
// Soporta rango invertido (raw100 < raw0). Recorta fuera de rango.
// Devuelve -1 si la articulacion no esta calibrada.
inline float jointPercent(const JointCalib &j, int raw) {
  if (j.raw0 < 0 || j.raw100 < 0 || j.raw0 == j.raw100) return -1.0f;
  float pct = (float)(raw - j.raw0) * 100.0f / (float)(j.raw100 - j.raw0);
  if (pct <= 0) pct = 0;  // <= cubre tambien el -0.0 (raw pegado en el extremo)
  // Sin tope superior a proposito: si el eje pasa el 100 % medido, el control
  // debe verlo (un clamp lo dejaria ciego). La pantalla recorta a 0-100.
  return pct;
}
