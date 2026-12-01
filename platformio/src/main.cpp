#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// 4 potes: GPIO34, GPIO35, GPIO36 (base), GPIO39
// Todos solo-entrada (ADC1), cableado: extremos a 3V3 y GND, cursor al GPIO.
#define POT34_PIN 34
#define POT35_PIN 35
#define POT36_PIN 36
#define POT39_PIN 39

static int readAvg(int pin) {
  long suma = 0;
  for (int i = 0; i < 10; i++) {
    suma += analogRead(pin);
    delay(20);
  }
  return suma / 10;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  analogReadResolution(12);          // 0-4095
  analogSetAttenuation(ADC_11db);    // rango completo 0-3.3V
  pinMode(POT34_PIN, INPUT);
  pinMode(POT35_PIN, INPUT);
  pinMode(POT36_PIN, INPUT);
  pinMode(POT39_PIN, INPUT);
  Serial.println("ESP32 brazo-robotico: lectura 34+35+36+39");
  Serial.printf("CAL 34:%d/%d 35:%d/%d 36:%d/%d 39:%d/%d\n",
                JOINT_34.raw0, JOINT_34.raw100, JOINT_35.raw0, JOINT_35.raw100,
                JOINT_36.raw0, JOINT_36.raw100, JOINT_39.raw0, JOINT_39.raw100);
}

void loop() {
  int raw34 = readAvg(POT34_PIN);
  int raw35 = readAvg(POT35_PIN);
  int raw36 = readAvg(POT36_PIN);
  int raw39 = readAvg(POT39_PIN);
  float cal34 = jointPercent(JOINT_34, raw34);
  float cal35 = jointPercent(JOINT_35, raw35);
  float cal36 = jointPercent(JOINT_36, raw36);
  float cal39 = jointPercent(JOINT_39, raw39);

  Serial.printf("P34 raw=%d cal=%.1f%% | P35 raw=%d cal=%.1f%% | P36 raw=%d cal=%.1f%% | P39 raw=%d cal=%.1f%%\n",
                raw34, cal34, raw35, cal35, raw36, cal36, raw39, cal39);

  delay(800); // lectura lenta
}

#endif // fin programa inactivo
