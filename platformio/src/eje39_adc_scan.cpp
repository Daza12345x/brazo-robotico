#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Escaner ADC1 para encontrar el pote del eje 39.
// NO toca el motor: solo lee pines analogicos.
// Gira el pote a mano de un extremo al otro y mira que columna cambia.
//
// Pines ADC1 del ESP32: 32, 33, 34, 35, 36, 39.
// 115200, 12 bits, atenuacion 11 dB.

#include <Arduino.h>

static const int PINS[] = {32, 33, 34, 35, 36, 39};
static const int NPINS = sizeof(PINS) / sizeof(PINS[0]);
static int mn[NPINS], mx[NPINS];

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (int i = 0; i < NPINS; i++) {
    pinMode(PINS[i], INPUT);
    int r = analogRead(PINS[i]);
    mn[i] = mx[i] = r;
  }
  Serial.println();
  Serial.println("ESCANER ADC1 eje39 (el motor NO se mueve)");
  Serial.println("Gira el pote a mano de un extremo al otro.");
  Serial.println("El pin que cambie es donde esta conectado el pote.");
  Serial.println("Formato: GPIOxx raw=... min=... max=... rango=...");
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last < 500) { delay(10); return; }
  last = millis();

  int r[NPINS];
  for (int i = 0; i < NPINS; i++) {
    r[i] = analogRead(PINS[i]);
    if (r[i] < mn[i]) mn[i] = r[i];
    if (r[i] > mx[i]) mx[i] = r[i];
    Serial.printf("GPIO%-2d raw=%4d min=%4d max=%4d rango=%4d\n",
                  PINS[i], r[i], mn[i], mx[i], mx[i] - mn[i]);
  }

  int best = 0;
  for (int i = 1; i < NPINS; i++) {
    if ((mx[i] - mn[i]) > (mx[best] - mn[best])) best = i;
  }
  Serial.printf(">> mayor rango: GPIO%d (%d cuentas)\n\n",
                PINS[best], mx[best] - mn[best]);
}

#endif // fin programa inactivo
