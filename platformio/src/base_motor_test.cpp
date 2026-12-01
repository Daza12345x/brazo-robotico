#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// Prueba motor eje BASE (no borra la lectura de potes: ese codigo sigue
// intacto en src/main.cpp y se compila con el env por defecto esp32dev).
// Este archivo solo se compila con el env base_motor.
//
// TB6612FNG canal A: AIN1=19, AIN2=18, PWMA=21. STBY a 3V3 (siempre enabled).
// Motor a VM con su fuente, tierra comun con el ESP32.
// Limites del pote base: JOINT_36 {4094 (0%), 328 (100%)} — invertido.

#define AIN1 19
#define AIN2 18
#define PWMA 21
#define PWM_CH 0
#define TEST_SPEED 130          // 0-255, lento a proposito
#define STOP_LOW_PCT 4.0f       // margen interno: no golpear topes
#define STOP_HIGH_PCT 96.0f
#define SWEEP_TIMEOUT_MS 9000
#define STALL_WINDOW_MS 1200
#define STALL_MIN_DPCT 0.4f

static int readAvg36() {
  long s = 0;
  for (int i = 0; i < 10; i++) { s += analogRead(36); delay(10); }
  return s / 10;
}

static void motorStop() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  ledcWrite(PWM_CH, 0);
}

// fwd=true: AIN1 HIGH / AIN2 LOW. Devuelve nada.
static void motorFwd(int speed) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  ledcWrite(PWM_CH, speed);
}

static void motorRev(int speed) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  ledcWrite(PWM_CH, speed);
}

// Mueve hacia el % objetivo usando la calibracion. fwdIsUp=true significa
// que "forward" sube el % (se autodetecta al inicio).
static bool fwdIsUp = true;

static bool driveToward(float targetPct, const char *label) {
  Serial.printf(">> %s hacia %.0f%% (vel %d)\n", label, targetPct, TEST_SPEED);
  unsigned long t0 = millis();
  unsigned long stallT0 = millis();
  float lastPct = jointPercent(JOINT_36, readAvg36());
  while (true) {
    int raw = readAvg36();
    if (raw < 150 || raw > 4200) {
      Serial.printf("!! raw=%d fuera de banda segura, paro\n", raw);
      motorStop();
      return false;
    }
    float pct = jointPercent(JOINT_36, raw);
    bool arrived = (targetPct >= 50) ? (pct >= targetPct) : (pct <= targetPct);
    Serial.printf("  base raw=%d cal=%.1f%%\n", raw, pct);
    if (arrived) {
      Serial.printf("OK llego a %.1f%% (raw=%d)\n", pct, raw);
      motorStop();
      return true;
    }
    if (millis() - t0 > SWEEP_TIMEOUT_MS) {
      Serial.println("!! timeout sin llegar, paro (revisa STBY/fuente/carga)");
      motorStop();
      return false;
    }
    if (millis() - stallT0 > STALL_WINDOW_MS) {
      if (fabsf(pct - lastPct) < STALL_MIN_DPCT) {
        Serial.println("!! atascado (no avanza el pote), paro");
        motorStop();
        return false;
      }
      lastPct = pct;
      stallT0 = millis();
    }
    // Elige direccion segun a donde hay que ir y el mapeo autodetectado.
    bool needUp = pct < targetPct;
    if (needUp == fwdIsUp) motorFwd(TEST_SPEED);
    else motorRev(TEST_SPEED);
    delay(250);
  }
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(36, INPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMA, PWM_CH);
  motorStop();

  Serial.println("TEST base: AIN1=19 AIN2=18 PWM=21 STBY=3V3");
  Serial.printf("CAL base 0%%=%d 100%%=%d\n", JOINT_36.raw0, JOINT_36.raw100);

  // Autodeteccion de sentido: pulso forward 400 ms y miro el pote.
  int r0 = readAvg36();
  motorFwd(TEST_SPEED);
  delay(400);
  motorStop();
  int r1 = readAvg36();
  Serial.printf("Pulso prueba: raw %d -> %d\n", r0, r1);
  if (abs(r1 - r0) < 12) {
    Serial.println("!! el pote casi no se movio: revisa STBY=3V3, fuente VM, tierras");
    Serial.println("Prueba abortada, resetea para reintentar. No se mueve nada mas.");
    return;
  }
  // Hacia 100% el raw baja (4094 -> 328). Si el raw bajo, forward sube el %.
  fwdIsUp = (r1 < r0);
  Serial.printf("Sentido: forward %s el %%\n", fwdIsUp ? "SUBE" : "BAJA");

  bool ok1 = driveToward(STOP_HIGH_PCT, "Barriendo");
  delay(1000);
  bool ok2 = false;
  if (ok1) ok2 = driveToward(STOP_LOW_PCT, "Volviendo");
  motorStop();
  Serial.printf("FIN prueba base: subida=%d bajada=%d. Resetea para repetir.\n",
                (int)ok1, (int)ok2);
}

void loop() {
  // Sin movimiento tras la prueba: solo reporta posicion.
  int raw = readAvg36();
  Serial.printf("base raw=%d cal=%.1f%% (idle)\n", raw, jointPercent(JOINT_36, raw));
  delay(1500);
}

#endif // fin programa inactivo
