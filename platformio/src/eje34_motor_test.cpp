#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// Prueba motor eje 34 (no toca main.cpp ni las otras pruebas:
// cada prueba vive en su archivo y su env).
//
// Segundo TB6612FNG, canal C: CIN1=33, CIN2=25, PWMC=32. STBY a 3V3.
// Motor a VM con su fuente, tierra comun con el ESP32.
// Limites del pote 34: JOINT_34 {1677 (0%), 65 (100%)} — invertido.

#define CIN1 33
#define CIN2 25
#define PWMC 32
#define PWM_CH 2
#define TEST_SPEED 130          // 0-255, lento a proposito
#define STOP_LOW_PCT 4.0f
#define STOP_HIGH_PCT 96.0f
#define SWEEP_TIMEOUT_MS 9000
#define STALL_WINDOW_MS 1200
#define STALL_MIN_DPCT 0.4f

static int readAvg34() {
  long s = 0;
  for (int i = 0; i < 10; i++) { s += analogRead(34); delay(10); }
  return s / 10;
}

static void motorStop() {
  digitalWrite(CIN1, LOW);
  digitalWrite(CIN2, LOW);
  ledcWrite(PWM_CH, 0);
}

static void motorFwd(int speed) {
  digitalWrite(CIN1, HIGH);
  digitalWrite(CIN2, LOW);
  ledcWrite(PWM_CH, speed);
}

static void motorRev(int speed) {
  digitalWrite(CIN1, LOW);
  digitalWrite(CIN2, HIGH);
  ledcWrite(PWM_CH, speed);
}

static bool fwdIsUp = true;

static bool driveToward(float targetPct, const char *label) {
  Serial.printf(">> %s hacia %.0f%% (vel %d)\n", label, targetPct, TEST_SPEED);
  unsigned long t0 = millis();
  unsigned long stallT0 = millis();
  float lastPct = jointPercent(JOINT_34, readAvg34());
  while (true) {
    int raw = readAvg34();
    if (raw < 20 || raw > 4200) {
      Serial.printf("!! raw=%d fuera de banda segura, paro\n", raw);
      motorStop();
      return false;
    }
    float pct = jointPercent(JOINT_34, raw);
    bool arrived = (targetPct >= 50) ? (pct >= targetPct) : (pct <= targetPct);
    Serial.printf("  eje34 raw=%d cal=%.1f%%\n", raw, pct);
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
  pinMode(34, INPUT);
  pinMode(CIN1, OUTPUT);
  pinMode(CIN2, OUTPUT);
  pinMode(PWMC, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMC, PWM_CH);
  motorStop();

  Serial.println("TEST eje34: CIN1=33 CIN2=25 PWM=32 STBY=3V3");
  Serial.printf("CAL eje34 0%%=%d 100%%=%d\n", JOINT_34.raw0, JOINT_34.raw100);

  int r0 = readAvg34();
  motorFwd(TEST_SPEED);
  delay(400);
  motorStop();
  int r1 = readAvg34();
  Serial.printf("Pulso prueba: raw %d -> %d\n", r0, r1);
  if (abs(r1 - r0) < 12) {
    Serial.println("!! el pote casi no se movio: revisa STBY=3V3, fuente VM, tierras");
    Serial.println("Prueba abortada, resetea para reintentar. No se mueve nada mas.");
    return;
  }
  // Hacia 100% el raw baja (1677 -> 65). Si el raw bajo, forward sube el %.
  fwdIsUp = (r1 < r0);
  Serial.printf("Sentido: forward %s el %%\n", fwdIsUp ? "SUBE" : "BAJA");

  bool ok1 = driveToward(STOP_HIGH_PCT, "Barriendo");
  delay(1000);
  bool ok2 = false;
  if (ok1) ok2 = driveToward(STOP_LOW_PCT, "Volviendo");
  motorStop();
  Serial.printf("FIN prueba eje34: subida=%d bajada=%d. Resetea para repetir.\n",
                (int)ok1, (int)ok2);
}

void loop() {
  int raw = readAvg34();
  Serial.printf("eje34 raw=%d cal=%.1f%% (idle)\n", raw, jointPercent(JOINT_34, raw));
  delay(1500);
}

#endif // fin programa inactivo
