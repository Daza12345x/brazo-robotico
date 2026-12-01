#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// Test de REPETIBILIDAD de la base: va y vuelve 30 <-> 70 % varias veces y
// mide la dispersion al volver al mismo punto. Mismas ganancias ya afinadas
// del PID (copia de src/pid_base.cpp, ese archivo no se toca).
// No tocar el brazo durante la prueba.

#define AIN1 19
#define AIN2 18
#define PWMA 21
#define PWM_CH 0

static float Kp = 5.0f;
static float Ki = 1.5f;
static float Kd = 2.0f;
static const int MAX_PWM = 200;
static const int MIN_PWM = 65;
static const float SETTLE_BAND = 1.0f;
static const float STOP_BAND = 0.4f;
static const float I_MAX = 120.0f;

static const float DT = 0.020f;

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static int readAvg36() {
  long s = 0;
  for (int i = 0; i < 3; i++) { s += analogRead(36); delay(2); }
  return s / 3;
}

static const bool UP_IS_FWD = false;

static void drivePWM(int u) {
  u = constrain(u, -MAX_PWM, MAX_PWM);
  if (u == 0) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); ledcWrite(PWM_CH, 0); return; }
  bool fwd = ((u > 0) == UP_IS_FWD);
  if (fwd) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); ledcWrite(PWM_CH, abs(u)); }
  else { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); ledcWrite(PWM_CH, abs(u)); }
}

static int pidStep(float sp, float pv) {
  float err = sp - pv;
  if (firstRun) { prevPv = pv; firstRun = false; }
  float dRaw = -(pv - prevPv) / DT;
  prevPv = pv;
  dFilt = 0.7f * dFilt + 0.3f * (Kd * dRaw);

  float p = Kp * err;
  float uNoI = p + dFilt;
  if (!(fabsf(uNoI) >= MAX_PWM && ((uNoI > 0) == (err > 0)))) {
    iTerm += Ki * err * DT;
    iTerm = constrain(iTerm, -I_MAX, I_MAX);
  }
  float u = p + iTerm + dFilt;

  if (fabsf(err) <= STOP_BAND) { iTerm *= 0.9f; return 0; }
  if (fabsf(err) > 3.0f && fabsf(u) < MIN_PWM) u = (err >= 0 ? MIN_PWM : -MIN_PWM);
  return (int)constrain(u, -MAX_PWM, MAX_PWM);
}

struct MoveRes { float sp; long settleMs; float errFinal; int rawFinal; bool ok; };

static MoveRes doMove(float sp) {
  MoveRes r = {sp, -1, 0.0f, 0, false};
  Serial.printf("== SP %.0f%% ==\n", sp);
  unsigned long t0 = millis(), inBandSince = 0, lastLog = 0, lastStep = 0;
  float errSum = 0; int errN = 0, rawSum = 0, rawN = 0;
  iTerm = 0; dFilt = 0; firstRun = true;
  while (millis() - t0 < 12000) {
    if (millis() - lastStep >= 20) {
      lastStep = millis();
      int raw = readAvg36();
      if (raw < 100 || raw > 4150) {
        Serial.printf("!! raw=%d fuera de banda, ABORTO\n", raw);
        drivePWM(0);
        return r;
      }
      float pv = jointPercent(JOINT_36, raw);
      float err = sp - pv;
      int u = pidStep(sp, pv);
      drivePWM(u);
      if (millis() - lastLog >= 500) {
        lastLog = millis();
        Serial.printf("t=%lus sp=%.0f pv=%.2f err=%+.2f u=%+d\n",
                      (millis() - t0) / 1000, sp, pv, err, u);
      }
      if (fabsf(err) <= SETTLE_BAND) {
        if (inBandSince == 0) inBandSince = millis();
        errSum += err; errN++; rawSum += raw; rawN++;
        if (millis() - inBandSince >= 800) {
          r.settleMs = millis() - t0;
          r.errFinal = errSum / errN;
          r.rawFinal = rawSum / rawN;
          r.ok = true;
          Serial.printf("LLEGA sp=%.0f pv=%.2f (raw=%d) settle=%lums\n",
                        sp, sp - r.errFinal, r.rawFinal, r.settleMs);
          drivePWM(0);
          delay(600);
          return r;
        }
      } else {
        inBandSince = 0; errSum = 0; errN = 0; rawSum = 0; rawN = 0;
      }
    }
  }
  Serial.printf("!! timeout sp=%.0f\n", sp);
  drivePWM(0);
  delay(600);
  return r;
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
  drivePWM(0);

  Serial.println("REPEAT base: 70->30->70->30->70->30->70, dispersion al volver");
  const float seq[] = {70.0f, 30.0f, 70.0f, 30.0f, 70.0f, 30.0f, 70.0f};
  MoveRes res[7];
  for (int i = 0; i < 7; i++) res[i] = doMove(seq[i]);

  // Dispersion por punto: max-min de los pv de llegada.
  float pv30[3], pv70[4]; int n30 = 0, n70 = 0;
  for (int i = 0; i < 7; i++) {
    if (!res[i].ok) continue;
    float pvLand = res[i].sp - res[i].errFinal;
    if (res[i].sp < 50 && n30 < 3) pv30[n30++] = pvLand;
    if (res[i].sp > 50 && n70 < 4) pv70[n70++] = pvLand;
  }
  Serial.println("---- LLEGADAS ----");
  for (int i = 0; i < 7; i++)
    Serial.printf("voy%d sp=%.0f pv=%.2f (raw=%d) ok=%d\n",
                  i + 1, res[i].sp, res[i].sp - res[i].errFinal, res[i].rawFinal, res[i].ok);
  if (n30 == 3) {
    float mn = pv30[0], mx = pv30[0];
    for (int i = 1; i < 3; i++) { if (pv30[i] < mn) mn = pv30[i]; if (pv30[i] > mx) mx = pv30[i]; }
    Serial.printf("Punto 30%%: %.2f %.2f %.2f -> dispersion %.2f%% (~%d raw)\n",
                  pv30[0], pv30[1], pv30[2], mx - mn, (int)((mx - mn) * 37.66f));
  }
  if (n70 == 4) {
    float mn = pv70[0], mx = pv70[0];
    for (int i = 1; i < 4; i++) { if (pv70[i] < mn) mn = pv70[i]; if (pv70[i] > mx) mx = pv70[i]; }
    Serial.printf("Punto 70%%: %.2f %.2f %.2f %.2f -> dispersion %.2f%% (~%d raw)\n",
                  pv70[0], pv70[1], pv70[2], pv70[3], mx - mn, (int)((mx - mn) * 37.66f));
  }
  Serial.println("FIN repeat. Mantengo 70%. Resetea para repetir.");
}

void loop() {
  static unsigned long lastStep = 0, lastLog = 0;
  if (millis() - lastStep >= 20) {
    lastStep = millis();
    float pv = jointPercent(JOINT_36, readAvg36());
    int u = pidStep(70.0f, pv);
    drivePWM(u);
    if (millis() - lastLog >= 1000) {
      lastLog = millis();
      Serial.printf("hold sp=70 pv=%.2f err=%+.2f u=%+d\n", pv, 70.0f - pv, u);
    }
  }
}

#endif // fin programa inactivo
