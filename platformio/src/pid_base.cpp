#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// PID de posicion para la BASE (pote 36, TB6612 canal A: AIN1=19, AIN2=18, PWMA=21).
// El motor (caja MG995) se maneja como DC + pote externo: el PID cierra el
// lazo con jointPercent(JOINT_36). Archivo y env propios (pid_base);
// src/main.cpp y las demas pruebas quedan intactas.
//
// Secuencia automatica: escalones 20 -> 80 -> 50 -> 30 %, mide tiempo de
// establecimiento, sobrepaso y error final por tramo, y luego MANTIENE el
// ultimo setpoint (regulacion). No tocar el brazo durante la prueba.

#define AIN1 19
#define AIN2 18
#define PWMA 21
#define PWM_CH 0

// ---- Ganancias (unidades: PWM por % de error) ----
static float Kp = 5.0f;
static float Ki = 1.5f;
static float Kd = 2.0f;   // derivativo sobre la medicion (sin kick)
static const int MAX_PWM = 200;
static const int MIN_PWM = 65;    // vence la friccion estatica
static const float SETTLE_BAND = 1.0f;  // %: dentro se considera llegado
static const float STOP_BAND = 0.4f;    // %: dentro se apaga el motor
static const float I_MAX = 120.0f;

static const float DT = 0.020f;  // 20 ms

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static int readAvg36() {
  long s = 0;
  for (int i = 0; i < 3; i++) { s += analogRead(36); delay(2); }
  return s / 3;
}

// Base: forward (AIN1 HIGH) BAJA el % — u>0 debe SUBIRlo, asi que va al reves.
static const bool UP_IS_FWD = false;

static void drivePWM(int u) {
  u = constrain(u, -MAX_PWM, MAX_PWM);
  if (u == 0) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); ledcWrite(PWM_CH, 0); return; }
  bool fwd = ((u > 0) == UP_IS_FWD);
  if (fwd) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); ledcWrite(PWM_CH, abs(u)); }
  else { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); ledcWrite(PWM_CH, abs(u)); }
}

// Un paso de PID. Devuelve u aplicado.
static int pidStep(float sp, float pv) {
  float err = sp - pv;
  if (firstRun) { prevPv = pv; firstRun = false; }
  float dRaw = -(pv - prevPv) / DT;  // derivativo sobre medicion (%/s)
  prevPv = pv;
  dFilt = 0.7f * dFilt + 0.3f * (Kd * dRaw);

  float p = Kp * err;
  // Anti-windup condicional: integra solo si no satura en el mismo sentido.
  float uNoI = p + dFilt;
  if (!(fabsf(uNoI) >= MAX_PWM && ((uNoI > 0) == (err > 0)))) {
    iTerm += Ki * err * DT;
    iTerm = constrain(iTerm, -I_MAX, I_MAX);
  }
  float u = p + iTerm + dFilt;

  if (fabsf(err) <= STOP_BAND) { iTerm *= 0.9f; return 0; }  // quieto en el punto
  if (fabsf(err) > 3.0f && fabsf(u) < MIN_PWM) u = (err >= 0 ? MIN_PWM : -MIN_PWM);  // patada solo lejos
  return (int)constrain(u, -MAX_PWM, MAX_PWM);
}

struct MoveRes { float sp; long settleMs; float overshoot; float errFinal; bool ok; };

static MoveRes doMove(float sp) {
  MoveRes r = {sp, -1, 0.0f, 0.0f, false};
  Serial.printf("== SP %.0f%% ==\n", sp);
  unsigned long t0 = millis(), inBandSince = 0, lastLog = 0, lastStep = 0;
  float errSum = 0; int errN = 0;
  bool reached = false;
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
      // Sobrepaso real: excursion mas alla del SP tras entrar en banda.
      if (fabsf(err) <= SETTLE_BAND) reached = true;
      if (reached) {
        float over = (sp >= 50) ? (pv - sp) : (sp - pv);
        if (over > r.overshoot) r.overshoot = over;
      }
      int u = pidStep(sp, pv);
      drivePWM(u);
      if (millis() - lastLog >= 100) {
        lastLog = millis();
        Serial.printf("t=%lus sp=%.0f pv=%.2f err=%+.2f u=%+d\n",
                      (millis() - t0) / 1000, sp, pv, err, u);
      }
      if (fabsf(err) <= SETTLE_BAND) {
        if (inBandSince == 0) inBandSince = millis();
        errSum += err; errN++;
        if (millis() - inBandSince >= 800) {
          r.settleMs = millis() - t0;
          r.errFinal = errSum / errN;
          r.ok = true;
          Serial.printf("OK sp=%.0f settle=%lums errFinal=%+.3f%% over=%.2f%%\n",
                        sp, r.settleMs, r.errFinal, r.overshoot);
          drivePWM(0);
          delay(600);
          return r;
        }
      } else {
        inBandSince = 0; errSum = 0; errN = 0;
      }
    }
  }
  Serial.printf("!! timeout sp=%.0f (no establecio)\n", sp);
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

  Serial.println("PID base: Kp Ki Kd sobre medicion, anti-windup, banda muerta");
  Serial.printf("G Kp=%.1f Ki=%.1f Kd=%.1f MAX=%d MIN=%d\n", Kp, Ki, Kd, MAX_PWM, MIN_PWM);
  Serial.printf("CAL base 0%%=%d 100%%=%d\n", JOINT_36.raw0, JOINT_36.raw100);

  const float seq[] = {20.0f, 80.0f, 50.0f, 30.0f};
  MoveRes res[4];
  for (int i = 0; i < 4; i++) res[i] = doMove(seq[i]);

  Serial.println("---- RESUMEN ----");
  for (int i = 0; i < 4; i++)
    Serial.printf("sp=%.0f ok=%d settle=%ldms over=%.2f%% errFinal=%+.3f%%\n",
                  res[i].sp, res[i].ok, res[i].settleMs, res[i].overshoot, res[i].errFinal);
  Serial.println("Mantengo ultimo SP (30%). Resetea para repetir.");
}

void loop() {
  // Regulacion continua en el ultimo setpoint.
  static unsigned long lastStep = 0, lastLog = 0;
  if (millis() - lastStep >= 20) {
    lastStep = millis();
    float pv = jointPercent(JOINT_36, readAvg36());
    int u = pidStep(30.0f, pv);
    drivePWM(u);
    if (millis() - lastLog >= 500) {
      lastLog = millis();
      Serial.printf("hold sp=30 pv=%.2f err=%+.2f u=%+d\n", pv, 30.0f - pv, u);
    }
  }
}

#endif // fin programa inactivo
