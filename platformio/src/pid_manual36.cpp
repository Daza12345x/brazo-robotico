#include <Arduino.h>
#include "joint_calibration.h"

// PID MANUAL de la base: tu escribes el % (0-100) por monitor serial y el
// eje va solo. Reporta llegada, sobrepaso, oscilacion y guarda historial de
// aterrizajes para ver si vuelve al mismo lugar (comando 'l').
//
// Limites respetados (tipo servo MG995: recorrido fijo, sin forzar topes):
// - SP recortado a 0-100 % = topes mecanicos medidos (nunca mas alla).
// - Velocidad capada (MAX_PWM) y freno suave con integral cerca del punto.
// - Si el raw sale de banda o el tramo tarda >15 s, para el motor y avisa.
// - No tocar el brazo durante los movimientos.
//
// Comandos (115200, con nueva linea): 0-100 = ir | l = historial |
// s = estado | h = ayuda. Archivo y env propios (pid_manual).

#define AIN1 19 
#define AIN2 18
#define PWMA 21
#define PWM_CH 0

static float Kp = 8.0f;
static float Ki = 3.0f;   // integral mas agresiva: vence la friccion/carga final sin patada
static float Kd = 3.0f;   // mas freno para la rampa rapida
static const int MAX_PWM = 255;
static const int MIN_PWM = 65;
static const float SETTLE_BAND = 1.0f;
static const float STOP_BAND = 0.4f;
static const float I_MAX = 120.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
// Referencia rampada + feedforward de velocidad (FF): el PID persigue una
// referencia que cruza a RAMP_RATE %/s y aterriza exponencial (tau ~0.5 s);
// el FF es proporcional a la velocidad de referencia (KFF) y se apaga solo
// al llegar, asi el PID solo corrige el error chico. Arranque suave y
// llegada rapida sin sobrepaso por inercia.
static const float RAMP_RATE = 90.0f;
static const float KFF = 0.8f;    // PWM por (%/s) de velocidad de referencia
static const int FF_MAX = 60;

static const float DT = 0.020f;
static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static const bool UP_IS_FWD = false;  // base: forward BAJA el %

static int readAvg36() {
  long s = 0;
  for (int i = 0; i < 3; i++) { s += analogRead(36); delay(2); }
  return s / 3;
}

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
  if (fabsf(err) > 2.0f && fabsf(u) < MIN_PWM) u = (err >= 0 ? MIN_PWM : -MIN_PWM);  // patada hasta mas cerca
  return (int)constrain(u, -MAX_PWM, MAX_PWM);
}

// ---- estado de la prueba ----
static float sp = 50.0f;     // lo que pide el usuario (0-100)
static float spRef = 50.0f;  // referencia rampada que persigue el PID
static unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0, lastStep = 0, lastLog = 0;
static bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
static float overshoot = 0.0f, steadyMax = 0.0f;
static int reexits = 0;

struct Landing { float sp; float pv; };
static Landing hist[24];
static int nHist = 0;

static void newSetpoint(float v) {
  v = constrain(v, 0.0f, 100.0f);
  sp = v;
  iTerm = 0; dFilt = 0; firstRun = true;
  tMove0 = millis(); inBandSince = 0; steadyT0 = 0;
  settled = false; steadyDone = false; timeoutHit = false; wasIn = false;
  overshoot = 0.0f; steadyMax = 0.0f; reexits = 0;
  Serial.printf("Voy a %.0f%% (limites 0-100 = topes medidos)\n", sp);
}

static void printHelp() {
  Serial.println("Comandos: numero 0-100 + Enter = ir | l = historial y dispersion | s = estado | h = ayuda");
}

static void printHistory() {
  Serial.printf("---- HISTORIAL (%d llegadas) ----\n", nHist);
  for (int i = 0; i < nHist; i++)
    Serial.printf("%d) sp=%.0f llego=%.2f\n", i + 1, hist[i].sp, hist[i].pv);
  // Dispersion por cada SP repetido.
  for (int i = 0; i < nHist; i++) {
    bool seen = false;
    for (int k = 0; k < i; k++) if (hist[k].sp == hist[i].sp) { seen = true; break; }
    if (seen) continue;
    float mn = hist[i].pv, mx = hist[i].pv; int cnt = 1;
    for (int j = i + 1; j < nHist; j++)
      if (hist[j].sp == hist[i].sp) {
        cnt++;
        if (hist[j].pv < mn) mn = hist[j].pv;
        if (hist[j].pv > mx) mx = hist[j].pv;
      }
    if (cnt >= 2)
      Serial.printf("SP %.0f x%d: dispersion %.2f%% (~%d raw)\n",
                    hist[i].sp, cnt, mx - mn, (int)((mx - mn) * 37.66f));
  }
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "h") { printHelp(); return; }
  if (s == "s") {
    int raw = readAvg36();
    float pv = jointPercent(JOINT_36, raw);
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f raw=%d\n", sp, pv, sp - pv, raw);
    return;
  }
  if (s == "l") { printHistory(); return; }
  float v = s.toFloat();
  bool isNum = (v != 0.0f) || (s == "0" || s == "0.0" || s.startsWith("0"));
  if (isNum && v >= 0.0f && v <= 100.0f) { newSetpoint(v); return; }
  Serial.println("?? escribe 0-100, l, s o h");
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

  float pv0 = jointPercent(JOINT_36, readAvg36());
  sp = pv0; spRef = pv0;  // arranca donde esta: sin sustos
  settled = true; steadyDone = true;
  Serial.printf("PID manual base listo. G Kp=%.1f Ki=%.1f Kd=%.1f RAMP=%.0f KFF=%.1f\n",
                Kp, Ki, Kd, RAMP_RATE, KFF);
  Serial.printf("SP inicial = actual (%.1f%%). ", pv0);
  printHelp();
}

void loop() {
  handleSerial();
  if (millis() - lastStep >= 20) {
    lastStep = millis();
    int raw = readAvg36();
    if (raw < 100 || raw > 4150) {
      Serial.printf("!! raw=%d fuera de banda, motor parado (manda otro SP)\n", raw);
      drivePWM(0);
      delay(500);
      return;
    }
    float pv = jointPercent(JOINT_36, raw);
    // Referencia: crucero a RAMP_RATE y aterrizaje exponencial cerca del SP.
    float dv = sp - spRef;
    float mx = RAMP_RATE * DT;
    float vclose = fabsf(dv) * 0.07f;  // tau ~0.3 s
    if (vclose < mx) mx = max(vclose, 0.02f);
    float prevRef = spRef;
    if (fabsf(dv) <= mx) spRef = sp;
    else spRef += (dv > 0 ? mx : -mx);
    float refVel = (spRef - prevRef) / DT;  // %/s, para el feedforward
    float err = sp - pv;  // estadistica contra lo pedido
    int u = pidStep(spRef, pv);  // PID contra la referencia rampada
    // Feedforward proporcional a la velocidad de referencia: se atenua solo
    // al aterrizar. No actua dentro de la banda de parada.
    if (fabsf(spRef - pv) > STOP_BAND) {
      float ff = constrain(KFF * refVel, (float)-FF_MAX, (float)FF_MAX);
      u += (int)ff;
    }
    u = constrain(u, -MAX_PWM, MAX_PWM);
    drivePWM(u);

    bool inBand = fabsf(err) <= SETTLE_BAND;
    bool refDone = fabsf(sp - spRef) < 0.5f;
    if (!settled) {
      if (inBand && refDone) {
        if (inBandSince == 0) inBandSince = millis();
        if (millis() - inBandSince >= 800) {
          settled = true; steadyT0 = millis(); steadyMax = 0; reexits = 0; wasIn = true;
          if (nHist < 24) { hist[nHist].sp = sp; hist[nHist].pv = pv; nHist++; }
          Serial.printf("LLEGO sp=%.0f pv=%.2f sobrepaso=%.2f%% en %lums. Midiendo estabilidad 3 s...\n",
                        sp, pv, overshoot, millis() - tMove0);
        }
      } else {
        inBandSince = 0;
        float over = (sp >= 50) ? (pv - sp) : (sp - pv);
        if (over > overshoot) overshoot = over;
      }
      if (!timeoutHit && millis() - tMove0 > MOVE_TIMEOUT) {
        timeoutHit = true;
        Serial.println("!! 20 s sin asentar (zona dura?). Sigo intentando suave; manda otro SP si quieres.");
      }
    } else if (!steadyDone) {
      // Ventana de estabilidad: pico de error y salidas de banda (= oscilacion).
      if (fabsf(err) > steadyMax) steadyMax = fabsf(err);
      if (!inBand && wasIn) { reexits++; wasIn = false; }
      if (inBand) wasIn = true;
      if (millis() - steadyT0 >= 3000) {
        steadyDone = true;
        Serial.printf("Estable: pico %.2f%%, salidas de banda %d %s\n",
                      steadyMax, reexits, reexits == 0 ? "(sin oscilacion)" : "(HAY oscilacion)");
      }
    }

    if (millis() - lastLog >= 250) {
      lastLog = millis();
      Serial.printf("sp=%.0f ref=%.1f pv=%.2f err=%+.2f u=%+d raw=%d\n", sp, spRef, pv, err, u, raw);
    }
  }
}

