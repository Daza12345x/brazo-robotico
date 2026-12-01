// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// PID MANUAL del eje 34: escribes el % (0-100) por monitor serial y el eje
// va solo. Receta probada (rampa + feedforward + PID con anti-windup) mas
// protecciones: ignora saltos imposibles del pote, STALL si empuja sin
// avance, clamp anti -0.0. Solo este archivo compila.
//
// Pote 35, TB6612 canal D: DIN1=27, DIN2=14, PWMD=12. STBY a 3V3.
// Calibracion eje35: 0% -> raw 2697, 100% -> raw 1512 (invertido).
// En el 34 forward BAJA el % (UP_IS_FWD = false).
// No tocar el brazo durante los movimientos.
//
// Comandos (115200, con nueva linea): 0-100 = ir | l = historial y
// dispersion | s = estado | t = test lazo abierto | h = ayuda.

#define DIN1 27
#define DIN2 14
#define PWMD 12
#define PWM_CH 0

static float Kp = 8.0f;
static float Ki = 3.0f;
static float Kd = 3.0f;
static const int MAX_PWM = 255;
static const int MIN_PWM = 65;    // vence la friccion estatica
static const float SETTLE_BAND = 1.0f;  // %: dentro se considera llegado
static const float STOP_BAND = 0.4f;    // %: dentro se apaga el motor
static const float I_MAX = 120.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
// Rampa del SP interno + feedforward: arranque suave sin patada.
static const float RAMP_RATE = 35.0f;  // suave: no sacude el cursor flojo
static const float KFF = 0.6f;
static const int FF_MAX = 60;

static const float DT = 0.020f;  // 20 ms

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static const bool UP_IS_FWD = true;  // eje35: forward SUBE el %

static int readAvg35() {
  long s = 0;
  for (int i = 0; i < 3; i++) { s += analogRead(35); delay(2); }
  return s / 3;
}

static void drivePWM(int u) {
  u = constrain(u, -MAX_PWM, MAX_PWM);
  if (u == 0) { digitalWrite(DIN1, LOW); digitalWrite(DIN2, LOW); ledcWrite(PWM_CH, 0); return; }
  bool fwd = ((u > 0) == UP_IS_FWD);
  if (fwd) { digitalWrite(DIN1, HIGH); digitalWrite(DIN2, LOW); ledcWrite(PWM_CH, abs(u)); }
  else { digitalWrite(DIN1, LOW); digitalWrite(DIN2, HIGH); ledcWrite(PWM_CH, abs(u)); }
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
  if (fabsf(err) > 2.0f && fabsf(u) < MIN_PWM) u = (err >= 0 ? MIN_PWM : -MIN_PWM);
  return (int)constrain(u, -MAX_PWM, MAX_PWM);
}

static float sp = 50.0f;
static float spRef = 50.0f;
static float overshoot = 0.0f, steadyMax = 0.0f;
static bool reachedFlag = false;
static int lastGoodRaw = -1;
static int badSamples = 0;
static bool signalLost = false;
static bool stalled = false;
static unsigned long stallT0 = 0;
static float stallPv = 0.0f;

static unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0, lastStep = 0, lastLog = 0;
static bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
static int reexits = 0;

struct Landing { float sp; float pv; };
static Landing hist[24];
static int nHist = 0;

static void newSetpoint(float v) {
  v = constrain(v, 0.0f, 100.0f);  // rango 0-100 como el manual de la base
  sp = v;
  iTerm = 0; dFilt = 0; firstRun = true;
  tMove0 = millis(); inBandSince = 0; steadyT0 = 0;
  settled = false; steadyDone = false; timeoutHit = false; wasIn = false;
  overshoot = 0.0f; steadyMax = 0.0f; reexits = 0; reachedFlag = false;
  stalled = false; stallT0 = 0;
  Serial.printf("Voy a %.0f%%\n", sp);
}

static void printHelp() {
  Serial.println("Comandos: numero 0-100 + Enter = ir | f = jog adelante | r = jog atras | l = historial | s = estado | t = test | h = ayuda");
}

static void printHistory() {
  Serial.printf("---- HISTORIAL (%d llegadas) ----\n", nHist);
  for (int i = 0; i < nHist; i++)
    Serial.printf("%d) sp=%.0f llego=%.2f\n", i + 1, hist[i].sp, hist[i].pv);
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
                    hist[i].sp, cnt, mx - mn, (int)((mx - mn) * 11.85f));
  }
}

static void openLoopTest() {
  // Solo a 120 PWM y 0.6 s por sentido: suficiente para ver si responde
  // sin estrellar el eje contra los topes.
  Serial.println("Test lazo abierto: fwd+rev a 120 PWM, 0.6 s");
  drivePWM(0);
  delay(300);
  int r0 = readAvg35();
  digitalWrite(DIN1, HIGH); digitalWrite(DIN2, LOW); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  int r1 = readAvg35();
  digitalWrite(DIN1, LOW); digitalWrite(DIN2, HIGH); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  int r2 = readAvg35();
  Serial.printf("PWM 120: fwd %+.1f%% | rev %+.1f%%\n",
                (r1 - r0) / 11.85f, (r2 - r1) / 11.85f);
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void jog(bool fwd) {
  // Movimiento a ciegas (sin pote): pulsos cortos para mover a ojo.
  // Mira el brazo; si golpea un tope, no repitas en ese sentido.
  Serial.println(fwd ? "Jog forward 0.8 s..." : "Jog reverse 0.8 s...");
  drivePWM(0);
  delay(200);
  if (fwd) { digitalWrite(DIN1, HIGH); digitalWrite(DIN2, LOW); }
  else { digitalWrite(DIN1, LOW); digitalWrite(DIN2, HIGH); }
  ledcWrite(PWM_CH, 120);
  delay(800);
  drivePWM(0);
  delay(300);
  Serial.printf("tras jog: pv=%.1f%%\n", jointPercent(JOINT_35, readAvg35()));
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "h") { printHelp(); return; }
  if (s == "s") {
    float pv = jointPercent(JOINT_35, readAvg35());
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f\n", sp, pv, sp - pv);
    return;
  }
  if (s == "l") { printHistory(); return; }
  if (s == "t") { openLoopTest(); return; }
  if (s == "f") { jog(true); return; }
  if (s == "r") { jog(false); return; }
  float v = s.toFloat();
  bool isNum = (v != 0.0f) || (s == "0" || s == "0.0" || s.startsWith("0"));
  if (isNum && v >= 0.0f && v <= 100.0f) { newSetpoint(v); return; }
  if (isNum) { Serial.println("?? fuera de rango: solo 0-100"); return; }
  Serial.println("?? escribe 0-100, l, s, t o h");
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(35, INPUT);
  pinMode(DIN1, OUTPUT);
  pinMode(DIN2, OUTPUT);
  pinMode(PWMD, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMD, PWM_CH);
  drivePWM(0);

  float pv0 = jointPercent(JOINT_35, readAvg35());
  sp = constrain(pv0, 0.0f, 100.0f);
  spRef = pv0;
  settled = true; steadyDone = true;
  Serial.printf("PID manual eje35 listo. G Kp=%.1f Ki=%.1f Kd=%.1f RAMP=%.0f KFF=%.1f\n",
                Kp, Ki, Kd, RAMP_RATE, KFF);
  Serial.printf("SP inicial = actual (%.1f%%). ", pv0);
  printHelp();
}

void loop() {
  handleSerial();
  if (millis() - lastStep >= 20) {
    lastStep = millis();
    if (stalled) {
      drivePWM(0);
      if (millis() - lastLog >= 1000) {
        lastLog = millis();
        Serial.println("STALL activo: motor parado, manda otro SP");
      }
      return;
    }
    int raw = readAvg35();
    if (lastGoodRaw >= 0 && abs(raw - lastGoodRaw) > 150) {
      badSamples++;
      if (badSamples == 1) Serial.println("!! salto imposible del pote, ignoro muestra (revisa cable cursor)");
      raw = lastGoodRaw;
      if (badSamples >= 25 && !signalLost) {
        signalLost = true;
        drivePWM(0);
        Serial.println("!! POTE SIN SENAL 0.5 s: motor parado hasta lectura valida");
      }
    } else {
      lastGoodRaw = raw;
      badSamples = 0;
      if (signalLost) { signalLost = false; Serial.println("senal del pote recuperada"); }
    }
    if (signalLost) return;
    if (raw < 30 || raw > 4150) {
      Serial.println("!! lectura fuera de banda, motor parado (manda otro SP)");
      drivePWM(0);
      delay(500);
      return;
    }
    float pv = jointPercent(JOINT_35, raw);
    float dv = sp - spRef;
    float mx = RAMP_RATE * DT;
    float vclose = fabsf(dv) * 0.05f;  // aterrizaje mas blando
    if (vclose < mx) mx = max(vclose, 0.02f);
    float prevRef = spRef;
    if (fabsf(dv) <= mx) spRef = sp;
    else spRef += (dv > 0 ? mx : -mx);
    float refVel = (spRef - prevRef) / DT;
    float err = sp - pv;
    int u = pidStep(spRef, pv);
    if (fabsf(spRef - pv) > STOP_BAND) {
      float ff = constrain(KFF * refVel, (float)-FF_MAX, (float)FF_MAX);
      u += (int)ff;
    }
    u = constrain(u, -MAX_PWM, MAX_PWM);
    drivePWM(u);
    if (abs(u) > 150) {
      if (stallT0 == 0) { stallT0 = millis(); stallPv = pv; }
      else if (millis() - stallT0 > 2500 && fabsf(pv - stallPv) < 0.5f) {
        drivePWM(0);
        stalled = true;
        Serial.println("!! STALL: empuje fuerte 2.5 s sin avance. Motor parado; manda otro SP o revisa hardware.");
      }
    } else {
      stallT0 = 0;
    }
    bool inBand = fabsf(err) <= SETTLE_BAND;
    bool refDone = fabsf(sp - spRef) < 0.5f;
    if (!settled) {
      if (inBand && refDone) {
        reachedFlag = true;
        if (inBandSince == 0) inBandSince = millis();
        if (millis() - inBandSince >= 800) {
          settled = true; steadyT0 = millis(); steadyMax = 0; reexits = 0; wasIn = true;
          if (nHist < 24) { hist[nHist].sp = sp; hist[nHist].pv = pv; nHist++; }
          Serial.printf("LLEGO sp=%.0f pv=%.2f sobrepaso=%.2f%% en %lums. Midiendo estabilidad 3 s...\n",
                        sp, pv, overshoot, millis() - tMove0);
          drivePWM(0);
          delay(600);
        }
      } else {
        inBandSince = 0;
        if (reachedFlag) {
          float over = (sp >= 50) ? (pv - sp) : (sp - pv);
          if (over > overshoot) overshoot = over;
        }
      }
      if (!timeoutHit && millis() - tMove0 > MOVE_TIMEOUT) {
        timeoutHit = true;
        Serial.println("!! 20 s sin asentar (zona dura?). Sigo intentando suave; manda otro SP si quieres.");
      }
    } else if (!steadyDone) {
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
      Serial.printf("sp=%.0f ref=%.1f pv=%.2f err=%+.2f u=%+d\n", sp, spRef, pv, err, u);
    }
  }
}
