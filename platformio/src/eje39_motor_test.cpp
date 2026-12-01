#if 0
#include <Arduino.h>

// PID MANUAL eje 39 con POTE DE GIRO CONTINUO (360 grados, sin tope).
// La posicion es un CIRCULO de 0 a 100 % (0 y 100 son el mismo punto).
// - Error por el camino mas corto (envoltura modulo 100).
// - Zona muerta del pote (cursor sin pista): se atraviesa sin parar hasta
//   GAP_TIMEOUT; si no sale, retrocede despacio por donde entro y para.
// - Detecta realimentacion invertida (el error crece empujando fuerte).
//
// Pote 39, TB6612 canal B: BIN1=16, BIN2=17, PWMB=4. STBY a 3V3.
// Calibracion (sacada de tu log): 0% -> raw ~80, 100% -> raw ~4015.
// UP_IS_FWD = false: en tu log u>0 hacia BAJAR el %, asi que se invierte.
//
// Comandos (115200, Enter): 0-100 = ir | x = PARO | f / r = jog |
// l = historial | s = estado | raw = lectura cruda | t = test | h = ayuda.

#define POT_PIN 39
#define BIN1 16
#define BIN2 17
#define PWMB 4
#define PWM_CH 0

static const int RAW_LO = 80;     // 0 %
static const int RAW_HI = 4015;   // 100 %
static const float COUNTS_PER_PCT = (RAW_HI - RAW_LO) / 100.0f;  // ~39

// Zona muerta: raw <= GAP_LO o raw >= GAP_HI
static const int GAP_LO = 70;
static const int GAP_HI = 4000;

static float Kp = 8.5f;
static int lastU = 0;
static float Ki = 3.5f;
static float Kd = 3.5f;
static const int MAX_PWM = 255;
static const int MIN_PWM = 120;
static const float SETTLE_BAND = 1.0f;
static const float STOP_BAND = 0.4f;
static const float I_MAX = 120.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
static const float RAMP_RATE = 20.0f;   // % por segundo
static const float KFF = 0.6f;
static const int FF_MAX = 60;
static const unsigned long GAP_TIMEOUT = 800;   // ms atravesando la zona muerta
static const unsigned long GAP_RECOVER = 1500;  // ms retrocediendo para salir
static const float WRAP_ZONE = 15.0f;
static const float MAX_JUMP = 4.5f;

static const float DT = 0.020f;

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static const bool UP_IS_FWD = false;   // CORREGIDO: antes true

// ---------- utilidades circulares ----------
static float wrap100(float x) {
  x = fmodf(x, 100.0f);
  if (x < 0) x += 100.0f;
  return x;
}

static float wrapErr(float e) {
  e = fmodf(e, 100.0f);
  if (e > 50.0f) e -= 100.0f;
  if (e < -50.0f) e += 100.0f;
  return e;
}

static float pctFromRaw(int raw) {
  return wrap100((raw - RAW_LO) / COUNTS_PER_PCT);
}

static bool inGap(int raw) {
  return raw <= GAP_LO || raw >= GAP_HI;
}

static int readAvg39() {
  int a = analogRead(POT_PIN); delay(2);
  int b = analogRead(POT_PIN); delay(2);
  int c = analogRead(POT_PIN); delay(2);
  if ((a > b) != (a > c)) return a;
  if ((b > a) != (b > c)) return b;
  return c;
}

static void drivePWM(int u) {
  u = constrain(u, -MAX_PWM, MAX_PWM);
  if (u == 0) { digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW); ledcWrite(PWM_CH, 0); return; }
  bool fwd = ((u > 0) == UP_IS_FWD);
  if (fwd) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); ledcWrite(PWM_CH, abs(u)); }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); ledcWrite(PWM_CH, abs(u)); }
}

static int pidStep(float sp, float pv) {
  float err = wrapErr(sp - pv);
  if (firstRun) { prevPv = pv; firstRun = false; }
  float dRaw = -wrapErr(pv - prevPv) / DT;
  dRaw = constrain(dRaw, -150.0f, 150.0f);
  prevPv = pv;
  dFilt = 0.7f * dFilt + 0.3f * (Kd * dRaw);
  float p = Kp * err;
  float uNoI = p + dFilt;
  if (!(fabsf(uNoI) >= MAX_PWM && ((uNoI > 0) == (err > 0)))) {
    iTerm += Ki * err * DT;
    iTerm = constrain(iTerm, -I_MAX, I_MAX);
  }
  float u = p + iTerm + dFilt;
  if (fabsf(err) <= STOP_BAND) {
    return (int)constrain(iTerm, -MAX_PWM, MAX_PWM);
  }
  if (fabsf(err) > 2.0f && fabsf(u) < MIN_PWM) u = (err >= 0 ? MIN_PWM : -MIN_PWM);
  return (int)constrain(u, -MAX_PWM, MAX_PWM);
}

static float sp = 50.0f;
static float spRef = 50.0f;
static float lastPv = 50.0f;
static int moveDir = 1;
static float overshoot = 0.0f, steadyMax = 0.0f;
static bool reachedFlag = false;
static bool havePv = false;
static float lastGoodPv = 0.0f;
static int badSamples = 0;
static bool signalLost = false;
static bool stalled = false;
static unsigned long stallT0 = 0;
static float stallPv = 0.0f;
static float stallErr0 = 0.0f;

// zona muerta
static bool gapActive = false;
static unsigned long gapT0 = 0, gapRecT0 = 0, gapLog = 0;
static int gapDir = 0;

static unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0, lastStep = 0, lastLog = 0;
static bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
static int reexits = 0;

struct Landing { float sp; float pv; };
static Landing hist[24];
static int nHist = 0;

static void emergencyStop() {
  drivePWM(0);
  lastU = 0;
  sp = lastPv; spRef = lastPv;
  iTerm = 0; dFilt = 0; firstRun = true;
  settled = true; steadyDone = true; stalled = false;
  gapActive = false; gapT0 = 0; gapRecT0 = 0;
  Serial.println("PARADO");
}

static void newSetpoint(float v) {
  v = constrain(v, 0.0f, 100.0f);
  sp = wrap100(v);
  moveDir = (wrapErr(sp - lastPv) >= 0) ? 1 : -1;
  iTerm = 0; dFilt = 0; firstRun = true;
  tMove0 = millis(); inBandSince = 0; steadyT0 = 0;
  settled = false; steadyDone = false; timeoutHit = false; wasIn = false;
  overshoot = 0.0f; steadyMax = 0.0f; reexits = 0; reachedFlag = false;
  stalled = false; stallT0 = 0;
  Serial.printf("Voy a %.0f%% (camino mas corto: %s)\n", sp, moveDir > 0 ? "sube" : "baja");
}

static void printHelp() {
  Serial.println("Comandos: numero 0-100 + Enter = ir | x = PARO | f = jog adelante | r = jog atras | l = historial | s = estado | raw = lectura cruda | t = test | h = ayuda");
}

static void printHistory() {
  Serial.printf("---- HISTORIAL (%d llegadas) ----\n", nHist);
  for (int i = 0; i < nHist; i++)
    Serial.printf("%d) sp=%.0f llego=%.2f\n", i + 1, hist[i].sp, hist[i].pv);
  for (int i = 0; i < nHist; i++) {
    bool seen = false;
    for (int k = 0; k < i; k++) if (hist[k].sp == hist[i].sp) { seen = true; break; }
    if (seen) continue;
    float mn = 0, mx = 0; int cnt = 1;
    for (int j = i + 1; j < nHist; j++)
      if (hist[j].sp == hist[i].sp) {
        cnt++;
        float d = wrapErr(hist[j].pv - hist[i].pv);
        if (d < mn) mn = d;
        if (d > mx) mx = d;
      }
    if (cnt >= 2)
      Serial.printf("SP %.0f x%d: dispersion %.2f%% (~%d raw)\n",
                    hist[i].sp, cnt, mx - mn, (int)((mx - mn) * COUNTS_PER_PCT));
  }
}

static void openLoopTest() {
  Serial.println("Test lazo abierto: fwd+rev a 120 PWM, 0.6 s");
  drivePWM(0);
  delay(300);
  float p0 = pctFromRaw(readAvg39());
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  float p1 = pctFromRaw(readAvg39());
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  float p2 = pctFromRaw(readAvg39());
  Serial.printf("PWM 120: fwd %+.1f%% | rev %+.1f%%\n", wrapErr(p1 - p0), wrapErr(p2 - p1));
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void jog(bool fwd) {
  Serial.println(fwd ? "Jog forward 0.8 s..." : "Jog reverse 0.8 s...");
  drivePWM(0);
  delay(200);
  if (fwd) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); }
  ledcWrite(PWM_CH, 120);
  delay(800);
  drivePWM(0);
  delay(300);
  Serial.printf("tras jog: pv=%.1f%%\n", pctFromRaw(readAvg39()));
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "x") { emergencyStop(); return; }
  if (s == "h") { printHelp(); return; }
  if (s == "raw") {
    int r = readAvg39();
    Serial.printf("raw=%d pv=%.2f%%%s\n", r, pctFromRaw(r), inGap(r) ? " (ZONA MUERTA)" : "");
    return;
  }
  if (s == "s") {
    float pv = pctFromRaw(readAvg39());
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f\n", sp, pv, wrapErr(sp - pv));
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
  Serial.println("?? escribe 0-100, x, l, s, raw, t o h");
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(POT_PIN, INPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMB, PWM_CH);
  drivePWM(0);

  int r0 = readAvg39();
  float pv0 = pctFromRaw(r0);
  sp = pv0; spRef = pv0; lastPv = pv0; lastGoodPv = pv0; havePv = true;
  settled = true; steadyDone = true;
  Serial.printf("PID manual eje39 360 v2 listo. Kp=%.1f Ki=%.1f Kd=%.1f RAMP=%.0f UP_IS_FWD=%d\n",
                Kp, Ki, Kd, RAMP_RATE, (int)UP_IS_FWD);
  Serial.printf("SP inicial = actual (%.1f%%, raw=%d). ", pv0, r0);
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
    int raw = readAvg39();

    // --- Zona muerta ---
    if (inGap(raw)) {
      if (gapT0 == 0) {
        gapT0 = millis();
        gapActive = true;
        gapDir = (lastU >= 0) ? 1 : -1;
        Serial.printf("Pote en zona muerta (raw=%d). Mantengo salida %+d hasta %lu ms.\n",
                      raw, lastU, GAP_TIMEOUT);
      }
      unsigned long dt = millis() - gapT0;
      if (dt < GAP_TIMEOUT) {
        if (millis() - gapLog >= 300) {
          gapLog = millis();
          Serial.printf("... zona muerta raw=%d (%lu ms). atravesando\n", raw, dt);
        }
        drivePWM(lastU);
        return;
      }
      // Timeout: retrocede despacio por donde entro para volver a la pista.
      if (gapRecT0 == 0) {
        gapRecT0 = millis();
        Serial.println("!! Zona muerta > 0.8 s: retrocedo despacio para salir.");
      }
      if (millis() - gapRecT0 < GAP_RECOVER) {
        drivePWM(-gapDir * MIN_PWM);
        return;
      }
      drivePWM(0);
      lastU = 0;
      if (millis() - gapLog >= 1000) {
        gapLog = millis();
        Serial.printf("!! atascado en zona muerta raw=%d, motor parado. Gira el eje a mano y manda otro SP.\n", raw);
      }
      return;
    }
    if (gapActive) {
      gapActive = false;
      gapT0 = 0; gapRecT0 = 0;
      Serial.println("Zona muerta superada; reanudo control.");
    }

    float pv = pctFromRaw(raw);

    // --- Salto imposible, salvo cerca del cruce ---
    float jump = fabsf(wrapErr(pv - lastGoodPv));
    bool nearWrap = (lastGoodPv < WRAP_ZONE || lastGoodPv > 100.0f - WRAP_ZONE) &&
                    (pv < WRAP_ZONE || pv > 100.0f - WRAP_ZONE);
    if (havePv && !nearWrap && jump > MAX_JUMP) {
      badSamples++;
      if (badSamples == 1) Serial.printf("!! salto imposible del pote (%.1f -> %.1f), ignoro muestra (revisa cable cursor)\n", lastGoodPv, pv);
      pv = lastGoodPv;
      if (badSamples >= 25 && !signalLost) {
        signalLost = true;
        drivePWM(0);
        Serial.println("!! POTE SIN SENAL 0.5 s: motor parado hasta lectura valida");
      }
    } else {
      lastGoodPv = pv;
      havePv = true;
      badSamples = 0;
      if (signalLost) { signalLost = false; Serial.println("senal del pote recuperada"); }
    }
    if (signalLost) return;
    lastPv = pv;

    // --- Rampa del SP interno por el camino corto ---
    float dv = wrapErr(sp - spRef);
    float mx = RAMP_RATE * DT;
    float vclose = fabsf(dv) * 0.05f;
    if (vclose < mx) mx = max(vclose, 0.02f);
    float prevRef = spRef;
    if (fabsf(dv) <= mx) spRef = sp;
    else spRef = wrap100(spRef + (dv > 0 ? mx : -mx));
    float refVel = wrapErr(spRef - prevRef) / DT;
    float err = wrapErr(sp - pv);
    int u = pidStep(spRef, pv);
    if (fabsf(wrapErr(spRef - pv)) > STOP_BAND) {
      float ff = constrain(KFF * refVel, (float)-FF_MAX, (float)FF_MAX);
      u += (int)ff;
    }
    u = constrain(u, -MAX_PWM, MAX_PWM);
    u = constrain(u, lastU - 12, lastU + 12);
    lastU = u;
    drivePWM(u);

    // --- STALL y REALIMENTACION INVERTIDA ---
    if (abs(u) > 150 && fabsf(err) > SETTLE_BAND) {
      if (stallT0 == 0) { stallT0 = millis(); stallPv = pv; stallErr0 = fabsf(err); }
      else if (millis() - stallT0 > 1500 && fabsf(err) > stallErr0 + 3.0f) {
        drivePWM(0); lastU = 0; stalled = true;
        Serial.println("!! REALIMENTACION INVERTIDA: el error crece empujando fuerte. Cambia UP_IS_FWD (o los cables del motor).");
      }
      else if (millis() - stallT0 > 2500 && fabsf(wrapErr(pv - stallPv)) < 0.5f) {
        drivePWM(0); lastU = 0; stalled = true;
        Serial.println("!! STALL: empuje fuerte 2.5 s sin avance. Motor parado; manda otro SP o revisa hardware.");
      }
    } else {
      stallT0 = 0;
    }

    bool inBand = fabsf(err) <= SETTLE_BAND;
    bool refDone = fabsf(wrapErr(sp - spRef)) < 0.5f;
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
          float over = -err * moveDir;
          if (over > overshoot) overshoot = over;
        }
      }
      if (!timeoutHit && millis() - tMove0 > MOVE_TIMEOUT) {
        timeoutHit = true;
        drivePWM(0); lastU = 0; stalled = true;   // ahora SI para el motor
        Serial.println("!! 20 s sin asentar: motor parado. Manda otro SP.");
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
      Serial.printf("sp=%.0f ref=%.1f pv=%.2f err=%+.2f u=%+d raw=%d\n", sp, spRef, pv, err, u, raw);
    }
  }
}
#
#endif // fin programa inactivo
