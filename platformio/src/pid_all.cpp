#include <Arduino.h>

// PID MANUAL 3 EJES en una sola placa ESP32 (PID siempre activo en J2/J3;
// J1 apaga motor al llegar porque la base no tiene gravedad que vencer).
//
// J1 base (pot36, TB6612 canal A: AIN1=19, AIN2=18, PWMA=21, ch PWM 0)
// J2 (pot39, TB6612 canal B: BIN1=16, BIN2=17, PWMB=4, ch PWM 1)
// J3 (pot34, TB6612 canal C: CIN1=33, CIN2=25, PWMC=32, ch PWM 2)
// STBY de los drivers a 3V3 (puenteado en hardware).
//
// Protocolo serie (115200, con nueva linea; J = 1/2/3):
//   J1 50 | J2 30 | J3 70  = ir a % (0-100, recortado)
//   S | S1 | S2 | S3       = estado: "Jn sp=.. ref=.. pv=.. err=.. u=.. raw=.."
//   RAW | RAW1 | RAW2 | RAW3 = lectura cruda: "Jn raw=.. pv=.."
//   F1 | R1 | F2 ...        = jog 0.8 s (solo si los 3 estan quietos)
//   X                      = sostener los 3 donde estan
//   L                      = historial | H = ayuda.
//
// Topes y ganancias = los programas individuales que ya funcionan:
// J1<-pid_manual36, J2<-pid_manual39_360, J3<-pid_manual34_39.

struct AxisCfg {
  char tag;                 // '1','2','3'
  uint8_t pot, in1, in2, pwm, ch;
  int raw0, raw100;         // calibracion 0% / 100%
  bool upIsFwd;             // true: u>0 SUBE el raw (verificado por eje)
  int guardLo, guardHi;     // corta la salida que empuje hacia el tope
  int gapLo, gapHi;         // fuera de esto = sin contacto (motor off). -1/9999 = off
  int gapSamples;
  int maxJump, badLim;
  float kp, ki, kd;
  int maxPwm, minPwm;
  float settle, stopBand, iMax;
  unsigned long timeout;
  float rampUp, rampDown;   // %/s
  int creepU;               // 0 = sin freno suave
  float kff;
  int ffMax;
  bool stopCut;             // true: apaga motor al llegar (J1)
  bool timeoutHold;         // true: sostiene al timeout/stall
};

static const AxisCfg AX[3] = {
  //             pot in1 in2 pwm ch  raw0 raw100 upIsFwd guard      gap        gsmp jump bad   kp   ki   kd   maxP minP set  stop  imax timeout   ramp    creep kff  ffmx cut hold
  {'1',           36, 19, 18, 21, 0,  4094, 328, false,  100, 4150,  -1, 9999,  4,    60,  20,   8.0f,3.0f,3.0f, 255, 65,  1.0f,0.4f,120.f,20000,   90.f,90.f, 0,   0.8f,60,  true, false},
  {'2',           39, 16, 17, 4, 1,  100, 2500, true,   80, 2500,   50, 2700,  4,    60,  20,   10.f,1.0f,0.0f, 150, 120, 1.0f,0.4f,60.f, 20000,   20.f,8.f,  40,  0.6f,60,  false,true},
  {'3',           34, 33, 25, 32, 2,  50, 3000,  true,   50, 3000,   50, 3200,  2,    30,  25,   9.0f,1.0f,0.25f,200, 150, 1.5f,0.4f,60.f, 20000,   20.f,8.f,  70,  0.6f,60,  false,true},
};

static const float DT = 0.020f;

struct AxisSt {
  float sp = 50.0f, spRef = 50.0f, lastPv = 50.0f;
  float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
  bool firstRun = true;
  int lastU = 0, lastGoodRaw = -1, badSamples = 0, gapCount = 0;
  int moveDir = 1;
  float overshoot = 0.0f, steadyMax = 0.0f;
  bool reachedFlag = false;
  unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0;
  unsigned long stallT0 = 0;
  float stallPv = 0.0f;
  bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
  int reexits = 0;
  struct Landing { float sp; float pv; };
  Landing hist[24];
  int nHist = 0;
};

static AxisSt ST[3];
static unsigned long lastStep = 0, lastLog = 0;

// ---------- utilidades ----------
static float pctFromRaw(const AxisCfg &c, int raw) {
  return (raw - c.raw0) * 100.0f / (float)(c.raw100 - c.raw0);
}

static int rawEst(const AxisCfg &c, float pct) {
  return c.raw0 + (int)(pct / 100.0f * (c.raw100 - c.raw0));
}

static int readAvg(uint8_t pin) {
  int a = analogRead(pin); delay(1);
  int b = analogRead(pin); delay(1);
  int c = analogRead(pin); delay(1);
  if ((a > b) != (a > c)) return a;
  if ((b > a) != (b > c)) return b;
  return c;
}

static void drivePWM(const AxisCfg &c, int u) {
  u = constrain(u, -c.maxPwm, c.maxPwm);
  if (u == 0) { digitalWrite(c.in1, LOW); digitalWrite(c.in2, LOW); ledcWrite(c.ch, 0); return; }
  bool fwd = ((u > 0) == c.upIsFwd);
  if (fwd) { digitalWrite(c.in1, HIGH); digitalWrite(c.in2, LOW); ledcWrite(c.ch, abs(u)); }
  else { digitalWrite(c.in1, LOW); digitalWrite(c.in2, HIGH); ledcWrite(c.ch, abs(u)); }
}

// true = u empuja el raw hacia ARRIBA (verificado por cableado+UP_IS_FWD)
static bool pushUp(const AxisCfg &c, int u) { return u != 0 && ((u > 0) == c.upIsFwd); }
static bool pushDn(const AxisCfg &c, int u) { return u != 0 && ((u < 0) == c.upIsFwd); }

static int pidStep(const AxisCfg &c, AxisSt &s, float sp, float pv) {
  float err = sp - pv;
  if (s.firstRun) { s.prevPv = pv; s.firstRun = false; }
  float dRaw = -(pv - s.prevPv) / DT;
  dRaw = constrain(dRaw, -40.0f, 40.0f);
  s.prevPv = pv;
  s.dFilt = 0.7f * s.dFilt + 0.3f * (c.kd * dRaw);
  float p = c.kp * err;
  float uNoI = p + s.dFilt;
  if (!(fabsf(uNoI) >= c.maxPwm && ((uNoI > 0) == (err > 0)))) {
    s.iTerm += c.ki * err * DT;
    s.iTerm = constrain(s.iTerm, -c.iMax, c.iMax);
  }
  float u = p + s.iTerm + s.dFilt;
  if (fabsf(err) <= c.stopBand) {
    if (c.stopCut) { s.iTerm *= 0.9f; return 0; }
    return (int)constrain(s.iTerm, (float)-c.maxPwm, (float)c.maxPwm);
  }
  if (fabsf(err) > 2.0f && fabsf(u) < c.minPwm) u = (err >= 0 ? c.minPwm : -c.minPwm);
  return (int)constrain(u, (float)-c.maxPwm, (float)c.maxPwm);
}

// Sostén activo: el PID sigue mandando; el motor NUNCA se apaga aquí.
static void holdActive(int i) {
  AxisSt &s = ST[i];
  s.lastU = 0;
  s.iTerm = 0; s.dFilt = 0; s.firstRun = true;
  s.stallT0 = 0;
  s.settled = true; s.steadyDone = true;
  s.sp = s.spRef = s.lastPv;
}

static void newSetpoint(int i, float v) {
  const AxisCfg &c = AX[i];
  AxisSt &s = ST[i];
  s.sp = constrain(v, 0.0f, 100.0f);
  s.spRef = s.lastPv;
  s.moveDir = (s.sp - s.lastPv >= 0) ? 1 : -1;
  s.iTerm = 0; s.dFilt = 0; s.firstRun = true;
  s.lastGoodRaw = -1; s.badSamples = 0; s.gapCount = 0;
  s.tMove0 = millis(); s.inBandSince = 0; s.steadyT0 = 0;
  s.settled = false; s.steadyDone = false; s.timeoutHit = false; s.wasIn = false;
  s.overshoot = 0.0f; s.steadyMax = 0.0f; s.reexits = 0; s.reachedFlag = false;
  s.stallT0 = 0;
  Serial.printf("J%c voy a %.1f%% (raw ~%d)\n", c.tag, s.sp, rawEst(c, s.sp));
}

static bool rawInGap(const AxisCfg &c, int raw) {
  return raw <= c.gapLo || raw >= c.gapHi;
}

static void jog(int i, bool fwd) {
  const AxisCfg &c = AX[i];
  for (int k = 0; k < 3; k++) if (!ST[k].settled) {
    Serial.println("?? espera a que terminen los movimientos");
    return;
  }
  int raw = readAvg(c.pot);
  if (rawInGap(c, raw)) { Serial.println("?? sin contacto: no muevo"); return; }
  if (raw >= c.guardHi && pushUp(c, fwd ? 1 : -1)) { Serial.println("?? no: pegado al limite alto"); return; }
  if (raw <= c.guardLo && pushDn(c, fwd ? 1 : -1)) { Serial.println("?? no: pegado al limite bajo"); return; }
  Serial.printf("J%c jog %s 0.8 s...\n", c.tag, fwd ? "adelante" : "atras");
  drivePWM(c, 0);
  delay(200);
  drivePWM(c, fwd ? 120 : -120);
  delay(800);
  drivePWM(c, 0);
  delay(300);
  int r2 = readAvg(c.pot);
  Serial.printf("J%c tras jog: raw=%d pv=%.1f%%%s\n", c.tag, r2, pctFromRaw(c, r2),
                rawInGap(c, r2) ? " (SIN CONTACTO)" : "");
  ST[i].lastGoodRaw = -1;
  if (!rawInGap(c, r2)) ST[i].lastPv = pctFromRaw(c, r2);
  holdActive(i);
}

static void printStatus(int i) {
  const AxisCfg &c = AX[i];
  AxisSt &s = ST[i];
  int raw = readAvg(c.pot);
  if (!rawInGap(c, raw)) s.lastPv = pctFromRaw(c, raw);
  Serial.printf("J%c sp=%.1f ref=%.1f pv=%.2f err=%+.2f u=%+d raw=%d\n",
                c.tag, s.sp, s.spRef, s.lastPv, s.sp - s.lastPv, s.lastU, raw);
}

static void printRaw(int i) {
  const AxisCfg &c = AX[i];
  int raw = readAvg(c.pot);
  Serial.printf("J%c raw=%d pv=%.2f%%%s\n", c.tag, raw, pctFromRaw(c, raw),
                rawInGap(c, raw) ? " (SIN CONTACTO)" : "");
}

static void printHistory() {
  for (int i = 0; i < 3; i++) {
    const AxisCfg &c = AX[i];
    AxisSt &s = ST[i];
    Serial.printf("---- HISTORIAL J%c (%d llegadas) ----\n", c.tag, s.nHist);
    for (int k = 0; k < s.nHist; k++)
      Serial.printf("J%c %d) sp=%.0f llego=%.2f\n", c.tag, k + 1, s.hist[k].sp, s.hist[k].pv);
  }
}

static void printHelp() {
  Serial.println("J1/J2/J3: J1 50 = ir | S/S1 = estado | RAW/RAW1 = crudo |");
  Serial.println("F1/R1 = jog 0.8 s (solo si todo quieto) | X = sostener todo | L = historial | H = ayuda");
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toUpperCase();
  if (s.length() == 0) return;
  if (s == "H") { printHelp(); return; }
  if (s == "X") {
    for (int i = 0; i < 3; i++) holdActive(i);
    Serial.println("SOSTENIDOS J1 J2 J3: PID activo en la posicion actual.");
    return;
  }
  if (s == "L") { printHistory(); return; }
  if (s == "S") { for (int i = 0; i < 3; i++) printStatus(i); return; }
  if (s == "RAW") { for (int i = 0; i < 3; i++) printRaw(i); return; }
  // Formas Jn + orden: "J1 50" | "S1" | "RAW1" | "F1" | "R1"
  if (s.length() >= 2 && s[0] == 'J' && s[1] >= '1' && s[1] <= '3') {
    int i = s[1] - '1';
    String rest = s.substring(2);
    rest.trim();
    if (rest.length() == 0) { printStatus(i); return; }
    float v = rest.toFloat();
    bool isNum = (v != 0.0f) || rest == "0" || rest == "0.0" || rest.startsWith("0");
    if (isNum && v >= 0.0f && v <= 100.0f) { newSetpoint(i, v); return; }
    if (isNum) { Serial.println("?? fuera de rango: solo 0-100"); return; }
  }
  if ((s[0] == 'S' || s[0] == 'F' || s[0] == 'R') && s.length() == 2 && s[1] >= '1' && s[1] <= '3') {
    int i = s[1] - '1';
    if (s[0] == 'S') { printStatus(i); return; }
    jog(i, s[0] == 'F');
    return;
  }
  if (s.startsWith("RAW") && s.length() == 4 && s[3] >= '1' && s[3] <= '3') {
    printRaw(s[3] - '1');
    return;
  }
  Serial.println("?? usa: J1 50 | S | RAW | F1/R1 | X | L | H");
}

static void stepAxis(int i) {
  const AxisCfg &c = AX[i];
  AxisSt &s = ST[i];

  int raw = readAvg(c.pot);

  // ----- Sin contacto: motor APAGADO (unico caso) -----
  if (rawInGap(c, raw)) {
    s.gapCount++;
    if (s.gapCount < c.gapSamples) { drivePWM(c, s.lastU); return; }
    drivePWM(c, 0);
    s.lastU = 0;
    static unsigned long lastGapMsg[3] = {0, 0, 0};
    if (millis() - lastGapMsg[i] > 2000) {
      lastGapMsg[i] = millis();
      Serial.printf("J%c SIN CONTACTO (raw=%d). Motor APAGADO; al volver la senal sostiene solo.\n", c.tag, raw);
    }
    return;
  }
  s.gapCount = 0;

  // ----- Salto imposible entre muestras -----
  if (s.lastGoodRaw >= 0 && abs(raw - s.lastGoodRaw) > c.maxJump) {
    s.badSamples++;
    if (s.badSamples == 1)
      Serial.printf("J%c salto imposible del pote (%d -> %d), ignoro muestra\n", c.tag, s.lastGoodRaw, raw);
    if (s.badSamples >= c.badLim) {
      holdActive(i);
      Serial.printf("J%c POTE INESTABLE: sosten activo donde esta. Revisa cable.\n", c.tag);
    } else {
      drivePWM(c, s.lastU);
    }
    return;
  }
  s.lastGoodRaw = raw;
  s.badSamples = 0;
  float pv = pctFromRaw(c, raw);
  s.lastPv = pv;

  // ----- Rampa del SP interno (asimetrica) -----
  float dv = s.sp - s.spRef;
  float mx = ((s.sp < s.spRef) ? c.rampDown : c.rampUp) * DT;
  float vclose = fabsf(dv) * 0.05f;
  if (vclose < mx) mx = max(vclose, 0.02f);
  float prevRef = s.spRef;
  if (fabsf(dv) <= mx) s.spRef = s.sp;
  else s.spRef += (dv > 0 ? mx : -mx);
  float refVel = (s.spRef - prevRef) / DT;
  float err = s.sp - pv;
  int u = pidStep(c, s, s.spRef, pv);
  if (fabsf(s.spRef - pv) > c.stopBand) {
    float ff = constrain(c.kff * refVel, (float)-c.ffMax, (float)c.ffMax);
    u += (int)ff;
  }
  u = constrain(u, -c.maxPwm, c.maxPwm);
  u = constrain(u, s.lastU - 12, s.lastU + 12);

  // ----- FRENO suave en el 0 -----
  if (c.creepU > 0 && pv < 8.0f && u < -c.creepU) u = -c.creepU;

  // ----- GUARDA: corta la salida que empuje hacia el tope -----
  bool guarded = false;
  if (raw <= c.guardLo && pushDn(c, u)) { u = 0; guarded = true; }
  if (raw >= c.guardHi && pushUp(c, u)) { u = 0; guarded = true; }
  if (guarded) {
    s.iTerm = 0;
    static unsigned long lastGuardMsg[3] = {0, 0, 0};
    if (millis() - lastGuardMsg[i] > 1000) {
      lastGuardMsg[i] = millis();
      Serial.printf("J%c GUARDA: raw=%d cerca del tope, corto la salida.\n", c.tag, raw);
    }
  }

  s.lastU = u;
  drivePWM(c, u);

  if (!guarded && abs(u) > (int)(0.9f * c.maxPwm) && fabsf(err) > c.settle) {
    if (s.stallT0 == 0) { s.stallT0 = millis(); s.stallPv = pv; }
    else if (millis() - s.stallT0 > 2500 && fabsf(pv - s.stallPv) < 0.5f) {
      if (c.timeoutHold) holdActive(i);
      Serial.printf("J%c STALL: empuje fuerte 2.5 s sin avance.\n", c.tag);
      return;
    }
  } else {
    s.stallT0 = 0;
  }

  bool inBand = fabsf(err) <= c.settle;
  bool refDone = fabsf(s.sp - s.spRef) < 0.5f;
  if (!s.settled) {
    if (inBand && refDone) {
      s.reachedFlag = true;
      if (s.inBandSince == 0) s.inBandSince = millis();
      if (millis() - s.inBandSince >= 800) {
        s.settled = true; s.steadyT0 = millis(); s.steadyMax = 0; s.reexits = 0; s.wasIn = true;
        if (s.nHist < 24) { s.hist[s.nHist].sp = s.sp; s.hist[s.nHist].pv = pv; s.nHist++; }
        Serial.printf("J%c LLEGO sp=%.1f pv=%.2f sobrepaso=%.2f%% en %lums. Midiendo 3 s...\n",
                      c.tag, s.sp, pv, s.overshoot, millis() - s.tMove0);
        s.firstRun = true; s.dFilt = 0;
        s.steadyT0 = millis();
      }
    } else {
      s.inBandSince = 0;
      if (s.reachedFlag) {
        float over = -err * s.moveDir;
        if (over > s.overshoot) s.overshoot = over;
      }
    }
    if (!s.timeoutHit && millis() - s.tMove0 > c.timeout) {
      s.timeoutHit = true;
      if (c.timeoutHold) holdActive(i);
      Serial.printf("J%c 20 s sin asentar: %s. Manda otro SP.\n",
                    c.tag, c.timeoutHold ? "sostengo donde estoy" : "sigo intentando suave");
      return;
    }
  } else if (!s.steadyDone) {
    if (fabsf(err) > s.steadyMax) s.steadyMax = fabsf(err);
    if (!inBand && s.wasIn) { s.reexits++; s.wasIn = false; }
    if (inBand) s.wasIn = true;
    if (millis() - s.steadyT0 >= 3000) {
      s.steadyDone = true;
      Serial.printf("J%c estable: pico %.2f%%, salidas %d %s\n",
                    c.tag, s.steadyMax, s.reexits, s.reexits == 0 ? "(sin oscilacion)" : "(HAY oscilacion)");
    }
  }

  if (millis() - lastLog >= 250) {
    lastLog = millis();
    Serial.printf("J%c sp=%.0f ref=%.1f pv=%.2f err=%+.2f u=%+d raw=%d\n",
                  c.tag, s.sp, s.spRef, pv, err, u, raw);
  }
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (int i = 0; i < 3; i++) {
    const AxisCfg &c = AX[i];
    pinMode(c.pot, INPUT);
    pinMode(c.in1, OUTPUT);
    pinMode(c.in2, OUTPUT);
    pinMode(c.pwm, OUTPUT);
    ledcSetup(c.ch, 20000, 8);
    ledcAttachPin(c.pwm, c.ch);
    drivePWM(c, 0);
  }
  Serial.println();
  Serial.println("PID manual J1+J2+J3 (logica 39-360, PID siempre activo en J2/J3).");
  for (int i = 0; i < 3; i++) {
    const AxisCfg &c = AX[i];
    AxisSt &s = ST[i];
    int raw = readAvg(c.pot);
    Serial.printf("J%c trabajo raw %d..%d | guarda <=%d >=%d | sin contacto <=%d >=%d\n",
                  c.tag, c.raw0, c.raw100, c.guardLo, c.guardHi, c.gapLo, c.gapHi);
    if (!rawInGap(c, raw)) s.lastPv = pctFromRaw(c, raw);
    s.lastGoodRaw = rawInGap(c, raw) ? -1 : raw;
    s.sp = s.spRef = s.lastPv;
    s.settled = true; s.steadyDone = true;
    Serial.printf("J%c SP inicial = actual (%.1f%%). ", c.tag, s.lastPv);
  }
  Serial.println();
  printHelp();
}

void loop() {
  handleSerial();
  if (millis() - lastStep >= (unsigned long)(DT * 1000)) {
    lastStep = millis();
    for (int i = 0; i < 3; i++) stepAxis(i);
  }
}
