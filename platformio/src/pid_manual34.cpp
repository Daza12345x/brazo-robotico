#if 0 // programa inactivo: solo pid_manual35.cpp compila
#include <Arduino.h>
#include "joint_calibration.h"

// PID MANUAL eje34 con el MODELO del 39-360 (rampa asimetrica + freno suave
// + anti-fantasmas + sosten activo, sin corte al llegar).
//
// Diferencias con el 39-360: pote NORMAL con topes (sin hueco/zona muerta),
// calibracion INVERTIDA (JOINT_34: 0% -> raw 1004, 100% -> raw 320) y
// forward BAJA el % (UP_IS_FWD = false).
//
// Pote 34, TB6612 canal C: CIN1=33, CIN2=25, PWMC=32. STBY a 3V3.
//
// Comandos (115200, con nueva linea): 0-100 = ir | f / r = jog |
// l = historial | s = estado | raw = lectura cruda | t = test |
// p / i / d = ver o cambiar Kp/Ki/Kd en caliente (ej: p 8.5) |
// x = parada | h = ayuda.

#define POT_PIN 34
#define CIN1 33
#define CIN2 25
#define PWMC 32
#define PWM_CH 0

// ------------------------------ LIMITES -----------------------------------
static const int BAND_LO = 1300;      // raw < 30   : fuera de banda (riel)
static const int BAND_HIGH = 0;  // raw > 4150 : fuera de banda (riel)
static const int MAX_RAW_JUMP = 25; // cuentas maximas entre muestras de 20 ms
static const int BAD_SAMPLES_LIMIT = 20;   // 0.5 s de saltos -> parar

static float Kp = 10.0f;
static int lastU = 0;
static float Ki = 0.0025f;
static float Kd = 0.0f;
static const int MAX_PWM = 250;
static const int MIN_PWM = 100;      // vence la friccion de este eje
static const float SETTLE_BAND = 1.0f;
static const float STOP_BAND = 0.4f;
static const float I_MAX = 120.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
static const float RAMP_UP = 20.0f;     // % por segundo subiendo
static const float RAMP_DOWN = 8.0f;    // % por segundo bajando (la gravedad ayuda)
static const int CREEP_U = 40;          // tope de empuje bajando dentro del 8 %
static const float KFF = 0.6f;
static const int FF_MAX = 60;

static const float DT = 0.020f;

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

// En el 34 forward BAJA el %: u > 0 debe bajar el raw.
static const bool UP_IS_FWD = false;

// ---------- utilidades ----------
static bool rawOutOfBand(int raw) { return raw < BAND_LO || raw > BAND_HIGH; }

static float pvFromRaw(int raw) { return jointPercent(JOINT_34, raw); }

static int rawEst(float pct) {
  return JOINT_34.raw0 + (int)(pct / 100.0f * (JOINT_34.raw100 - JOINT_34.raw0));
}

static int readAvg34() {
  int a = analogRead(POT_PIN); delay(2);
  int b = analogRead(POT_PIN); delay(2);
  int c = analogRead(POT_PIN); delay(2);
  if ((a > b) != (a > c)) return a;
  if ((b > a) != (b > c)) return b;
  return c;
}

static void drivePWM(int u) {
  u = constrain(u, -MAX_PWM, MAX_PWM);
  if (u == 0) { digitalWrite(CIN1, LOW); digitalWrite(CIN2, LOW); ledcWrite(PWM_CH, 0); return; }
  bool fwd = ((u > 0) == UP_IS_FWD);
  if (fwd) { digitalWrite(CIN1, HIGH); digitalWrite(CIN2, LOW); ledcWrite(PWM_CH, abs(u)); }
  else { digitalWrite(CIN1, LOW); digitalWrite(CIN2, HIGH); ledcWrite(PWM_CH, abs(u)); }
}

static int pidStep(float sp, float pv) {
  float err = sp - pv;
  if (firstRun) { prevPv = pv; firstRun = false; }
  float dRaw = -(pv - prevPv) / DT;
  dRaw = constrain(dRaw, -40.0f, 40.0f);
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
static int lastGoodRaw = -1;
static int badSamples = 0;
static bool stalled = false;        // true = motor PARADO, espera orden tuya
static unsigned long stallT0 = 0;
static float stallPv = 0.0f;

static unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0, lastStep = 0, lastLog = 0;
static bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
static int reexits = 0;

struct Landing { float sp; float pv; };
static Landing hist[24];
static int nHist = 0;

// Deja el motor parado y el control quieto en la posicion actual.
static void holdStill() {
  drivePWM(0);
  iTerm = 0; dFilt = 0; firstRun = true;
  stalled = true;
  settled = true; steadyDone = true;
  sp = spRef = constrain(lastPv, 0.0f, 100.0f);
}

static void newSetpoint(float v) {
  sp = constrain(v, 0.0f, 100.0f);
  spRef = lastPv;                       // la rampa parte de donde esta ahora
  moveDir = (sp - lastPv >= 0) ? 1 : -1;
  iTerm = 0; dFilt = 0; firstRun = true;
  lastGoodRaw = -1; badSamples = 0;
  tMove0 = millis(); inBandSince = 0; steadyT0 = 0;
  settled = false; steadyDone = false; timeoutHit = false; wasIn = false;
  overshoot = 0.0f; steadyMax = 0.0f; reexits = 0; reachedFlag = false;
  stalled = false; stallT0 = 0;
  Serial.printf("Voy a %.1f%% (raw ~%d)\n", sp, rawEst(sp));
}

static void printHelp() {
  Serial.println("Comandos: 0-100 = ir | f/r = jog | l = historial | s = estado | raw = crudo | t = test | p/i/d = Kp/Ki/Kd (ej: p 8.5) | x = parada | h = ayuda");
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
                    hist[i].sp, cnt, mx - mn, (int)((mx - mn) * 6.84f));
  }
}

static void openLoopTest() {
  int raw = readAvg34();
  float p = pvFromRaw(raw);
  if (rawOutOfBand(raw) || p < 15.0f || p > 85.0f) {
    Serial.println("?? el test necesita el eje entre 15% y 85%. Llevalo ahi y repite.");
    return;
  }
  Serial.println("Test lazo abierto: fwd+rev a 120 PWM, 0.6 s");
  holdStill();
  delay(300);
  float p0 = pvFromRaw(readAvg34());
  drivePWM(120);
  delay(600);
  drivePWM(0); delay(400);
  float p1 = pvFromRaw(readAvg34());
  drivePWM(-120);
  delay(600);
  drivePWM(0); delay(400);
  float p2 = pvFromRaw(readAvg34());
  Serial.printf("PWM 120: fwd %+.1f%% | rev %+.1f%%\n", p1 - p0, p2 - p1);
  lastGoodRaw = -1;
  lastPv = p2;
  holdStill();
}

static void jog(bool fwd) {
  if (!stalled && !settled) { Serial.println("?? espera a que termine el movimiento o manda otro SP"); return; }
  int raw = readAvg34();
  if (fwd && raw >= JOINT_34.raw0 + 50) { Serial.println("?? no: ya estas pegado al extremo del 0%"); return; }
  if (!fwd && raw <= JOINT_34.raw100 - 50) { Serial.println("?? no: ya estas pegado al extremo del 100%"); return; }
  Serial.println(fwd ? "Jog forward 0.8 s (baja el %)..." : "Jog reverse 0.8 s (sube el %)...");
  drivePWM(0);
  delay(200);
  drivePWM(fwd ? 120 : -120);
  delay(800);
  drivePWM(0);
  delay(300);
  int r2 = readAvg34();
  Serial.printf("tras jog: raw=%d pv=%.1f%%%s\n", r2, pvFromRaw(r2), rawOutOfBand(r2) ? " (FUERA DE BANDA)" : "");
  lastGoodRaw = -1;
  if (!rawOutOfBand(r2)) lastPv = pvFromRaw(r2);
  holdStill();
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "h") { printHelp(); return; }
  if (s == "x") { holdStill(); Serial.println("PARADA (x): motor apagado y quieto."); return; }
  if (s == "raw") {
    int r = readAvg34();
    Serial.printf("raw=%d pv=%.2f%%%s\n", r, pvFromRaw(r), rawOutOfBand(r) ? " (FUERA DE BANDA)" : "");
    return;
  }
  if (s == "s") {
    int r = readAvg34();
    float pv = pvFromRaw(r);
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f raw=%d G Kp=%.1f Ki=%.1f Kd=%.1f %s\n",
                  sp, pv, sp - pv, r, Kp, Ki, Kd, stalled ? "(PARADO)" : "");
    return;
  }
  if (s == "l") { printHistory(); return; }
  if (s == "t") { openLoopTest(); return; }
  if (s == "f") { jog(true); return; }
  if (s == "r") { jog(false); return; }
  if (s[0] == 'p' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Kp=%.2f (uso: p 8.5)\n", Kp);
    else { Kp = s.substring(2).toFloat(); iTerm = 0; dFilt = 0; firstRun = true; Serial.printf("Kp=%.2f\n", Kp); }
    return;
  }
  if (s[0] == 'i' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Ki=%.2f I_MAX=%.0f (uso: i 1.5)\n", Ki, I_MAX);
    else { Ki = s.substring(2).toFloat(); iTerm = 0; dFilt = 0; firstRun = true; Serial.printf("Ki=%.2f\n", Ki); }
    return;
  }
  if (s[0] == 'd' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Kd=%.2f (uso: d 2)\n", Kd);
    else { Kd = s.substring(2).toFloat(); iTerm = 0; dFilt = 0; firstRun = true; Serial.printf("Kd=%.2f\n", Kd); }
    return;
  }
  float v = s.toFloat();
  bool isNum = (v != 0.0f) || (s == "0" || s == "0.0" || s.startsWith("0"));
  if (isNum && v >= 0.0f && v <= 100.0f) { newSetpoint(v); return; }
  if (isNum) { Serial.println("?? fuera de rango: solo 0-100"); return; }
  Serial.println("?? escribe 0-100, x, l, s, raw, t, f, r, p/i/d o h");
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(POT_PIN, INPUT);
  pinMode(CIN1, OUTPUT);
  pinMode(CIN2, OUTPUT);
  pinMode(PWMC, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMC, PWM_CH);
  drivePWM(0);

  int raw = readAvg34();
  Serial.println();
  Serial.printf("PID manual eje34 (modelo 360). Kp=%.1f Ki=%.1f Kd=%.1f UP/DOWN=%.0f/%.0f UP_IS_FWD=%d\n",
                Kp, Ki, Kd, RAMP_UP, RAMP_DOWN, (int)UP_IS_FWD);
  Serial.printf("Trabajo raw %d..%d = 0..100%% (invertido) | banda <%d / >%d\n",
                JOINT_34.raw0, JOINT_34.raw100, BAND_LO, BAND_HIGH);
  if (!rawOutOfBand(raw)) lastPv = pvFromRaw(raw);
  lastGoodRaw = rawOutOfBand(raw) ? -1 : raw;

  if (rawOutOfBand(raw)) {
    holdStill();
    Serial.printf("Arranque fuera de banda (raw=%d). NO me muevo. Gira a mano al centro, y manda un SP.\n", raw);
  } else {
    sp = spRef = constrain(lastPv, 0.0f, 100.0f);
    settled = true; steadyDone = true;
    Serial.printf("SP inicial = actual (%.1f%%). ", lastPv);
  }
  printHelp();
}

void loop() {
  handleSerial();
  if (millis() - lastStep >= 20) {
    lastStep = millis();

    // ----- PARADO: espera una orden tuya, solo vigila el pote -----
    if (stalled) {
      drivePWM(0);
      int r = readAvg34();
      if (!rawOutOfBand(r)) lastPv = pvFromRaw(r);
      if (millis() - lastLog >= 2000) {
        lastLog = millis();
        Serial.printf("PARADO (raw=%d%s): manda un SP 0-100, f/r o x.\n", r, rawOutOfBand(r) ? ", FUERA DE BANDA" : "");
      }
      return;
    }

    int raw = readAvg34();

    // ----- Fuera de banda: motor PARADO y quieto -----
    if (rawOutOfBand(raw)) {
      holdStill();
      Serial.printf("!! raw=%d fuera de banda: motor PARADO y quieto. Gira a mano al centro y manda un SP.\n", raw);
      return;
    }

    // ----- Salto imposible entre muestras -----
    if (lastGoodRaw >= 0 && abs(raw - lastGoodRaw) > MAX_RAW_JUMP) {
      badSamples++;
      if (badSamples == 1)
        Serial.printf("!! salto imposible del pote (%d -> %d), ignoro muestra (revisa cable cursor)\n", lastGoodRaw, raw);
      if (badSamples >= BAD_SAMPLES_LIMIT) {
        holdStill();
        Serial.println("!! POTE INESTABLE 0.5 s: motor parado y quieto. Revisa cable/cursor y manda un SP.");
      } else {
        drivePWM(lastU);
      }
      return;
    }
    lastGoodRaw = raw;
    badSamples = 0;
    float pv = pvFromRaw(raw);
    lastPv = pv;

    // ----- Rampa del SP interno (asimetrica: baja despacio) -----
    float dv = sp - spRef;
    float mx = ((sp < spRef) ? RAMP_DOWN : RAMP_UP) * DT;
    float vclose = fabsf(dv) * 0.05f;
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
    u = constrain(u, lastU - 12, lastU + 12);

    // ----- FRENO suave en el 0: bajando dentro del 8 %, gatear; subir, libre -----
    if (pv < 8.0f && u < -CREEP_U) u = -CREEP_U;

    lastU = u;
    drivePWM(u);

    if (abs(u) > 150 && fabsf(err) > SETTLE_BAND) {
      if (stallT0 == 0) { stallT0 = millis(); stallPv = pv; }
      else if (millis() - stallT0 > 2500 && fabsf(pv - stallPv) < 0.5f) {
        holdStill();
        Serial.println("!! STALL: empuje fuerte 2.5 s sin avance. Motor parado; manda otro SP o revisa hardware.");
        return;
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
          Serial.printf("LLEGO sp=%.1f pv=%.2f sobrepaso=%.2f%% en %lums. Midiendo estabilidad 3 s...\n",
                        sp, pv, overshoot, millis() - tMove0);
          // Sin corte de potencia: se mantiene el sosten activo (este eje tambien
          // puede caer si se suelta).
          firstRun = true; dFilt = 0;
          steadyT0 = millis();
        }
      } else {
        inBandSince = 0;
        if (reachedFlag) {
          float over = -err * moveDir;   // >0 = paso del objetivo
          if (over > overshoot) overshoot = over;
        }
      }
      if (!timeoutHit && millis() - tMove0 > MOVE_TIMEOUT) {
        timeoutHit = true;
        holdStill();
        Serial.println("!! 20 s sin asentar: motor parado y quieto. Manda otro SP.");
        return;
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

#endif // fin programa inactivo
