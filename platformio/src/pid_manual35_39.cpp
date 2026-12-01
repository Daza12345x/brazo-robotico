#include <Arduino.h>

// PID MANUAL eje35 con LA MISMA LOGICA del manual 39-360.
//
// Solo cambian pines y calibracion:
//   Pote 35 (pin 35), TB6612 canal D: DIN1=27, DIN2=14, PWMD=12. STBY a 3V3.
//   Calibracion (header, eje35): 0% -> raw 2697, 100% -> raw 1512.
//   Tramo de trabajo raw 1512..2697.
//
// *** DIRECCION (verificada 2026-12-01 con f+raw) ***
//   En el 35, DIN1-HIGH SUBE el raw. El pote es invertido (% SUBE = raw BAJA),
//   asi que u > 0 debe BAJAR el raw -> UP_IS_FWD = false.
//   Si algun dia 'f' SUBE el raw, avisa: hay que volverlo a true.
//
// Comandos (115200, con nueva linea): 0-100 = ir | f / r = jog |
// l = historial | s = estado | raw = lectura cruda | t = test |
// p/i/d = ver o cambiar Kp/Ki/Kd en caliente (ej: p 9) | h = ayuda.

#define POT_PIN 35
#define DIN1 27
#define DIN2 14
#define PWMD 12
#define PWM_CH 0

// ------------------------------ LIMITES DEL POTE ----------------------------
static const int SAFE_LO = 2697; // raw del 0 % (calibrado 2026-12-01)
static const int SAFE_HI = 1512;    // raw del 100 % (calibrado 2026-12-01)
static const int GUARD_LO = 1490;   // por debajo: no se permite bajar mas
static const int GUARD_HI = 2720;  // por encima: no se permite subir mas
static const int GAP_LOW = 1400;     // raw <= 1400 : fuera del tramo / sin contacto
static const int GAP_HIGH = 2800;  // raw >= 2800 : fuera del tramo / riel VCC
static const int GAP_SAMPLES = 2;  // lecturas seguidas para declarar fallo
static const int MAX_RAW_JUMP =20;   // cuentas maximas entre muestras de 20 ms
static const int BAD_SAMPLES_LIMIT = 20;   // 0.5 s de saltos -> parar
static const float COUNTS_PER_PCT = (SAFE_LO - SAFE_HI) / 100.0f;  // ~11.85

static float Kp = 7.0f;
static int lastU = 0;
static float Ki = 0.5f;
static float Kd = 2.25f;
static const int MAX_PWM = 255;
static const int MIN_PWM = 160;
static const float SETTLE_BAND = 1.0f;
static const float STOP_BAND = 0.4f;
static const float I_MAX = 60.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
static const float RAMP_UP = 20.0f;     // % por segundo subiendo
static const float RAMP_DOWN = 8.0f;    // % por segundo bajando (la gravedad ayuda: no correr)
static const int CREEP_U = 40;          // tope de empuje bajando dentro del 8 % (gatear, no embestir)
static const float KFF = 0.6f;
static const int FF_MAX = 60;

static const float DT = 0.020f;

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

// u > 0 debe BAJAR el raw (pote invertido; DIN1-HIGH lo sube).
static const bool UP_IS_FWD = false;

// ---------- utilidades ----------
static bool rawInGap(int raw) { return raw <= GAP_LOW || raw >= GAP_HIGH; }

// Invertido: el raw BAJA cuando el % sube.
static float pctFromRaw(int raw) {
  return (SAFE_LO - raw) / COUNTS_PER_PCT;
}

static int readAvg35() {
  int a = analogRead(POT_PIN); delay(2);
  int b = analogRead(POT_PIN); delay(2);
  int c = analogRead(POT_PIN); delay(2);
  if ((a > b) != (a > c)) return a;
  if ((b > a) != (b > c)) return b;
  return c;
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
static int gapCount = 0;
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
  lastU = 0;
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
  lastGoodRaw = -1; badSamples = 0; gapCount = 0;   // re-baseline del pote
  tMove0 = millis(); inBandSince = 0; steadyT0 = 0;
  settled = false; steadyDone = false; timeoutHit = false; wasIn = false;
  overshoot = 0.0f; steadyMax = 0.0f; reexits = 0; reachedFlag = false;
  stalled = false; stallT0 = 0;
  Serial.printf("Voy a %.1f%% (raw ~%d)\n", sp, SAFE_LO - (int)(sp * COUNTS_PER_PCT));
}

static void printHelp() {
  Serial.println("Comandos: 0-100 = ir | f/r = jog | l = historial | s = estado | raw = crudo | t = test | p/i/d = Kp/Ki/Kd (ej: p 9) | x = parada | h = ayuda");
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
                    hist[i].sp, cnt, mx - mn, (int)((mx - mn) * COUNTS_PER_PCT));
  }
}

static void openLoopTest() {
  int raw = readAvg35();
  float p = pctFromRaw(raw);
  if (rawInGap(raw) || p < 15.0f || p > 85.0f) {
    Serial.println("?? el test necesita el eje entre 15% y 85%. Llevalo ahi y repite.");
    return;
  }
  Serial.println("Test lazo abierto: fwd+rev a 120 PWM, 0.6 s");
  holdStill();
  delay(300);
  float p0 = pctFromRaw(readAvg35());
  drivePWM(120);
  delay(600);
  drivePWM(0); delay(400);
  float p1 = pctFromRaw(readAvg35());
  drivePWM(-120);
  delay(600);
  drivePWM(0); delay(400);
  float p2 = pctFromRaw(readAvg35());
  Serial.printf("PWM 120: fwd %+.1f%% | rev %+.1f%%\n", p1 - p0, p2 - p1);
  lastGoodRaw = -1;
  lastPv = p2;
  holdStill();
}

static void jog(bool fwd) {
  if (!stalled && !settled) { Serial.println("?? espera a que termine el movimiento o manda otro SP"); return; }
  int raw = readAvg35();
  if (fwd && raw <= GUARD_LO) { Serial.println("?? no: ya estas pegado al limite bajo"); return; }
  if (!fwd && raw >= GUARD_HI && !rawInGap(raw)) { Serial.println("?? no: ya estas pegado al limite alto"); return; }
  Serial.println(fwd ? "Jog forward 0.8 s..." : "Jog reverse 0.8 s...");
  drivePWM(0);
  delay(200);
  drivePWM(fwd ? 120 : -120);
  delay(800);
  drivePWM(0);
  delay(300);
  int r2 = readAvg35();
  Serial.printf("tras jog: raw=%d pv=%.1f%%%s\n", r2, pctFromRaw(r2), rawInGap(r2) ? " (SIN CONTACTO)" : "");
  lastGoodRaw = -1;
  if (!rawInGap(r2)) lastPv = pctFromRaw(r2);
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
    int r = readAvg35();
    Serial.printf("raw=%d pv=%.2f%%%s\n", r, pctFromRaw(r), rawInGap(r) ? " (SIN CONTACTO)" : "");
    return;
  }
  if (s == "s") {
    int r = readAvg35();
    float pv = pctFromRaw(r);
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f raw=%d %s\n", sp, pv, sp - pv, r,
                  stalled ? "(PARADO)" : "");
    return;
  }
  if (s == "l") { printHistory(); return; }
  if (s == "t") { openLoopTest(); return; }
  if (s == "f") { jog(true); return; }
  if (s == "r") { jog(false); return; }
  if (s[0] == 'p' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Kp=%.2f (uso: p 9)\n", Kp);
    else { Kp = s.substring(2).toFloat(); iTerm = 0; dFilt = 0; firstRun = true; Serial.printf("Kp=%.2f\n", Kp); }
    return;
  }
  if (s[0] == 'i' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Ki=%.2f I_MAX=%.0f (uso: i 0.5)\n", Ki, I_MAX);
    else { Ki = s.substring(2).toFloat(); iTerm = 0; dFilt = 0; firstRun = true; Serial.printf("Ki=%.2f\n", Ki); }
    return;
  }
  if (s[0] == 'd' && (s.length() == 1 || s[1] == ' ')) {
    if (s.length() == 1) Serial.printf("Kd=%.2f (uso: d 0.25)\n", Kd);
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
  pinMode(DIN1, OUTPUT);
  pinMode(DIN2, OUTPUT);
  pinMode(PWMD, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMD, PWM_CH);
  drivePWM(0);

  int raw = readAvg35();
  Serial.println();
  Serial.printf("PID manual eje35 (logica 39-360). Kp=%.1f Ki=%.1f Kd=%.1f UP/DOWN=%.0f/%.0f UP_IS_FWD=%d\n",
                Kp, Ki, Kd, RAMP_UP, RAMP_DOWN, (int)UP_IS_FWD);
  Serial.printf("Trabajo raw %d..%d = 0..100%% (invertido) | guarda <=%d / >=%d | sin contacto <=%d / >=%d\n",
                SAFE_LO, SAFE_HI, GUARD_LO, GUARD_HI, GAP_LOW, GAP_HIGH);
  if (!rawInGap(raw)) lastPv = pctFromRaw(raw);
  lastGoodRaw = rawInGap(raw) ? -1 : raw;

  if (rawInGap(raw) || raw < GUARD_LO || raw > GUARD_HI) {
    holdStill();
    Serial.printf("Arranque fuera de la zona de trabajo (raw=%d). NO me muevo. Usa f/r o gira a mano, y manda un SP.\n", raw);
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
      int r = readAvg35();
      if (!rawInGap(r)) lastPv = pctFromRaw(r);
      if (millis() - lastLog >= 2000) {
        lastLog = millis();
        Serial.printf("PARADO (raw=%d%s): manda un SP 0-100, f/r o x.\n", r, rawInGap(r) ? ", SIN CONTACTO" : "");
      }
      return;
    }

    int raw = readAvg35();

    // ----- SIN CONTACTO: varias lecturas seguidas; un microcorte se ignora -----
    if (rawInGap(raw)) {
      gapCount++;
      if (gapCount < GAP_SAMPLES) { drivePWM(lastU); return; }
      holdStill();
      Serial.printf("!! Pote sin contacto (raw=%d). Motor PARADO y quieto. Usa f/r o gira a mano al centro, y manda un SP.\n", raw);
      return;
    }
    gapCount = 0;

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
    float pv = pctFromRaw(raw);
    lastPv = pv;

    // ----- Rampa del SP interno -----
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

    // ----- GUARDA: corta cualquier salida que empuje hacia el limite -----
    bool guarded = false;
    if (raw <= GUARD_LO && u > 0) { u = 0; guarded = true; }
    if (raw >= GUARD_HI && u < 0) { u = 0; guarded = true; }
    if (guarded) {
      iTerm = 0;
      static unsigned long lastGuardMsg = 0;
      if (millis() - lastGuardMsg > 1000) {
        lastGuardMsg = millis();
        Serial.printf("GUARDA: raw=%d cerca del limite, corto la salida hacia el.\n", raw);
      }
    }

    lastU = u;
    drivePWM(u);

    if (!guarded && abs(u) > 150 && fabsf(err) > SETTLE_BAND) {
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
          // Sin corte de potencia: este eje cae por gravedad si se suelta.
          // Se mantiene el sosten activo y se mide la estabilidad con control.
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
