#if 0 // programa inactivo: solo pid_manual34.cpp compila
#include <Arduino.h>
#include "joint_calibration.h"

// PID MANUAL del eje 39: escribes el % (0-100) por monitor serial y el eje
// va solo. Receta probada (rampa + feedforward + PID con anti-windup) mas
// protecciones: ignora saltos imposibles del pote, STALL si empuja sin
// avance, clamp anti -0.0. Solo este archivo compila.
//
// Pote 39, TB6612 canal B: BIN1=16, BIN2=17, PWMB=4. STBY a 3V3.
// Calibracion eje39: 0% -> raw 2000, 100% -> raw 4000 (directo).
// En el 39 forward BAJA el raw, asi que UP_IS_FWD = false.
// No tocar el brazo durante los movimientos.
//
// Comandos (115200, con nueva linea): 0-100 = ir | l = historial y
// dispersion | s = estado | t = test lazo abierto | h = ayuda.

#define BIN1 16
#define BIN2 17
#define PWMB 4
#define PWM_CH 0

static float Kp = 3.0f;
static int lastU = 0;  // memoria de rampa de salida (anti-patada)   // fuerza proporcional: mas = mas brusco
static float Ki =2.0f;   // corrige error fijo y friccion
static float Kd = 1.0f;   // freno: mas = mas nervioso con ruido
static const int MAX_PWM = 255;
static const int MIN_PWM = 65;    // vence la friccion estatica
static const float SETTLE_BAND = 1.0f;  // %: dentro se considera llegado
static const float STOP_BAND = 0.4f;    // %: dentro se apaga el motor
static const float I_MAX = 120.0f;
static const unsigned long MOVE_TIMEOUT = 20000;
// Rampa del SP interno + feedforward: arranque suave sin patada.
static const float RAMP_RATE = 20.0f;  // lento pero seguro: no sacude el cursor flojo  // suave: no sacude el cursor flojo
static const float KFF = 0.6f;
static const int FF_MAX = 60;

static const float DT = 0.020f;  // 20 ms

static float iTerm = 0.0f, dFilt = 0.0f, prevPv = 0.0f;
static bool firstRun = true;

static const bool UP_IS_FWD = false;  // eje39: forward BAJA el raw; reverse sube el %

static int readAvg39() {
  // Mediana de 3: un pico aislado (rebote del cursor) no pasa nunca.
  int a = analogRead(39); delay(2);
  int b = analogRead(39); delay(2);
  int c = analogRead(39); delay(2);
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
  float err = sp - pv;
  if (firstRun) { prevPv = pv; firstRun = false; }
  float dRaw = -(pv - prevPv) / DT;
  dRaw = constrain(dRaw, -150.0f, 150.0f);  // tope fisico: lo demas es ruido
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
    // Dentro de la banda: sin P ni D (quieto), pero se mantiene el esfuerzo
    // integral aprendido para sostener la carga sin ceder ni oscilar.
    return (int)constrain(iTerm, -MAX_PWM, MAX_PWM);
  }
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
static unsigned long lastBandMsg = 0;

static unsigned long tMove0 = 0, inBandSince = 0, steadyT0 = 0, lastStep = 0, lastLog = 0;
static bool settled = true, steadyDone = true, timeoutHit = false, wasIn = true;
static int reexits = 0;

struct Landing { float sp; float pv; };
static Landing hist[24];
static int nHist = 0;

static void newSetpoint(float v) {
  v = constrain(v, 0.0f, 100.0f);  // rango 0-100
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
                    hist[i].sp, cnt, mx - mn,
                    (int)((mx - mn) * abs(JOINT_39.raw100 - JOINT_39.raw0) / 100.0f));
  }
}

static void openLoopTest() {
  // Solo a 120 PWM y 0.6 s por sentido: suficiente para ver si responde
  // sin estrellar el eje contra los topes.
  Serial.println("Test lazo abierto: fwd+rev a 120 PWM, 0.6 s");
  drivePWM(0);
  delay(300);
  int r0 = readAvg39();
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  int r1 = readAvg39();
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); ledcWrite(PWM_CH, 120);
  delay(600);
  drivePWM(0); delay(400);
  int r2 = readAvg39();
  Serial.printf("PWM 120: fwd %+.1f%% | rev %+.1f%%\n",
                jointPercent(JOINT_39, r1) - jointPercent(JOINT_39, r0),
                jointPercent(JOINT_39, r2) - jointPercent(JOINT_39, r1));
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void jog(bool fwd) {
  // Movimiento a ciegas (sin pote): pulsos cortos para mover a ojo.
  // Mira el brazo; si golpea un tope, no repitas en ese sentido.
  Serial.println(fwd ? "Jog forward 0.8 s..." : "Jog reverse 0.8 s...");
  drivePWM(0);
  delay(200);
  if (fwd) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); }
  ledcWrite(PWM_CH, 120);
  delay(800);
  drivePWM(0);
  delay(300);
  Serial.printf("tras jog: pv=%.1f%%\n", jointPercent(JOINT_39, readAvg39()));
  iTerm = 0; dFilt = 0; firstRun = true;
}

static void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim(); s.toLowerCase();
  if (s.length() == 0) return;
  if (s == "h") { printHelp(); return; }
  if (s == "s") {
    float pv = jointPercent(JOINT_39, readAvg39());
    float pvd = constrain(pv, 0.0f, 115.0f);
    Serial.printf("sp=%.1f pv=%.2f err=%+.2f\n", sp, pvd, sp - pvd);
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
  pinMode(39, INPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMB, PWM_CH);
  drivePWM(0);

  float pv0 = jointPercent(JOINT_39, readAvg39());
  sp = constrain(pv0, 0.0f, 100.0f);
  spRef = pv0;
  settled = true; steadyDone = true;
  Serial.printf("PID manual eje39 listo +hold integral. G Kp=%.1f Ki=%.1f Kd=%.1f RAMP=%.0f\n",
                Kp, Ki, Kd, RAMP_RATE);
  Serial.printf("SP inicial = actual (%.1f%%). ", constrain(pv0, 0.0f, 115.0f));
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
    if (lastGoodRaw >= 0 && abs(raw - lastGoodRaw) > 100) {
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
    if (raw < 30 || raw > 4150) {  // el 100 % legitimo lee ~65: margen hasta 30
      if (millis() - lastBandMsg > 2000) {
        lastBandMsg = millis();
        Serial.println("!! lectura fuera de banda, motor parado (manda otro SP)");
      }
      drivePWM(0);
      delay(500);
      return;
    }
    float pv = jointPercent(JOINT_39, raw);  // sin clamp: el control debe ver mas alla del 100 %
    float pvD = constrain(pv, 0.0f, 115.0f);  // lo que se muestra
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
    u = constrain(u, lastU - 12, lastU + 12);  // rampa de salida: 0->255 en ~0.4 s, sin patadas
    lastU = u;
    drivePWM(u);
    if (abs(u) > 150 && fabsf(err) > SETTLE_BAND) {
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
                        sp, pvD, overshoot, millis() - tMove0);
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
      Serial.printf("sp=%.0f ref=%.1f pv=%.2f err=%+.2f u=%+d\n", sp, spRef, pvD, sp - pvD, u);
    }
  }
}

#endif // fin programa inactivo
