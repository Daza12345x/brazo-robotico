#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>
#include "joint_calibration.h"

// Demo: mueve los 4 motores AL MISMO TIEMPO con un vaiven leve.
// No toca main.cpp ni las pruebas individuales (archivo y env propios).
//
// Canales: base A(19,18,21) | eje39 B(16,17,4) | eje34 C(33,25,32) | eje35 D(27,14,12)
// STBY de ambos drivers a 3V3. Movimiento: 1.2 s hacia el centro + 1.2 s de
// vuelta, velocidad baja, con guardas de limites por pote en cada paso.

#define NJ 4
#define DEMO_SPEED 100
#define PHASE_MS 1200
#define STEP_MS 100

struct Motor {
  const char *name;
  int in1, in2, pwm, ch, pot;
  const JointCalib *j;
  bool fwdIsUp;   // medido en pruebas: base=false, 39=true, 34=false, 35=true
  bool dirUp;     // direccion de la fase actual (true = subir %)
  bool done;      // joint detenido por guarda
};

static Motor M[NJ] = {
  {"base",  19, 18, 21, 0, 36, &JOINT_36, false, true, false},
  {"eje39", 16, 17,  4, 1, 39, &JOINT_39, true,  true, false},
  {"eje34", 33, 25, 32, 2, 34, &JOINT_34, false, true, false},
  {"eje35", 27, 14, 12, 3, 35, &JOINT_35, true,  true, false},
};

static int readAvg(int pin) {
  long s = 0;
  for (int i = 0; i < 5; i++) { s += analogRead(pin); delay(10); }
  return s / 5;
}

static void drive(const Motor &m, bool up, int speed) {
  bool fwd = (up == m.fwdIsUp);
  digitalWrite(m.in1, fwd ? HIGH : LOW);
  digitalWrite(m.in2, fwd ? LOW : HIGH);
  ledcWrite(m.ch, speed);
}

static void stop(const Motor &m) {
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
  ledcWrite(m.ch, 0);
}

static void stopAll() {
  for (int i = 0; i < NJ; i++) stop(M[i]);
}

// Mueve todos los joints juntos, cada uno en su M[i].dirUp.
// Cada joint se detiene solo si llega a su margen; los demas siguen.
static void phase(const char *label) {
  Serial.printf(">> %s (todos juntos, vel %d)\n", label, DEMO_SPEED);
  for (int i = 0; i < NJ; i++) M[i].done = false;
  unsigned long t0 = millis();
  while (millis() - t0 < PHASE_MS) {
    for (int i = 0; i < NJ; i++) {
      if (M[i].done) continue;
      int raw = readAvg(M[i].pot);
      float pct = jointPercent(*M[i].j, raw);
      bool atLimit = M[i].dirUp ? (pct >= 95.0f) : (pct <= 5.0f);
      bool unsafe = (raw < 0 || raw > 4095);  // fuera de rango ADC = fallo real
      if (atLimit || unsafe) {
        stop(M[i]);
        M[i].done = true;
        Serial.printf("  %s frena en %.1f%% (raw=%d)\n", M[i].name, pct, raw);
        continue;
      }
      drive(M[i], M[i].dirUp, DEMO_SPEED);
    }
    delay(STEP_MS);
  }
  stopAll();
  for (int i = 0; i < NJ; i++) {
    int raw = readAvg(M[i].pot);
    Serial.printf("  %s raw=%d cal=%.1f%%\n", M[i].name, raw, jointPercent(*M[i].j, raw));
  }
}

void setup() {
  Serial.begin(115200);
  delay(600);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (int i = 0; i < NJ; i++) {
    pinMode(M[i].pot, INPUT);
    pinMode(M[i].in1, OUTPUT);
    pinMode(M[i].in2, OUTPUT);
    pinMode(M[i].pwm, OUTPUT);
    ledcSetup(M[i].ch, 20000, 8);
    ledcAttachPin(M[i].pwm, M[i].ch);
  }
  stopAll();
  Serial.println("DEMO 4 motores: vaiven leve simultaneo, manos fuera");

  // Fase 1: cada joint hacia el centro (hay recorrido seguro garantizado).
  // Fase 2: de vuelta hacia donde estaba.
  for (int i = 0; i < NJ; i++) {
    int raw = readAvg(M[i].pot);
    float pct = jointPercent(*M[i].j, raw);
    Serial.printf("  %s parte en %.1f%% (raw=%d)\n", M[i].name, pct, raw);
  }
  // Direccion por joint: hacia 50% (centro = recorrido seguro).
  for (int i = 0; i < NJ; i++) {
    int raw = readAvg(M[i].pot);
    M[i].dirUp = jointPercent(*M[i].j, raw) < 50.0f;
  }
  phase("Fase A: hacia el centro");
  delay(500);
  // Fase B: de vuelta (invierto la direccion de cada uno).
  for (int i = 0; i < NJ; i++) M[i].dirUp = !M[i].dirUp;
  phase("Fase B: de vuelta");
  Serial.println("FIN demo. Resetea para repetir.");
}

void loop() {
  for (int i = 0; i < NJ; i++) {
    int raw = readAvg(M[i].pot);
    Serial.printf("%s=%.1f%% ", M[i].name, jointPercent(*M[i].j, raw));
  }
  Serial.println("(idle)");
  delay(1500);
}

#endif // fin programa inactivo
