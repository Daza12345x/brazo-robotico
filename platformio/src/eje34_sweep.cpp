#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
#include <Arduino.h>

// Barrido CIEGO del eje 34 (sin pote: el cursor esta averiado).
// Mueve a tiempo fijo como la prueba de la base: forward 2 s, pausa,
// reverse 2 s, pausa y FIN. No usa el pote para nada.
// SOLO este archivo compila (los demas estan con #if 0).
//
// Motor 34, TB6612 canal C: CIN1=33, CIN2=25, PWMC=32. STBY a 3V3.
// OJO: vigila el brazo; si golpea fuerte un tope, corta VM.
// Resetea para repetir.

#define CIN1 33
#define CIN2 25
#define PWMC 32
#define PWM_CH 0
#define TEST_PWM 120
#define FWD_MS 2000
#define REV_MS 2000

static void motorStop() {
  digitalWrite(CIN1, LOW);
  digitalWrite(CIN2, LOW);
  ledcWrite(PWM_CH, 0);
}

void setup() {
  Serial.begin(115200);
  delay(600);
  pinMode(CIN1, OUTPUT);
  pinMode(CIN2, OUTPUT);
  pinMode(PWMC, OUTPUT);
  ledcSetup(PWM_CH, 20000, 8);
  ledcAttachPin(PWMC, PWM_CH);
  motorStop();

  Serial.println("BARRRIDO CIEGO eje34: fwd 2 s, pausa, rev 2 s. Mira el brazo.");
  Serial.println(">> forward...");
  digitalWrite(CIN1, HIGH); digitalWrite(CIN2, LOW); ledcWrite(PWM_CH, TEST_PWM);
  delay(FWD_MS);
  motorStop();
  Serial.println("<< stop 1 s");
  delay(1000);
  Serial.println(">> reverse...");
  digitalWrite(CIN1, LOW); digitalWrite(CIN2, HIGH); ledcWrite(PWM_CH, TEST_PWM);
  delay(REV_MS);
  motorStop();
  Serial.println("FIN barrido. Resetea para repetir.");
}

void loop() {
  Serial.println("(idle, sin pote no hay seguimiento)");
  delay(2000);
}

#endif // fin programa inactivo
