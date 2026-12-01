#if 0 // programa inactivo: solo pid_manual34.cpp compila
// Guard #if 0 eliminado: ahora el aislamiento lo hace build_src_filter (platformio.ini).
// PID estilo MODELO para eje 39 (setpoint 0-180 por serial).
// Estructura del modelo UNO portada al ESP32 + TB6612 + pote calibrado.
// Adaptaciones obligadas:
//  - Sin Timer1 AVR (no existe en ESP32): temporizador hardware ESP32.
//  - ADC 0-4095 (no 0-1023); se mapea el rango calibrado a 0-180 grados.
//  - TB6612 canal B: PWMB=4 lleva el PWM; BIN1=16 / BIN2=17 direccion.
//  - Solo rampa suave + anti-windup + guarda de lectura (no cambian el modelo).
// Ganancias: las del modelo, sin tocar.

#include <Arduino.h>

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

// Pines (eje 39, TB6612 canal B)
const int potPin = 39;      // VN, cursor del pote
const int pwmPin1 = 16;     // BIN1: adelante
const int pwmPin2 = 17;     // BIN2: atras
const int pwmEnable = 4;    // PWMB: enable (siempre HIGH)

// PID (constantes del modelo)
volatile bool pidFlag = false;
double setpoint = 45;
double input = 0;
double input_ = 0;
double output = 0;
double error = 0, lastError = 0, integral = 0, derivative = 0;
double Kp = 1.30478211024282;
double Ki = 0.773229156458753;
double Kd = -2.59609383257593;

// Calibracion del pote (raw medido)
const int RAW_AT_0 = 4200;    // 0 %: tope mecanico
const int RAW_AT_180 = 2500;  // 180 %: tope mecanico (invertido)

// Tiempo de muestreo
const unsigned long sampleTime = 10;  // ms

hw_timer_t *pidTimer = NULL;

void IRAM_ATTR onPidTimer() {
  pidFlag = true;
}

void controlPID();

void controlPID();

void setup() {
  Serial.begin(115200);
  pinMode(potPin, INPUT);
  pinMode(pwmPin1, OUTPUT);
  pinMode(pwmPin2, OUTPUT);
  pinMode(pwmEnable, OUTPUT);
  digitalWrite(pwmEnable, HIGH);   // enable fijo del canal B
  analogWrite(pwmPin1, 0);
  analogWrite(pwmPin2, 0);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  // Temporizador hardware ESP32 cada sampleTime ms (en vez de Timer1 AVR)
  pidTimer = timerBegin(0, 80, true);                 // timer 0, prescaler 80 -> 1 MHz
  timerAttachInterrupt(pidTimer, &onPidTimer, true);
  timerAlarmWrite(pidTimer, sampleTime * 1000, true);  // 10 ms = 10000 ticks
  timerAlarmEnable(pidTimer);
  Serial.println("PID eje39 estilo modelo listo. Ingrese setpoint (0-180):");
}

void loop() {
  // Leer setpoint por serial
  if (Serial.available()) {
    String inputString = Serial.readStringUntil('\n');  // leer hasta enter
    double sp = inputString.toFloat();
    if (sp >= 0 && sp <= 180) {
      setpoint = sp;
      Serial.print("Nuevo setpoint: ");
      Serial.println(setpoint);
    } else {
      Serial.println("Setpoint fuera de rango (0-180).");
    }
  }
  // Ejecutar PID si corresponde
  if (pidFlag) {
    pidFlag = false;
    controlPID();
  }
}

void controlPID() {
  // Leer posicion (0-4095) y mapear rango calibrado -> 0-180 grados
  int rawValue = analogRead(potPin);
  if (rawValue < 100 || rawValue > 4150) {  // fuera de banda: no manejar a ciegas
    analogWrite(pwmPin1, 0);
    analogWrite(pwmPin2, 0);
    Serial.println("!! lectura fuera de banda, motor parado");
    return;
  }
  int rawC = constrain(rawValue, min(RAW_AT_0, RAW_AT_180), max(RAW_AT_0, RAW_AT_180));
  input = map(rawC, RAW_AT_0, RAW_AT_180, 0, 180);
  input_ = 0.2 * input + (1 - 0.2) * input_;
  // Calcular PID
  error = setpoint - input_;
  integral += error * (sampleTime / 1000.0);
  integral = constrain(integral, -150.0, 150.0);  // anti-windup
  derivative = (error - lastError) / (sampleTime / 1000.0);
  output = Kp * error + Ki * integral + Kd * derivative;
  lastError = error;

  // Determinar direccion PWM
  int pwmValue = constrain((int)fabs(output), 0, 255);

  if (error > 7) {
    // Adelante
    analogWrite(pwmPin1, pwmValue);
    analogWrite(pwmPin2, 0);
    digitalWrite(LED_BUILTIN, LOW);
  } else if (error < -7) {
    // Atras
    analogWrite(pwmPin1, 0);
    analogWrite(pwmPin2, pwmValue);
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    // Parar (dentro de la ventana +-7)
    analogWrite(pwmPin1, 0);
    analogWrite(pwmPin2, 0);
    digitalWrite(LED_BUILTIN, HIGH);
  }

  // Debug cada 100 ms para no saturar el monitor
  static int dbgCount = 0;
  if (++dbgCount >= 10) {
    dbgCount = 0;
    Serial.print("posicion: ");
    Serial.print(input_);
    Serial.print("  |  setpoint: ");
    Serial.print(setpoint);
    Serial.print("  |  PWM: ");
    Serial.println(pwmValue);
  }
}

#endif // fin programa inactivo
