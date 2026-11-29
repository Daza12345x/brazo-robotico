// Configuracion hardware y parametros (ajustar al cableado real).
// Pines ADC: solo ADC1 (GPIO32-39) para no pelear con el WiFi (apagado).
#pragma once

#define N_CANALES 5
#define PINES_ADC {32, 33, 34, 35, 36}          // J1..J5 (potenciometros)
#define PINES_DIR_A {25, 14, 16, 19, 23}        // H-bridge IN1 por canal
#define PINES_DIR_B {26, 12, 17, 21, 5}         // H-bridge IN2 por canal
#define PINES_PWM {27, 13, 18, 22, 15}          // H-bridge ENA/PWM por canal

#define TS_MS 10                 // periodo de control (100 Hz)
#define TIMEOUT_CMD_MS 1000      // sin comando valido -> PWM 0 (recuperable)
#define TELEMETRIA_MS 100        // periodo de telemetria
#define PWM_MAX 255.0
#define ZONA_MUERTA_DEG 1.0
#define I_MAX 120.0              // tope integral (unidades de salida/Ki)

// PID iniciales (punto de partida, NO afinados: fase 8 los calibra).
#define PID_KP {3.0, 3.0, 3.0, 3.0, 0.0}
#define PID_KI {0.8, 0.8, 0.8, 0.8, 0.0}
#define PID_KD {0.02, 0.02, 0.02, 0.02, 0.0}

// Deteccion de bloqueo (proxy de sobrecorriente sin sensor de corriente).
#define STALL_ERR_DEG 15.0
#define STALL_TIEMPO_MS 500

// Margen ADC fuera del rango calibrado antes de declarar fallo.
#define ADC_MARGEN 150
// Tiempo con motor activo y ADC quieto antes de declarar sensor bloqueado.
#define SENSOR_QUIETO_MS 2000
