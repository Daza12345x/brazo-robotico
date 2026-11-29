// Firmware ESP32: 5 lazos PID independientes (J1..J4 + J5 pendiente).
// La PC envia referencias; el ESP32 cierra el lazo con los potenciometros.
// Requiere calibrar cada canal (comando 'calibrar'); J5 nace deshabilitado.
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "nucleo/pid.h"
#include "nucleo/calibracion.h"
#include "nucleo/seguridad.h"
#include "nucleo/protocolo.h"
#include "nucleo/articulacion.h"

static const int kAdc[N_CANALES] = PINES_ADC;
static const int kDirA[N_CANALES] = PINES_DIR_A;
static const int kDirB[N_CANALES] = PINES_DIR_B;
static const int kPwm[N_CANALES] = PINES_PWM;
static const double kKp[N_CANALES] = PID_KP;
static const double kKi[N_CANALES] = PID_KI;
static const double kKd[N_CANALES] = PID_KD;

static Articulacion* g_can[N_CANALES];
static Seguridad g_seg(TIMEOUT_CMD_MS);
static Preferences g_nvs;
static String g_linea;
static unsigned long g_t_ctrl = 0;
static unsigned long g_t_tel = 0;
static double g_qr[N_CANALES] = {0};
static double g_pw[N_CANALES] = {0};

static PidConfig pid_por_defecto(int j) {
    PidConfig c;
    c.kp = kKp[j];
    c.ki = kKi[j];
    c.kd = kKd[j];
    c.out_min = -PWM_MAX;
    c.out_max = PWM_MAX;
    c.i_max = I_MAX;
    c.zona_muerta = ZONA_MUERTA_DEG;
    c.ts = TS_MS / 1000.0;
    return c;
}

static Calib calib_nula() {
    Calib c;
    c.valida = false;
    return c;
}

static void guardar_canal(int j);
static void cargar_todo() {
    for (int j = 0; j < N_CANALES; ++j) {
        char k[16];
        std::snprintf(k, sizeof(k), "ch%d", j);
        PidConfig pc = pid_por_defecto(j);
        Calib cal = calib_nula();
        if (g_nvs.isKey(k)) {
            String s = g_nvs.getString(k);
            // formato: kp,ki,kd,adc_min,adc_max,deg_min,deg_max,valida
            int v = 0;
            if (std::sscanf(s.c_str(), "%lf,%lf,%lf,%d,%d,%lf,%lf,%d", &pc.kp,
                            &pc.ki, &pc.kd, &cal.adc_min, &cal.adc_max,
                            &cal.deg_min, &cal.deg_max, &v) == 8) {
                cal.valida = (v != 0);
                pc.out_min = -PWM_MAX;
                pc.out_max = PWM_MAX;
                pc.i_max = I_MAX;
                pc.zona_muerta = ZONA_MUERTA_DEG;
                pc.ts = TS_MS / 1000.0;
            }
        }
        g_can[j] = new Articulacion(j, pc, cal);
    }
}

static void aplicar_pwm(int j, double u) {
    int v = (int)(u >= 0 ? u + 0.5 : u - 0.5);
    if (v > 255) v = 255;
    if (v < -255) v = -255;
    if (v >= 0) {
        digitalWrite(kDirA[j], HIGH);
        digitalWrite(kDirB[j], LOW);
        analogWrite(kPwm[j], v);
    } else {
        digitalWrite(kDirA[j], LOW);
        digitalWrite(kDirB[j], HIGH);
        analogWrite(kPwm[j], -v);
    }
}

static void parar_todo() {
    for (int j = 0; j < N_CANALES; ++j) {
        analogWrite(kPwm[j], 0);
        digitalWrite(kDirA[j], LOW);
        digitalWrite(kDirB[j], LOW);
    }
}

static void atender_linea(const String& linea, unsigned long ms) {
    Mensaje m = decodificar_linea(linea.c_str());
    if (!m.valido) {
        Serial.println(construir_error(1, m.error).c_str());
        return;
    }
    g_seg.comando_recibido(ms);
    if (m.tipo == "ping") {
        Serial.println(construir_ack("ping").c_str());
    } else if (m.tipo == "paro") {
        g_seg.paro();
        parar_todo();
        Serial.println(construir_ack("paro").c_str());
    } else if (m.tipo == "rearmar") {
        bool ok = true;
        for (int j = 0; j < N_CANALES; ++j)
            if (!g_can[j]->calibrada()) ok = false;
        if (g_seg.estado() == EstadoSeg::PARO) ok = true;  // paro manual
        if (g_seg.rearmar(ok)) {
            for (int j = 0; j < N_CANALES; ++j) {
                g_can[j]->rearmar();
                g_can[j]->set_objetivo(g_can[j]->objetivo());
            }
            Serial.println(construir_ack("rearmar").c_str());
        } else {
            Serial.println(construir_error(2, "causa sin resolver").c_str());
        }
    } else if (m.tipo == "mover") {
        double q[4];
        if (!extraer_vector_q(m.datos, q)) {
            Serial.println(construir_error(3, "q invalido").c_str());
            return;
        }
        for (int j = 0; j < 4; ++j) {
            if (!g_can[j]->calibrada()) {
                Serial.println(construir_error(4, "canal sin calibrar").c_str());
                return;
            }
            g_can[j]->set_objetivo(q[j]);
        }
        Serial.println(construir_ack("mover").c_str());
    } else if (m.tipo == "home") {
        for (int j = 0; j < 4; ++j) g_can[j]->set_objetivo(0.0);
        Serial.println(construir_ack("home").c_str());
    } else if (m.tipo == "pid") {
        int j;
        double kp, ki, kd;
        if (!extraer_pid(m.datos, j, kp, ki, kd) || j > 3) {
            Serial.println(construir_error(3, "pid invalido").c_str());
            return;
        }
        PidConfig pc = pid_por_defecto(j);
        pc.kp = kp;
        pc.ki = ki;
        pc.kd = kd;
        g_can[j]->set_pid(pc);
        guardar_canal(j);
        Serial.println(construir_ack("pid").c_str());
    } else if (m.tipo == "calibrar") {
        int j, amin, amax;
        double dmin, dmax;
        if (!extraer_calib(m.datos, j, amin, amax, dmin, dmax) || j > 3) {
            Serial.println(construir_error(3, "calib invalida").c_str());
            return;
        }
        Calib c;
        c.adc_min = amin;
        c.adc_max = amax;
        c.deg_min = dmin;
        c.deg_max = dmax;
        c.valida = true;
        g_can[j]->set_calib(c);
        g_can[j]->set_objetivo(dmin);
        guardar_canal(j);
        Serial.println(construir_ack("calibrar").c_str());
    } else {
        Serial.println(construir_error(5, "tipo no implementado").c_str());
    }
}

static void guardar_canal(int j) {
    // Punto unico de escritura NVS (tras 'pid' y 'calibrar').
    char k[16];
    std::snprintf(k, sizeof(k), "ch%d", j);
    PidConfig pc = g_can[j]->pid_config();
    Calib c = g_can[j]->calib();
    char v[96];
    std::snprintf(v, sizeof(v), "%.4f,%.4f,%.4f,%d,%d,%.2f,%.2f,%d", pc.kp,
                  pc.ki, pc.kd, c.adc_min, c.adc_max, c.deg_min, c.deg_max,
                  c.valida ? 1 : 0);
    g_nvs.putString(k, v);
}

void setup() {
    Serial.begin(115200);
    for (int j = 0; j < N_CANALES; ++j) {
        pinMode(kDirA[j], OUTPUT);
        pinMode(kDirB[j], OUTPUT);
        pinMode(kPwm[j], OUTPUT);
        analogWrite(kPwm[j], 0);
    }
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    g_nvs.begin("brazo", false);
    cargar_todo();
    parar_todo();
    // Arranque seguro: motores apagados hasta el primer 'mover'/'home'.
    Serial.println(construir_ack("listo").c_str());
}

void loop() {
    const unsigned long ms = millis();
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\n') {
            atender_linea(g_linea, ms);
            g_linea = "";
        } else if (g_linea.length() < 240) {
            g_linea += ch;
        }
    }
    g_seg.latido(ms);
    if (ms - g_t_ctrl >= TS_MS) {
        g_t_ctrl = ms;
        const bool hab = g_seg.motores_habilitados();
        for (int j = 0; j < N_CANALES; ++j) {
            const int adc = (j < 4) ? analogRead(kAdc[j]) : 0;
            SalidaCanal s = g_can[j]->paso(adc, hab && j < 4, ms);
            g_qr[j] = s.grados;
            g_pw[j] = s.pwm;
            if (s.fallo == 3 && j < 4) {
                analogWrite(kPwm[j], 0);  // sin calibrar: apagado seguro
            } else if (s.fallo != 0 && j < 4) {
                g_seg.senalar_fallo(10 + j);
                parar_todo();
            } else if (hab && j < 4 &&
                       g_seg.detectar_bloqueo(std::fabs(s.error),
                                              std::fabs(s.pwm), PWM_MAX,
                                              STALL_ERR_DEG, STALL_TIEMPO_MS,
                                              ms)) {
                g_seg.senalar_fallo(20 + j);
                parar_todo();
            } else if (hab && j < 4) {
                aplicar_pwm(j, s.pwm);
            } else {
                analogWrite(kPwm[j], 0);
            }
        }
        if (!hab) parar_todo();
    }
    if (ms - g_t_tel >= TELEMETRIA_MS) {
        g_t_tel = ms;
        Serial.println(construir_telemetria(g_qr, g_pw, (int)g_seg.estado(),
                                            g_seg.codigo())
                           .c_str());
    }
}
