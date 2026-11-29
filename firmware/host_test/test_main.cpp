// Banco de pruebas del nucleo en PC (MSVC/GCC): planta simulada + fallos.
// Compilar: cl /EHsc /std:c++17 /I../src test_main.cpp ../src/nucleo/*.cpp
// Ejecutar: test_fw.exe  (salida 0 = todo verde)
#include <cstdio>
#include <cmath>
#include <string>
#include "../src/nucleo/pid.h"
#include "../src/nucleo/calibracion.h"
#include "../src/nucleo/seguridad.h"
#include "../src/nucleo/protocolo.h"
#include "../src/nucleo/articulacion.h"

static int g_fallos = 0;
#define CHECK(cond, nombre)                                              \
    do {                                                                 \
        if (cond) {                                                      \
            std::printf("ok   %s\n", nombre);                            \
        } else {                                                         \
            std::printf("FALLO %s (linea %d)\n", nombre, __LINE__);       \
            ++g_fallos;                                                  \
        }                                                                \
    } while (0)

// Motor DC con potenciometro: primer orden hacia pwm/255*VMAX.
struct Planta {
    double ang = 0.0, vel = 0.0;
    bool bloqueada = false;
    void paso(double pwm, double dt) {
        const double vt = pwm / 255.0 * 240.0;
        vel += (vt - vel) * dt / 0.03;
        if (!bloqueada) ang += vel * dt;
    }
};

static Calib kCalib() {
    Calib c;
    c.adc_min = 200;
    c.adc_max = 3895;
    c.deg_min = -90.0;
    c.deg_max = 90.0;
    c.valida = true;
    return c;
}

static int adc_de(double ang, int& tick) {
    const Calib c = kCalib();
    double f = (ang - c.deg_min) / (c.deg_max - c.deg_min);
    int a = int(c.adc_min + f * (c.adc_max - c.adc_min)) + (tick++ % 7) - 3;
    if (a < 0) a = 0;
    if (a > 4095) a = 4095;
    return a;
}

static PidConfig kPid() {
    PidConfig c;
    c.kp = 3.0;
    c.ki = 0.8;
    c.kd = 0.02;
    c.out_min = -255.0;
    c.out_max = 255.0;
    c.i_max = 120.0;
    c.zona_muerta = 1.0;
    c.ts = 0.01;
    return c;
}

static void prueba_converge() {
    Articulacion ch(0, kPid(), kCalib());
    Planta p;
    ch.set_objetivo(60.0);
    int tick = 0;
    unsigned long ms = 0;
    for (int i = 0; i < 300; ++i, ms += 10) {
        SalidaCanal s = ch.paso(adc_de(p.ang, tick), true, ms);
        p.paso(s.pwm, 0.01);
    }
    CHECK(std::fabs(p.ang - 60.0) < 1.0, "pid converge a 60deg");
}

static void prueba_antiwindup() {
    Pid pid(kPid());
    for (int i = 0; i < 500; ++i) pid.paso(150.0);  // error enorme sostenido
    CHECK(std::fabs(pid.integral()) <= 120.0 + 1e-9, "integral acotada");
    CHECK(pid.saturado(), "salida saturada con error enorme");
    // Al cerrar el error, no debe quedarse pegado por windup.
    double u = pid.paso(0.5);
    CHECK(std::fabs(u) < 255.0, "desatura al cerrar el error");
}

static void prueba_zona_muerta() {
    Pid pid(kPid());
    CHECK(pid.paso(0.5) == 0.0, "zona muerta frena");
    CHECK(pid.paso(-0.9) == 0.0, "zona muerta frena negativo");
    CHECK(pid.paso(5.0) != 0.0, "fuera de zona actua");
}

static void prueba_calib() {
    CanalSensor s(kCalib());
    int f = s.actualizar(200, false, 0);
    CHECK(f == 0 && std::fabs(s.grados() + 90.0) < 0.1, "adc_min -> -90");
    f = s.actualizar(3895, false, 10);
    CHECK(f == 0 && std::fabs(s.grados() - 90.0) < 0.1, "adc_max -> +90");
    f = s.actualizar(5000, false, 20);
    CHECK(f == 1, "adc fuera de rango");
    f = s.actualizar(200 - 200, false, 30);  // 0: fuera del margen 150
    CHECK(f == 1, "adc fuera del margen calibrado");
}

static void prueba_sensor_bloqueado() {
    CanalSensor s(kCalib());
    int f = 0;
    for (unsigned long ms = 0; ms <= 2500; ms += 10)
        f = s.actualizar(2000, true, ms);  // motor activo, adc quieto
    CHECK(f == 2, "sensor bloqueado detectado");
}

static void prueba_paro_latch() {
    Seguridad s;
    CHECK(s.motores_habilitados(), "arranca habilitado");
    s.paro();
    CHECK(!s.motores_habilitados(), "paro corta motores");
    CHECK(!s.rearmar(false), "no rearma sin resolver");
    CHECK(s.rearmar(true), "rearma tras paro manual");
    CHECK(s.motores_habilitados(), "vuelve a habilitar");
}

static void prueba_timeout() {
    Seguridad s(1000);
    s.comando_recibido(0);
    s.latido(500);
    CHECK(s.motores_habilitados(), "dentro del timeout habilitado");
    s.latido(1500);
    CHECK(!s.motores_habilitados(), "timeout corta motores");
    CHECK(s.estado() == EstadoSeg::NORMAL, "timeout no hace latch");
    s.comando_recibido(1600);
    CHECK(s.motores_habilitados(), "se recupera con comando");
}

static void prueba_bloqueo_motor() {
    Seguridad s;
    Articulacion ch(1, kPid(), kCalib());
    Planta p;
    p.bloqueada = true;  // eje atascado
    ch.set_objetivo(60.0);
    int tick = 0, cod = 0;
    for (unsigned long ms = 0; ms <= 1200; ms += 10) {
        SalidaCanal out = ch.paso(adc_de(p.ang, tick), true, ms);
        p.paso(out.pwm, 0.01);
        if (s.detectar_bloqueo(std::fabs(out.error), std::fabs(out.pwm),
                               255.0, 15.0, 500, ms)) {
            s.senalar_fallo(21);
            cod = s.codigo();
            break;
        }
    }
    CHECK(cod == 21, "bloqueo detectado y latched");
    CHECK(!s.motores_habilitados(), "bloqueo corta motores");
}

static void prueba_protocolo() {
    double q[4] = {10.0, -20.0, 30.0, -5.0};
    std::string linea = construir_mover(q);
    Mensaje m = decodificar_linea(linea + "\n");
    CHECK(m.valido && m.tipo == "mover", "mover roundtrip");
    double q2[4] = {0};
    CHECK(extraer_vector_q(m.datos, q2) && std::fabs(q2[2] - 30.0) < 1e-9,
          "extrae vector q");
    CHECK(!decodificar_linea("{roto").valido, "rechaza linea rota");
    CHECK(!decodificar_linea("{\"tipo\":\"nave\",\"datos\":{}}").valido,
          "rechaza tipo desconocido");
    double qr[5] = {1, 2, 3, 4, 0}, pw[5] = {10, 20, 30, 40, 0};
    Mensaje t = decodificar_linea(construir_telemetria(qr, pw, 0, 0));
    CHECK(t.valido && t.tipo == "telemetria", "telemetria valida");
}

int main() {
    prueba_converge();
    prueba_antiwindup();
    prueba_zona_muerta();
    prueba_calib();
    prueba_sensor_bloqueado();
    prueba_paro_latch();
    prueba_timeout();
    prueba_bloqueo_motor();
    prueba_protocolo();
    if (g_fallos == 0) {
        std::printf("TODO VERDE\n");
        return 0;
    }
    std::printf("FALLOS: %d\n", g_fallos);
    return 1;
}
