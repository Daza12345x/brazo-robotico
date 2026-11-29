// Canal de control: sensor + PID + objetivo. ISO C++.
#pragma once
#include "pid.h"
#include "calibracion.h"

struct SalidaCanal {
    double grados = 0.0;
    double error = 0.0;
    double pwm = 0.0;
    int fallo = 0;
};

class Articulacion {
public:
    Articulacion(int id, const PidConfig& pc, const Calib& cal);
    void set_objetivo(double g) { objetivo_ = g; }
    double objetivo() const { return objetivo_; }
    void set_pid(const PidConfig& c) { pid_.configurar(c); }
    void set_calib(const Calib& c) {
        cal_ = c;
        sensor_.set_calib(c);
    }
    bool calibrada() const { return cal_.valida; }
    const Calib& calib() const { return cal_; }
    PidConfig pid_config() const { return pid_.config(); }
    void rearmar() {
        sensor_.rearmar();
        pid_.reiniciar();
    }
    // habilitar=false -> PWM 0 pero sigue leyendo el sensor.
    SalidaCanal paso(int adc, bool habilitar, unsigned long ms);

private:
    int id_;
    Pid pid_;
    CanalSensor sensor_;
    Calib cal_;
    double objetivo_ = 0.0;
};
