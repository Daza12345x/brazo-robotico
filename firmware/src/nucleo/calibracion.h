// Sensor: mapa lineal ADC<->grados + deteccion de fallos.
// Fallos: 0 ok, 1 ADC fuera de rango, 2 sensor bloqueado, 3 sin calibrar.
#pragma once

struct Calib {
    int adc_min = 0;
    int adc_max = 4095;
    double deg_min = 0.0;
    double deg_max = 0.0;
    bool valida = false;
};

class CanalSensor {
public:
    explicit CanalSensor(const Calib& c = Calib());
    void set_calib(const Calib& c);
    // motor_activo: el canal esta comandando PWM != 0. ms: tiempo.
    // Devuelve codigo de fallo (0 = ok).
    int actualizar(int adc, bool motor_activo, unsigned long ms);
    double grados() const { return grados_; }
    int fallo() const { return fallo_; }
    void rearmar();

private:
    Calib c_;
    double grados_ = 0.0;
    int fallo_ = 0;
    int ultimo_adc_ = -1;
    unsigned long cambio_ms_ = 0;
};
