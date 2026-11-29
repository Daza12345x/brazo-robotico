// PID con anti-windup (integracion condicional + tope) y zona muerta.
// ISO C++: sin dependencias Arduino, testeable en PC.
#pragma once

struct PidConfig {
    double kp = 3.0;
    double ki = 0.8;
    double kd = 0.02;
    double out_min = -255.0;
    double out_max = 255.0;
    double i_max = 120.0;
    double zona_muerta = 1.0;
    double ts = 0.01;
};

class Pid {
public:
    explicit Pid(const PidConfig& c = PidConfig());
    void configurar(const PidConfig& c);
    // Un paso de control. Devuelve salida ya limitada.
    double paso(double error);
    void reiniciar();
    double integral() const { return i_; }
    bool saturado() const { return sat_; }
    const PidConfig& config() const { return c_; }

private:
    PidConfig c_;
    double i_ = 0.0;
    double prev_err_ = 0.0;
    bool primero_ = true;
    bool sat_ = false;
};
