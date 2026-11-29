#include "pid.h"
#include <cmath>

Pid::Pid(const PidConfig& c) : c_(c) {}

void Pid::configurar(const PidConfig& c) {
    c_ = c;
    reiniciar();
}

void Pid::reiniciar() {
    i_ = 0.0;
    prev_err_ = 0.0;
    primero_ = true;
    sat_ = false;
}

double Pid::paso(double error) {
    if (std::fabs(error) < c_.zona_muerta) {
        prev_err_ = error;
        primero_ = false;
        sat_ = false;
        return 0.0;
    }
    const double p = c_.kp * error;
    const double d = primero_ ? 0.0 : c_.kd * (error - prev_err_) / c_.ts;
    const double i_cand = i_ + error * c_.ts;
    const double u_abierta = p + c_.ki * i_cand + d;
    const bool sat_pos = u_abierta > c_.out_max;
    const bool sat_neg = u_abierta < c_.out_min;
    // Anti-windup: no integrar si saturaria en el mismo sentido del error.
    if (!((sat_pos && error > 0.0) || (sat_neg && error < 0.0))) {
        i_ = i_cand;
        if (i_ > c_.i_max) i_ = c_.i_max;
        if (i_ < -c_.i_max) i_ = -c_.i_max;
    }
    double u = p + c_.ki * i_ + d;
    sat_ = false;
    if (u > c_.out_max) {
        u = c_.out_max;
        sat_ = true;
    } else if (u < c_.out_min) {
        u = c_.out_min;
        sat_ = true;
    }
    prev_err_ = error;
    primero_ = false;
    return u;
}
