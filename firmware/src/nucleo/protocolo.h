// Protocolo JSON por lineas, compatible con gui/nucleo.py.
// Solo std::string: compila igual en ESP32 (Arduino) y en PC.
#pragma once
#include <string>

struct Mensaje {
    bool valido = false;
    std::string tipo;
    std::string datos;  // sub-objeto JSON en bruto
    std::string error;
};

Mensaje decodificar_linea(const std::string& linea);
bool extraer_vector_q(const std::string& datos, double q[4]);
bool extraer_pid(const std::string& datos, int& j, double& kp, double& ki,
                 double& kd);
bool extraer_calib(const std::string& datos, int& j, int& adc_min,
                   int& adc_max, double& deg_min, double& deg_max);
std::string construir_telemetria(const double qreal[5], const double pwm[5],
                                 int estado, int codigo);
std::string construir_ack(const std::string& eco);
std::string construir_error(int codigo, const std::string& detalle);
std::string construir_mover(const double q[4]);
