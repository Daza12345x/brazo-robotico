#include "seguridad.h"
#include <cmath>

Seguridad::Seguridad(unsigned long timeout_cmd_ms) : timeout_ms_(timeout_cmd_ms) {}

void Seguridad::senalar_fallo(int codigo) {
    if (estado_ == EstadoSeg::NORMAL) {
        estado_ = EstadoSeg::FALLO;
        codigo_ = codigo;
    }
}

void Seguridad::paro() {
    estado_ = EstadoSeg::PARO;
    codigo_ = 90;
}

bool Seguridad::rearmar(bool causa_resuelta) {
    if (estado_ == EstadoSeg::NORMAL) return true;
    if (!causa_resuelta) return false;
    estado_ = EstadoSeg::NORMAL;
    codigo_ = 0;
    stall_armado_ = false;
    timeout_ = false;
    return true;
}

void Seguridad::comando_recibido(unsigned long ms) {
    ultimo_cmd_ms_ = ms;
    hay_cmd_ = true;
    timeout_ = false;
}

void Seguridad::latido(unsigned long ms) {
    if (hay_cmd_ && ms - ultimo_cmd_ms_ > timeout_ms_) timeout_ = true;
}

bool Seguridad::motores_habilitados() const {
    return estado_ == EstadoSeg::NORMAL && !timeout_;
}

bool Seguridad::detectar_bloqueo(double error_abs, double pwm_abs, double pwm_max,
                                  double err_umbral, unsigned long duracion_ms,
                                  unsigned long ms) {
    if (error_abs > err_umbral && pwm_abs >= pwm_max - 1.0) {
        if (!stall_armado_) {
            stall_armado_ = true;
            stall_ini_ms_ = ms;
        } else if (ms - stall_ini_ms_ > duracion_ms) {
            return true;
        }
    } else {
        stall_armado_ = false;
    }
    return false;
}
