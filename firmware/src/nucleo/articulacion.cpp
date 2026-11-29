#include "articulacion.h"

Articulacion::Articulacion(int id, const PidConfig& pc, const Calib& cal)
    : id_(id), pid_(pc), sensor_(cal), cal_(cal) {}

SalidaCanal Articulacion::paso(int adc, bool habilitar, unsigned long ms) {
    SalidaCanal s;
    const bool motor_activo = habilitar;
    s.fallo = sensor_.actualizar(adc, motor_activo, ms);
    s.grados = sensor_.grados();
    if (s.fallo != 0 || !habilitar) {
        s.error = objetivo_ - s.grados;
        s.pwm = 0.0;
        return s;
    }
    s.error = objetivo_ - s.grados;
    s.pwm = pid_.paso(s.error);
    return s;
}
