#include "calibracion.h"
#include <cstdlib>

#ifndef ADC_MARGEN
#define ADC_MARGEN 150
#endif
#ifndef SENSOR_QUIETO_MS
#define SENSOR_QUIETO_MS 2000
#endif

CanalSensor::CanalSensor(const Calib& c) : c_(c) {}

void CanalSensor::set_calib(const Calib& c) {
    c_ = c;
    rearmar();
}

void CanalSensor::rearmar() {
    fallo_ = 0;
    ultimo_adc_ = -1;
}

int CanalSensor::actualizar(int adc, bool motor_activo, unsigned long ms) {
    if (!c_.valida) {
        fallo_ = 3;
        return fallo_;
    }
    if (adc < 0 || adc > 4095 || adc < c_.adc_min - ADC_MARGEN ||
        adc > c_.adc_max + ADC_MARGEN) {
        fallo_ = 1;
        return fallo_;
    }
    if (ultimo_adc_ < 0) {
        ultimo_adc_ = adc;
        cambio_ms_ = ms;
    } else if (std::abs(adc - ultimo_adc_) > 1) {
        ultimo_adc_ = adc;
        cambio_ms_ = ms;
    } else if (motor_activo && ms - cambio_ms_ > SENSOR_QUIETO_MS) {
        fallo_ = 2;
        return fallo_;
    }
    const double f = double(adc - c_.adc_min) / double(c_.adc_max - c_.adc_min);
    grados_ = c_.deg_min + f * (c_.deg_max - c_.deg_min);
    fallo_ = 0;
    return fallo_;
}
