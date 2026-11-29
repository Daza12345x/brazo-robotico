"""Fase 8: asistente de calibracion manual por canal.

El tecnico mueve el eje a sus topes fisicos, lee el ADC y registra los
grados reales (transportador). Este modulo valida la medicion y arma el
comando 'calibrar' para el firmware. Sin hardware no hay valores: los
limites del JSON siguen null hasta medir.
"""
RECORRIDO_ADC_MIN = 500
RECORRIDO_DEG_MIN = 10.0


def validar_medicion(j, adc_min, adc_max, deg_min, deg_max):
    """Devuelve {'ok', 'motivo', 'comando'|'datos'}."""
    if not (0 <= j <= 3):
        return {'ok': False, 'motivo': 'canal j debe ser 0..3 (J5 pendiente)',
                'comando': None}
    for v in (adc_min, adc_max):
        if not (0 <= v <= 4095):
            return {'ok': False,
                    'motivo': 'ADC fuera de 0..4095: %r' % (v,),
                    'comando': None}
    if adc_max - adc_min < RECORRIDO_ADC_MIN:
        return {'ok': False,
                'motivo': 'recorrido ADC %d < %d (revisar cableado o tope)'
                % (adc_max - adc_min, RECORRIDO_ADC_MIN), 'comando': None}
    if abs(deg_max - deg_min) < RECORRIDO_DEG_MIN:
        return {'ok': False,
                'motivo': 'recorrido angular < %.1f grados' % RECORRIDO_DEG_MIN,
                'comando': None}
    if (adc_max > adc_min) != (deg_max > deg_min):
        return {'ok': False,
                'motivo': 'signo inconsistente: ADC y grados deben crecer '
                          'juntos (o invertir el puente H)',
                'comando': None}
    datos = {'j': j, 'adc_min': adc_min, 'adc_max': adc_max,
             'deg_min': float(deg_min), 'deg_max': float(deg_max)}
    return {'ok': True, 'motivo': None,
            'comando': {'tipo': 'calibrar', 'datos': datos}}
