"""Fase 8: validacion del asistente de calibracion (sin hardware)."""
import sys
import os
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot import asistente_calibracion as A


class TestCalibracion(unittest.TestCase):
    def test_medicion_valida(self):
        r = A.validar_medicion(0, 200, 3895, -90.0, 90.0)
        self.assertTrue(r['ok'], r['motivo'])
        self.assertEqual(r['comando']['tipo'], 'calibrar')
        self.assertEqual(r['comando']['datos']['j'], 0)

    def test_canal_j5_rechazado(self):
        r = A.validar_medicion(4, 200, 3895, -90.0, 90.0)
        self.assertFalse(r['ok'])

    def test_recorrido_corto(self):
        r = A.validar_medicion(1, 2000, 2100, -90.0, 90.0)
        self.assertFalse(r['ok'])
        self.assertIn('ADC', r['motivo'])

    def test_signo_inconsistente(self):
        r = A.validar_medicion(1, 200, 3895, 90.0, -90.0)
        self.assertFalse(r['ok'])

    def test_adc_fuera(self):
        r = A.validar_medicion(2, -5, 5000, 0.0, 90.0)
        self.assertFalse(r['ok'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
