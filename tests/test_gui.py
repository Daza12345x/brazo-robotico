"""Pruebas del nucleo sin Qt de la GUI (fase 4).

python -m unittest discover -s tests -v
"""
import math
import sys
import os
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from gui import nucleo as N
from robot import cinematica as C
from tests.test_ik import gamma_de_pose

MODELO = C.construir_modelo()


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


class TestNucleo(unittest.TestCase):
    def test_escena_q0(self):
        e = N.DatosEscena.desde_fk((0, 0, 0, 0), MODELO)
        self.assertEqual(len(e.segmentos), 4)
        self.assertEqual(e.segmentos[0][2], 'base')
        self.assertLess(dist(e.segmentos[0][0], MODELO['O0']), 1e-9)
        self.assertLess(dist(e.tcp, MODELO['TCP']), 0.5)
        self.assertEqual(set(e.ejes), {'J1', 'J2', 'J3', 'J4'})

    def test_escena_otra_pose(self):
        q = (10.0, -20.0, 15.0, 45.0)
        e = N.DatosEscena.desde_fk(q, MODELO)
        r = C.fkine(*q, modelo=MODELO)
        self.assertLess(dist(e.tcp, r['tcp']), 1e-9)
        self.assertLess(dist(e.segmentos[3][0], r['origenes']['O3']), 1e-9)

    def test_estado_trail(self):
        st = N.EstadoRobot(MODELO)
        self.assertEqual(len(st.trail), 1)
        st.actualizar((10.0, 0, 0, 0))
        st.actualizar((20.0, 0, 0, 0))
        self.assertEqual(len(st.trail), 3)
        esc = st.escena()
        self.assertEqual(len(esc['trail']), 3)
        self.assertLess(dist(esc['tcp'], esc['trail'][-1]), 1e-9)

    def test_protocolo_roundtrip(self):
        linea = N.Protocolo.codificar('mover', {'q': [1, 2, 3, 4]})
        self.assertTrue(linea.endswith('\n'))
        msg = N.Protocolo.decodificar(linea)
        self.assertEqual(msg, {'tipo': 'mover', 'datos': {'q': [1, 2, 3, 4]}})

    def test_protocolo_invalido(self):
        for mala in ('no json', '{"tipo":"x","datos":{}}',
                     '{"tipo":"mover","datos":[1]}', '[1,2]'):
            with self.assertRaises(ValueError, msg=mala):
                N.Protocolo.decodificar(mala)
        with self.assertRaises(ValueError):
            N.Protocolo.codificar('x', {})

    def test_validador_ok(self):
        q = (10.0, -20.0, 15.0, 0.0)
        t = C.fkine(*q, modelo=MODELO)['tcp']
        v = N.ValidadorTrayectoria(MODELO)
        r = v.validar(t[0], t[1], t[2], gamma=gamma_de_pose(q),
                      q_actual=(0, 0, 0, 0), n=10)
        self.assertTrue(r['ok'], r.get('motivo'))
        self.assertEqual(len(r['puntos']), 11)
        self.assertEqual(r['puntos'][0], (0, 0, 0, 0))
        for a, b in zip(r['puntos'][-1], r['q']):
            self.assertAlmostEqual(a, b)
        self.assertLess(dist(r['tcp_final'], t), 1.0)

    def test_validador_inaccesible(self):
        v = N.ValidadorTrayectoria(MODELO)
        r = v.validar(2000.0, 0.0, 500.0)
        self.assertFalse(r['ok'])
        self.assertTrue(r['motivo'])
        self.assertEqual(r['puntos'], [])

    def test_telemetria_simulada(self):
        st = N.EstadoRobot(MODELO)
        msg = N.Protocolo.decodificar(
            N.Protocolo.codificar('telemetria', st.telemetria_simulada()['datos']))
        self.assertEqual(msg['datos']['q_real'], [0, 0, 0, 0])


if __name__ == '__main__':
    unittest.main(verbosity=2)
