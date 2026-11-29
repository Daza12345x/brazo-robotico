"""Pruebas de cinematica inversa analitica (fase 3).

python -m unittest discover -s tests -v
"""
import math
import sys
import os
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot import cinematica as C
from robot import cinematica_inversa as I

MODELO = C.construir_modelo()


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def gamma_de_pose(q):
    """Angulo gamma real de una pose: para roundtrip con q4 != 0."""
    r = C.fkine(*q, modelo=MODELO)
    o3, t = r['origenes']['O3'], r['tcp']
    q1r = math.radians(q[0])
    er = (math.cos(q1r), math.sin(q1r), 0.0)
    # O3->TCP en marco {0}: convertir diferencia via ejes del modelo.
    m = MODELO
    w = (t[0] - o3[0], t[1] - o3[1], t[2] - o3[2])
    v0 = (C._vd(w, m['x0']), C._vd(w, m['y0']), C._vd(w, m['z0']))
    rr = v0[0] * er[0] + v0[1] * er[1]
    return math.degrees(math.atan2(v0[2], rr))


class TestIK(unittest.TestCase):
    def test_roundtrip_malla(self):
        n = 0
        for q1 in (-60.0, 0.0, 60.0):
            for q2 in (-30.0, 0.0, 30.0):
                for q3 in (-20.0, 0.0, 20.0):
                    for q4 in (0.0, 45.0):
                        q = (q1, q2, q3, q4)
                        t = C.fkine(*q, modelo=MODELO)['tcp']
                        g = gamma_de_pose(q)
                        r = I.ikine(t[0], t[1], t[2], gamma=g,
                                    q_actual=q, modelo=MODELO)
                        self.assertTrue(r['alcanzable'], q)
                        self.assertLess(r['error_fk_mm'], 0.5, q)
                        n += 1
        self.assertGreater(n, 20)

    def test_recupera_articulaciones_con_semilla(self):
        for q in [(0.0, 30.0, -60.0, 0.0), (45.0, 10.0, -30.0, -60.0),
                  (-30.0, 25.0, -10.0, 45.0)]:
            t = C.fkine(*q, modelo=MODELO)['tcp']
            r = I.ikine(t[0], t[1], t[2], gamma=gamma_de_pose(q),
                        q_actual=q, modelo=MODELO)
            self.assertTrue(r['alcanzable'], q)
            for a, b in zip(r['q'], q):
                self.assertAlmostEqual(a, b, delta=0.5, msg=q)

    def test_ejemplo_pliego_fuera_de_alcance(self):
        # O1=(-190,-54,-129); el punto esta a ~498 mm (> 220 mm de alcance).
        r = I.ikine(150.0, 100.0, 200.0, modelo=MODELO)
        self.assertFalse(r['alcanzable'])
        self.assertIn('alcance', r['motivo'])

    def test_lejos_inaccesible(self):
        r = I.ikine(2000.0, 0.0, 500.0, modelo=MODELO)
        self.assertFalse(r['alcanzable'])

    def test_sobre_eje_j1_inaccesible(self):
        o1 = MODELO['O1']
        r = I.ikine(o1[0], o1[1], o1[2] + 100.0, modelo=MODELO)
        self.assertFalse(r['alcanzable'])

    def test_limites_filtran(self):
        q = (0.0, 40.0, 0.0, 0.0)
        t = C.fkine(*q, modelo=MODELO)['tcp']
        g = gamma_de_pose(q)
        r = I.ikine(t[0], t[1], t[2], gamma=g, q_actual=q, modelo=MODELO)
        self.assertTrue(r['alcanzable'])
        # Limites imposibles: todo queda excluido.
        r2 = I.ikine(t[0], t[1], t[2], gamma=g, q_actual=q,
                     limites={'J1': (1000.0, 2000.0)}, modelo=MODELO)
        self.assertFalse(r2['alcanzable'])
        self.assertIn('limite', r2['motivo'])
        # Limites factibles: la solucion los respeta.
        r3 = I.ikine(t[0], t[1], t[2], gamma=g, q_actual=q,
                     limites={'J2': (-50.0, 50.0)}, modelo=MODELO)
        self.assertTrue(r3['alcanzable'])
        self.assertLessEqual(abs(r3['q'][1]), 50.0)

    def test_solucion_cercana_a_semilla(self):
        q = (0.0, 30.0, -60.0, 0.0)
        t = C.fkine(*q, modelo=MODELO)['tcp']
        g = gamma_de_pose(q)
        r = I.ikine(t[0], t[1], t[2], gamma=g, q_actual=(0, 0, 0, 0),
                    modelo=MODELO)
        self.assertTrue(r['alcanzable'])
        self.assertLess(r['error_fk_mm'], 0.5)


if __name__ == '__main__':
    unittest.main(verbosity=2)
