"""Pruebas de cinematica directa contra geometria.json (fase 2).

Se ejecutan con: python -m unittest discover -s tests -v
desde la raiz del proyecto (requiere Python 3.8+; solo biblioteca estandar).
"""
import math
import sys
import os
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot import cinematica as C

MODELO = C.construir_modelo()
TCP = MODELO['TCP']
A = MODELO['A']
O1_REF = MODELO['O1']
J1_P = (-190.12, -54.5, 0.0)  # un punto del eje J1 (vertical)

POSES = [(0.0, 0.0, 0.0, 0.0),
         (10.0, -20.0, 15.0, 0.0),
         (-30.0, 25.0, -10.0, 45.0),
         (0.0, 0.0, 0.0, 90.0),
         (45.0, 10.0, -30.0, -60.0)]


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


class TestFK(unittest.TestCase):
    def test_q0_es_tcp(self):
        r = C.fkine(modelo=MODELO)
        self.assertLess(dist(r['tcp'], TCP), 0.5)

    def test_origenes_q0(self):
        r = C.fkine(modelo=MODELO)
        for k in ('O1', 'O2', 'O3'):
            self.assertLess(dist(r['origenes'][k], MODELO[k]), 0.5)

    def test_longitudes_invariantres(self):
        for q in POSES:
            o = C.fkine(*q, modelo=MODELO)['origenes']
            self.assertAlmostEqual(dist(o['O2'], o['O1']), 90.5, delta=0.3)
            self.assertAlmostEqual(dist(o['O3'], o['O2']), 90.51, delta=0.3)

    def test_brazo_plano(self):
        """Con q1 fijo, (TCP-O1).A es constante: movimiento en plano."""
        ref = None
        for q in [p for p in POSES if p[0] == 0.0]:
            t = C.fkine(*q, modelo=MODELO)['tcp']
            v = dot(sub(t, O1_REF), A)
            if ref is None:
                ref = v
            self.assertAlmostEqual(v, ref, delta=0.3)

    def test_j1_circulo(self):
        """Solo q1: misma altura y misma distancia al eje J1."""
        vals = []
        for q1 in (0.0, 30.0, -60.0, 120.0):
            t = C.fkine(q1, 0, 0, 0, modelo=MODELO)['tcp']
            w = sub(t, J1_P)
            vals.append((t[2], math.sqrt(w[0] ** 2 + w[1] ** 2)))
        for z, r in vals[1:]:
            self.assertAlmostEqual(z, vals[0][0], delta=0.3)
            self.assertAlmostEqual(r, vals[0][1], delta=0.3)

    def test_q4_sobre_eje_muneca(self):
        """q4 gira la herramienta sobre el eje J4 ACTUAL: radio 39.41 mm."""
        for q in POSES:
            r = C.fkine(*q, modelo=MODELO)
            t = r['tcp']
            p, d = r['eje_J4']['punto'], r['eje_J4']['dir']
            w = sub(t, p)
            axial = dot(w, d)
            radial = math.sqrt(max(dot(w, w) - axial ** 2, 0.0))
            self.assertAlmostEqual(radial, 39.41, delta=0.3)

    def test_herramienta_ortonormal(self):
        # Delta 1e-4: el JSON trae origenes/ejes redondeados a 0.01 mm.
        T = MODELO['T_tool']
        cols = [[T[r][c] for r in range(3)] for c in range(3)]
        for i in range(3):
            self.assertAlmostEqual(math.sqrt(dot(cols[i], cols[i])), 1.0,
                                   delta=1e-4)
            for j in range(i + 1, 3):
                self.assertAlmostEqual(dot(cols[i], cols[j]), 0.0, delta=1e-4)

    def test_limites_siguen_null(self):
        lim = MODELO['geo']['limites_articulares_deg']
        for k in ('J1', 'J2', 'J3', 'J4', 'J5'):
            self.assertIsNone(lim[k])


if __name__ == '__main__':
    unittest.main(verbosity=2)
