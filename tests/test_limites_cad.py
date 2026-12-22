"""Los limites del CAD deben coincidir en geometria.json y en las dos copias del URDF."""
import math
import os
import unittest
import xml.etree.ElementTree as ET

from robot import cinematica as C

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDFS = [os.path.join(RAIZ, 'urdf', 'brazo.urdf'),
         os.path.join(RAIZ, 'ros2', 'brazo', 'urdf', 'brazo.urdf')]
LIM = C.cargar_geometria()['limites_cad_deg']
EJES = ('J1', 'J2', 'J3', 'J4')


def joints(path):
    return {j.get('name'): j for j in ET.parse(path).getroot().findall('joint')}


def limites_deg(joint):
    lim = joint.find('limit')
    return [math.degrees(float(lim.get(k))) for k in ('lower', 'upper')]


class TestLimitesCad(unittest.TestCase):

    def test_json_valido(self):
        for eje in EJES:
            lo, hi = LIM[eje]
            self.assertLess(lo, 0.0)
            self.assertGreater(hi, 0.0)
            self.assertLessEqual(hi - lo, 180.0 + 1e-6)

    def test_urdf_coincide_con_json(self):
        for path in URDFS:
            js = joints(path)
            for eje in EJES:
                for a, b in zip(limites_deg(js[eje]), LIM[eje]):
                    self.assertAlmostEqual(a, b, delta=0.01)

    def test_engranajes_cubren_el_recorrido_de_la_muneca(self):
        for path in URDFS:
            js = joints(path)
            for nombre in ('gear_in', 'gear_idler'):
                mimic = js[nombre].find('mimic')
                self.assertEqual(mimic.get('joint'), 'J4')
                k = float(mimic.get('multiplier'))
                esperado = sorted(k * v for v in LIM['J4'])
                for a, b in zip(limites_deg(js[nombre]), esperado):
                    self.assertAlmostEqual(a, b, delta=0.01)

    def test_copias_del_urdf_iguales(self):
        a, b = (open(p, encoding='utf-8').read() for p in URDFS)
        self.assertEqual(a, b)


if __name__ == '__main__':
    unittest.main(verbosity=2)
