"""Fase 7: integracion GUI/nucleo + firmware (simulado).

Cadena completa: IK -> ValidadorTrayectoria -> ClienteBrazo -> sim ->
telemetria -> FK. Sin hardware: el simulador habla el protocolo real.
"""
import math
import sys
import os
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'firmware', 'sim'))

from robot import cinematica as C
from robot import comunicacion as K
from gui.nucleo import ValidadorTrayectoria, EstadoRobot
from tests.test_comms import esperar_q
from tests.test_ik import gamma_de_pose
import firmware_sim as SIM


class TestIntegracion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pc, cls.fw = K.crear_loopback()
        cls.sim = SIM.SimFirmware(cls.fw)
        cls.sim.start()
        cls.cli = K.ClienteBrazo(cls.pc, timeout=3.0)
        for j in range(4):
            c = SIM.MAPA_REAL[j]
            r = cls.cli.calibrar(j, c['adc_min'], c['adc_max'],
                                 c['deg_min'], c['deg_max'])
            assert r is not None and r['tipo'] == 'ack', r
        cls.val = ValidadorTrayectoria()

    @classmethod
    def tearDownClass(cls):
        cls.sim.detener()
        cls.cli.cerrar()

    def ir_a(self, xyz, gamma):
        r = self.val.validar(*xyz, gamma=gamma, q_actual=(0, 0, 0, 0))
        self.assertTrue(r['ok'], r.get('motivo'))
        resp = self.cli.mover(r['q'])
        self.assertEqual(resp['tipo'], 'ack')
        tel = esperar_q(self.cli, r['q'], tol=1.0, max_s=12.0)
        self.assertIsNotNone(tel, 'no converge a %s' % (xyz,))
        fin = C.fkine(*tel['datos']['q_real'][:4])['tcp']
        self.assertLess(math.dist(fin, xyz), 8.0)
        return r

    def test_secuencia_poses(self):
        q0 = (10.0, -20.0, 15.0, 0.0)
        t0 = C.fkine(*q0)['tcp']
        self.ir_a(t0, gamma_de_pose(q0))
        self.ir_a((-260.0, -65.0, -40.0), -60.0)  # demo con numeros redondos
        r = self.cli.home()
        self.assertEqual(r['tipo'], 'ack')
        tel = esperar_q(self.cli, (0, 0, 0, 0), tol=1.0, max_s=12.0)
        self.assertIsNotNone(tel)

    def test_j5_rechazado(self):
        r = self.cli.calibrar(4, 200, 3895, -90.0, 90.0)
        self.assertIsNotNone(r)
        self.assertEqual(r['tipo'], 'error')

    def test_pid_remoto(self):
        r = self.cli.set_pid(0, 4.0, 1.0, 0.05)
        self.assertEqual(r['tipo'], 'ack')
        r = self.cli.set_pid(9, 1.0, 0.0, 0.0)
        self.assertEqual(r['tipo'], 'error')

    def test_precision_repetibilidad(self):
        # Fase 8 en simulador: mismo objetivo 3 veces, dispersion del TCP.
        puntos = []
        for _ in range(3):
            r = self.val.validar(-260.0, -65.0, -40.0, gamma=-60.0,
                                 q_actual=(0, 0, 0, 0))
            self.assertTrue(r['ok'])
            self.cli.mover(r['q'])
            tel = esperar_q(self.cli, r['q'], tol=1.0, max_s=12.0)
            self.assertIsNotNone(tel)
            puntos.append(C.fkine(*tel['datos']['q_real'][:4])['tcp'])
        for a in puntos[1:]:
            self.assertLess(math.dist(a, puntos[0]), 4.0)

    def test_estado_gui_sigue_telemetria(self):
        self.ir_a((-260.0, -65.0, -40.0), -60.0)
        t = self.cli.telemetria(timeout=2.0)
        self.assertIsNotNone(t)
        st = EstadoRobot()
        st.actualizar(t['datos']['q_real'][:4])
        self.assertLess(
            math.dist(st.escena()['tcp'], C.fkine(
                *t['datos']['q_real'][:4])['tcp']), 1e-9)


if __name__ == '__main__':
    unittest.main(verbosity=2)
