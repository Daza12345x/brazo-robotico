"""Pruebas fase 6: cliente PC <-> simulador del firmware (round-trip real).

Sin hardware: el simulador ejecuta el mismo protocolo y lazo que main.cpp.
"""
import sys
import os
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'firmware', 'sim'))

from robot import comunicacion as K
from robot import cinematica as C
from gui.nucleo import ValidadorTrayectoria
import firmware_sim as SIM


def esperar_q(cli, objetivo, tol=3.0, max_s=12.0):
    cli.descartar_entrada()
    fin = time.monotonic() + max_s
    while time.monotonic() < fin:
        cli.ping()  # keep-alive: el firmware exige comando cada 1 s
        t = cli.telemetria(timeout=0.5)
        if t is None:
            continue
        q = t['datos']['q_real'][:4]
        if all(abs(a - b) < tol for a, b in zip(q, objetivo)):
            return t
        time.sleep(0.1)
    return None


class TestComms(unittest.TestCase):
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

    @classmethod
    def tearDownClass(cls):
        cls.sim.detener()
        cls.cli.cerrar()

    def test_ping(self):
        self.assertTrue(self.cli.ping())

    def test_arranque_sin_calibrar(self):
        pc, fw = K.crear_loopback()
        sim = SIM.SimFirmware(fw)
        sim.start()
        try:
            cli = K.ClienteBrazo(pc, timeout=3.0)
            r = cli.mover((10.0, 0, 0, 0))
            self.assertIsNotNone(r)
            self.assertEqual(r['tipo'], 'error')
            t = cli.telemetria(timeout=2.0)
            self.assertIsNotNone(t)
            self.assertEqual(t['datos']['estado'], 0)  # sin latch
            self.assertEqual(t['datos']['pwm'][:4], [0, 0, 0, 0])
        finally:
            sim.detener()
            pc.cerrar()

    def test_mover_y_converge(self):
        obj = (20.0, -15.0, 10.0, 30.0)
        r = self.cli.mover(obj)
        self.assertIsNotNone(r)
        self.assertEqual(r['tipo'], 'ack')
        t = esperar_q(self.cli, obj)
        self.assertIsNotNone(t, 'no converge')
        self.assertEqual(t['datos']['estado'], 0)

    def test_home(self):
        self.cli.mover((20.0, -15.0, 10.0, 30.0))
        r = self.cli.home()
        self.assertEqual(r['tipo'], 'ack')
        t = esperar_q(self.cli, (0, 0, 0, 0))
        self.assertIsNotNone(t)

    def test_paro_y_rearme(self):
        self.cli.mover((30.0, 0, 0, 0))
        time.sleep(0.3)
        r = self.cli.paro()
        self.assertEqual(r['tipo'], 'ack')
        t = self.cli.telemetria(timeout=2.0)
        self.assertEqual(t['datos']['estado'], 2)
        self.assertEqual(t['datos']['pwm'][:4], [0, 0, 0, 0])
        r = self.cli.rearmar()
        self.assertEqual(r['tipo'], 'ack')
        t = self.cli.telemetria(timeout=2.0)
        self.assertEqual(t['datos']['estado'], 0)

    def test_timeout_firmware_corta(self):
        self.cli.mover((40.0, 0, 0, 0))
        time.sleep(0.4)
        time.sleep(1.6)  # sin comandos: el firmware corta PWM
        self.cli.descartar_entrada()  # la cola trae telemetria vieja
        t = self.cli.telemetria(timeout=2.0)
        self.assertIsNotNone(t)
        self.assertEqual(t['datos']['pwm'][:4], [0, 0, 0, 0])
        self.assertTrue(self.cli.ping())  # se recupera con comando

    def test_perdida_lado_pc(self):
        self.assertTrue(self.cli.ping())
        self.assertFalse(self.cli.perdida(5.0))
        self.sim.silencio = True
        time.sleep(0.4)
        self.assertTrue(self.cli.perdida(0.2))
        self.sim.silencio = False
        self.assertTrue(self.cli.ping())
        self.assertFalse(self.cli.perdida(5.0))

    def test_linea_corrupta(self):
        self.pc.escribir(b'basura sin json\n')
        m = self.cli.leer_mensaje(timeout=2.0)
        self.assertIsNotNone(m)
        self.assertEqual(m['tipo'], 'error')

    def test_trayectoria_cartesiana(self):
        v = ValidadorTrayectoria()
        q0 = (10.0, -20.0, 15.0, 0.0)
        t = C.fkine(*q0)['tcp']
        from tests.test_ik import gamma_de_pose
        r = v.validar(t[0], t[1], t[2], gamma=gamma_de_pose(q0),
                      q_actual=(0, 0, 0, 0))
        self.assertTrue(r['ok'], r.get('motivo'))
        resp = self.cli.mover(r['q'])
        self.assertEqual(resp['tipo'], 'ack')
        tel = esperar_q(self.cli, r['q'], tol=1.0)
        self.assertIsNotNone(tel, 'no converge a 1 grado')
        fin = C.fkine(*tel['datos']['q_real'][:4])['tcp']
        import math
        # Precision honesta: zona muerta de 1 grado por eje, apilable en
        # ~8 mm de TCP. Afinar zona muerta/ganancias es trabajo de fase 8.
        self.assertLess(math.dist(fin, t), 8.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
