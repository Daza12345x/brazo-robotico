"""Gemelo conductual del nucleo C++ del firmware (fase 5).

Replica linea por linea la matematica de firmware/src/nucleo/*.cpp
(PID+antiwindup, calibracion, seguridad, protocolo con el mismo scanning
manual, mismos umbrales). Valida el DISENO: el .cpp para ESP32 se compila
con PlatformIO en un PC con toolchain (ver firmware/README.md).
La prueba cruzada con gui.nucleo.Protocolo SI ejecuta codigo real de ambas
orillas del cable (formatos snprintf del C++).
"""
import math
import sys
import os
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from gui import nucleo as G

# --- constantes identicas a config.h / nucleo ---
TS = 0.01
PWM_MAX = 255.0
ZONA_MUERTA = 1.0
I_MAX = 120.0
KP, KI, KD = 3.0, 0.8, 0.02
STALL_ERR, STALL_MS = 15.0, 500
TIMEOUT_MS = 1000
ADC_MARGEN = 150
QUIETO_MS = 2000
ADC_MIN, ADC_MAX = 200, 3895
DEG_MIN, DEG_MAX = -90.0, 90.0


class Pid:
    def __init__(self):
        self.i = 0.0
        self.prev = 0.0
        self.primero = True
        self.sat = False

    def paso(self, e):
        if abs(e) < ZONA_MUERTA:
            self.prev, self.primero, self.sat = e, False, False
            return 0.0
        p = KP * e
        d = 0.0 if self.primero else KD * (e - self.prev) / TS
        i_cand = self.i + e * TS
        u_ab = p + KI * i_cand + d
        if not ((u_ab > PWM_MAX and e > 0) or (u_ab < -PWM_MAX and e < 0)):
            self.i = max(-I_MAX, min(I_MAX, i_cand))
        u = p + KI * self.i + d
        self.sat = False
        if u > PWM_MAX:
            u, self.sat = PWM_MAX, True
        elif u < -PWM_MAX:
            u, self.sat = -PWM_MAX, True
        self.prev, self.primero = e, False
        return u


class Sensor:
    def __init__(self, valida=True):
        self.valida = valida
        self.grados = 0.0
        self.fallo = 0
        self.ult = -1
        self.cambio = 0

    def actualizar(self, adc, motor, ms):
        if not self.valida:
            self.fallo = 3
            return 3
        if not (0 <= adc <= 4095) or adc < ADC_MIN - ADC_MARGEN or \
                adc > ADC_MAX + ADC_MARGEN:
            self.fallo = 1
            return 1
        if self.ult < 0:
            self.ult, self.cambio = adc, ms
        elif abs(adc - self.ult) > 1:
            self.ult, self.cambio = adc, ms
        elif motor and ms - self.cambio > QUIETO_MS:
            self.fallo = 2
            return 2
        f = (adc - ADC_MIN) / (ADC_MAX - ADC_MIN)
        self.grados = DEG_MIN + f * (DEG_MAX - DEG_MIN)
        self.fallo = 0
        return 0


class Seguridad:
    NORMAL, FALLO, PARO = 0, 1, 2

    def __init__(self):
        self.estado, self.codigo = 0, 0
        self.ult_cmd, self.hay, self.to = 0, False, False
        self.st_arm, self.st_ini = False, 0

    def senalar(self, cod):
        if self.estado == 0:
            self.estado, self.codigo = 1, cod

    def paro(self):
        self.estado, self.codigo = 2, 90

    def rearmar(self, ok):
        if self.estado == 0:
            return True
        if not ok:
            return False
        self.estado, self.codigo, self.st_arm, self.to = 0, 0, False, False
        return True

    def cmd(self, ms):
        self.ult_cmd, self.hay, self.to = ms, True, False

    def latido(self, ms):
        if self.hay and ms - self.ult_cmd > TIMEOUT_MS:
            self.to = True

    def hab(self):
        return self.estado == 0 and not self.to

    def bloqueo(self, eabs, pabs, ms):
        if eabs > STALL_ERR and pabs >= PWM_MAX - 1.0:
            if not self.st_arm:
                self.st_arm, self.st_ini = True, ms
            elif ms - self.st_ini > STALL_MS:
                return True
        else:
            self.st_arm = False
        return False


# --- protocolo con el mismo scanning manual del C++ ---
def _vstr(o, k):
    k = '"%s"' % k
    p = o.find(k)
    if p < 0:
        return None
    p = o.find(':', p + len(k))
    a = o.find('"', p + 1)
    b = o.find('"', a + 1)
    return o[a + 1:b] if 0 <= a < b else None


def _vobj(o, k):
    k = '"%s"' % k
    p = o.find(k)
    if p < 0:
        return None
    p = o.find(':', p + len(k))
    a = o.find('{', p + 1)
    if a < 0:
        return None
    niv = 0
    for i in range(a, len(o)):
        niv += o[i] == '{'
        niv -= o[i] == '}'
        if niv == 0:
            return o[a:i + 1]
    return None


def decodificar(linea):
    s = linea.strip()
    if len(s) < 2 or s[0] != '{' or s[-1] != '}':
        return None
    t = _vstr(s, 'tipo')
    d = _vobj(s, 'datos')
    if t not in ('mover', 'home', 'pid', 'calibrar', 'paro', 'rearmar',
                 'ping', 'telemetria', 'ack', 'error') or d is None:
        return None
    return (t, d)


def construir_mover(q):
    # identico al snprintf del C++ (2 decimales, sin espacios)
    return '{"tipo":"mover","datos":{"q":[%.2f,%.2f,%.2f,%.2f]}}' % tuple(q)


def extraer_q(datos):
    p = datos.find('"q"')
    p = datos.find('[', p)
    nums = datos[p + 1:datos.find(']', p)].split(',')
    return [float(x) for x in nums[:4]]


class Planta:
    def __init__(self):
        self.ang, self.vel, self.bloq = 0.0, 0.0, False

    def paso(self, pwm, dt=TS):
        vt = pwm / 255.0 * 240.0
        self.vel += (vt - self.vel) * dt / 0.03
        if not self.bloq:
            self.ang += self.vel * dt


def adc_de(ang, tick):
    f = (ang - DEG_MIN) / (DEG_MAX - DEG_MIN)
    a = int(ADC_MIN + f * (ADC_MAX - ADC_MIN)) + (tick[0] % 7) - 3
    tick[0] += 1
    return max(0, min(4095, a))


class TestFirmware(unittest.TestCase):
    def test_converge(self):
        pid, pl, sen, tick = Pid(), Planta(), Sensor(), [0]
        sp = 60.0
        for ms in range(0, 3000, 10):
            sen.actualizar(adc_de(pl.ang, tick), True, ms)
            u = pid.paso(sp - sen.grados)
            pl.paso(u)
        self.assertEqual(sen.fallo, 0)
        self.assertLess(abs(pl.ang - 60.0), 1.0)

    def test_antiwindup(self):
        pid = Pid()
        for _ in range(500):
            pid.paso(150.0)
        self.assertLessEqual(abs(pid.i), I_MAX + 1e-9)
        self.assertTrue(pid.sat)
        self.assertLess(abs(pid.paso(0.5)), 255.0)

    def test_zona_muerta(self):
        pid = Pid()
        self.assertEqual(pid.paso(0.5), 0.0)
        self.assertEqual(pid.paso(-0.9), 0.0)
        self.assertNotEqual(pid.paso(5.0), 0.0)

    def test_calib(self):
        s = Sensor()
        self.assertEqual(s.actualizar(200, False, 0), 0)
        self.assertAlmostEqual(s.grados, -90.0, delta=0.1)
        self.assertEqual(s.actualizar(3895, False, 10), 0)
        self.assertAlmostEqual(s.grados, 90.0, delta=0.1)
        self.assertEqual(s.actualizar(5000, False, 20), 1)
        self.assertEqual(s.actualizar(0, False, 30), 1)

    def test_sensor_bloqueado(self):
        s = Sensor()
        f = 0
        for ms in range(0, 2501, 10):
            f = s.actualizar(2000, True, ms)
        self.assertEqual(f, 2)

    def test_paro_latch(self):
        s = Seguridad()
        self.assertTrue(s.hab())
        s.paro()
        self.assertFalse(s.hab())
        self.assertFalse(s.rearmar(False))
        self.assertTrue(s.rearmar(True))
        self.assertTrue(s.hab())

    def test_timeout(self):
        s = Seguridad()
        s.cmd(0)
        s.latido(500)
        self.assertTrue(s.hab())
        s.latido(1500)
        self.assertFalse(s.hab())
        self.assertEqual(s.estado, 0)
        s.cmd(1600)
        self.assertTrue(s.hab())

    def test_bloqueo_motor(self):
        s, pid, pl, tick = Seguridad(), Pid(), Planta(), [0]
        pl.bloq = True  # eje atascado; escalon grande = saturacion inmediata
        cod = 0
        for ms in range(0, 1201, 10):
            g = (adc_de(pl.ang, tick) - ADC_MIN) / (ADC_MAX - ADC_MIN) * 180 - 90
            u = pid.paso(150.0 - g)
            pl.paso(u)
            if s.bloqueo(abs(150.0 - g), abs(u), ms):
                s.senalar(21)
                cod = s.codigo
                break
        self.assertEqual(cod, 21)
        self.assertFalse(s.hab())

    def test_protocolo_twin(self):
        m = decodificar(construir_mover([10.0, -20.0, 30.0, -5.0]) + '\n')
        self.assertEqual(m[0], 'mover')
        q = extraer_q(m[1])
        self.assertAlmostEqual(q[2], 30.0)
        self.assertIsNone(decodificar('{roto'))
        self.assertIsNone(decodificar('{"tipo":"nave","datos":{}}'))

    def test_protocolo_cruzado_gui(self):
        # Ida: formato exacto del snprintf C++ -> decodificador real de la GUI.
        linea = construir_mover([10.0, -20.0, 30.0, -5.0]) + '\n'
        msg = G.Protocolo.decodificar(linea)
        self.assertEqual(msg['datos']['q'], [10.0, -20.0, 30.0, -5.0])
        # Vuelta: linea real de la GUI -> parser gemelo del C++.
        linea2 = G.Protocolo.codificar('mover', {'q': [1.5, 2.5, 3.5, 4.5]})
        m = decodificar(linea2)
        self.assertEqual(m[0], 'mover')
        self.assertAlmostEqual(extraer_q(m[1])[3], 4.5)


if __name__ == '__main__':
    unittest.main(verbosity=2)
