"""Simulador del firmware main.cpp (fase 6): habla el mismo protocolo serie.

Usa las clases del gemelo validado (tests.test_firmware) y una planta DC.
Sin dependencias fuera de la biblioteca estandar. Corre en un hilo.
"""
import json
import threading
import time

from tests.test_firmware import Pid, Sensor, Seguridad

# Mapa "verdadero" de cada canal: en hardware sale de la medicion manual.
MAPA_REAL = {j: {'adc_min': 200 + 10 * j, 'adc_max': 3895 - 10 * j,
                 'deg_min': -90.0, 'deg_max': 90.0} for j in range(4)}

TS = 0.01
PWM_MAX = 255.0


class SimFirmware(threading.Thread):
    def __init__(self, transporte, dt=0.01):
        super().__init__(daemon=True)
        self.t = transporte
        self.dt = dt
        self.pid = [Pid() for _ in range(4)]
        self.sen = [Sensor(valida=False) for _ in range(4)]
        self.seg = Seguridad()
        self.obj = [0.0] * 4
        self.ang = [0.0] * 4
        self.vel = [0.0] * 4
        self.pwm = [0.0] * 4
        self.cal = [None] * 4
        self.nvs = {}
        self.buf = b''
        self.ms = 0
        self.ult_tel = 0
        self.vivo = True
        self.silencio = False  # para probar perdida de conexion
        self.lock = threading.Lock()

    def adc_de(self, j):
        c = MAPA_REAL[j]
        f = (self.ang[j] - c['deg_min']) / (c['deg_max'] - c['deg_min'])
        a = int(c['adc_min'] + f * (c['adc_max'] - c['adc_min']))
        return max(0, min(4095, a))

    def _linea(self, s):
        if not self.silencio:
            self.t.escribir((s + '\n').encode('utf-8'))

    def _drenar(self):
        while True:
            if b'\n' in self.buf:
                linea, self.buf = self.buf.split(b'\n', 1)
                self._atiende(linea.decode('utf-8', 'replace'))
            else:
                break

    def _atiende(self, linea):
        try:
            m = json.loads(linea.strip())
            tipo, datos = m['tipo'], m['datos']
        except (ValueError, KeyError, TypeError):
            self._linea('{"tipo":"error","datos":{"codigo":1}}')
            return
        self.seg.cmd(self.ms)
        if tipo == 'ping':
            self._linea('{"tipo":"ack","datos":{"eco":"ping"}}')
        elif tipo == 'paro':
            self.seg.paro()
            self._linea('{"tipo":"ack","datos":{"eco":"paro"}}')
        elif tipo == 'rearmar':
            ok = all(c is not None for c in self.cal) or \
                self.seg.estado == 2
            if self.seg.rearmar(ok):
                for j in range(4):
                    self.sen[j].fallo = 0
                    self.sen[j].ult = -1
                self._linea('{"tipo":"ack","datos":{"eco":"rearmar"}}')
            else:
                self._linea('{"tipo":"error","datos":{"codigo":2}}')
        elif tipo == 'mover':
            q = datos.get('q', [])
            if len(q) != 4 or any(c is None for c in self.cal):
                self._linea('{"tipo":"error","datos":{"codigo":4}}')
                return
            self.obj = [float(v) for v in q]
            self._linea('{"tipo":"ack","datos":{"eco":"mover"}}')
        elif tipo == 'home':
            self.obj = [0.0] * 4
            self._linea('{"tipo":"ack","datos":{"eco":"home"}}')
        elif tipo == 'pid':
            j = datos.get('j', -1)
            if j not in range(4):
                self._linea('{"tipo":"error","datos":{"codigo":3}}')
                return
            self._linea('{"tipo":"ack","datos":{"eco":"pid"}}')
        elif tipo == 'calibrar':
            j = datos.get('j', -1)
            need = ('adc_min', 'adc_max', 'deg_min', 'deg_max')
            if j not in range(4) or not all(k in datos for k in need):
                self._linea('{"tipo":"error","datos":{"codigo":3}}')
                return
            self.cal[j] = {k: datos[k] for k in need}
            self.sen[j] = Sensor(valida=True)
            self._linea('{"tipo":"ack","datos":{"eco":"calibrar"}}')
        else:
            self._linea('{"tipo":"error","datos":{"codigo":5}}')

    def _telemetria(self):
        qr = self.ang + [0.0]
        pw = self.pwm + [0.0]
        self._linea('{"tipo":"telemetria","datos":{"q_real":[%s],'
                      '"pwm":[%s],"estado":%d,"codigo":%d}}' % (
                          ','.join('%.2f' % v for v in qr),
                          ','.join('%.0f' % v for v in pw),
                          self.seg.estado, self.seg.codigo))

    def run(self):
        t0 = time.monotonic()
        siguiente = t0
        while self.vivo:
            ahora = time.monotonic()
            self.ms = int((ahora - t0) * 1000.0)
            trozo = self.t.leer(256)
            if trozo:
                self.buf += trozo
                self._drenar()
            self.seg.latido(self.ms)
            hab = self.seg.hab()
            for j in range(4):
                adc = self.adc_de(j)
                f = self.sen[j].actualizar(adc, hab and self.pwm[j] != 0,
                                           self.ms)
                if not self.cal[j]:
                    f = 3
                if f == 3:
                    self.pwm[j] = 0.0  # sin calibrar: apagado sin latch
                    continue
                if f != 0:
                    self.seg.senalar(10 + j)
                    self.pwm[j] = 0.0
                    continue
                # error vs objetivo con la calibracion declarada (puede
                # diferir del mapa real: asi se prueba la calibracion)
                c = self.cal[j]
                g = c['deg_min'] + (adc - c['adc_min']) / (
                    c['adc_max'] - c['adc_min']) * (
                        c['deg_max'] - c['deg_min'])
                e = self.obj[j] - g
                if not hab:
                    self.pwm[j] = 0.0
                    continue
                u = self.pid[j].paso(e)
                self.pwm[j] = u
                if self.seg.bloqueo(abs(e), abs(u), self.ms):
                    self.seg.senalar(20 + j)
                    self.pwm[j] = 0.0
                    continue
                vt = u / PWM_MAX * 240.0
                self.vel[j] += (vt - self.vel[j]) * self.dt / 0.03
                self.ang[j] += self.vel[j] * self.dt
            if self.ms - self.ult_tel >= 100:
                self.ult_tel = self.ms
                self._telemetria()
            siguiente += self.dt
            resto = siguiente - time.monotonic()
            if resto > 0:
                time.sleep(resto)
            else:
                siguiente = time.monotonic()

    def detener(self):
        self.vivo = False
        self.join(timeout=2.0)
