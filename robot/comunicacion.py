"""Cliente PC del brazo (fase 6): protocolo JSON sobre transporte inyectable.

TransporteSerie usa pyserial (solo al instanciarse); en pruebas se usa el
loopback del simulador (firmware/sim). Sin dependencias obligatorias.
"""
import json
import time
from collections import deque
import threading

TIPOS = ('mover', 'home', 'pid', 'calibrar', 'paro', 'rearmar', 'ping',
         'telemetria', 'ack', 'error')


class Transporte:
    def escribir(self, datos: bytes):
        raise NotImplementedError

    def leer(self, n: int) -> bytes:
        raise NotImplementedError

    def cerrar(self):
        pass


class TransporteSerie(Transporte):
    def __init__(self, puerto, baudios=115200, timeout=0.05):
        try:
            import serial
        except ImportError:
            raise RuntimeError('pyserial no instalado: pip install pyserial')
        self.ser = serial.Serial(puerto, baudios, timeout=timeout)

    def escribir(self, datos: bytes):
        self.ser.write(datos)

    def leer(self, n: int) -> bytes:
        return self.ser.read(n)

    def cerrar(self):
        self.ser.close()


class ExtremoLoopback(Transporte):
    """Un extremo de un par loopback (el otro lo mueve el simulador)."""

    def __init__(self, entrada: deque, salida: deque, lock: threading.Lock):
        self.entrada = entrada
        self.salida = salida
        self.lock = lock
        self.cerrado = False

    def escribir(self, datos: bytes):
        with self.lock:
            self.salida.extend(datos)

    def leer(self, n: int) -> bytes:
        with self.lock:
            out = bytearray()
            while self.entrada and len(out) < n:
                out.append(self.entrada.popleft())
            return bytes(out)

    def cerrar(self):
        self.cerrado = True


def crear_loopback():
    lock = threading.Lock()
    a, b = deque(), deque()
    return ExtremoLoopback(a, b, lock), ExtremoLoopback(b, a, lock)


class ClienteBrazo:
    """Mismo protocolo que gui/nucleo.Protocolo + firmware/protocolo.h."""

    def __init__(self, transporte: Transporte, timeout=2.0):
        self.t = transporte
        self.timeout = timeout
        self.buf = b''
        self.ultima_rx = None

    def _enviar(self, tipo, datos):
        if tipo not in TIPOS or not isinstance(datos, dict):
            raise ValueError('comando invalido')
        self.t.escribir((json.dumps({'tipo': tipo, 'datos': datos}) + '\n')
                        .encode('utf-8'))

    def leer_mensaje(self, timeout=None):
        fin = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            if b'\n' in self.buf:
                linea, self.buf = self.buf.split(b'\n', 1)
                try:
                    msg = json.loads(linea.decode('utf-8', 'replace'))
                except ValueError:
                    continue  # linea corrupta: se descarta y se sigue
                if not isinstance(msg, dict):
                    continue
                if msg.get('tipo') not in TIPOS:
                    continue
                if not isinstance(msg.get('datos'), dict):
                    continue
                self.ultima_rx = time.monotonic()
                return msg
            if time.monotonic() >= fin:
                return None
            chunk = self.t.leer(16)
            if chunk:
                self.buf += chunk
            else:
                time.sleep(0.005)

    def transaccion(self, tipo, datos, timeout=None):
        self._enviar(tipo, datos)
        fin = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            m = self.leer_mensaje(timeout=max(0.0, fin - time.monotonic()))
            if m is None:
                return None
            if m['tipo'] in ('ack', 'error'):
                return m

    def ping(self):
        r = self.transaccion('ping', {})
        return r is not None and r['tipo'] == 'ack'

    def mover(self, q):
        return self.transaccion('mover', {'q': [float(v) for v in q]})

    def home(self):
        return self.transaccion('home', {})

    def set_pid(self, j, kp, ki, kd):
        return self.transaccion('pid', {'j': j, 'kp': kp, 'ki': ki, 'kd': kd})

    def calibrar(self, j, adc_min, adc_max, deg_min, deg_max):
        return self.transaccion('calibrar', {'j': j, 'adc_min': adc_min,
                                             'adc_max': adc_max,
                                             'deg_min': deg_min,
                                             'deg_max': deg_max})

    def paro(self):
        return self.transaccion('paro', {})

    def rearmar(self):
        return self.transaccion('rearmar', {})

    def telemetria(self, timeout=1.0):
        fin = time.monotonic() + timeout
        while True:
            m = self.leer_mensaje(timeout=max(0.0, fin - time.monotonic()))
            if m is None:
                return None
            if m['tipo'] == 'telemetria':
                return m

    def descartar_entrada(self):
        """Vacía la cola: la telemetría a 10 Hz se acumula si no se lee."""
        self.buf = b''
        while True:
            if not self.t.leer(256):
                break

    def perdida(self, umbral_s):
        if self.ultima_rx is None:
            return True
        return time.monotonic() - self.ultima_rx > umbral_s

    def cerrar(self):
        self.t.cerrar()
