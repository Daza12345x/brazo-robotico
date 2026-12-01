"""Interfaz web del brazo: firmware unificado pid_all (J1+J2+J3 en un ESP32).

Uso:  python3 -m brazo_bridge.webui --port 8090
Abrir en el PC: http://localhost:8090
"""
import argparse
import glob
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import sys
import os
_SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_SW, '/tmp'):
    if _p not in sys.path:
        sys.path.append(_p)

from brazo_bridge.joint_bridge import Bus, Joint
from brazo_bridge.proto import q_to_pct
from ik_brazo import L1, L2, L3, L4, Q4_FIXED
from brazo_bridge.limits import check_xyz

import logging
logging.basicConfig(level=logging.WARNING)

# Unica placa: los 3 ejes viven en el mismo puerto (firmware pid_all).
# q_at_* SUPUESTOS 1:1 (4096 cuentas = 360 grados).
JOINTS = {
    'J1': {'jid': 1, 'pot': 36, 'raw0': 4094, 'raw100': 328,
           'q0': -2.889, 'q1': 2.889, 'supuesto': True},
    'J2': {'jid': 2, 'pot': 39, 'raw0': 100, 'raw100': 2500,
           'q0': -1.841, 'q1': 1.841, 'supuesto': True},
    'J3': {'jid': 3, 'pot': 34, 'raw0': 50, 'raw100': 2000,
           'q0': -1.492, 'q1': 1.492, 'supuesto': True},
}


def chain(q1, q2, q3, q4=Q4_FIXED):
    """Puntos base-hombro-codo-muneca-tcp en metros (marco mundo)."""
    c1, s1 = math.cos(q1), math.sin(q1)
    ex = L2 * math.cos(q2)
    ez = L2 * math.sin(q2)
    q23 = q2 + q3
    wx = ex + L3 * math.cos(q23)
    wz = ez + L3 * math.sin(q23)
    q234 = q23 + q4
    tx = wx + L4 * math.cos(q234)
    tz = wz + L4 * math.sin(q234)
    return {'base': (0.0, 0.0, 0.0),
            'shoulder': (0.0, 0.0, L1),
            'elbow': (c1 * ex, s1 * ex, L1 + ez),
            'wrist': (c1 * wx, s1 * wx, L1 + wz),
            'tcp': (c1 * tx, s1 * tx, L1 + tz)}


class State:
    def __init__(self):
        self.log = logging.getLogger('webui')
        self.bus = None
        self.joints = {}
        self.target = None
        self.msg = 'buscando placa pid_all...'
        self.frozen = False
        self.lock = threading.Lock()
        self.last_q = {}
        threading.Thread(target=self._loop, daemon=True).start()

    def _probe(self):
        if self.bus is not None and self.bus.ser is not None:
            return
        cands = sorted(set(glob.glob('/dev/serial/by-id/*') + glob.glob('/dev/ttyUSB*')))
        for port in cands:
            bus = Bus(port, 115200, self.log)
            if not bus._open():
                continue
            t0 = time.time()
            buf = b''
            found = False
            bus.ser.write(b'H\n')
            while time.time() - t0 < 6.0:
                n = bus.ser.in_waiting
                if n:
                    buf += bus.ser.read(n)
                else:
                    time.sleep(0.2)
                if (b'J1/J2/J3:' in buf or b'PID manual J1+J2+J3' in buf
                        or (b'J1 sp=' in buf and b'J2 sp=' in buf)):
                    found = True
                    break
            if found:
                with self.lock:
                    self.bus = bus
                    self.joints = {}
                    for name, c in JOINTS.items():
                        self.joints[name] = Joint(
                            name, c['jid'], raw0=c['raw0'], raw100=c['raw100'],
                            q0=c['q0'], q1=c['q1'], bus=bus, logger=self.log,
                            supuesto=c['supuesto'])
                    self.msg = 'placa pid_all en %s (J1+J2+J3)' % port
                return
            try:
                bus.ser.close()
            except Exception:
                pass
        with self.lock:
            self.bus = None
            self.joints = {}
            self.msg = 'buscando placa pid_all...'

    def _loop(self):
        while True:
            with self.lock:
                joints = dict(self.joints)
            if not joints:
                self._probe()
            for j in joints.values():
                j.poll()
            time.sleep(0.2)

    def snapshot(self):
        with self.lock:
            joints = dict(self.joints)
            tgt, msg, frozen = self.target, self.msg, self.frozen
        out = {'joints': {}, 'tcp': None, 'segments': None, 'fresh': {},
               'target': tgt, 'msg': msg, 'frozen': frozen}
        qs = {}
        for n in ('J1', 'J2', 'J3'):
            j = joints.get(n)
            q = float('nan')
            pct = raw = sp = None
            on = j is not None
            lo = hi = None
            if j is not None:
                c = JOINTS[n]
                lo, hi = round(math.degrees(c['q0']), 1), round(math.degrees(c['q1']), 1)
                if j.last_pct is not None:
                    pct = round(j.last_pct, 2)
                    q = c['q0'] + (j.last_pct / 100.0) * (c['q1'] - c['q0'])
                raw = j.last_raw
            qs[n] = q
            out['joints'][n] = {
                'q_deg': None if q != q else round(math.degrees(q), 2),
                'pct': pct, 'raw': raw, 'sp': None,
                'online': on, 'supuesto': True,
                'span_deg': [lo, hi] if lo is not None else None,
                'eje': ('pot %d' % JOINTS[n]['pot']) if on else None,
            }
            if q == q:
                with self.lock:
                    self.last_q[n] = q
                out['fresh'][n] = True
            else:
                out['fresh'][n] = False
        qq = [self.last_q.get(n, 0.0) for n in ('J1', 'J2', 'J3')]
        try:
            segs = chain(*qq)
            out['segments'] = segs
            if all(v == v for v in qs.values()):
                out['tcp'] = list(segs['tcp'])
        except Exception:
            pass
        out['joints']['J4'] = {'q_deg': 0.0, 'online': True, 'supuesto': False, 'fijo': True}
        return out

    def _send(self, q):
        # q: dict articulacion -> radianes
        pcts = {}
        for n, v in q.items():
            j = self.joints.get(n)
            if j is None:
                return False, '%s sin placa conectada' % n
            c = JOINTS[n]
            try:
                pcts[n] = q_to_pct(v, c['q0'], c['q1'])
            except ValueError as e:
                return False, str(e)
        return self._send_pct(pcts)

    def _send_pct(self, d):
        # d: dict articulacion -> SP 0-100 directo
        for n, pct in d.items():
            j = self.joints.get(n)
            if j is None:
                return False, '%s sin placa conectada' % n
            c = JOINTS[n]
            try:
                pct = max(0.0, min(100.0, float(pct)))
            except (TypeError, ValueError):
                return False, '%s SP invalido' % n
            if j.last_raw is None:
                return False, '%s sin lectura del pote' % n
            lo, hi = (c['raw0'], c['raw100']) if c['raw0'] <= c['raw100'] else (c['raw100'], c['raw0'])
            if not (lo - 100 <= j.last_raw <= hi + 100):
                return False, '%s fuera de zona (raw=%d): revisa el pote' % (n, j.last_raw)
            with self.lock:
                ok_bus = self.bus is not None
            if not ok_bus or not self._bus_send(j.jid, pct):
                return False, '%s sin conexion serie' % n
        with self.lock:
            self.msg = 'moviendo %s' % ', '.join('%s->%.0f%%' % kv for kv in d.items())
        return True, ''

    def _bus_send(self, jid, pct):
        bus = self.bus
        if bus is None:
            return False
        outs = bus.cmd('J%d %.1f' % (jid, pct))
        return bool(outs)

    def go_xyz(self, x, y, z):
        if self.frozen:
            return {'error': 'congelado (estop activo)'}
        with self.lock:
            live = set(self.joints)
        if live != {'J1', 'J2', 'J3'}:
            return {'error': 'faltan ejes: %s' % sorted({'J1', 'J2', 'J3'} - live)}
        seed = [self._qof(n) for n in ('J1', 'J2', 'J3')]
        seed = None if any(v != v for v in seed) else seed
        try:
            q = check_xyz(x / 1000.0, y / 1000.0, z / 1000.0, seed=seed)
        except ValueError as e:
            return {'error': str(e)}
        ok, why = self._send(dict(zip(('J1', 'J2', 'J3'), q)))
        if not ok:
            return {'error': why}
        with self.lock:
            self.target = [x, y, z]
            self.msg = 'moviendo a XYZ(%g, %g, %g) mm' % (x, y, z)
        return {'ok': True, 'q_deg': [round(math.degrees(v), 2) for v in q]}

    def _qof(self, n):
        j = self.joints.get(n)
        if j is None or j.last_pct is None:
            return float('nan')
        c = JOINTS[n]
        return c['q0'] + (j.last_pct / 100.0) * (c['q1'] - c['q0'])

    def go_joints(self, d):
        if self.frozen:
            return {'error': 'congelado (estop activo)'}
        q = {}
        for n in ('J1', 'J2', 'J3'):
            if n not in d:
                continue
            j = self.joints.get(n)
            if j is None:
                return {'error': '%s sin placa conectada' % n}
            c = JOINTS[n]
            v = math.radians(d[n])
            a, b = (c['q0'], c['q1']) if c['q0'] <= c['q1'] else (c['q1'], c['q0'])
            if not (a - 1e-9 <= v <= b + 1e-9):
                return {'error': '%s fuera de limites' % n}
            q[n] = v
        if not q:
            return {'error': 'nada que mover'}
        ok, why = self._send(q)
        if not ok:
            return {'error': why}
        with self.lock:
            self.target = None
            self.msg = 'moviendo articulaciones'
        return {'ok': True}

    def go_pct(self, d):
        if self.frozen:
            return {'error': 'congelado (estop activo)'}
        dd = {}
        for n in ('J1', 'J2', 'J3'):
            if n not in d:
                continue
            if n not in self.joints:
                return {'error': '%s sin placa conectada' % n}
            dd[n] = d[n]
        if not dd:
            return {'error': 'nada que mover'}
        ok, why = self._send_pct(dd)
        if not ok:
            return {'error': why}
        with self.lock:
            self.target = None
        return {'ok': True}


STATE = None
HERE = os.path.dirname(os.path.abspath(__file__))


class Handler(BaseHTTPRequestHandler):
    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == '/':
            self.path = '/index.html'
            with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                body = f.read()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/api/state':
            self._json(STATE.snapshot())
        else:
            self._json({'error': 'ruta?'}, 404)

    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0))
        try:
            data = json.loads(self.rfile.read(n) or b'{}')
        except Exception:
            data = {}
        if self.path == '/api/xyz':
            self._json(STATE.go_xyz(data.get('x'), data.get('y'), data.get('z')))
        elif self.path == '/api/joints':
            self._json(STATE.go_joints(data))
        elif self.path == '/api/pct':
            self._json(STATE.go_pct(data))
        elif self.path == '/api/estop':
            with STATE.lock:
                STATE.frozen = bool(data.get('on', True))
                STATE.msg = 'CONGELADO (estop)' if STATE.frozen else 'listo'
            self._json({'ok': True, 'frozen': STATE.frozen})
        else:
            self._json({'error': 'ruta?'}, 404)

    def log_message(self, *a):
        pass


def main():
    global STATE
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8090)
    a = ap.parse_args()
    STATE = State()
    srv = ThreadingHTTPServer(('127.0.0.1', a.port), Handler)
    print('interfaz en http://localhost:%d' % a.port, flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
