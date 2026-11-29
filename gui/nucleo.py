"""Nucleo sin Qt de la GUI: estado, escena 3D, protocolo y validador.

Todo testeable sin PySide6/matplotlib. La ventana (ventana.py) solo lo usa.
"""
import json
import math

try:
    from robot import cinematica as C
    from robot import cinematica_inversa as I
except ImportError:
    import cinematica as C
    import cinematica_inversa as I

TIPOS_VALIDOS = ('mover', 'home', 'pid', 'telemetria', 'ack', 'error')
TRAIL_MAX = 200


def _dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


class DatosEscena:
    """Segmentos, puntos y ejes listos para dibujar (marco del modelo, mm)."""

    def __init__(self, segmentos, puntos, ejes, tcp):
        self.segmentos = segmentos  # [(p0, p1, nombre)]
        self.puntos = puntos        # {'O1':..., 'TCP':...}
        self.ejes = ejes            # {'J1':{'punto':...,'dir':...},...}
        self.tcp = tcp

    @classmethod
    def desde_fk(cls, q=(0.0, 0.0, 0.0, 0.0), modelo=None):
        m = modelo or C.construir_modelo()
        r = C.fkine(*q, modelo=m)
        o = r['origenes']
        tcp = r['tcp']
        seg = [(m['O0'], o['O1'], 'base'),
               (o['O1'], o['O2'], 'hombro'),
               (o['O2'], o['O3'], 'codo'),
               (o['O3'], tcp, 'herramienta')]
        pts = {'O0': m['O0'], 'O1': o['O1'], 'O2': o['O2'], 'O3': o['O3'],
               'TCP': tcp}
        return cls(seg, pts, C.ejes_modelo(m), tcp)


class EstadoRobot:
    """q actual/objetivo + estela del TCP. Sin E/S: la fase 6 la conecta."""

    def __init__(self, modelo=None):
        self.modelo = modelo or C.construir_modelo()
        self.q_actual = (0.0, 0.0, 0.0, 0.0)
        self.q_objetivo = (0.0, 0.0, 0.0, 0.0)
        self.trail = [C.fkine(modelo=self.modelo)['tcp']]
        self.en_movimiento = False

    def actualizar(self, q):
        self.q_actual = tuple(q)
        self.q_objetivo = tuple(q)
        self.trail.append(C.fkine(*q, modelo=self.modelo)['tcp'])
        self.trail = self.trail[-TRAIL_MAX:]
        return self.escena()

    def escena(self):
        e = DatosEscena.desde_fk(self.q_actual, self.modelo)
        return {'segmentos': e.segmentos, 'puntos': e.puntos,
                'ejes': e.ejes, 'tcp': e.tcp, 'trail': list(self.trail)}

    def telemetria_simulada(self):
        r = C.fkine(*self.q_actual, modelo=self.modelo)
        return {'tipo': 'telemetria',
                'datos': {'q_real': list(self.q_actual),
                          'tcp': [round(v, 2) for v in r['tcp']],
                          'en_movimiento': self.en_movimiento}}


class Protocolo:
    """Lineas JSON terminadas en \\n. Valida tipo y datos."""

    @staticmethod
    def codificar(tipo, datos):
        if tipo not in TIPOS_VALIDOS:
            raise ValueError('tipo invalido: %r' % (tipo,))
        if not isinstance(datos, dict):
            raise ValueError('datos debe ser dict')
        return json.dumps({'tipo': tipo, 'datos': datos}) + '\n'

    @staticmethod
    def decodificar(linea):
        try:
            msg = json.loads(linea.strip())
        except ValueError:
            raise ValueError('linea no es JSON: %r' % (linea[:60],))
        if not isinstance(msg, dict):
            raise ValueError('mensaje debe ser objeto')
        if msg.get('tipo') not in TIPOS_VALIDOS:
            raise ValueError('tipo invalido: %r' % (msg.get('tipo'),))
        if not isinstance(msg.get('datos'), dict):
            raise ValueError('datos debe ser dict')
        return msg


class ValidadorTrayectoria:
    """Punto a punto: IK + interpolacion articular con verificacion FK."""

    def __init__(self, modelo=None):
        self.modelo = modelo or C.construir_modelo()

    def validar(self, x, y, z, gamma=-90.0, q_actual=(0, 0, 0, 0),
                limites=None, n=20):
        r = I.ikine(x, y, z, gamma=gamma, q_actual=q_actual,
                    limites=limites, modelo=self.modelo)
        if not r['alcanzable']:
            return {'ok': False, 'motivo': r['motivo'], 'puntos': []}
        q0 = tuple(q_actual)
        q1 = tuple(r['q'])
        puntos = []
        for i in range(n + 1):
            a = i / n
            qi = tuple(a0 + (a1 - a0) * a for a0, a1 in zip(q0, q1))
            if limites:
                for ji, qq in zip(('J1', 'J2', 'J3', 'J4'), qi):
                    if limites.get(ji) is not None:
                        lo, hi = limites[ji]
                        if qq < lo or qq > hi:
                            return {'ok': False,
                                    'motivo': 'limite %s en paso %d' % (ji, i),
                                    'puntos': []}
            puntos.append(qi)
        fin = C.fkine(*q1, modelo=self.modelo)['tcp']
        if _dist(fin, (x, y, z)) > 1.0:
            return {'ok': False, 'motivo': 'FK final no coincide', 'puntos': []}
        return {'ok': True, 'q': q1, 'rama': r['rama'], 'puntos': puntos,
                'tcp_final': fin}
