"""Cinematica directa (FK) del brazo. Craig clasico + herramienta.

Reconstruye el marco herramienta desde los ejes (no copia la matriz R
redondeada del JSON): xT = eje J4, zT = radial muneca->TCP, yT = zT x xT.
"""
import json
import math
import os

_GEOMETRIA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          'config', 'geometria.json')


def _vs(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _va(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _vm(s, a):
    return (s * a[0], s * a[1], s * a[2])


def _vd(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _vx(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _vn(a):
    n = math.sqrt(_vd(a, a))
    if n <= 0:
        raise ValueError('vector nulo')
    return (a[0] / n, a[1] / n, a[2] / n)


def _mm(M, N):
    return [[sum(M[i][k] * N[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def dh_craig(a, alfa_deg, d, theta_deg):
    """Matriz Craig: Rz(th)*Tz(d)*Tx(a)*Rx(alfa)."""
    ar = math.radians(alfa_deg)
    tr = math.radians(theta_deg)
    ca, sa = math.cos(ar), math.sin(ar)
    ct, st = math.cos(tr), math.sin(tr)
    return [[ct, -st * ca, st * sa, ct * a],
            [st, ct * ca, -ct * sa, st * a],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def rot_z(q_deg):
    c = math.cos(math.radians(q_deg))
    s = math.sin(math.radians(q_deg))
    return [[c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]]


def cargar_geometria(path=_GEOMETRIA):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def construir_modelo(geo=None):
    """Arma marcos, DH y herramienta desde el JSON. Devuelve dict modelo."""
    geo = geo or cargar_geometria()
    z0 = tuple(geo['base_frame']['z0'])
    x0 = _vn(tuple(geo['base_frame']['x0']))
    y0 = _vn(_vx(z0, x0))
    # Eje de cabeceo A: horizontal y perpendicular a x0.
    A = _vn(_vx(x0, z0))
    O0 = tuple(geo['origenes_marcos_mm']['O0_base'])
    O1 = tuple(geo['origenes_marcos_mm']['O1_en_J1'])
    O2 = tuple(geo['origenes_marcos_mm']['O2_en_J2'])
    O3 = tuple(geo['origenes_marcos_mm']['O3_en_J3'])
    dh = geo['tabla_DH_Craig']
    filas = [('J1', dh['J1']), ('J2', dh['J2']), ('J3', dh['J3'])]
    TCP = tuple(geo['tcp']['tcp_mm'])
    # Marco herramienta reconstruido desde los ejes.
    xT = _vn(A)
    zT = _vn(_vs(TCP, O3))
    yT = _vn(_vx(zT, xT))
    # Re-ortogonalizar xT frente a zT por el redondeo del JSON.
    xT = _vn(_vs(xT, _vm(_vd(xT, zT), zT)))
    x3 = _vn(_vs(O3, O2))
    y3 = _vn(_vx(A, x3))
    t = tuple(_vd(_vs(TCP, O3), e) for e in (x3, y3, A))
    R = [[_vd(xT, x3), _vd(yT, x3), _vd(zT, x3)],
         [_vd(xT, y3), _vd(yT, y3), _vd(zT, y3)],
         [_vd(xT, A), _vd(yT, A), _vd(zT, A)]]
    T_tool = [list(R[0]) + [t[0]],
              list(R[1]) + [t[1]],
              list(R[2]) + [t[2]],
              [0.0, 0.0, 0.0, 1.0]]
    return {'z0': z0, 'x0': x0, 'y0': y0, 'A': A,
            'O0': O0, 'O1': O1, 'O2': O2, 'O3': O3,
            'filas': [(n, (f['a_mm'], f['alpha_deg'], f['d_mm'],
                           f['theta0_deg'])) for n, f in filas],
            'TCP': TCP, 'xT': xT, 'yT': yT, 'zT': zT,
            'T_tool': T_tool, 'geo': geo}


def _a_modelo(p0, m):
    """Punto de marco {0} a marco del modelo."""
    x0, y0, z0, O0 = m['x0'], m['y0'], m['z0'], m['O0']
    return _va(O0, _va(_vm(p0[0], x0), _va(_vm(p0[1], y0), _vm(p0[2], z0))))


def fkine(q1=0.0, q2=0.0, q3=0.0, q4=0.0, modelo=None):
    """FK: q en grados relativos a la pose CAD. TCP en marco del modelo (mm).

    q4 gira la herramienta sobre el eje J4 (0 = pose CAD).
    """
    m = modelo or construir_modelo()
    Ts = []
    T = [[1.0, 0.0, 0.0, 0.0],
         [0.0, 1.0, 0.0, 0.0],
         [0.0, 0.0, 1.0, 0.0],
         [0.0, 0.0, 0.0, 1.0]]
    for (_, (a, al, d, th0)), q in zip(m['filas'], (q1, q2, q3)):
        T = _mm(T, dh_craig(a, al, d, th0 + q))
        Ts.append([row[:] for row in T])
    # Eje J4 actual: eje z del marco {3} (antes del giro q4) en marco modelo.
    z3_0 = (T[0][2], T[1][2], T[2][2])
    x0, y0, z0 = m['x0'], m['y0'], m['z0']
    u_muneca = _va(_vm(z3_0[0], x0),
                   _va(_vm(z3_0[1], y0), _vm(z3_0[2], z0)))
    T = _mm(T, rot_z(q4))
    T = _mm(T, m['T_tool'])
    o = [_a_modelo((t[0][3], t[1][3], t[2][3]), m) for t in Ts]
    tcp = _a_modelo((T[0][3], T[1][3], T[2][3]), m)
    return {'tcp': tcp, 'T05': T,
            'origenes': {'O1': o[0], 'O2': o[1], 'O3': o[2]},
            'eje_J4': {'punto': o[2], 'dir': u_muneca}}


def ejes_modelo(modelo=None):
    """Rectas de los 4 ejes en el marco del modelo (para fase 3)."""
    m = modelo or construir_modelo()
    geo = m['geo']
    pts = geo['ejes_articulaciones']
    return {'J1': {'punto': tuple(pts['J1_base']['punto_mm']),
                   'dir': (0.0, 0.0, 1.0)},
            'J2': {'punto': tuple(pts['J2_hombro']['punto_mm']),
                   'dir': m['A']},
            'J3': {'punto': tuple(pts['J3_codo']['punto_mm']),
                   'dir': m['A']},
            'J4': {'punto': tuple(pts['J4_muneca']['punto_mm']),
                   'dir': m['A']}}
