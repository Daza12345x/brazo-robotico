"""Capa anticolision y workspace: valida un XYZ antes de mover nada."""
import math

import os
import sys
_SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_SW, '/tmp'):
    if _p not in sys.path:
        sys.path.append(_p)
from ik_brazo import ik, fk, Unreachable, LIMITS

# Reglas de autocolision (conservadoras; se ajustan al comisionar)
MIN_ELBOW = math.radians(15)  # codo nunca casi plegado (eslabon contra eslabon)
Z_CLEAR = 0.005               # TCP por encima de la mesa (m)


def check_xyz(x, y, z, seed=None):
    """Devuelve (q1, q2, q3) o lanza ValueError con el motivo en claro."""
    try:
        q = ik(x, y, z, seed=seed)
    except Unreachable as e:
        raise ValueError('inalcanzable: %s' % e)
    q1, q2, q3 = q
    for name, key, v in zip(('J1', 'J2', 'J3'), ('q1', 'q2', 'q3'), q):
        lo, hi = LIMITS[key]
        a, b = (lo, hi) if lo <= hi else (hi, lo)
        if not (a - 1e-9 <= v <= b + 1e-9):
            raise ValueError('%s fuera de limites' % name)
    if abs(q3) < MIN_ELBOW:
        raise ValueError('codo casi plegado (auto-colision)')
    if z < Z_CLEAR:
        raise ValueError('TCP bajo la mesa')
    return q


def workspace_samples(n=12):
    """Puntos de prueba dentro del alcance para la UI (rejilla r/z)."""
    import ik_brazo as K
    pts = []
    for r in (0.06, 0.12, 0.18):
        for h in (0.02, 0.10, 0.20):
            try:
                q = ik(r, 0.0, K.L1 + h)
                pts.append({'x': r, 'y': 0.0, 'z': K.L1 + h,
                            'q': [round(v, 3) for v in q]})
            except Unreachable:
                pass
            if len(pts) >= n:
                return pts
    return pts


def selftest():
    import ik_brazo as K
    # alcanzable central
    q = check_xyz(0.12, 0.0, K.L1 + 0.10)
    x, y, z = fk(*q)
    assert abs(x - 0.12) < 1e-9 and abs(y) < 1e-9 and abs(z - K.L1 - 0.10) < 1e-9
    # rechazos con motivo
    for bad in [(2.0, 0.0, 0.1), (0.05, 0.0, 0.001), (0.0, 0.0, K.L1 + 0.5)]:
        try:
            check_xyz(*bad)
        except ValueError:
            pass
        else:
            raise AssertionError('debió rechazar %r' % (bad,))
    assert len(workspace_samples()) > 5
    print('limits OK')


if __name__ == '__main__':
    selftest()
