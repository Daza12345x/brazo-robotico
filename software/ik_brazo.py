"""ik_core: cinematica del brazo (J1 base + J2/J3 planares, J4 fijo).

Convencion PDF "Brazo antropomorfico 4 GDL parametros":
  q = 0 -> brazo extendido horizontal al frente; q2 > 0 levanta;
  q3 < 0 tipico codo-arriba. Unidades: metros y radianes.
Geometria por defecto = PDF (L1 pendiente de confirmar: PDF 65 mm vs URDF 75 mm).
"""
import math

# ---------------- geometria (confirmada por el usuario) ----------------
L1 = 0.065   # base -> hombro (65 mm medidos; el URDF trae 0.075 -> corregirlo)
L2 = 0.090   # hombro -> codo
L3 = 0.090   # codo -> muneca
L4 = 0.035   # muneca -> TCP
Q4_FIXED = 0.0  # J4 aparcado RECTO (alineado con el antebrazo); NO se mueve

# Mapeo ROS -> hardware (usuario): J1 = eje36 (pot 36), J2 = eje39 (pot 39),
# J3 = eje34 (pot 34). J4 quieto. Topes en raw salen de cada pid_manual*.

# topes reales pendientes (paso 1); URDF trae +-180 de placeholder
LIMITS = {
    'q1': (-math.pi, math.pi),
    'q2': (-math.pi, math.pi),
    'q3': (-math.pi, math.pi),
}
R_MIN = 0.02   # radio minimo (falla la singularidad de base)
Z_MIN = 0.005  # TCP por encima de la mesa


class Unreachable(Exception):
    pass


def _eff_link(q4=Q4_FIXED):
    """Eslabon efectivo muneca->TCP visto desde el codo (q4 conocido)."""
    a = L3 + L4 * math.cos(q4)
    b = L4 * math.sin(q4)
    return math.hypot(a, b), math.atan2(b, a)  # (R, delta)


def fk(q1, q2, q3, q4=Q4_FIXED):
    """Directa -> (x, y, z) en metros."""
    q23 = q2 + q3
    q234 = q23 + q4
    r = L2 * math.cos(q2) + L3 * math.cos(q23) + L4 * math.cos(q234)
    h = L1 + L2 * math.sin(q2) + L3 * math.sin(q23) + L4 * math.sin(q234)
    return (r * math.cos(q1), r * math.sin(q1), h)


def _branches(r, h, q4):
    R, delta = _eff_link(q4)
    D2 = r * r + h * h
    D = math.sqrt(D2)
    if D > L2 + R + 1e-9 or D < abs(L2 - R) - 1e-9:
        raise Unreachable('fuera de alcance (D=%.3f m)' % D)
    if D < 1e-9:
        raise Unreachable('singularidad sobre el eje de base')
    cos_a = (L2 * L2 + D2 - R * R) / (2 * L2 * D)
    cos_a = max(-1.0, min(1.0, cos_a))
    a = math.acos(cos_a)
    base = math.atan2(h, r)
    sols = []
    for s in (+1, -1):
        q2 = base + s * a
        beta = math.atan2(h - L2 * math.sin(q2), r - L2 * math.cos(q2))
        alpha = beta + delta
        sols.append((q2, alpha - q2))
    return sols


def _in_limits(q1, q2, q3):
    for q, (lo, hi) in zip((q1, q2, q3), LIMITS.values()):
        if not (lo - 1e-9 <= q <= hi + 1e-9):
            return False
    return True


def ik(x, y, z, q4=Q4_FIXED, seed=None):
    """Inversa -> (q1, q2, q3). Rama codo-arriba (q3<0); con seed elige la continua."""
    if z < Z_MIN:
        raise Unreachable('z bajo la mesa')
    r = math.hypot(x, y)
    if r < R_MIN:
        raise Unreachable('radio minimo (base)')
    q1 = math.atan2(y, x)
    h = z - L1
    sols = _branches(r, h, q4)
    ok = [(q1, q2, q3) for (q2, q3) in sols if _in_limits(q1, q2, q3)]
    if not ok:
        raise Unreachable('sin rama dentro de limites')
    if seed is not None:
        ok.sort(key=lambda s: sum((a - b) ** 2 for a, b in zip(s, seed)))
        return ok[0]
    neg = [s for s in ok if s[2] < 0]
    return neg[0] if neg else ok[0]


def selftest():
    import random
    random.seed(7)
    n = 0
    for _ in range(3000):
        q = (random.uniform(-2.5, 2.5), random.uniform(-1.2, 1.2), random.uniform(-1.2, 0.05))
        if not _in_limits(*q):
            continue
        x, y, z = fk(*q)
        if z < Z_MIN or math.hypot(x, y) < R_MIN:
            continue
        q2 = ik(x, y, z, seed=q)
        assert all(abs(a - b) < 1e-9 for a, b in zip(q, q2)), (q, q2)
        n += 1
    assert n > 200, n
    for bad in [(2.0, 0.0, 0.1), (0.0, 0.0, -0.05), (0.001, 0.0, 0.3), (0.005, 0.0, 0.065)]:
        try:
            ik(*bad)
        except Unreachable:
            pass
        else:
            raise AssertionError('debió rechazar %r' % (bad,))
    print('ik_core OK: %d roundtrips + 4 rechazos' % n)


if __name__ == '__main__':
    selftest()
