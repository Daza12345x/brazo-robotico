"""Cinematica inversa analitica del brazo 4R (fase 3).

Estrategia (marco {0} de cinematica.fkine):
- q1 sale de la restriccion axial (T-O1).u(q1) = tz (2 ramas asin).
- En el plano del brazo (e_r(q1), z0): centro de muneca O3 = T - rho*(O3->TCP)
  con el parametro de muneca gamma (angulo absoluto en el plano, desde la
  horizontal; -90 = herramienta hacia abajo) y 2R clasico (2 ramas codo).
- q4 = gamma - lambda - delta_tool, con lambda el angulo absoluto del
  antebrazo y delta_tool el angulo base radial de la herramienta en marco {3}.
- De 4 combinaciones se filtra por limites y se elige la mas cercana a q_actual.
- limites: dict {'J1':(min,max),...} o None (el JSON los trae null: sin
  verificar fisicamente no se inventan; pasarlos solo cuando se midan).
"""
import math

try:
    from robot import cinematica as C
except ImportError:  # carga directa del archivo
    import cinematica as C


def _norm180(a):
    a = a % 360.0
    return a - 360.0 if a > 180.0 else a


def _clamp(x, lo=-1.0, hi=1.0):
    return lo if x < lo else hi if x > hi else x


def ikine(x, y, z, gamma=-90.0, q_actual=(0.0, 0.0, 0.0, 0.0),
          limites=None, modelo=None):
    """IK(posicion modelo mm, gamma°) -> dict con 'alcanzable', 'q', 'motivo'."""
    m = modelo or C.construir_modelo()
    Tt = m['T_tool']
    tx, ty, tz = Tt[0][3], Tt[1][3], Tt[2][3]
    rho = math.hypot(tx, ty)
    dtool = math.degrees(math.atan2(ty, tx))
    x0, y0, z0, O0 = m['x0'], m['y0'], m['z0'], m['O0']
    a1 = m['filas'][1][1][0]
    a2 = m['filas'][2][1][0]
    th0_2 = m['filas'][1][1][3]
    th0_3 = m['filas'][2][1][3]
    d1 = m['filas'][0][1][2]

    def a_f0(p):
        w = (p[0] - O0[0], p[1] - O0[1], p[2] - O0[2])
        return (C._vd(w, x0), C._vd(w, y0), C._vd(w, z0))

    T0 = a_f0((x, y, z))
    O1 = (0.0, 0.0, d1)
    wx, wy, wz = T0[0] - O1[0], T0[1] - O1[1], T0[2] - O1[2]
    rho_h = math.hypot(wx, wy)
    if rho_h < abs(tz) - 1e-9:
        return {'alcanzable': False, 'q': None,
                'motivo': 'base: objetivo a menos de %.2f mm del eje J1 '
                          '(sin plano de brazo)' % abs(tz),
                'soluciones': []}
    s = math.degrees(math.asin(_clamp(tz / rho_h)))
    delta = math.degrees(math.atan2(wy, wx))
    gr = math.radians(gamma)
    cg, sg = math.cos(gr), math.sin(gr)
    sols = []
    motivos = []
    for q1 in (_norm180(delta + s), _norm180(delta + 180.0 - s)):
        q1r = math.radians(q1)
        er = (math.cos(q1r), math.sin(q1r), 0.0)
        u = (math.sin(q1r), -math.cos(q1r), 0.0)
        O3 = (T0[0] - rho * cg * er[0] - tz * u[0],
              T0[1] - rho * cg * er[1] - tz * u[1],
              T0[2] - rho * sg - tz * u[2])
        rx, rz = (O3[0] - O1[0]) * er[0] + (O3[1] - O1[1]) * er[1], O3[2] - O1[2]
        dist = math.hypot(rx, rz)
        if dist < 1e-6:
            motivos.append('codo: centro de muneca sobre el hombro')
            continue
        if dist > a1 + a2 + 1e-9 or dist < abs(a1 - a2) - 1e-9:
            motivos.append('codo: |O1O3|=%.1f fuera del alcance [%.1f, %.1f]' %
                           (dist, abs(a1 - a2), a1 + a2))
            continue
        psi = math.degrees(math.atan2(rz, rx))
        cb = _clamp((a1 * a1 + dist * dist - a2 * a2) / (2.0 * a1 * dist))
        for signo in (1.0, -1.0):
            beta = signo * math.degrees(math.acos(cb))
            th2p = psi + beta
            q2 = _norm180(th2p - th0_2)
            r2 = a1 * math.cos(math.radians(th2p))
            z2 = a1 * math.sin(math.radians(th2p))
            lam = math.degrees(math.atan2(rz - z2, rx - r2))
            q3 = _norm180(lam - th2p - th0_3)
            q4 = _norm180(gamma - lam - dtool)
            q = (q1, q2, q3, q4)
            mal = None
            if limites:
                for ji, qq in zip(('J1', 'J2', 'J3', 'J4'), q):
                    if limites.get(ji) is not None:
                        lo, hi = limites[ji]
                        if qq < lo - 1e-9 or qq > hi + 1e-9:
                            mal = 'limite %s: q=%.2f fuera de [%.1f, %.1f]' % (
                                ji, qq, lo, hi)
                            break
            if mal is not None:
                motivos.append(mal)
                continue
            costo = sum(abs(_norm180(qi - si))
                        for qi, si in zip(q, q_actual))
            sols.append({'q': q, 'costo': costo,
                         'rama': {'base': 'A' if q1 == _norm180(delta + s)
                                  else 'B',
                                  'codo': 'arriba' if signo > 0 else 'abajo'}})
    if not sols:
        return {'alcanzable': False, 'q': None,
                'motivo': motivos[0] if motivos else 'sin solucion',
                'soluciones': []}
    sols.sort(key=lambda d: d['costo'])
    mejor = sols[0]
    ver = C.fkine(*mejor['q'], modelo=m)
    err = math.sqrt(sum((a - b) ** 2 for a, b in zip(ver['tcp'], (x, y, z))))
    return {'alcanzable': True, 'q': mejor['q'], 'motivo': None,
            'rama': mejor['rama'], 'soluciones': sols,
            'error_fk_mm': err}
