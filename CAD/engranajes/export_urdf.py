# Exporta STL por ocurrencia + genera brazo.urdf con ejes y piezas reales (Fase 1).
# Corre dentro de Fusion 360 (globals: component, root, design, adsk).
#
# Correcciones respecto a la version anterior:
#   - Cada malla usa la transformada REAL de su ocurrencia (occ.transform), no solo
#     el marco del link. Antes todas las piezas caian en el origen del link.
#   - Escala de malla segun unidades del documento (mm -> 0.001). Antes 0.01 fijo.
#   - Los origenes de articulacion incluyen la rotacion entre marcos (rpy), no solo
#     la traslacion.
#   - El ensamble se reexpresa en el marco base (base_link = base fisica).
#   - Se descartan piezas invisibles (F2C) y se nombran unicas las ocurrencias
#     repetidas (G3M_A / G3M_B).
import math, json, os, shutil

root = component
BASE = os.environ.get('BRAZO_BASE', os.path.join(os.path.expanduser('~'), 'brazo-robotico'))
MESHDIR = os.path.join(BASE, 'urdf', 'meshes')
os.makedirs(MESHDIR, exist_ok=True)
geo = json.load(open(os.path.join(BASE, 'config', 'geometria.json'), encoding='utf-8'))
rep = {'stl': [], 'errores': []}


def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vdot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def vnorm(a):
    n = math.sqrt(vdot(a, a)); return (a[0] / n, a[1] / n, a[2] / n)
def vcross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


A = vnorm((-0.1102, 0.9939, 0.0))
Z0 = (0.0, 0.0, 1.0)
X0 = vnorm(geo['base_frame']['x0'])
Y0 = vnorm(vcross(Z0, X0))


def R_of(x, y, z):
    return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
def mmul(R, S):
    return [[sum(R[i][k] * S[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def Rx(d):
    r = math.radians(d); c, s = math.cos(r), math.sin(r)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]
def Rz(d):
    r = math.radians(d); c, s = math.cos(r), math.sin(r)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]
def Rt(R):
    return [[R[0][0], R[1][0], R[2][0]], [R[0][1], R[1][1], R[2][1]], [R[0][2], R[1][2], R[2][2]]]
def Rv(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def build_zyx(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def err_max(Aa, Bb):
    return max(abs(Aa[i][j] - Bb[i][j]) for i in range(3) for j in range(3))


def rpy_urdf(R):
    # URDF: R = Rz(y) * Ry(p) * Rx(r). Se elige la rama que reconstruye R
    # (incluye pitch fuera de +-90 y gimbal lock).
    h = math.hypot(R[2][1], R[2][2])
    cands = []
    if h > 1e-9:
        cands.append((math.atan2(R[2][1], R[2][2]), math.atan2(-R[2][0], h), math.atan2(R[1][0], R[0][0])))
        cands.append((math.atan2(-R[2][1], -R[2][2]), math.atan2(-R[2][0], -h), math.atan2(-R[1][0], -R[0][0])))
    if R[2][0] <= 0.0:
        cands.append((math.atan2(R[0][1], R[1][1]), math.pi / 2.0, 0.0))
    else:
        cands.append((math.atan2(-R[0][1], R[1][1]), -math.pi / 2.0, 0.0))
    best = min(cands, key=lambda c: err_max(build_zyx(c), R))
    return best, err_max(build_zyx(best), R)


# ---- matrices 4x4 homogeneas (cm) ----
def m4_Rt(R, t):
    return [[R[0][0], R[0][1], R[0][2], t[0]],
            [R[1][0], R[1][1], R[1][2], t[1]],
            [R[2][0], R[2][1], R[2][2], t[2]],
            [0.0, 0.0, 0.0, 1.0]]
def m4_from_arr(a):
    return [[a[4 * i + j] for j in range(4)] for i in range(4)]
def m4_mul(M, N):
    return [[sum(M[i][k] * N[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def m4_inv(M):
    R = [row[:3] for row in M[:3]]
    t = [M[i][3] for i in range(3)]
    Rt_ = Rt(R)
    ti = [-sum(Rt_[i][j] * t[j] for j in range(3)) for i in range(3)]
    out = [[Rt_[i][0], Rt_[i][1], Rt_[i][2], ti[i]] for i in range(3)]
    out.append([0.0, 0.0, 0.0, 1.0])
    return out


R0 = R_of(X0, Y0, Z0)
O0 = tuple(v / 10.0 for v in geo['origenes_marcos_mm']['O0_base'])
O1 = tuple(v / 10.0 for v in geo['origenes_marcos_mm']['O1_en_J1'])
O2 = tuple(v / 10.0 for v in geo['origenes_marcos_mm']['O2_en_J2'])
O3 = tuple(v / 10.0 for v in geo['origenes_marcos_mm']['O3_en_J3'])
th2 = geo['tabla_DH_Craig']['J2']['theta0_deg']
th3 = geo['tabla_DH_Craig']['J3']['theta0_deg']
R1 = mmul(R0, Rx(90.0))
R2 = mmul(R1, Rz(th2))
R3 = mmul(R2, Rz(th3))
rep['check_R1z_es_A'] = [round(v, 6) for v in Rv(R1, (0, 0, 1))]
t_tool = tuple(v / 10.0 for v in geo['tcp']['marco_herramienta']['t_mm_en_marco3'])
TCP = tuple(v / 10.0 for v in geo['tcp']['tcp_mm'])
TCP_check = (O3[0] + R3[0][0] * t_tool[0] + R3[0][1] * t_tool[1] + R3[0][2] * t_tool[2],
             O3[1] + R3[1][0] * t_tool[0] + R3[1][1] * t_tool[1] + R3[1][2] * t_tool[2],
             O3[2] + R3[2][0] * t_tool[0] + R3[2][1] * t_tool[1] + R3[2][2] * t_tool[2])
rep['check_TCP_mm'] = round(math.dist(TCP_check, TCP) * 10.0, 4)
H3 = (-27.373, -3.338, -0.595)
MPT = (-29.05, -3.273, 0.284)

FRAMES = {'base': (R0, O0), 'link1': (R1, O1), 'link2': (R2, O1),
          'link3': (R3, O2), 'tool': (R3, O3),
          'gear_in': (R3, H3), 'gear_idler': (R3, MPT)}
FRAMES4 = {k: m4_Rt(R, t) for k, (R, t) in FRAMES.items()}
Ginv = m4_inv(FRAMES4['base'])
FRAMES4 = {k: m4_mul(Ginv, M) for k, M in FRAMES4.items()}

# Unidades del STL exportado -> metros (Fusion exporta en unidades del documento).
_UNIT_TO_M = {'mm': 0.001, 'cm': 0.01, 'm': 1.0, 'in': 0.0254, 'ft': 0.3048}
try:
    _du = design.unitsManager.defaultLengthUnits
except Exception:
    _du = 'mm'
SCALE = float(os.environ.get('BRAZO_STL_SCALE', str(_UNIT_TO_M.get(_du, 0.001))))
rep['units'] = _du
rep['scale'] = SCALE

# malla logica -> (link, componente, T objetivo en cm o None)
SPECS = [
    ('base_MB2M', 'base', 'MB2M', None),
    ('base_MB4M', 'base', 'MB4M', None),
    ('link1_mg996_arm_4pad', 'link1', 'mg996_arm_4pad', None),
    ('link1_MB1M', 'base', 'MB1M', None),
    ('link1_MB1R', 'link1', 'MB1R', None),
    ('link1_B1', 'link1', 'B1', None),
    ('link1_B2', 'link1', 'B2', None),
    ('link2_mg996_arm_round', 'link2', 'mg996_arm_round', (-16.323, -1.766, -15.419)),
    ('link2_M1', 'link2', 'M1', None),
    ('link2_M2', 'link2', 'M2', None),
    ('link3_mg996_arm_round', 'link3', 'mg996_arm_round', (-21.597, -2.446, -7.835)),
    ('link3_F1', 'link3', 'F1', None),
    ('link3_F2', 'link3', 'F2', None),
    ('link3_M3_idler_axle', 'link3', 'M3_idler_axle', None),
    ('tool_G1M', 'tool', 'G1M', None),
    ('tool_G2M', 'tool', 'G2M', None),
    ('tool_G3M_A', 'tool', 'G3M', (-19.656, -25.529, 31.719)),
    ('tool_G3M_B', 'tool', 'G3M', (-1.073, 16.848, -1.065)),
    ('tool_G25_ou', 'tool', 'G25_ou', None),
    ('gear_in_G25_in', 'gear_in', 'G25_in', None),
    ('gear_in_mg996_arm_round_Copia', 'gear_in', 'mg996_arm_round', (-26.959, -2.749, -4.545)),
    ('gear_idler_G21_idler', 'gear_idler', 'G21_idler', None),
]


def all_by_comp(comp):
    out = []
    for o in root.allOccurrences:
        nm = o.component.name
        if nm == comp or nm.startswith(comp + ' '):
            out.append(o)
    return out


def pick(comp, target):
    cs = all_by_comp(comp)
    if not cs:
        return None
    if target is None or len(cs) == 1:
        return cs[0]
    def d(o):
        t = o.transform.translation
        return math.dist((t.x, t.y, t.z), target)
    return min(cs, key=d)


expo = design.exportManager
ASSIGN = []
for logical, link, comp, target in SPECS:
    o = pick(comp, target)
    if o is None:
        rep['errores'].append('no encontrado: %s' % comp)
        continue
    fp = os.path.join(MESHDIR, logical + '.stl')
    try:
        opt = expo.createSTLExportOptions(o, fp)
        try: opt.isBinary = True
        except Exception: pass
        try: opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
        except Exception: pass
        expo.execute(opt)
        rep['stl'].append('%s %dKB' % (logical, int(os.path.getsize(fp) / 1024)))
        ASSIGN.append((logical, link, o))
    except Exception as e:
        rep['errores'].append('%s: %s' % (logical, str(e).splitlines()[0][:100]))

rep['asignacion'] = {}
for logical, link, o in ASSIGN:
    rep['asignacion'].setdefault(link, []).append(logical)

LINK_ORDER = [('base_link', 'base'), ('link1', 'link1'), ('link2', 'link2'),
              ('link3', 'link3'), ('tool_link', 'tool'),
              ('gear_in_link', 'gear_in'), ('gear_idler_link', 'gear_idler')]
KEY = dict(LINK_ORDER)
by_link = {}
for logical, link, o in ASSIGN:
    by_link.setdefault(link, []).append((logical, o))

L = []
L.append('<?xml version="1.0"?>')
L.append('<!-- Brazo robotico 5-DOF (J1-J4; J5 pendiente). Ejes/longitudes: config/geometria.json (Fase 1).')
L.append('     Mallas por pieza con su transformada real del ensamble; escala %g. Limites: limites_cad_deg de config/geometria.json. Unidades: metros. -->' % SCALE)
L.append('<robot name="brazo">')
rep['rpy'] = {}
for link, lk in LINK_ORDER:
    Finv = m4_inv(m4_Rt(*FRAMES[lk]))
    L.append('  <link name="%s">' % link)
    for logical, o in by_link.get(lk, []):
        Mocc = m4_from_arr(o.transform.asArray())
        V = m4_mul(Finv, Mocc)
        rpy, err = rpy_urdf([row[:3] for row in V[:3]])
        rep['rpy'][logical] = round(err, 9)
        L.append('    <visual><origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f"/>' % (V[0][3] / 100.0, V[1][3] / 100.0, V[2][3] / 100.0, rpy[0], rpy[1], rpy[2]))
        L.append('      <geometry><mesh filename="package://brazo/meshes/%s.stl" scale="%g %g %g"/></geometry></visual>' % (logical, SCALE, SCALE, SCALE))
    L.append('  </link>')


def joint_frame(parent, child):
    return m4_mul(m4_inv(FRAMES4[parent]), FRAMES4[child])


def joint_axis(child, axis_model):
    v = Rv(Rt(FRAMES[child][0]), axis_model)
    n = math.sqrt(vdot(v, v))
    return [v[0] / n, v[1] / n, v[2] / n]


Amod = A
JDEF = [
    ('J1', 'base_link', 'link1', joint_frame('base', 'link1'), joint_axis('link1', Z0), None),
    ('J2', 'link1', 'link2', joint_frame('link1', 'link2'), joint_axis('link2', Amod), None),
    ('J3', 'link2', 'link3', joint_frame('link2', 'link3'), joint_axis('link3', Amod), None),
    ('J4', 'link3', 'tool_link', joint_frame('link3', 'tool'), joint_axis('tool', Amod), None),
    ('gear_in', 'link3', 'gear_in_link', joint_frame('link3', 'gear_in'), joint_axis('gear_in', Amod), ('J4', 1.0)),
    ('gear_idler', 'link3', 'gear_idler_link', joint_frame('link3', 'gear_idler'), joint_axis('gear_idler', Amod), ('J4', -25.0 / 21.0)),
]
# Limites del CAD en grados, referidos al q=0 del URDF versionado. Si el ensamble se
# exporta en otra pose, el cero cambia y hay que volver a referirlos.
with open(os.path.join(BASE, 'config', 'geometria.json'), encoding='utf-8') as _f:
    LIM = {k: v for k, v in json.load(_f)['limites_cad_deg'].items() if k in ('J1', 'J2', 'J3', 'J4')}


def joint_limits(name, mimic):
    lo, hi = LIM[mimic[0]] if mimic else LIM[name]
    if mimic:
        lo, hi = sorted((lo * mimic[1], hi * mimic[1]))
    return math.radians(lo), math.radians(hi)


rep['ejes_norma'] = [round(math.sqrt(vdot(j[4], j[4])), 6) for j in JDEF]
for jn, parent, child, OJ, ax, mimic in JDEF:
    rpy, _ = rpy_urdf([row[:3] for row in OJ[:3]])
    L.append('  <joint name="%s" type="revolute">' % jn)
    L.append('    <parent link="%s"/>' % parent)
    L.append('    <child link="%s"/>' % child)
    L.append('    <origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f"/>' % (OJ[0][3] / 100.0, OJ[1][3] / 100.0, OJ[2][3] / 100.0, rpy[0], rpy[1], rpy[2]))
    L.append('    <axis xyz="%.6f %.6f %.6f"/>' % (ax[0], ax[1], ax[2]))
    L.append('    <limit lower="%.4f" upper="%.4f" effort="10" velocity="3.0"/>' % joint_limits(jn, mimic))
    if mimic:
        L.append('    <mimic joint="%s" multiplier="%.6f"/>' % mimic)
    L.append('  </joint>')
L.append('</robot>')
urdf = '\n'.join(L) + '\n'
urdf_path = os.path.join(BASE, 'urdf', 'brazo.urdf')
open(urdf_path, 'w', encoding='utf-8').write(urdf)

try:
    import xml.dom.minidom as _x
    _x.parse(urdf_path)
    rep['xml_ok'] = True
except Exception as e:
    rep['xml_ok'] = 'ERR ' + str(e)[:100]

# Sincroniza con los paquetes ROS2 (el versionado en el repo y el workspace local).
rep['ros_sync'] = []
for ros_pkg in (os.path.join(BASE, 'ros2', 'brazo'),
                os.path.join(BASE, '..', 'ros2_ws', 'src', 'brazo')):
    if not os.path.isdir(os.path.dirname(ros_pkg)):
        continue
    os.makedirs(os.path.join(ros_pkg, 'urdf'), exist_ok=True)
    os.makedirs(os.path.join(ros_pkg, 'meshes'), exist_ok=True)
    shutil.copyfile(urdf_path, os.path.join(ros_pkg, 'urdf', 'brazo.urdf'))
    for logical, link, o in ASSIGN:
        shutil.copyfile(os.path.join(MESHDIR, logical + '.stl'), os.path.join(ros_pkg, 'meshes', logical + '.stl'))
    rep['ros_sync'].append(ros_pkg)

rep['n_stl'] = len(rep['stl'])
print('URDF_EXPORT ' + json.dumps(rep))
