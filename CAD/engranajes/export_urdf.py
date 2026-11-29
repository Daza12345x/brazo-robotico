# Exporta STL por ocurrencia + genera brazo.urdf con ejes reales (Fase 1).
# Lee config/geometria.json del disco (mm) y trabaja en cm como el modelo.
import math, json, os
root = component
BASE = r'C:\Users\dazar\brazo-robotico'
os.makedirs(BASE + '\\urdf\\meshes', exist_ok=True)
geo = json.load(open(BASE + '\\config\\geometria.json', encoding='utf-8'))
rep = {'stl': [], 'errores': []}

def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])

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
    return (R[0][0]*v[0]+R[0][1]*v[1]+R[0][2]*v[2], R[1][0]*v[0]+R[1][1]*v[1]+R[1][2]*v[2], R[2][0]*v[0]+R[2][1]*v[1]+R[2][2]*v[2])
def frame_inv_pt(R, t, p):
    w = vsub(p, t); return Rv(Rt(R), w)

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
TCP_check = (O3[0]+R3[0][0]*t_tool[0]+R3[0][1]*t_tool[1]+R3[0][2]*t_tool[2],
             O3[1]+R3[1][0]*t_tool[0]+R3[1][1]*t_tool[1]+R3[1][2]*t_tool[2],
             O3[2]+R3[2][0]*t_tool[0]+R3[2][1]*t_tool[1]+R3[2][2]*t_tool[2])
rep['check_TCP_mm'] = round(math.dist(TCP_check, TCP) * 10.0, 4)
H3 = (-27.373, -3.338, -0.595)
MPT = (-29.05, -3.273, 0.284)
FRAMES = {'base': (R0, O0), 'link1': (R1, O1), 'link2': (R2, O2),
          'link3': (R3, O3), 'tool': (R3, O3),
          'gear_in': (R3, H3), 'gear_idler': (R3, MPT)}

def rpy_zyx(R):
    import math as _m
    y = _m.atan2(R[1][0], R[0][0]); p = _m.atan2(-R[2][0], _m.sqrt(R[2][1]**2 + R[2][2]**2)); r = _m.atan2(R[2][1], R[2][2])
    return (r, p, y)
def rpy_xyz(R):
    import math as _m
    p = _m.asin(max(-1.0, min(1.0, R[0][2]))); y = _m.atan2(-R[0][1], R[0][0]); r = _m.atan2(-R[1][2], R[2][2])
    return (r, p, y)
def build_zyx(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],[sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],[-sp, cp*sr, cp*cr]]
def build_xyz(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cp*cy, -cp*sy, sp],[cr*sy+sr*sp*cy, cr*cy-sr*sp*sy, -sr*cp],[sr*sy-cr*sp*cy, sr*cy+cr*sp*sy, cr*cp]]
def err_max(A, B):
    return max(abs(A[i][j]-B[i][j]) for i in range(3) for j in range(3))
def mesh_origin(Rf, tf):
    Rrel = Rt(Rf); trel = Rv(Rt(Rf), (-tf[0], -tf[1], -tf[2]))
    e1 = err_max(build_zyx(rpy_zyx(Rrel)), Rrel)
    e2 = err_max(build_xyz(rpy_xyz(Rrel)), Rrel)
    if e1 <= e2:
        return rpy_zyx(Rrel), trel, 'zyx', e1
    return rpy_xyz(Rrel), trel, 'xyz', e2

ANCH = {'S_a': (-27.189, -4.998, -0.595), 'S_b': (-24.806, -4.885, -5.868),
        'S_c': (-19.128, -4.406, -12.9), 'S_d': (-19.112, -5.525, -17.34)}
CUERNO = {'H_1': (-24.975, -3.364, -5.868), 'H_2': (-19.323, -2.642, -12.9),
          'H_3': (-27.373, -3.338, -0.595), 'P4': (-19.112, -5.525, -15.67)}
LINK_SERVO = {'S_a': 'link3', 'S_b': 'link2', 'S_c': 'link1', 'S_d': 'base'}
LINK_CUERNO = {'H_1': 'link3', 'H_2': 'link2', 'H_3': 'gear_in', 'P4': 'link1'}
GRUPOS = {'base': ['MB2M', 'MB4M'], 'link1': ['MB1M', 'MB1R', 'B1', 'B2'],
          'link2': ['M1', 'M2'], 'link3': ['F1', 'F2', 'F2C', 'M3_idler_axle'],
          'tool': ['G1M', 'G25_ou', 'G3M', 'G2M'],
          'gear_in': ['G25_in'], 'gear_idler': ['G21_idler']}
def occ_bbox_center(o):
    xs, ys, zs = [], [], []
    for i in range(o.bRepBodies.count):
        bb = o.bRepBodies.item(i).boundingBox
        xs += [bb.minPoint.x, bb.maxPoint.x]
        ys += [bb.minPoint.y, bb.maxPoint.y]
        zs += [bb.minPoint.z, bb.maxPoint.z]
    return ((min(xs)+max(xs))/2.0, (min(ys)+max(ys))/2.0, (min(zs)+max(zs))/2.0)
asign = {}
for o in [x for x in root.allOccurrences if x.component.name == 'mg996R']:
    c = occ_bbox_center(o)
    nm = min(ANCH, key=lambda k: math.dist(c, ANCH[k]))
    asign.setdefault(LINK_SERVO[nm], []).append(('mg996R', o))
ron = [x for x in root.allOccurrences if x.component.name in ('mg996_arm_round', 'mg996_arm_round Copia')]
for o in ron + [x for x in root.allOccurrences if x.component.name == 'mg996_arm_4pad']:
    c = occ_bbox_center(o)
    nm = min(CUERNO, key=lambda k: math.dist(c, CUERNO[k]))
    asign.setdefault(LINK_CUERNO[nm], []).append((o.component.name, o))
for link, comps in GRUPOS.items():
    for nm in comps:
        for o in [x for x in root.allOccurrences if x.component.name == nm]:
            asign.setdefault(link, []).append((nm, o))
rep['asignacion'] = {k: sorted(set(n for n, o in v)) for k, v in asign.items()}
expo = design.exportManager
archivos = {}
for link, lst in asign.items():
    for nm, o in lst:
        fn = 'meshes/%s_%s.stl' % (link, nm.replace(' ', '_'))
        fp = BASE + '\\urdf\\' + fn.replace('/', '\\')
        try:
            opt = expo.createSTLExportOptions(o, fp)
            try: opt.isBinary = True
            except Exception: pass
            try:
                opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
            except Exception: pass
            expo.execute(opt)
            import os as _os
            sz = _os.path.getsize(fp)
            archivos.setdefault(link, []).append(fn)
            rep['stl'].append('%s %dKB' % (fn, int(sz / 1024)))
        except Exception as e:
            rep['errores'].append('%s: %s' % (fn, str(e).splitlines()[0][:100]))
def joint_origin_xyz(parent, child_pt):
    Rf, tf = FRAMES[parent]
    p = frame_inv_pt(Rf, tf, child_pt)
    return [p[0] / 100.0, p[1] / 100.0, p[2] / 100.0]
def joint_axis(child, axis_model):
    Rf, tf = FRAMES[child]
    v = Rv(Rt(Rf), axis_model)
    n = math.sqrt(vdot(v, v))
    return [v[0] / n, v[1] / n, v[2] / n]
Amod = (-0.1102, 0.9939, 0.0)
JDEF = [
    ('J1', 'base_link', 'link1', joint_origin_xyz('base', O1), joint_axis('link1', Z0)),
    ('J2', 'link1', 'link2', joint_origin_xyz('link1', O2), joint_axis('link2', Amod)),
    ('J3', 'link2', 'link3', joint_origin_xyz('link2', O3), joint_axis('link3', Amod)),
    ('J4', 'link3', 'tool_link', [0, 0, 0], joint_axis('tool', Amod)),
    ('gear_in', 'link3', 'gear_in_link', joint_origin_xyz('link3', H3), joint_axis('gear_in', Amod)),
    ('gear_idler', 'link3', 'gear_idler_link', joint_origin_xyz('link3', MPT), joint_axis('gear_idler', Amod)),
]
rep['ejes_norma'] = [round(math.sqrt(vdot(j[4], j[4])), 6) for j in JDEF]
L = []
L.append('<?xml version="1.0"?>')
L.append('<!-- Brazo robotico 5-DOF (muestra J1-J4+q4; J5 pendiente). Ejes y longitudes: config/geometria.json (Fase 1, medido). Limites +-180 PLACEHOLDER: medir topes reales (fase 8). Unidades: metros. -->')
L.append('<robot name="brazo">')
for link in ['base_link', 'link1', 'link2', 'link3', 'tool_link', 'gear_in_link', 'gear_idler_link']:
    Lk = {'base_link': 'base', 'link1': 'link1', 'link2': 'link2', 'link3': 'link3', 'tool_link': 'tool', 'gear_in_link': 'gear_in', 'gear_idler_link': 'gear_idler'}[link]
    Rf, tf = FRAMES[Lk]
    rpy, tr, conv, err = mesh_origin(Rf, tf)
    rep.setdefault('rpy', {})[link] = [conv, round(err, 9)]
    L.append('  <link name="%s">' % link)
    for fn in archivos.get(Lk, []):
        L.append('    <visual><origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f"/>' % (tr[0]/100.0, tr[1]/100.0, tr[2]/100.0, rpy[0], rpy[1], rpy[2]))
        L.append('      <geometry><mesh filename="package://brazo/%s" scale="0.01 0.01 0.01"/></geometry></visual>' % fn)
    L.append('  </link>')
MIMIC = {'gear_in': ('J4', 1.0), 'gear_idler': ('J4', -25.0/21.0)}
for jn, parent, child, org, ax in JDEF:
    L.append('  <joint name="%s" type="revolute">' % jn)
    L.append('    <parent link="%s"/>' % parent)
    L.append('    <child link="%s"/>' % child)
    L.append('    <origin xyz="%.6f %.6f %.6f" rpy="0 0 0"/>' % (org[0], org[1], org[2]))
    L.append('    <axis xyz="%.6f %.6f %.6f"/>' % (ax[0], ax[1], ax[2]))
    L.append('    <limit lower="-3.1416" upper="3.1416" effort="10" velocity="3.0"/>')
    if jn in MIMIC:
        L.append('    <mimic joint="%s" multiplier="%.6f"/>' % MIMIC[jn])
    L.append('  </joint>')
L.append('</robot>')
open(BASE + '\\urdf\\brazo.urdf', 'w', encoding='utf-8').write('\n'.join(L) + '\n')
try:
    import xml.dom.minidom as _x
    _x.parse(BASE + '\\urdf\\brazo.urdf')
    rep['xml_ok'] = True
except Exception as e:
    rep['xml_ok'] = 'ERR ' + str(e)[:100]
rep['n_stl'] = len(rep['stl'])
print('URDF_EXPORT ' + json.dumps(rep))
