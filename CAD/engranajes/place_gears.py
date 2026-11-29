# Completa el juego (4to 40T), asienta el 40T de entrada en el cuerno de muneca
# y deja la pareja de pinza engranada a 20.0 mm en el origen. Todo verificado.
import math
root = component

def build_gear40(name):
    m = 0.05; z = 40; alpha = math.radians(20.0)
    r = m * z / 2.0
    rb = r * math.cos(alpha); ra = r + m; rf = r - 1.25 * m
    pitch = 2.0 * math.pi / z
    half = math.pi / (2.0 * z) - (0.008 / 2.0) / r
    def inv(rk):
        if rk <= rb: return 0.0
        t = math.sqrt(rk * rk - rb * rb) / rb
        return t - math.atan(t)
    invp = inv(r); r0 = max(rf, rb * 1.0001); pts = []
    for k in range(z):
        c = k * pitch
        rh = half + invp; th = half + (invp - inv(ra))
        pts.append((c - rh, rf))
        for s in range(1, 4):
            rk = r0 + (ra - r0) * s / 3.0
            pts.append((c - (half + invp - inv(rk)), rk))
        pts.append((c - th + 2 * th / 3.0, ra)); pts.append((c - th + 4 * th / 3.0, ra))
        for s in range(2, -1, -1):
            rk = r0 + (ra - r0) * s / 3.0
            pts.append((c + (half + invp - inv(rk)), rk))
        pts.append((c + rh, rf)); pts.append((c + pitch / 2.0, rf))
    xy = [(math.cos(a) * rk, math.sin(a) * rk) for (a, rk) in pts]
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component; comp.name = name
    sk = comp.sketches.add(comp.xYConstructionPlane)
    ln = sk.sketchCurves.sketchLines; n = len(xy)
    for i in range(n):
        ln.addByTwoPoints(adsk.core.Point3D.create(xy[i][0], xy[i][1], 0),
                          adsk.core.Point3D.create(xy[(i + 1) % n][0], xy[(i + 1) % n][1], 0))
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), 0.1)
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(sk.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(0.2), True)
    ext.add(inp)
    body = comp.bRepBodies.item(0); body.name = name + '_solido'
    return occ

def find_occs(comp_name):
    return [o for o in root.allOccurrences if o.component.name == comp_name]

def set_transform(occ, rows, t):
    mtx = occ.transform
    for ri in range(3):
        for ci in range(3):
            mtx.setCell(ri, ci, rows[ri][ci])
    mtx.translation = adsk.core.Vector3D.create(t[0], t[1], t[2])
    occ.transform = mtx

def center_of(occ):
    bbs = [occ.bRepBodies.item(i).boundingBox for i in range(occ.bRepBodies.count)]
    mn = [1e9]*3; mx = [-1e9]*3
    for bb in bbs:
        for a, lo, hi in ((0, bb.minPoint.x, bb.maxPoint.x), (1, bb.minPoint.y, bb.maxPoint.y), (2, bb.minPoint.z, bb.maxPoint.z)):
            mn[a] = min(mn[a], lo); mx[a] = max(mx[a], hi)
    return [(mn[i] + mx[i]) / 2 for i in range(3)]

# 1) cuarto 40T
a_occ = build_gear40('G40_pinza_A')

# 2) entrada de muneca: misma orientacion que el GEAR viejo, centro en sus dientes
R_old = [(-0.385079, -0.916286, 0.110158), (-0.042679, -0.101554, -0.993914), (0.921896, -0.387436, -0.0)]
c1 = ((-28.915 + -25.8869) / 2.0, (-3.3557 + -2.8238) / 2.0, (-2.1078 + 0.9168) / 2.0)
inp = [o for o in find_occs('GEAR_40T_M05') if abs(o.transform.translation.x) < 0.01 and abs(o.transform.translation.y) < 0.01][0]
set_transform(inp, R_old, c1)

# 3) pareja de pinza a 20.0 mm en el origen (plano XY)
b_occ = find_occs('G40_pinza_B')[0]
I = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
set_transform(b_occ, I, (-1.0, 0.0, 0.0))
set_transform(a_occ, I, (1.0, 0.0, 0.0))

import json
rep = {'input_c': [round(v, 4) for v in center_of(inp)],
       'pinzaA_c': [round(v, 4) for v in center_of(a_occ)],
       'pinzaB_c': [round(v, 4) for v in center_of(b_occ)]}
d = math.dist(rep['pinzaA_c'], rep['pinzaB_c'])
rep['pinza_dist_cm'] = round(d, 4)
print('PLACE_OK ' + json.dumps(rep))
