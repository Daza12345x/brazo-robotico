# Constructor de engranajes evolventes dentro de Fusion (via execute_code).
# Todo en cm (unidades internas de Fusion). Se incrusta SPEC arriba al enviar.
import math

# ---- parametros (inyectados al enviar; valores por defecto = G40) ----
SPEC = {'m': 0.05, 'z': 40, 'alpha': 20.0, 'thick': 0.6, 'bore': 0.20,
        'backlash': 0.008, 'flank': 3, 'comp_name': 'G40_M05_T6'}

m = SPEC['m']; z = SPEC['z']
alpha = math.radians(SPEC['alpha'])
r = m * z / 2.0
rb = r * math.cos(alpha)
ra = r + m
rf = r - 1.25 * m
pitch = 2.0 * math.pi / z
half_tooth = math.pi / (2.0 * z) - (SPEC['backlash'] / 2.0) / r

def inv_ang(rk):
    if rk <= rb:
        return 0.0
    t = math.sqrt(rk * rk - rb * rb) / rb
    return t - math.atan(t)

inv_p = inv_ang(r)
r0 = max(rf, rb * 1.0001)
pts = []
for k in range(z):
    c = k * pitch
    root_half = half_tooth + inv_p
    tip_half = half_tooth + (inv_p - inv_ang(ra))
    a_root_r = c - root_half
    a_root_l = c + root_half
    a_tip_r = c - tip_half
    a_tip_l = c + tip_half
    pts.append((a_root_r, rf))
    for s in range(1, SPEC['flank'] + 1):
        rk = r0 + (ra - r0) * s / SPEC['flank']
        pts.append((c - (half_tooth + inv_p - inv_ang(rk)), rk))
    pts.append((a_tip_r + (a_tip_l - a_tip_r) / 3.0, ra))
    pts.append((a_tip_r + 2.0 * (a_tip_l - a_tip_r) / 3.0, ra))
    for s in range(SPEC['flank'] - 1, -1, -1):
        rk = r0 + (ra - r0) * s / SPEC['flank']
        pts.append((c + (half_tooth + inv_p - inv_ang(rk)), rk))
    pts.append((a_root_l, rf))
    pts.append((c + pitch / 2.0, rf))

xy = [(math.cos(a) * rk, math.sin(a) * rk) for (a, rk) in pts]

occ = component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
comp = occ.component
comp.name = SPEC['comp_name']
sk = comp.sketches.add(comp.xYConstructionPlane)
lines = sk.sketchCurves.sketchLines
n = len(xy)
for i in range(n):
    p1 = adsk.core.Point3D.create(xy[i][0], xy[i][1], 0)
    p2 = adsk.core.Point3D.create(xy[(i + 1) % n][0], xy[(i + 1) % n][1], 0)
    lines.addByTwoPoints(p1, p2)
c0 = adsk.core.Point3D.create(0, 0, 0)
sk.sketchCurves.sketchCircles.addByCenterRadius(c0, SPEC['bore'] / 2.0)
prof = sk.profiles.item(0)
ext = comp.features.extrudeFeatures
inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(SPEC['thick'] / 2.0), True)
ext.add(inp)
body = comp.bRepBodies.item(0)
body.name = SPEC['comp_name'] + '_body'
print('GEAR_OK ' + comp.name + ' vol=' + str(round(body.volume, 4)))
