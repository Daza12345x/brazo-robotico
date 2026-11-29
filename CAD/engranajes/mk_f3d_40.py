# Crea GEAR_40T_M05.f3d nativo: documento nuevo + evolvente parametrica + export.
import math, json
root = component
app = adsk.core.Application.get()
ems = design.parentDocument
SPEC = {'m': 0.05, 'z': 40, 'alpha': 20.0, 'thick': 0.6, 'bore': 0.20,
        'backlash': 0.008, 'flank': 3, 'phase': 0.0}
m = SPEC['m']; z = SPEC['z']
alpha = math.radians(SPEC['alpha'])
r = m * z / 2.0
rb = r * math.cos(alpha); ra = r + m; rf = r - 1.25 * m
pitch = 2.0 * math.pi / z
half = math.pi / (2.0 * z) - (SPEC['backlash'] / 2.0) / r
def inv_ang(rk):
    if rk <= rb: return 0.0
    t = math.sqrt(rk * rk - rb * rb) / rb
    return t - math.atan(t)
inv_p = inv_ang(r)
r0 = max(rf, rb * 1.0001)
pts = []
for k in range(z):
    c = k * pitch + SPEC['phase']
    rh = half + inv_p; th = half + (inv_p - inv_ang(ra))
    pts.append((c - rh, rf))
    for s in range(1, SPEC['flank'] + 1):
        rk = r0 + (ra - r0) * s / SPEC['flank']
        pts.append((c - (half + inv_p - inv_ang(rk)), rk))
    pts.append((c - th + 2 * th / 3.0, ra)); pts.append((c - th + 4 * th / 3.0, ra))
    for s in range(SPEC['flank'] - 1, -1, -1):
        rk = r0 + (ra - r0) * s / SPEC['flank']
        pts.append((c + (half + inv_p - inv_ang(rk)), rk))
    pts.append((c + rh, rf)); pts.append((c + pitch / 2.0, rf))
xy = [(math.cos(aa) * rk, math.sin(aa) * rk) for (aa, rk) in pts]
newDoc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
try: newDoc.activate()
except Exception: pass
des2 = app.activeProduct
rc = des2.rootComponent
try: rc.name = 'GEAR_40T_M05'
except Exception: pass
sk = rc.sketches.add(rc.xYConstructionPlane)
ln = sk.sketchCurves.sketchLines
n = len(xy)
for i in range(n):
    ln.addByTwoPoints(adsk.core.Point3D.create(xy[i][0], xy[i][1], 0),
                      adsk.core.Point3D.create(xy[(i + 1) % n][0], xy[(i + 1) % n][1], 0))
sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), SPEC['bore'] / 2.0)
prof = None
for i in range(sk.profiles.count):
    if sk.profiles.item(i).profileLoops.count == 2:
        prof = sk.profiles.item(i)
        break
if prof is None:
    prof = sk.profiles.item(0)
ext = rc.features.extrudeFeatures
inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(SPEC['thick']), True)
ext.add(inp)
body = rc.bRepBodies.item(0)
body.name = 'G40_solido'
out = 'C:/Users/dazar/brazo-robotico/CAD/engranajes/GEAR_40T_M05.f3d'
import os
os.makedirs(os.path.dirname(out), exist_ok=True)
fo = des2.exportManager.createFusionArchiveExportOptions(out)
des2.exportManager.execute(fo)
ok = os.path.exists(out)
try: ems.activate()
except Exception: pass
print('F3D40 bodies=%d vol=%.4f saved=%s' % (rc.bRepBodies.count, round(body.volume, 4), ok))
