# Reconstruye la pareja de pinza con fase canonica (dientes en k*p).
import math
root = component
def build(m_, z, thick, bore, bl, name):
    alpha = math.radians(20.0)
    r = m_ * z / 2.0
    rb = r * math.cos(alpha); ra = r + m_; rf = r - 1.25 * m_
    pitch = 2.0 * math.pi / z; half = math.pi / (2.0 * z) - (bl / 2.0) / r
    def inv(rk):
        if rk <= rb: return 0.0
        t = math.sqrt(rk * rk - rb * rb) / rb; return t - math.atan(t)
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
    xy = [(math.cos(aa) * rk, math.sin(aa) * rk) for (aa, rk) in pts]
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component; comp.name = name
    sk = comp.sketches.add(comp.xYConstructionPlane)
    ln = sk.sketchCurves.sketchLines; n = len(xy)
    for i in range(n):
        p1 = adsk.core.Point3D.create(xy[i][0], xy[i][1], 0)
        p2 = adsk.core.Point3D.create(xy[(i + 1) % n][0], xy[(i + 1) % n][1], 0)
        ln.addByTwoPoints(p1, p2)
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), bore / 2.0)
    prof = sk.profiles.item(0)
    for i in range(sk.profiles.count):
        if sk.profiles.item(i).profileLoops.count == 2:
            prof = sk.profiles.item(i); break
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(thick), True)
    ext.add(inp)
    body = comp.bRepBodies.item(0); body.name = name + '_solido'
    return round(body.volume, 4)
for o in [x for x in root.allOccurrences if x.component.name in ('G25_pinza_A', 'G25_pinza_B')]:
    o.deleteMe()
va = build(0.08, 25, 0.6, 0.30, 0.008, 'G25_pinza_A')
vb = build(0.08, 25, 0.6, 0.30, 0.008, 'G25_pinza_B')
print('REBUILD_AB vol=%.4f,%.4f' % (va, vb))
