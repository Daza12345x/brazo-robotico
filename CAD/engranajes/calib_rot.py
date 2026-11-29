# Calibra unidades de setToRotation: gira 0.5 (rad o deg?) y mide el desfase real.
import math
root = component
occ = [o for o in root.allOccurrences if o.component.name == 'GEAR_34T_M05'][0]
def tip_angle():
    b = occ.bRepBodies.item(0)
    best = (-1.0, 0.0)
    for v in b.vertices:
        g = v.geometry
        rr = g.x * g.x + g.y * g.y
        if rr > best[0]:
            best = (rr, math.atan2(g.y, g.x))
    return best[1]
a0 = tip_angle()
m = adsk.core.Matrix3D.create()
m.setToRotation(0.5, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
occ.transform = m
a1 = tip_angle()
m2 = adsk.core.Matrix3D.create()
m2.setToRotation(0.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
occ.transform = m2
d = (a1 - a0) * 180.0 / math.pi
print('CALIB ddeg=%.3f => %s' % (d, 'RADIANES' if abs(abs(d) - 28.648) < 3.0 else ('GRADOS' if abs(abs(d) - 0.5) < 0.3 else 'RARO')))
