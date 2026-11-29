# Calibra unidades siguiendo el MISMO vertice (token persistente).
import math
root = component
occ = [o for o in root.allOccurrences if o.component.name == 'GEAR_34T_M05'][0]
b = occ.bRepBodies.item(0)
best_rr = -1.0; best_tok = None
for v in b.vertices:
    g = v.geometry
    rr = g.x * g.x + g.y * g.y
    if rr > best_rr:
        best_rr = rr; best_tok = v.entityToken

def angle_of(tok):
    for vv in b.vertices:
        if vv.entityToken == tok:
            g = vv.geometry
            return math.atan2(g.y, g.x)
    return None

a0 = angle_of(best_tok)
m = adsk.core.Matrix3D.create()
m.setToRotation(0.5, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
occ.transform = m
a1 = angle_of(best_tok)
m2 = adsk.core.Matrix3D.create()
occ.transform = m2
a2 = angle_of(best_tok)
d1 = (a1 - a0) * 180.0 / math.pi
d2 = (a2 - a1) * 180.0 / math.pi
print('CALIB2 d1deg=%.3f (0.5 aplicado) d2deg=%.3f (vuelta a identidad)' % (d1, d2))
