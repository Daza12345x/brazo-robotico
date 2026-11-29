# Coloca la pareja de pinza (fase canonica) y verifica interferencia.
import math
root = component
def occ1(nm):
    cs = [o for o in root.allOccurrences if o.component.name == nm]
    return cs[0] if cs else None
def place_Rz(o, c, deg):
    M = adsk.core.Matrix3D.create()
    M.setToRotation(math.radians(deg), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    M.translation = adsk.core.Vector3D.create(c[0], c[1], c[2])
    o.transform = M
o_pa = occ1('G25_pinza_A')
o_pb = occ1('G25_pinza_B')
place_Rz(o_pa, (1.0, 0.0, 0.0), 7.2)
place_Rz(o_pb, (-1.0, 0.0, 0.0), -7.2)
def center_of(o):
    b = o.bRepBodies.item(0)
    bb = b.boundingBox
    return ((bb.minPoint.x + bb.maxPoint.x) / 2.0, (bb.minPoint.y + bb.maxPoint.y) / 2.0, (bb.minPoint.z + bb.maxPoint.z) / 2.0)
ca = center_of(o_pa)
cb = center_of(o_pb)
boc = adsk.core.ObjectCollection.create()
for o in (o_pa, o_pb):
    for i in range(o.bRepBodies.count):
        boc.add(o.bRepBodies.item(i))
res = design.analyzeInterference(design.createInterferenceInput(boc))
iv = 'n=0' if res is None else 'n=%d' % res.count
print('AB_OK d=%.3f %s' % (round(math.dist(ca, cb) * 10, 3), iv))
