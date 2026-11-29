# Asienta el 40T de entrada con matriz fresca (rotacion Z->eje + traslacion).
import math
root = component
a = (0.110158, -0.993914, 0.0)
z = (0.0, 0.0, 1.0)
rx = (z[1]*a[2]-z[2]*a[1], z[2]*a[0]-z[0]*a[2], z[0]*a[1]-z[1]*a[0])
n = math.sqrt(sum(v*v for v in rx)); rx = tuple(v/n for v in rx)
ang = math.acos(max(-1.0, min(1.0, z[0]*a[0]+z[1]*a[1]+z[2]*a[2])))
c1 = ((-28.915 + -25.8869) / 2.0, (-3.3557 + -2.8238) / 2.0, (-2.1078 + 0.9168) / 2.0)
occ = [o for o in root.allOccurrences if o.component.name == 'GEAR_40T_M05' and abs(o.transform.translation.x) < 0.01 and abs(o.transform.translation.y) < 0.01][0]
m = adsk.core.Matrix3D.create()
m.setToRotation(math.degrees(ang) if False else ang, adsk.core.Vector3D.create(*rx), adsk.core.Point3D.create(0, 0, 0))
m.translation = adsk.core.Vector3D.create(*c1)
occ.transform = m
bb = occ.bRepBodies.item(0).boundingBox
cx = (bb.minPoint.x + bb.maxPoint.x) / 2; cy = (bb.minPoint.y + bb.maxPoint.y) / 2; cz = (bb.minPoint.z + bb.maxPoint.z) / 2
print('SEAT_OK c=%.4f,%.4f,%.4f' % (cx, cy, cz))
