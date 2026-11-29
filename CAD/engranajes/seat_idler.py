# Coloca el G34_idler nuevo en el punto medio (llamada separada).
import math
root = component
a = (0.110158, -0.993914, 0.0)
n = math.sqrt(sum(v*v for v in a)); a = tuple(v/n for v in a)
z = (0.0, 0.0, 1.0)
rx = (z[1]*a[2]-z[2]*a[1], z[2]*a[0]-z[0]*a[2], z[0]*a[1]-z[1]*a[0])
n = math.sqrt(sum(v*v for v in rx)); rx = tuple(v/n for v in rx)
c1 = ((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw = ((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off = sum((c2raw[i]-c1[i])*a[i] for i in range(3))
c2 = (c2raw[0]-off*a[0], c2raw[1]-off*a[1], c2raw[2]-off*a[2])
m = ((c1[0]+c2[0])/2.0, (c1[1]+c2[1])/2.0, (c1[2]+c2[2])/2.0)
occ = [o for o in root.allOccurrences if o.component.name == 'G34_idler'][0]
M = adsk.core.Matrix3D.create()
M.setToRotation(math.pi/2.0, adsk.core.Vector3D.create(rx[0], rx[1], rx[2]), adsk.core.Point3D.create(0, 0, 0))
M.translation = adsk.core.Vector3D.create(m[0], m[1], m[2])
occ.transform = M
bb = occ.bRepBodies.item(0).boundingBox
print('IDLER_AT c=%.4f,%.4f,%.4f' % ((bb.minPoint.x+bb.maxPoint.x)/2, (bb.minPoint.y+bb.maxPoint.y)/2, (bb.minPoint.z+bb.maxPoint.z)/2))
