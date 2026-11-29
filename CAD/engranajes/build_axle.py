# Crea el eje M2 del loco (cilindro O2 x 8 mm) en el punto medio, eje a.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
occ=root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
comp=occ.component; comp.name='M2_idler_axle'
sk=comp.sketches.add(comp.xYConstructionPlane)
sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0,0,0),0.1)
ext=comp.features.extrudeFeatures
inp=ext.createInput(sk.profiles.item(0),adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(0.4),True)
ext.add(inp)
body=comp.bRepBodies.item(0); body.name='M2x8_shaft'
M=adsk.core.Matrix3D.create()
M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
M.translation=adsk.core.Vector3D.create(m[0],m[1],m[2])
occ.transform=M
bb=body.boundingBox
print('AXLE_OK c=%.3f,%.3f,%.3f vol=%.4f'%( (bb.minPoint.x+bb.maxPoint.x)/2,(bb.minPoint.y+bb.maxPoint.y)/2,(bb.minPoint.z+bb.maxPoint.z)/2, round(body.volume,4)))
