# Coloca 6 arandelas M2: 3 por lado del loco, y verifica.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
slots={'Washer_M2_A1':0.115,'Washer_M2_A2':0.145,'Washer_M2_A3':0.175,'Washer_M2_B1':-0.115,'Washer_M2_B2':-0.145,'Washer_M2_B3':-0.175}
rep={}
for nm,s in slots.items():
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    if not cs:
        rep[nm]='FAIL no-existe'; continue
    o=cs[0]
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(m[0]+a[0]*s,m[1]+a[1]*s,m[2]+a[2]*s)
    o.transform=M
    b=o.bRepBodies.item(0); bb=b.boundingBox
    cx=(bb.minPoint.x+bb.maxPoint.x)/2.0; cy=(bb.minPoint.y+bb.maxPoint.y)/2.0; cz=(bb.minPoint.z+bb.maxPoint.z)/2.0
    v=[cx-m[0],cy-m[1],cz-m[2]]
    along=v[0]*a[0]+v[1]*a[1]+v[2]*a[2]
    perp=math.sqrt(max(0.0,vdot(v,v)-along*along))
    rep[nm]='s=%.3f perp=%.4f'%(along,perp)
print('WASHERS_PLACED '+json.dumps(rep))
