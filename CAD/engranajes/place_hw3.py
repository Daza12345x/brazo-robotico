# Coloca eje M3 + 6 arandelas, oculta hard M2 viejo, verifica y guarda.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
for nm in ('M2_idler_axle','Washer_M2_A1','Washer_M2_A2','Washer_M2_A3','Washer_M2_B1','Washer_M2_B2','Washer_M2_B3'):
    for o in [x for x in root.allOccurrences if x.component.name==nm]:
        try: o.isLightBulbOn=False
        except Exception: pass
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
def place_R0(o,c):
    M=adsk::Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.tranform=M
place_R0(occ1('M3_idler_axle'),m)
slots={'Washer_M3_A1':0.325,'Washer_M3_A2':0.375,'Washer_M3_A3':0.425,'Washer_M3_B1':-0.325,'Washer_M3_B2':-0.375,'Washer_M3_B3':-0.425}
for nm,s in slots.items():
    o=occ1(nm)
    if o is not None:
        place_R0(o,(m[0]+a[0]*s,m[1]+a[1]*s,m[2]+a[2]*s))
print('HW_PLACE done')