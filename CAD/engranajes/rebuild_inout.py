# Reconstruye entrada/salida con fase integrada; oculta los 40T viejos (reversible).
import math
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm(vcross((0.0,0.0,1.0),a))
def R0v(v):
    c=vdot(rx,v); cx=vcross(rx,v)
    return (cx[0]+rx[0]*c,cx[1]+rx[1]*c,cx[2]+rx[2]*c)
X0=R0v((1.0,0.0,0.0)); Y0=R0v((0.0,1.0,0.0))
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
def lang(w):
    return math.atan2(vdot(w,Y0),vdot(w,X0))
p40=2*math.pi/40.0
d_in=lang(vnorm(vsub(m,c1)))
d_ou=math.atan2(vdot(vnorm(vsub(m,c2)),Y0),vdot(vnorm(vsub(m,c2)),X0))-p40/2.0
def build40(name,delta,center):
    mm=0.05; z=40; alpha=math.radians(20.0)
    r=mm*z/2.0; rb=r*math.cos(alpha); ra=r+mm; rf=r-1.25*mm
    pitch=2.0*math.pi/z; half=math.pi/(2.0*z)-(0.008/2.0)/r
    def inv(rk):
        if rk<=rb: return 0.0
        t=math.sqrt(rk*rk-rb*rb)/rb; return t-math.atan(t)
    invp=inv(r); r0=max(rf,rb*1.0001); pts=[]
    for k in range(z):
        c=k*pitch+delta
        rh=half+invp; th=half+(invp-inv(ra))
        pts.append((c-rh,rf))
        for s in range(1,4):
            rk=r0+(ra-r0)*s/3.0
            pts.append((c-(half+invp-inv(rk)),rk))
        pts.append((c-th+2*th/3.0,ra)); pts.append((c-th+4*th/3.0,ra))
        for s in range(2,-1,-1):
            rk=r0+(ra-r0)*s/3.0
            pts.append((c+(half+invp-inv(rk)),rk))
        pts.append((c+rh,rf)); pts.append((c+pitch/2.0,rf))
    xy=[(math.cos(aa)*rk,math.sin(aa)*rk) for (aa,rk) in pts]
    occ=root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp=occ.component; comp.name=name
    sk=comp.sketches.add(comp.xYConstructionPlane)
    ln=sk.sketchCurves.sketchLines; n=len(xy)
    for i in range(n):
        ln.addByTwoPoints(adsk.core.Point3D.create(xy[i][0],xy[i][1],0),adsk.core.Point3D.create(xy[(i+1)%n][0],xy[(i+1)%n][1],0))
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0,0,0),0.1)
    ext=comp.features.extrudeFeatures
    inp=ext.createInput(sk.profiles.item(0),adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(0.2),True)
    ext.add(inp)
    body=comp.bRepBodies.item(0); body.name=name+'_solido'
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(center[0],center[1],center[2])
    occ.transform=M
    bb=body.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2,(bb.minPoint.y+bb.maxPoint.y)/2,(bb.minPoint.z+bb.maxPoint.z)/2)
for o in [o for o in root.allOccurrences if o.component.name=='GEAR_40T_M05']:
    o.isLightBulbOn=False
ci=build40('G40_in',d_in,c1)
co=build40('G40_ou',d_ou,c2)
print('REBUILT in=%.3f,%.3f,%.3f ou=%.3f,%.3f,%.3f'%(ci[0],ci[1],ci[2],co[0],co[1],co[2]))
