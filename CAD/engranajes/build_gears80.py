# Construye el juego m0.8 (G25 x4 + G21 x1) con fase integrada. Sin colocar.
import math
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
def R0v(v):
    c=vdot(rx,v); cx=vcross(rx,v)
    return (cx[0]+rx[0]*c,cx[1]+rx[1]*c,cx[2]+rx[2]*c)
X0=R0v((1.0,0.0,0.0)); Y0=R0v((0.0,1.0,0.0))
def lang(w):
    return math.atan2(vdot(w,Y0),vdot(w,X0))
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
p25=2*math.pi/25.0; p21=2*math.pi/21.0
d_in=lang(vnorm(vsub(m,c1))) % p25
d_id=(lang(vnorm(vsub(c1,m))) - p21/2.0) % p21
d_ou=(lang(vnorm(vsub(m,c2))) - p25/2.0) % p25
d_pa=math.fmod(math.pi,p25)
d_pb=(-p25/2.0) % p25
def hide(nm):
    for o in [x for x in root.allOccurrences if x.component.name==nm]:
        try: o.isLightBulbOn=False
        except Exception: pass
for nm in ('G40_in','G40_ou','G34_idler','G40_pinza_A','G40_pinza_B','GEAR_40T_M05','GEAR_34T_M05'):
    hide(nm)
def build(m_,z,thick,bore,bl,name,phase):
    alpha=math.radians(20.0)
    r=m_*z/2.0; rb=r*math.cos(alpha); ra=r+m_; rf=r-1.25*m_
    pitch=2.0*math.pi/z; half=math.pi/(2.0*z)-(bl/2.0)/r
    def inv(rk):
        if rk<=rb: return 0.0
        t=math.sqrt(rk*rk-rb*rb)/rb; return t-math.atan(t)
    invp=inv(r); r0=max(rf,rb*1.0001); pts=[]
    for k in range(z):
        c=k*pitch+phase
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
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0,0,0),bore/2.0)
    prof=sk.profiles.item(0)
    for i in range(sk.profiles.count):
        if sk.profiles.item(i).profileLoops.count==2:
            prof=sk.profiles.item(i); break
    ext=comp.features.extrudeFeatures
    inp=ext.createInput(prof,adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(thick),True)
    ext.add(inp)
    body=comp.bRepBodies.item(0); body.name=name+'_solido'
    return round(body.volume,4)
out={}
out['G25_in']=build(0.08,25,0.6,0.30,0.008,'G25_in',d_in)
out['G25_ou']=build(0.08,25,0.6,0.30,0.008,'G25_ou',d_ou)
out['G25_pinza_A']=build(0.08,25,0.6,0.30,0.008,'G25_pinza_A',d_pa)
out['G25_pinza_B']=build(0.08,25,0.6,0.30,0.008,'G25_pinza_B',d_pb)
out['G21_idler']=build(0.08,21,0.6,0.30,0.008,'G21_idler',d_id)
print('BUILD80 '+str(out))
