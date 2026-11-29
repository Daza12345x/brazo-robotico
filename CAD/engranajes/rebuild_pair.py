# Reconstruye pareja pinza G25 fase canonica, coloca y verifica (todo en una llamada).
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[2])
a=vnorm((0.110158,-0.993914,0.0))
e1=(-0.993914,-0.110158,0.0)
e2=vcross(a,e1)
def wrap(x):
    while x>math.pi: x-=2*math.pi
    while x<=-math.pi: x+=2*math.pi
    return x
for o in [x for x in root.allOccurrences if x.component.name in ('G25_pinza_A','G25_pinza_B')]:
    try: o.deleteMe()
    except Exception: pass
left=[o for o in root.allOccurrences if o.component.name in ('G25_pinza_A','G25_pinza_B')]
rep={'restos':len(left)}
def build40(name):
    m=0.08; z=25; alpha=math.radians(20.0)
    r=m*z/2.0; rb=r*math.cos(alpha); ra=r+m; rf=r-1.25*m
    pitch=2.0*math.pi/z; half=math.pi/(2.0*z)-(0.08/2.0)/r
    def inv(rk):
        if rk<=rb: return 0.0
        t=math.sqrt(rk*rk-rb*rb)/rb; return t-math.atan(t)
    invp=inv(r); r0=max(rf,rb*1.0001); pts=[]
    for k in range(z):
        c=k*pitch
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
    xy=[(math.cos(t)*rk,math.sin(t)*rk) for (t,rk) in pts]
    occ=root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp=occ.component; comp.name=name
    sk=comp.sketches.add(comp.xYConstructionPlane)
    ln=sk.sketchCurves.sketchLines; n=len(xy)
    for i in range(n):
        p1=adsk.core.Point3D.create(xy[i][0],xy[i][1],0)
        p2=adsk.core.Point3D.create(xy[(i+1)%n][0],xy[(i+1)%n][1],0)
        ln.addByTwoPoints(p1,p2)
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0,0,0),0.15)
    prof=sk.profiles.item(0)
    for i in range(sk.profiles.count):
        if sk.profiles.item(i).profileLoops.count==2:
            prof=sk.profiles.item(i); break
    ext=comp.features.extrudeFeatures
    inp=ext.createInput(prof,adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(0.6),True)
    ext.add(inp)
    body=comp.bRepBodies.item(0); body.name=name+'_solido'
    return round(body.volume,4)
rep['vol']= [build40('G25_pinza_A'),build40('G25_pinza_B')]
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
def place_Rz(o,c,deg):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.radians(deg),adsk.core.Vector3D.create(0,0,1),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
oA=occ1('G25_pinza_A'); oB=occ1('G25_pinza_B')
place_Rz(oA,(1.0,0.0,0.0),7.2); place_Rz(oB,(-1.0,0.0,0.0),-7.2)
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
ca=center_of(oA); cb=center_of(oB)
rep['c']=[[round(v,2) for v in ca],[round(v,2) for v in cb]]
rep['d_mm']=round(math.dist(ca,cb)*10,3)
boc=adsk.core.ObjectCollection.create()
for o in (oA,oB):
    for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
res=design.analyzeInterference(design.createInterferenceInput(boc))
rep['interf']='n=0' if res is None else 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
print('PAIR_OK '+json.dumps(rep))
