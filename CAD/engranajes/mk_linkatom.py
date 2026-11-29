# Pasada atomica: recolocar + juntas + links + prueba + guardar, con checks.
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
def occ_near(nm,c):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    if not cs: return None
    def d(o):
        t=o.transform.translation
        return abs(t.x-c[0])+abs(t.y-c[1])+abs(t.z-c[2])
    return min(cs,key=d)
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
rep={'ok':True}
def place_R0(o,c):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
def place_Rz(o,c,deg):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.radians(deg),adsk.core.Vector3D.create(0,0,1),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
o_in, o_id, o_ou = occ1('G25_in'), occ1('G21_idler'), occ1('G25_ou')
place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2)
place_R0(occ1('M3_idler_axle'),m)
place_Rz(occ1('G25_pinza_A'),(1.0,0.0,0.0),7.2); place_Rz(occ1('G25_pinza_B'),(-1.0,0.0,0.0),-7.2)
slots={'Washer_M3_A1':0.325,'Washer_M3_A2':0.375,'Washer_M3_A3':0.425,'Washer_M3_B1':-0.325,'Washer_M3_B2':-0.375,'Washer_M3_B3':-0.425}
for nm,s in slots.items():
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    if cs: place_R0(cs[0],(m[0]+a[0]*s,m[1]+a[1]*s,m[2]+a[2]*s))
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def chk(tag):
    cc1,cm,cc2=center_of(o_in),center_of(o_id),center_of(o_ou)
    dd=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
    rep[tag]={'d_mm':dd}
    return dd
rep['tras_recolocar']=chk('chk0')
o_ax = occ1('M3_idler_axle')
o_horn = occ_near('mg996_arm_round', c1)
o_drum = occ1('G1M')
def find_cyl(occ,r0,r1,near,maxd):
    best=None
    for i in range(occ.bRepBodies.count):
        b=occ.bRepBodies.item(i)
        for f in b.faces:
            try: g=adsk.core.Cylinder.cast(f.geometry)
            except Exception: continue
            if g is None: continue
            ax=g.axis
            if abs(ax.x*a[0]+ax.y*a[1]+ax.z*a[2])<0.999: continue
            if not (r0<=g.radius<=r1): continue
            o=(g.origin.x,g.origin.y,g.origin.z)
            v=vsub(o,near); t=vdot(v,a)
            perp=math.sqrt(max(0.0,vdot(v,v)-t*t))
            if perp<maxd and (best is None or perp<best[0]): best=(perp,f,g.radius)
    return best
Q=adsk.fusion.JointQuadrantAngleTypes.StartJointQuadrantAngleType
H=adsk.fusion.JointKeyPointTypes.MiddleKeyPoint
ZD=adsk.fusion.JointDirections.ZAxisJointDirection
def mkab(tag,oG,rG,oC,rC,ctr,rmax):
    try:
        if oG is None or oC is None: return tag+':FAIL falta-ocurrencia'
        fg=find_cyl(oG,rG[0],rG[1],ctr,0.3)
        if fg is None: return tag+':FAIL no-bore'
        fc=find_cyl(oC,rC[0],rC[1],ctr,rmax)
        if fc is None: return tag+':FAIL no-carrier'
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        inp=root.asBuiltJoints.createInput(oG,oC,gG)
        try: inp.setAsRevoluteJointMotion(ZD)
        except Exception: inp.setAsRevoluteJointMotion()
        j=root.asBuiltJoints.add(inp)
        try: j.name=tag
        except Exception: pass
        return tag+':OK'
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:110]
rep['J_id']=mkab('Jab_tren_id',o_id,(0.13,0.17),o_ax,(0.13,0.17),m,0.5)
rep['tras_Jid']=chk('chk1')
rep['J_in']=mkab('Jab_tren_in',o_in,(0.13,0.17),o_horn,(0.9,1.15),c1,2.0)
rep['J_ou']=mkab('Jab_tren_ou',o_ou,(0.13,0.17),o_drum,(1.0,1.15),c2,2.0)
rep['tras_Jall']=chk('chk2')
RM=adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType
def findj(nm):
    for j in [x for x in root.asBuiltJoints]:
        try:
            if j.name==nm: return j
        except Exception: pass
    return None
def mklink(tag,n1,n2,v1,v2):
    try:
        j1,j2=findj(n1),findj(n2)
        if j1 is None or j2 is None: return tag+':SKIP sin-joints'
        li=root.motionLinks.createInput()
        li.jointOne=j1; li.jointTwo=j2
        li.motionOne=RM; li.motionTwo=RM
        li.valueOne=adsk.core.ValueInput.createByReal(v1)
        li.valueTwo=adsk.core.ValueInput.createByReal(v2)
        try: li.isReversed=True
        except Exception: pass
        ml=root.motionLinks.add(li)
        try: ml.name=tag
        except Exception: pass
        return tag+':OK'
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:100]
rep['ML1']=mklink('ML_tren_in_id','Jab_tren_in','Jab_tren_id',25.0,21.0)
rep['ML2']=mklink('ML_tren_id_ou','Jab_tren_id','Jab_tren_ou',21.0,25.0)
rep['tras_ML']=chk('chk3')
def rot_of(j):
    try:
        rm=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        return rm.rotationValue if rm else None
    except Exception:
        return None
j1,j2,j3=findj('Jab_tren_in'),findj('Jab_tren_id'),findj('Jab_tren_ou')
r1a,r2a,r3a=rot_of(j1),rot_of(j2),rot_of(j3)
rep['ang_antes']=[round(math.degrees(v),2) if v is not None else -999 for v in (r1a,r2a,r3a)]
if None in (r1a,r2a,r3a):
    rep['ok']=False; rep['motivo']='sin lectura de angulos; vinculos incompletos'
else:
    adsk.fusion.RevoluteJointMotion.cast(j1.jointMotion).rotationValue=r1a+math.radians(30.0)
    r1b,r2b,r3b=rot_of(j1),rot_of(j2),rot_of(j3)
    rep['ang_mas30']=[round(math.degrees(v),2) for v in (r1b,r2b,r3b)]
    rep['esperado']=[30.0,round(-30.0*25.0/21.0,2),30.0]
    adsk.fusion.RevoluteJointMotion.cast(j1.jointMotion).rotationValue=r1a
    r1c,r2c,r3c=rot_of(j1),rot_of(j2),rot_of(j3)
    rep['ang_devuelto']=[round(math.degrees(v),2) for v in (r1c,r2c,r3c)]
def pair_interf(oA,oB):
    try:
        boc=adsk.core.ObjectCollection.create()
        for o in (oA,oB):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d'%(res.count)
    except Exception as e:
        return 'ERR'
rep['if_final']=[pair_interf(o_in,o_id),pair_interf(o_id,o_ou)]
rep['nlinks']=root.motionLinks.count
try:
    doc=app.activeDocument
    try: doc.save('muse: vinculo 1:1 persistente del tren')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('LINK_ATOM '+json.dumps(rep))
