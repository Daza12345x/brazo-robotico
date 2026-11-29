# Intento 2: juntas rigidas REGULARES con marcos forzados al mismo origen.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
rep={}
try:
    rep['ML_doc']=str(root.motionLinks.createInput.__doc__)[:200]
except Exception as e:
    rep['ML_doc']='ERR '+str(e).splitlines()[0][:100]
c1=(-27.40095,-3.08975,-0.5955)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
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
o_in, o_ou = occ1('G25_in'), occ1('G25_ou')
o_id = occ1('G21_idler')
o_drum, o_horn = occ1('G1M'), occ_near('mg996_arm_round', c1)
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def place_R0(o,c):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
cc1,cm,cc2=center_of(o_in),center_of(o_id),center_of(o_ou)
d0=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
rep['d_antes_mm']=d0
if abs(d0[0]-18.81)>0.2 or abs(d0[1]-18.741)>0.2:
    place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2)
    cc1,cm,cc2=center_of(o_in),center_of(o_id),center_of(o_ou)
    rep['recolocado']=True
    rep['d_recolocado_mm']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
Q=adsk.fusion.JointQuadrantAngleTypes.StartJointQuadrantAngleType
H=adsk.fusion.JointKeyPointTypes.MiddleKeyPoint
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
fg=find_cyl(o_ou,0.13,0.17,c2,0.3)
rep['sonda_cara_engranaje']='hay' if fg else 'NO-hay'
if fg:
    g0=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
    try:
        pt=adsk.core.Point3D.create(c2[0],c2[1],c2[2])
        g0.origin=pt
        rep['origen_forzable']=True
    except Exception as e:
        rep['origen_forzable']='ERR '+str(e).splitlines()[0][:80]
for tag in ('Jab2_ou','Jab2_in'):
    for j in [x for x in root.joints]:
        try:
            if j.name==tag: j.deleteMe(); rep.setdefault('limpieza',[]).append(tag)
        except Exception: pass
def mkreg(tag,oG,rG,oC,rC,ctr,rmax):
    try:
        if oG is None or oC is None: return tag+':FAIL falta-ocurrencia'
        fg=find_cyl(oG,rG[0],rG[1],ctr,0.3)
        if fg is None: return tag+':FAIL no-bore'
        fc=find_cyl(oC,rC[0],rC[1],ctr,rmax)
        if fc is None: return tag+':FAIL no-carrier'
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        gC=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fc[1],Q,H)
        try:
            gG.origin=adsk.core.Point3D.create(ctr[0],ctr[1],ctr[2])
            gC.origin=adsk.core.Point3D.create(ctr[0],ctr[1],ctr[2])
            forz='forzados'
        except Exception:
            forz='auto'
        inp=root.joints.createInput(gG,gC)
        inp.setAsRigidJointMotion()
        j=root.joints.add(inp)
        try: j.name=tag
        except Exception: pass
        return tag+':OK '+forz
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:110]
rep['J_ou']=mkreg('Jab2_ou',o_ou,(0.13,0.17),o_drum,(1.0,1.15),c2,2.0)
cc1x,cmx,cc2x=center_of(o_in),center_of(o_id),center_of(o_ou)
mov_ou=[round(math.dist(cc1,cc1x)*10,3),round(math.dist(cm,cmx)*10,3),round(math.dist(cc2,cc2x)*10,3)]
rep['desplaz_tras_Jou_mm']=mov_ou
rep['ok']=True
if max(mov_ou)>0.2:
    rep['ok']=False; rep['motivo']='J_ou desplaza; rollback'
else:
    rep['J_in']=mkreg('Jab2_in',o_in,(0.13,0.17),o_horn,(0.9,1.15),c1,2.0)
    cy1,cy2,cy3=center_of(o_in),center_of(o_id),center_of(o_ou)
    mov_in=[round(math.dist(cc1x,cy1)*10,3),round(math.dist(cmx,cy2)*10,3),round(math.dist(cc2x,cy3)*10,3)]
    rep['desplaz_tras_Jin_mm']=mov_in
    if max(mov_in)>0.2:
        rep['ok']=False; rep['motivo']='J_in desplaza; rollback'
if not rep['ok']:
    for tag in ('Jab2_ou','Jab2_in'):
        for j in [x for x in root.joints]:
            try:
                if j.name==tag: j.deleteMe(); rep.setdefault('rollback',[]).append(tag)
            except Exception: pass
    place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2)
    cc1,cm,cc2=center_of(o_in),center_of(o_id),center_of(o_ou)
    rep['d_rollback_mm']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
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
rep['if']=[pair_interf(o_in,o_id),pair_interf(o_id,o_ou)]
rep['njoints']=root.joints.count
if rep['ok']:
    try:
        doc=app.activeDocument
        try: doc.save('muse: rigidos regulares del tren')
        except Exception: doc.save()
        rep['saved']=True
    except Exception as e:
        rep['saved']='ERR '+str(e).splitlines()[0][:60]
else:
    try:
        doc=app.activeDocument
        try: doc.save('muse: rollback, tren intacto')
        except Exception: doc.save()
        rep['saved']=True
    except Exception as e:
        rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('RIGID2 '+json.dumps(rep))
