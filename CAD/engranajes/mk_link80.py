# Juntas as-built + motion links del tren m0.8, con verificacion de centros,
# prueba funcional (+30 en entrada) y rollback si algo se desplaza.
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
for tag in ('Jab_tren_in','Jab_tren_id','Jab_tren_ou'):
    for j in [x for x in root.asBuiltJoints]:
        try:
            if j.name==tag: j.deleteMe(); rep.setdefault('limpieza',[]).append(tag)
        except Exception: pass
for tag in ('ML_tren_in_id','ML_tren_id_ou'):
    try:
        for ml in [x for x in root.motionLinks]:
            try:
                if ml.name==tag: ml.deleteMe(); rep.setdefault('limpieza',[]).append(tag)
            except Exception: pass
    except Exception: pass
o_in, o_id, o_ou = occ1('G25_in'), occ1('G21_idler'), occ1('G25_ou')
o_ax = occ1('M3_idler_axle')
o_horn = occ_near('mg996_arm_round', c1)
o_drum = occ1('G1M')
rep['portadoras'] = {'horn': o_horn is not None, 'axle': o_ax is not None, 'drum': o_drum is not None}
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
c_in0, c_id0, c_ou0 = center_of(o_in), center_of(o_id), center_of(o_ou)
rep['centros_antes']=[[round(v,4) for v in c_in0],[round(v,4) for v in c_id0],[round(v,4) for v in c_ou0]]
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
        return tag+':OK rG=%.3f rC=%.3f'%(fg[2],fc[2])
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:110]
rep['J_in']=mkab('Jab_tren_in',o_in,(0.13,0.17),o_horn,(0.9,1.15),c1,2.0)
rep['J_ou']=mkab('Jab_tren_ou',o_ou,(0.13,0.17),o_drum,(1.0,1.15),c2,2.0)
rep['J_id']=mkab('Jab_tren_id',o_id,(0.13,0.17),o_ax,(0.13,0.17),m,0.5)
c_in1, c_id1, c_ou1 = center_of(o_in), center_of(o_id), center_of(o_ou)
mov=[round(math.dist(c_in0,c_in1)*10,3),round(math.dist(c_id0,c_id1)*10,3),round(math.dist(c_ou0,c_ou1)*10,3)]
rep['desplaz_mm']=mov
rep['centros_despues']=[[round(v,4) for v in c_in1],[round(v,4) for v in c_id1],[round(v,4) for v in c_ou1]]
if max(mov)>0.2:
    rep['ok']=False; rep['motivo']='juntas desplazaron piezas; rollback manual: reejecutar fix_place80'
    print('MK_LINK80 '+json.dumps(rep)); raise SystemExit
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
def rot_of(j):
    try:
        rm=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        return rm.rotationValue if rm else None
    except Exception:
        return None
def rot_set(j,v):
    rm=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
    rm.rotationValue=v
j1,j2,j3=findj('Jab_tren_in'),findj('Jab_tren_id'),findj('Jab_tren_ou')
r1a,r2a,r3a=rot_of(j1),rot_of(j2),rot_of(j3)
rep['ang_antes_deg']=[round(math.degrees(v),2) if v is not None else None for v in (r1a,r2a,r3a)]
rot_set(j1,r1a+math.radians(30.0))
r1b,r2b,r3b=rot_of(j1),rot_of(j2),rot_of(j3)
rep['ang_mas30_deg']=[round(math.degrees(v),2) if v is not None else None for v in (r1b,r2b,r3b)]
def pair_interf(oA,oB):
    try:
        boc=adsk.core.ObjectCollection.create()
        for o in (oA,oB):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:60]
rep['if_girado']=[pair_interf(o_in,o_id),pair_interf(o_id,o_ou)]
rot_set(j1,r1a)
r1c,r2c,r3c=rot_of(j1),rot_of(j2),rot_of(j3)
rep['ang_restaurado_deg']=[round(math.degrees(v),2) if v is not None else None for v in (r1c,r2c,r3c)]
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou)
rep['d_final_mm']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
rep['if_final']=[pair_interf(o_in,o_id),pair_interf(o_id,o_ou)]
rep['nlinks']=root.motionLinks.count
try:
    doc=app.activeDocument
    try: doc.save('muse: vinculo de movimiento 1:1 del tren')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('MK_LINK80 '+json.dumps(rep))
