# Juntas as-built (sin snap) + motion links, todo verificado en la llamada.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
def occ_near(nm,c):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return min(cs,key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2])) if cs else None
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
o_in=occ1('G40_in'); o_id=occ1('G34_idler'); o_ou=occ1('G40_ou'); o_ax=occ1('M2_idler_axle')
o_horn=occ_near('mg996_arm_round',(-26.96,-2.75,-4.55)); o_drum=occ1('G1M')
rep={}
for j in [x for x in root.joints]:
    try:
        n0=j.name
        j.deleteMe(); rep.setdefault('del_joints',[]).append(n0)
    except Exception as e:
        rep.setdefault('del_joints',[]).append('ERR:'+str(e)[:40])
def place_R0(o,c):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2)
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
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
rep['J_in']=mkab('Jab_wrist_in',o_in,(0.09,0.12),o_horn,(0.9,1.15),c1,2.0)
rep['J_ou']=mkab('Jab_wrist_ou',o_ou,(0.09,0.12),o_drum,(1.0,1.15),c2,2.0)
rep['J_id']=mkab('Jab_fore_id',o_id,(0.10,0.12),o_ax,(0.09,0.11),m,0.5)
rep['nasbuilt']=root.asBuiltJoints.count
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou)
rep['centers']=[[round(v,3) for v in cc1],[round(v,3) for v in cm],[round(v,3) for v in cc2]]
rep['d']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
links={}
try:
    RM=adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType
    JI=[x for x in root.asBuiltJoints]
    def findj(nm):
        for j in JI:
            try:
                if j.name==nm: return j
            except Exception: pass
        return None
    j1=findj('Jab_wrist_in'); j2=findj('Jab_fore_id'); j3=findj('Jab_wrist_ou')
    if j1 is not None and j2 is not None:
        try:
            li=root.motionLinks.createInput()
            li.jointOne=j1; li.jointTwo=j2
            li.motionOne=RM; li.motionTwo=RM
            li.valueOne=adsk.core.ValueInput.createByReal(40.0)
            li.valueTwo=adsk.core.ValueInput.createByReal(34.0)
            try: li.isReversed=True
            except Exception: pass
            ml=root.motionLinks.add(li)
            try: ml.name='ML_in_id'
            except Exception: pass
            links['ML_in_id']='OK'
        except Exception as e:
            links['ML_in_id']='FAIL '+str(e).splitlines()[0][:100]
    else: links['ML_in_id']='SKIP sin-joints'
    if j2 is not None and j3 is not None:
        try:
            li=root.motionLinks.createInput()
            li.jointOne=j2; li.jointTwo=j3
            li.motionOne=RM; li.motionTwo=RM
            li.valueOne=adsk.core.ValueInput.createByReal(34.0)
            li.valueTwo=adsk.core.ValueInput.createByReal(40.0)
            try: li.isReversed=True
            except Exception: pass
            ml=root.motionLinks.add(li)
            try: ml.name='ML_id_ou'
            except Exception: pass
            links['ML_id_ou']='OK'
        except Exception as e:
            links['ML_id_ou']='FAIL '+str(e).splitlines()[0][:100]
    else: links['ML_id_ou']='SKIP sin-joints'
except Exception as e:
    links['FATAL']='FAIL '+str(e).splitlines()[0][:100]
rep['links']=links
try: rep['nlinks']=root.motionLinks.count
except Exception: rep['nlinks']='?'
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
o_pa=occ1('G40_pinza_A'); o_pb=occ1('G40_pinza_B')
rep['if']=[pair_interf(o_in,o_id),pair_interf(o_id,o_ou),pair_interf(o_pa,o_pb)]
print('ABML '+json.dumps(rep))
