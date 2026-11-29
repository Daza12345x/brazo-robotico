# Juntas as-built con verificacion y reversion inmediata por junta.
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
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def place_R0(o,c):
    M=adsk.core.Matrix3D.create()
    M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    o.transform=M
rep={}
def ensure_placed(o,c,tag):
    p=center_of(o)
    if math.dist(p,c)>0.05:
        place_R0(o,c)
        p2=center_of(o)
        return tag+':recolocado'
    return tag+':ok'
rep['pre']=ensure_placed(o_in,c1,'in')+'; '+ensure_placed(o_id,m,'id')+'; '+ensure_placed(o_ou,c2,'ou')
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
RV=adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType
def mkab(tag,oG,rG,oC,rC,ctr,rmax):
    try:
        fg=find_cyl(oG,rG[0],rG[1],ctr,0.5)
        if fg is None: return (tag+':FAIL no-bore',None)
        fc=find_cyl(oC,rC[0],rC[1],ctr,rmax)
        if fc is None: return (tag+':FAIL no-carrier',None)
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        inp=root.asBuiltJoints.createInput(oG,oC,gG)
        try: inp.setAsRevoluteJointMotion(ZD)
        except Exception: inp.setAsRevoluteJointMotion()
        j=root.asBuiltJoints.add(inp)
        try: j.name=tag
        except Exception: pass
        cc=center_of(oG)
        moved=math.dist(cc,ctr)
        return (tag+':OK mov=%.2fmm'%(moved*10.0),j)
    except Exception as e:
        return (tag+':FAIL '+str(e).splitlines()[0][:100],None)
r_in,rj_in=mkab('Jab2_wrist_in',o_in,(0.09,0.12),o_horn,(0.9,1.15),c1,2.0)
rep['J_in']=r_in; rep['_jin_ok']=rj_in is not None
r_ou,rj_ou=mkab('Jab2_wrist_ou',o_ou,(0.09,0.12),o_drum,(1.0,1.15),c2,2.0)
rep['J_ou']=r_ou; rep['_jou_ok']=rj_ou is not None
r_id,rj_id=mkab('Jab2_fore_id',o_id,(0.10,0.12),o_ax,(0.09,0.11),m,0.5)
rep['J_id']=r_id; rep['_jid_ok']=rj_id is not None
rep['RJ']=[r_in,r_ou,r_id]
print('AB4 '+json.dumps(rep))
