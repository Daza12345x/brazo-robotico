# Juntas con pre-compensacion: calcula el snap axial, pre-mueve el engranaje y crea la junta.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vadd(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def vmul(s,a): return (s*a[0],s*a[1],s*a[2])
a=vnorm((0.110158,-0.993914,0.0))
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
for o,nm in ((o_horn,'horn'),(o_drum,'drum'),(o_ax,'axle')):
    try: o.isGrounded=True; rep['g_'+nm]=True
    except Exception: rep['g_'+nm]=False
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
            if perp<maxd and (best is None or perp<best[0]): best=(perp,f,g.radius,o)
    return best
def ax_center_of_face(f):
    bb=f.boundingBox
    c=((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
    return c
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
Q=adsk.fusion.JointQuadrantAngleTypes.StartJointQuadrantAngleType
H=adsk.fusion.JointKeyPointTypes.MiddleKeyPoint
ZD=adsk.fusion.JointDirections.ZAxisJointDirection
def mkjoint(tag,oG,rG,oC,rC,ctrG,ctrC,rmax):
    try:
        fg=find_cyl(oG,rG[0],rG[1],ctrG,0.2)
        if fg is None: return tag+':FAIL no-bore'
        fc=find_cyl(oC,rC[0],rC[1],ctrC,rmax)
        if fc is None: return tag+':FAIL no-carrier'
        cg=ax_center_of_face(fg[1]); cc=ax_center_of_face(fc[1])
        snap=vdot(vsub(cc,cg),a)
        pre=vsub(ctrG,vmul(snap,a))
        mt=oG.transform
        mt.translation=adsk.core.Vector3D.create(pre[0],pre[1],pre[2])
        oG.transform=mt
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        gC=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fc[1],Q,H)
        inp=root.joints.createInput(gG,gC)
        inp.setAsRevoluteJointMotion(ZD)
        j=root.joints.add(inp)
        try: j.name=tag
        except Exception: pass
        c=center_of(oG)
        return tag+':OK snap=%.3f pos=%.3f,%.3f,%.3f'%(snap,c[0],c[1],c[2])
    except Exception as e:
        msg=tag+':FAIL '+str(e).splitlines()[0][:80]
        try:
            mt2=oG.transform
            mt2.translation=adsk.core.Vector3D.create(ctrG[0],ctrG[1],ctrG[2])
            oG.transform=mt2
            return msg+' +restored'
        except Exception:
            return msg+' NO-RESTORE'
r1=mkjoint('J_wrist_in',o_in,(0.09,0.12),o_horn,(0.9,1.15),c1,c1,1.5)
r2=mkjoint('J_wrist_ou',o_ou,(0.09,0.12),o_drum,(1.0,1.15),c2,c2,1.5)
r3=mkjoint('J_fore_id',o_id,(0.10,0.12),o_ax,(0.09,0.11),m,m,0.5)
rep['J_in']=r1; rep['J_ou']=r2; rep['J_id']=r3
rep['njoints']=root.joints.count
print('JOINTS3 '+json.dumps(rep))
