# Crea juntas de revolucion con geometria cilindrica medida + motion links.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
def occ_near(comp_name,c):
    cs=[o for o in root.allOccurrences if o.component.name==comp_name]
    if not cs: return None
    return min(cs,key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2]))
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def dist_pt_line(p,lp):
    v=vsub(p,lp); t=vdot(v,a)
    return math.sqrt(max(0.0,vdot(v,v)-t*t))
def find_cyl(occ,rmin,rmax,near_pt,maxdist):
    best=None
    for i in range(occ.bRepBodies.count):
        b=occ.bRepBodies.item(i)
        for f in b.faces:
            try:
                g=adsk.core.Cylinder.cast(f.geometry)
            except Exception:
                continue
            if g is None: continue
            ax=g.axis
            if abs(ax.x*a[0]+ax.y*a[1]+ax.z*a[2])<0.999: continue
            if not (rmin<=g.radius<=rmax): continue
            o=(g.origin.x,g.origin.y,g.origin.z)
            d=dist_pt_line(o,near_pt)
            if d<maxdist and (best is None or d<best[0]):
                best=(d,f,g.radius)
    return best
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
o_in=[o for o in root.allOccurrences if o.component.name=='G40_in'][0]
o_id=[o for o in root.allOccurrences if o.component.name=='G34_idler'][0]
o_ou=[o for o in root.allOccurrences if o.component.name=='G40_ou'][0]
o_horn=occ_near('mg996_arm_round',(-26.96,-2.75,-4.55))
o_drum=[o for o in root.allOccurrences if o.component.name=='G1M'][0]
rep={}
Q=adsk.fusion.JointQuadrantAngleTypes.StartJointQuadrantAngleType
H=adsk.fusion.JointKeyPointTypes.MiddleKeyPoint
def ground(o):
    try: o.isGrounded=True; return True
    except Exception: return False
rep['ground_horn']=ground(o_horn); rep['ground_drum']=ground(o_drum)
def mkjoint(tag,oG,rG,oC,rC,carrier_pt,gtol=0.2):
    try:
        fg=find_cyl(oG,rG[0],rG[1],center_of(oG),gtol)
        if fg is None: return tag+':FAIL no-bore'
        fc=find_cyl(oC,rC[0],rC[1],carrier_pt,0.15)
        if fc is None: return tag+':FAIL no-carrier-face'
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        gC=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fc[1],Q,H)
        inp=root.joints.createInput(gG,gC)
        inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j=root.joints.add(inp)
        try: j.name=tag
        except Exception: pass
        return tag+':OK rG=%.3f rC=%.3f'%(fg[2],fc[2])
    except Exception as e:
        return tag+':FAIL '+str(e).splitlines()[0][:120]
rep['J_in']=mkjoint('J_wrist_in',o_in,(0.09,0.12),o_horn,(0.9,1.15),c1)
rep['J_ou']=mkjoint('J_wrist_ou',o_ou,(0.09,0.12),o_drum,(1.0,1.15),c2)
idcarr=None; idinfo='none'
for cn in ('F1','F2','M1','M2','G1M','G2M','G3M'):
    for o in [x for x in root.allOccurrences if x.component.name==cn]:
        f=find_cyl(o,0.07,0.16,m,0.15)
        if f is not None and (idcarr is None or f[0]<idcarr[0]):
            idcarr=(f[0],o,cn)
if idcarr is None:
    rep['J_id']='SKIP sin-eje-M2-modelado'
else:
    try: idcarr[1].isGrounded=True
    except Exception: pass
    rep['J_id']=mkjoint('J_fore_id',o_id,(0.10,0.12),idcarr[1],(0.07,0.16),m)+ ' en '+idcarr[2]
print('JOINTS '+json.dumps(rep))
