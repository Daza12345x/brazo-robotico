# Prueba decisiva: una sola junta as-built + verificacion inmediata.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
o_id=[o for o in root.allOccurrences if o.component.name=='G34_idler'][0]
o_ax=[o for o in root.allOccurrences if o.component.name=='M2_idler_axle'][0]
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
pre=center_of(o_id)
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
rep={'pre':[round(v,3) for v in pre]}
try:
    fg=find_cyl(o_id,0.10,0.12,pre,0.5)
    fc=find_cyl(o_ax,0.09,0.11,pre,0.5)
    if fg is None: rep['res']='FAIL no-bore-idler'
    elif fc is None: rep['res']='FAIL no-axle-face'
    else:
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        inp=root.asBuiltJoints.createInput(o_id,o_ax,gG)
        try: inp.setAsRevoluteJointMotion(ZD)
        except Exception: inp.setAsRevoluteJointMotion()
        j=root.asBuiltJoints.add(inp)
        try: j.name='Jab_test_idler'
        except Exception: pass
        cc=center_of(o_id)
        import math as _m
        rep['res']='OK post=%.3f,%.3f,%.3f mov=%.2fmm'%(cc[0],cc[1],cc[2],_m.dist(cc,pre)*10)
        rep['njoints']=root.asBuiltJoints.count
except Exception as e:
    rep['res']='FAIL '+str(e).splitlines()[0][:120]
print('TESTJ '+json.dumps(rep))
