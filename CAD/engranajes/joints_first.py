# Intento final: juntas primero (en origen, sin nada que romper), luego colocar.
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
rep={'del':[]}
for j in [x for x in root.asBuiltJoints]:
    try: nm=j.name
    except Exception: nm='?'
    if nm=='Jab_test_idler':
        try: j.deleteMe(); rep['del'].append(nm)
        except Exception as e: rep['del'].append('ERR')
o_in=occ1('G40_in'); o_id=occ1('G34_idler'); o_ou=occ1('G40_ou'); o_ax=occ1('M2_idler_axle')
o_horn=[o for o in root.allOccurrences if o.component.name=='mg996_arm_round'][0]
o_drum=occ1('G1M')
def find_cyl(occ,r0,r1):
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
            if best is None or g.radius<best[2]: best=(0.0,f,g.radius)
    return best
Q=adsk.fusion.JointQuadrantAngleTypes.StartJointQuadrantAngleType
H=adsk.fusion.JointKeyPointTypes.MiddleKeyPoint
ZD=adsk.fusion.JointDirections.ZAxisJointDirection
def mkjoint(tag,oG,rG,oC,rC):
    try:
        fg=find_cyl(oG,rG[0],rG[1])
        if fg is None: return (tag+':FAIL no-bore',None)
        fc=find_cyl(oC,rC[0],rC[1])
        if fc is None: return (tag+':FAIL no-carrier',None)
        gG=adsk.fusion.JointGeometry.createByCylinderOrConeFace(fg[1],Q,H)
        inp=root.asBuiltJoints.createInput(oG,oC,gG)
        try: inp.setAsRevoluteJointMotion(ZD)
        except Exception: inp.setAsRevoluteJointMotion()
        j=root.asBuiltJoints.add(inp)
        try: j.name=tag
        except Exception: pass
        return (tag+':OK rG=%.3f rC=%.3f'%(fg[2],fc[2]),j)
    except Exception as e:
        return (tag+':FAIL '+str(e).splitlines()[0][:120],None)
r_in,j_in=mkjoint('Jw2_in',o_in,(0.09,0.12),o_horn,(0.9,1.15))
r_ou,j_ou=mkab_out=mkjoint('Jw2_ou',o_ou,(0.09,0.12),o_drum,(1.0,1.15))
r_id,j_id=mkjoint('Jw2_id',o_id,(0.10,0.12),o_ax,(0.09,0.11))
rep['J']=r_in; rep['J2']=r_ou; rep['J3']=r_id
try: rep['nasbuilt']=root.asBuiltJoints.count
except Exception: rep['nasbuilt']='?'
print('JFIRST '+json.dumps(rep))
