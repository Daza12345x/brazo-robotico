# Quita la junta danina, repone la entrada y verifica todo en la misma llamada.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
rep={'del':[]}
for j in [x for x in root.asBuiltJoints]:
    try: nm=j.name
    except Exception: nm='?'
    if nm=='Jab2_wrist_in':
        try: j.deleteMe(); rep['del'].append(nm)
        except Exception as e: rep['del'].append(nm+':ERR')
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
o_in=[o for o in root.allOccurrences if o.component.name=='G40_in'][0]
M=adsk.core.Matrix3D.create()
M.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
M.translation=adsk.core.Vector3D.create(c1[0],c1[1],c1[2])
o_in.transform=M
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
cc=center_of(o_in)
rep['c_in']=[round(v,3) for v in cc]
b=o_in.bRepBodies.item(0)
ns=[]
for f in b.faces:
    if f.area>1.5:
        ok,n=f.evaluator.getNormalAtPoint(f.pointOnFace)
        if ok: ns.append([round(n.x,3),round(n.y,3),round(n.z,3)])
rep['n_in']=ns[:2]
print('FIX '+json.dumps(rep))
