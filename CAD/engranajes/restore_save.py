# Restaura todo y GUARDA el documento explicitamente.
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
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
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
o_in=occ1('G40_in'); o_id=occ1('G34_idler'); o_ou=occ1('G40_ou'); o_ax=occ1('M2_idler_axle')
o_pa=occ1('G40_pinza_A'); o_pb=occ1('G40_pinza_B')
place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2); place_R0(o_ax,m)
place_Rz(o_pa,(1.0,0.0,0.0),0.0); place_Rz(o_pb,(-1.0,0.0,0.0),-4.5)
rep={}
try:
    doc=app.activeDocument
    rep['docname']=doc.name
    try: doc.save('muse: tren engranajes verificado')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:100]
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou); ca=center_of(o_pa); cb=center_of(o_pb); cx=center_of(o_ax)
rep['c']=[[round(v,2) for v in cc1],[round(v,2) for v in cm],[round(v,2) for v in cc2],[round(v,2) for v in ca],[round(v,2) for v in cb],[round(v,2) for v in cx]]
rep['d']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3),round(math.dist(ca,cb)*10,3)]
print('SAVE '+json.dumps(rep))
