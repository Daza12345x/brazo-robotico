# Repara: borra juntas as-built creadas, recoloca todo, verifica y guarda.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
rep={'borradas':[]}
for j in [x for x in root.asBuiltJoints]:
    try:
        if j.name in ('Jab_tren_id','Jab_tren_ou','Jab_tren_in'):
            n=j.name; j.deleteMe(); rep['borradas'].append(n)
    except Exception as e:
        rep.setdefault('err',[]).append(str(e)[:60])
rep['n_asbuilt']=root.asBuiltJoints.count
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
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
o_in, o_id, o_ou = occ1('G25_in'), occ1('G21_idler'), occ1('G25_ou')
place_R0(o_in,c1); place_R0(o_id,m); place_R0(o_ou,c2)
place_R0(occ1('M3_idler_axle'),m)
place_Rz(occ1('G25_pinza_A'),(1.0,0.0,0.0),7.2); place_Rz(occ1('G25_pinza_B'),(-1.0,0.0,0.0),-7.2)
slots={'Washer_M3_A1':0.325,'Washer_M3_A2':0.375,'Washer_M3_A3':0.425,'Washer_M3_B1':-0.325,'Washer_M3_B2':-0.375,'Washer_M3_B3':-0.425}
for nm,s in slots.items():
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    if cs: place_R0(cs[0],(m[0]+a[0]*s,m[1]+a[1]*s,m[2]+a[2]*s))
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
cc1,cm,cc2=center_of(o_in),center_of(o_id),center_of(o_ou)
rep['d_mm']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
def pair_interf(nA,nB):
    try:
        oA=[o for o in root.allOccurrences if o.component.name==nA][0]
        oB=[o for o in root.allOccurrences if o.component.name==nB][0]
        boc=adsk.core.ObjectCollection.create()
        for o in (oA,oB):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:60]
rep['if']=[pair_interf('G25_in','G21_idler'),pair_interf('G21_idler','G25_ou')]
try:
    doc=app.activeDocument
    try: doc.save('muse: tren restaurado tras prueba de juntas')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('FIX_AFTER_LINK '+json.dumps(rep))
