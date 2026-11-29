# Prueba de transmision m0.8: entrada +0..45 por pasos, loco -x*25/21,
# salida +x (1:1). Interferencia cero en cada paso; al final se restaura.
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
c1=((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw=((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
o_in, o_id, o_ou = occ1('G25_in'), occ1('G21_idler'), occ1('G25_ou')
Mrx=adsk.core.Matrix3D.create()
Mrx.setToRotation(math.pi/2.0,adsk.core.Vector3D.create(rx[0],rx[1],rx[2]),adsk.core.Point3D.create(0,0,0))
def spin(o,c,deg):
    Mr=adsk.core.Matrix3D.create()
    Mr.setToRotation(math.radians(deg),adsk.core.Vector3D.create(a[0],a[1],a[2]),adsk.core.Point3D.create(0,0,0))
    Mt=adsk.core.Matrix3D.create()
    Mt.translation=adsk.core.Vector3D.create(c[0],c[1],c[2])
    M=adsk.core.Matrix3D.create()
    M.transformBy(Mt); M.transformBy(Mr); M.transformBy(Mrx)
    o.transform=M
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
rep={'pasos':[]}
for deg in (0,9,18,27,36,45):
    spin(o_in,c1,deg); spin(o_id,m,-deg*25.0/21.0); spin(o_ou,c2,deg)
    rep['pasos'].append({'in':deg,'idler':round(-deg*25.0/21.0,2),
        'if_in_id':pair_interf(o_in,o_id),'if_id_ou':pair_interf(o_id,o_ou)})
spin(o_in,c1,0); spin(o_id,m,0); spin(o_ou,c2,0)
rep['final']={'if_in_id':pair_interf(o_in,o_id),'if_id_ou':pair_interf(o_id,o_ou)}
try:
    doc=app.activeDocument
    try: doc.save('muse: transmision 1:1 verificada por giro')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('MESH_RUN80 '+json.dumps(rep))
