# Verificacion final completa m0.8 + hardware + guardado.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def pair_interf(nA,nB):
    try:
        a=occ1(nA); b=occ1(nB)
        if a is None or b is None: return 'AUSENTE'
        boc=adsk.core.ObjectCollection.create()
        for o in (a,b):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:60]
rep={}
rep['if']=[pair_interf('G25_in','G21_idler'),pair_interf('G21_idler','G25_ou'),pair_interf('G25_pinza_A','G25_pinza_B'),pair_interf('Washer_M3_A1','G21_idler'),pair_interf('Washer_M3_A1','M3_idler_axle'),pair_interf('M2_idler_axle','G21_idler')]
cc={'in':center_of(occ1('G25_in')),'id':center_of(occ1('G21_idler')),'ou':center_of(occ1('G25_ou')),'A':center_of(occ1('G25_pinza_A')),'B':center_of(occ1('G25_pinza_B')),'ax':center_of(occ1('M3_idler_axle')),'W1':center_of(occ1('Washer_M3_A1'))}
rep['c']={k:[round(v,2) for v in c] for k,c in cc.items()}
rep['d_in_id_mm']=round(math.dist(cc['in'],cc['id'])*10,3)
rep['d_id_ou_mm']=round(math.dist(cc['id'],cc['ou'])*10,3)
rep['d_AB_mm']=round(math.dist(cc['A'],cc['B'])*10,3)
try:
    doc=app.activeDocument; rep['doc']=doc.name
    try: doc.save('muse: tren m0.8 + tornilleria M3 verificado')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlined()[0][:60]
print('FINAL80 '+json.dumps(rep))
