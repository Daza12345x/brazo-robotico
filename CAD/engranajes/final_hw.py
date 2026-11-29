# Verificacion final del tren con tornilleria: interferencias + centros + guardado.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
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
def center_of(nm):
    o=[x for x in root.allOccurrences if x.component.name==nm][0]
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
rep={}
rep['if_in_id']=pair_interf('G40_in','G34_idler')
rep['if_id_ou']=pair_interf('G34_idler','G40_ou')
rep['if_washer_idler']=pair_interf('Washer_M2_A1','G34_idler')
rep['if_washer_shaft']=pair_interf('Washer_M2_A1','M2_idler_axle')
rep['if_AB']=pair_interf('G40_pinza_A','G40_pinza_B')
c1=center_of('G40_in'); cm=center_of('G34_idler'); c2=center_of('G40_ou')
rep['d']=[round(math.dist(c1,cm)*10,3),round(math.dist(cm,c2)*10,3)]
ca=center_of('G40_pinza_A'); cb=center_of('G40_pinza_B')
rep['d_AB']=round(math.dist(ca,cb)*10,3)
try:
    doc=app.activeDocument; rep['doc']=doc.name
    try: doc.save('muse: tren + tornilleria M2 verificados')
    except Exception: doc.save()
    rep['saved']=True
except Exception as e:
    rep['saved']='ERR '+str(e).splitlines()[0][:60]
print('FINAL_HW '+json.dumps(rep))
