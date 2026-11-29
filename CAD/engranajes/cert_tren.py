# Certificacion final del tren: centros, distancias, interferencia, conteos.
import math, json
root = component
rep = {}
def center_of(nm):
    o=[o for o in root.allOccurrences if o.component.name==nm][0]
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
cc1,cm,cc2=center_of('G25_in'),center_of('G21_idler'),center_of('G25_ou')
rep['centros']=[[round(v,4) for v in cc1],[round(v,4) for v in cm],[round(v,4) for v in cc2]]
rep['d_mm']=[round(math.dist(cc1,cm)*10,3),round(math.dist(cm,cc2)*10,3)]
def pair_interf(nA,nB):
    oA=[o for o in root.allOccurrences if o.component.name==nA][0]
    oB=[o for o in root.allOccurrences if o.component.name==nB][0]
    boc=adsk.core.ObjectCollection.create()
    for o in (oA,oB):
        for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
    res=design.analyzeInterference(design.createInterferenceInput(boc))
    if res is None: return 'n=0'
    return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
rep['if']=[pair_interf('G25_in','G21_idler'),pair_interf('G21_idler','G25_ou')]
rep['njoints']=root.joints.count
rep['nasbuilt']=root.asBuiltJoints.count
rep['nlinks']=root.motionLinks.count
tA=[o for o in root.allOccurrences if o.component.name=='G25_pinza_A'][0].transform.translation
tB=[o for o in root.allOccurrences if o.component.name=='G25_pinza_B'][0].transform.translation
rep['pinza_d_mm']=round(math.dist((tA.x,tA.y,tA.z),(tB.x,tB.y,tB.z))*10,3)
print('CERT_TREN '+json.dumps(rep))
