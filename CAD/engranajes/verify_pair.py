# Verifica pareja pinza: diametro punta, fase, interferencia (solo lectura).
import math, json
root = component
def occ1(nm):
    cs=[o for o in root.allOccurrences if o.component.name==nm]
    return cs[0] if cs else None
def wrap(x):
    while x>math.pi: x-=2*math.pi
    while x<=-math.pi: x+=2*math.pi
    return x
oA=occ1('G25_pinza_A'); oB=occ1('G25_pinza_B')
rep={}
for tag,o,cx in (('A',oA,(1.0,0.0,0.0)),('B',oB,(-1.0,0.0,0.0))):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    sx=bb.maxPoint.x-bb.minPoint.x; sy=bb.maxPoint.y-bb.minPoint.y; sz=bb.maxPoint.z-bb.minPoint.z
    rep['diam_'+tag]=[round(sx,3),round(sy,3),round(sz,3)]
p25=2*math.pi/25.0
def resid(o,c,tdeg,want_gap):
    ref=math.radians(tdeg)-(p25/2.0 if want_gap else 0.0)
    b=o.bRepBodies.item(0); best=1e9
    for v in b.vertices:
        g=v.geometry; u=g.x-c[0]; w=g.y-c[1]
        if u*u+w*w>0.99*0.99:
            d=abs(wrap(math.atan2(w,u)-ref))
            if d<best: best=d
    return round(best*180.0/math.pi,2)
ca=(1.0,0.0,0.0); cb=(-1.0,0.0,0.0)
rep['r_A']=resid(oA,ca,180.0,False)
rep['r_B']=resid(oB,cb,0.0,True)
boc=adsk.core.ObjectCollection.create()
for o in (oA,oB):
    for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
res=design.analyzeInterference(design.createInterferenceInput(boc))
rep['if']='n=0' if res is None else 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
print('PAIR_CHK '+json.dumps(rep))
