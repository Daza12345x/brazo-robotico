# Histograma angular de puntas para contar dientes reales (solo lectura).
import math, json
root = component
o=[x for x in root.allOccurrences if x.component.name=='G25_pinza_A'][0]
b=o.bRepBodies.item(0)
bb=b.boundingBox
cx=(bb.minPoint.x+bb.maxPoint.x)/2.0; cy=(bb.minPoint.y+bb.maxPoint.y)/2.0
angs=[]
for v in b.vertices:
    g=v.geometry
    dx=g.x-cx; dy=g.y-cy
    r=math.sqrt(dx*dx+dy*dy)
    if r>0.95:
        angs.append(round(math.degrees(math.atan2(dy,dx)),1))
angs.sort()
gaps=[round(angs[i+1]-angs[i],2) for i in range(len(angs)-1)]
import collections
hist=collections.Counter([round(g/1.0) for g in gaps])
print('N=%d maxgap=%.2f mingap=%.2f hist=%s'%(len(angs),max(gaps) if gaps else 0,min(gaps) if gaps else 0,dict(list(hist.items())[:12])))
print('ANGS='+str(angs[:60]))