# Radio maximo real de vertices (solo lectura).
import math, json
root = component
out = {}
for nm in ('G25_pinza_A','G25_pinza_B','G25_in','G21_idler'):
    for o in root.allOccurrences:
        if o.component.name != nm: continue
        b=o.bRepBodies.item(0)
        bb=b.boundingBox
        cx=(bb.minPoint.x+bb.maxPoint.x)/2.0; cy=(bb.minPoint.y+bb.maxPoint.y)/2.0; cz=(bb.minPoint.z+bb.maxPoint.z)/2.0
        rmax=0.0; n=0
        for v in b.vertices:
            g=v.geometry
            r=math.sqrt((g.x-cx)**2+(g.y-cy)**2+(g.z-cz)**2)
            if r>rmax: rmax=r
            n+=1
        out[nm]=[round(rmax*10,3),n]
print(json.dumps(out))