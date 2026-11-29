# Foto actual de posiciones (solo lectura).
import json
root = component
out = []
for o in root.allOccurrences:
    if 'GEAR' in o.component.name or 'G40' in o.component.name or 'G34' in o.component.name:
        t = o.transform.translation
        b = o.bRepBodies.item(0); bb = b.boundingBox
        out.append([o.component.name, round(t.x,3), round(t.y,3), round(t.z,3),
                    round((bb.minPoint.x+bb.maxPoint.x)/2,3), round((bb.minPoint.y+bb.maxPoint.y)/2,3), round((bb.minPoint.z+bb.maxPoint.z)/2,3)])
print(json.dumps(out))
