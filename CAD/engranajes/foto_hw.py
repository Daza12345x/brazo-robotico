# Verifica arandelas y eje (solo lectura).
import json
root = component
out = []
for o in root.allOccurrences:
    if o.component.name.startswith('Washer_M2_') or o.component.name == 'M2_idler_axle':
        b = o.bRepBodies.item(0); bb = b.boundingBox
        out.append([o.component.name, round((bb.minPoint.x+bb.maxPoint.x)/2,3), round((bb.minPoint.y+bb.maxPoint.y)/2,3), round((bb.minPoint.z+bb.maxPoint.z)/2,3)])
print(json.dumps(out))
