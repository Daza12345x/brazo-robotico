# Censo pareja pinza (solo lectura).
import json
root = component
out = []
for o in root.allOccurrences:
    if o.component.name in ('G25_pinza_A', 'G25_pinza_B'):
        b = o.bRepBodies.item(0) if o.bRepBodies.count > 0 else None
        t = o.transform.translation
        out.append([o.component.name, round(t.x,2), round(t.y,2), round(t.z,2), round(b.volume,4) if b else None])
print(json.dumps(out))