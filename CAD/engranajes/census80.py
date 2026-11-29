# Censo rapido de G25/G21 (solo lectura).
import json
root = component
out = {}
for o in root.allOccurrences:
    if o.component.name.startswith('G25') or o.component.name.startswith('G21'):
        b = o.bRepBodies.item(0) if o.bRepBodies.count > 0 else None
        t = o.transform.translation
        out[o.component.name] = {'bodies': o.bRepBodies.count,
                                 'vol': round(b.volume, 4) if b else None,
                                 'T': [round(t.x,3), round(t.y,3), round(t.z,3)]}
print(json.dumps(out))
