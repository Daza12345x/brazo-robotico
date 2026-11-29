# Censo de cuerpos por componente (solo lectura).
import json
root = component
out = {}
for o in root.allOccurrences:
    n = o.component.name
    out[n] = out.get(n, 0) + o.bRepBodies.count
out['__root__'] = root.bRepBodies.count
print(json.dumps(out, sort_keys=True))
