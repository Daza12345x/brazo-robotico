# Lista componentes del ensamble con conteo y bbox. Solo lectura.
import json
root = component
rep = {}
nombres = sorted(set(o.component.name for o in root.allOccurrences))
for nm in nombres:
    occs = [o for o in root.allOccurrences if o.component.name == nm]
    nb = sum(o.bRepBodies.count for o in occs)
    try: nmsh = sum(len(o.meshBodies) for o in occs)
    except Exception: nmsh = '?'
    rep[nm] = {'n_occ': len(occs), 'n_brep': nb, 'n_mesh': nmsh}
print('COMPS ' + json.dumps(rep))
