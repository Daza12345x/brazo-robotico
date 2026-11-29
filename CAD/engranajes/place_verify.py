# Coloca G40_pinza_A en (+1,0,0) y verifica el juego completo (solo lectura salvo ese move).
import math
root = component
occA = [o for o in root.allOccurrences if o.component.name == 'G40_pinza_A'][0]
m = occA.transform
m.translation = adsk.core.Vector3D.create(1.0, 0.0, 0.0)
occA.transform = m

def center_of(occ):
    mn = [1e9]*3; mx = [-1e9]*3
    for i in range(occ.bRepBodies.count):
        bb = occ.bRepBodies.item(i).boundingBox
        for a, lo, hi in ((0, bb.minPoint.x, bb.maxPoint.x), (1, bb.minPoint.y, bb.maxPoint.y), (2, bb.minPoint.z, bb.maxPoint.z)):
            mn[a] = min(mn[a], lo); mx[a] = max(mx[a], hi)
    return [(mn[i] + mx[i]) / 2 for i in range(3)]

import json
names = {}
for o in root.allOccurrences:
    if o.component.name in ('GEAR_40T_M05', 'GEAR_34T_M05', 'G40_pinza_B', 'G40_pinza_A', 'GEAR'):
        names.setdefault(o.component.name, []).append(center_of(o))
rep = {k: [[round(v, 4) for v in c] for c in v] for k, v in names.items()}
pa = rep['G40_pinza_A'][0]; pb = rep['G40_pinza_B'][0]
rep['pinza_AB_dist_cm'] = round(math.dist(pa, pb), 4)
print('VERIFY_OK ' + json.dumps(rep))
