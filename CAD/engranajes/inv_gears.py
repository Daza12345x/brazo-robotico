# Inventario de engranajes: centros y traslaciones actuales. Solo lectura.
import json
root = component
nombres = ('G25_in','G21_idler','G25_ou','G25_pinza_A','G25_pinza_B',
           'M3_idler_axle','G40_in','G40_ou','G34_idler','G40_pinza_A',
           'G40_pinza_B','Washer_M3_A1','Washer_M3_A2','Washer_M3_A3',
           'Washer_M3_B1','Washer_M3_B2','Washer_M3_B3')
rep = {}
for nm in nombres:
    occs = [o for o in root.allOccurrences if o.component.name == nm]
    if not occs:
        rep[nm] = None
        continue
    o = occs[0]
    try:
        b = o.bRepBodies.item(0)
        bb = b.boundingBox
        c = ((bb.minPoint.x + bb.maxPoint.x) / 2.0,
             (bb.minPoint.y + bb.maxPoint.y) / 2.0,
             (bb.minPoint.z + bb.maxPoint.z) / 2.0)
    except Exception:
        c = None
    t = o.transform.translation
    rep[nm] = {'centro': [round(v, 4) if v is not None else None for v in c] if c else None,
               'trasl': [round(t.x, 4), round(t.y, 4), round(t.z, 4)],
               'n': len(occs)}
print('INV_GEARS ' + json.dumps(rep))
