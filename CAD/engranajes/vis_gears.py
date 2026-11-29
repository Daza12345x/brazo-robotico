# Visibilidad de juegos viejo vs nuevo. Solo lectura.
import json
root = component
rep = {}
for nm in ('G25_in','G21_idler','G25_ou','G25_pinza_A','G25_pinza_B','M3_idler_axle','G40_in','G40_ou','G34_idler','G40_pinza_A','G40_pinza_B','GEAR_40T_M05','GEAR_34T_M05'):
    occs=[o for o in root.allOccurrences if o.component.name==nm]
    if not occs:
        rep[nm]='ausente'; continue
    try:
        rep[nm]={'n':len(occs),'luz':[bool(o.isLightBulbOn) for o in occs]}
    except Exception as e:
        rep[nm]='ERR '+str(e)[:60]
print('VIS '+json.dumps(rep))
