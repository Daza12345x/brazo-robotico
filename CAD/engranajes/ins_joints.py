# Inspeccion de juntas y vinculos existentes + portadoras. Solo lectura.
import json
root = component
rep = {}
try:
    rep['joints'] = [{'name': j.name, 'type': str(j.jointMotion.jointMotionType) if j.jointMotion else '?'} for j in root.joints]
except Exception as e:
    rep['joints'] = 'ERR ' + str(e).splitlines()[0][:80]
try:
    rep['asbuilt'] = [{'name': j.name} for j in root.asBuiltJoints]
except Exception as e:
    rep['asbuilt'] = 'ERR ' + str(e).splitlines()[0][:80]
try:
    rep['motionlinks'] = [{'name': ml.name if hasattr(ml, 'name') else '?'} for ml in root.motionLinks]
except Exception as e:
    rep['motionlinks'] = 'ERR ' + str(e).splitlines()[0][:80]
nombres = sorted(set(o.component.name for o in root.allOccurrences if 'arm_round' in o.component.name or 'horn' in o.component.name.lower() or o.component.name in ('G1M', 'M3_idler_axle')))
rep['portadoras'] = {}
for nm in nombres:
    occs = [o for o in root.allOccurrences if o.component.name == nm]
    o = occs[0]
    t = o.transform.translation
    rep['portadoras'][nm] = {'n': len(occs), 'trasl': [round(t.x, 3), round(t.y, 3), round(t.z, 3)]}
print('INS_JOINTS ' + json.dumps(rep))
