# Reconocimiento: juntas, timeline y posiciones (solo lectura).
import json
root = component
out = {}
try:
    out['njoints'] = root.joints.count
    out['joints'] = []
    for i in range(root.joints.count):
        j = root.joints.item(i)
        try: nm = j.name
        except Exception: nm = '?'
        try: jt = str(j.jointMotion.jointType)
        except Exception: jt = '?'
        out['joints'].append(nm + ':' + jt)
except Exception as e:
    out['joints'] = 'ERR ' + str(e)[:60]
try:
    out['nasbuilt'] = root.asBuiltJoints.count
    out['asbuilt'] = []
    for i in range(root.asBuiltJoints.count):
        j = root.asBuiltJoints.item(i)
        try: nm = j.name
        except Exception: nm = '?'
        try:
            o1 = j.occurrenceOne.component.name if j.occurrenceOne else '?'
            o2 = j.occurrenceTwo.component.name if j.occurrenceTwo else '?'
        except Exception: o1 = o2 = '?'
        out['asbuilt'].append(nm + ':' + o1 + '<->' + o2)
except Exception as e:
    out['asbuilt'] = 'ERR ' + str(e)[:60]
try:
    tl = design.timeline
    out['timeline'] = [tl.count, tl.markerPosition]
except Exception as e:
    out['timeline'] = 'ERR ' + str(e)[:60]
out['gears'] = []
for o in root.allOccurrences:
    if o.component.name in ('G40_in', 'G34_idler', 'G40_ou', 'G40_pinza_A', 'G40_pinza_B', 'M2_idler_axle'):
        t = o.transform.translation
        out['gears'].append([o.component.name, round(t.x,3), round(t.y,3), round(t.z,3)])
print(json.dumps(out))
