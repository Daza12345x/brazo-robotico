# Estado tras intento de vinculos: juntas, links y centros. Solo lectura.
import math, json
root = component
rep = {}
try:
    items = []
    for j in root.asBuiltJoints:
        try:
            jm = j.jointMotion
            items.append({'name': j.name, 'motion': str(jm.jointMotionType) if jm else None})
        except Exception as e:
            items.append({'name': '?', 'err': str(e)[:60]})
    rep['asbuilt'] = items
except Exception as e:
    rep['asbuilt'] = 'ERR ' + str(e).splitlines()[0][:80]
try:
    rep['motionlinks'] = [ml.name for ml in root.motionLinks]
except Exception as e:
    rep['motionlinks'] = 'ERR ' + str(e).splitlines()[0][:80]
def center_of(nm):
    try:
        o = [o for o in root.allOccurrences if o.component.name == nm][0]
        b = o.bRepBodies.item(0); bb = b.boundingBox
        return [round((bb.minPoint.x + bb.maxPoint.x) / 2.0, 4),
                round((bb.minPoint.y + bb.maxPoint.y) / 2.0, 4),
                round((bb.minPoint.z + bb.maxPoint.z) / 2.0, 4)]
    except Exception as e:
        return 'ERR ' + str(e).splitlines()[0][:60]
rep['centros'] = {'G25_in': center_of('G25_in'), 'G21_idler': center_of('G21_idler'), 'G25_ou': center_of('G25_ou')}
print('STATUS_LINK ' + json.dumps(rep))
