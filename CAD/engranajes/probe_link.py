# Miembros de MotionLinks/MotionLink (solo lectura).
import json
out = {}
for n in ('MotionLinks', 'MotionLink'):
    try:
        o = getattr(adsk.fusion, n)
        out[n] = [v for v in dir(o) if not v.startswith('_')]
    except Exception as e:
        out[n] = 'ERR'
print(json.dumps(out))
try:
    print('ADD_DOC=' + str(adsk.fusion.MotionLinks.add.__doc__))
except Exception as e:
    print('ADD_DOC ERR ' + str(e)[:100])
