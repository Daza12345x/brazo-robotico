# Miembros de MotionLinkInput y firma de createInput (solo lectura).
import json
out = {}
try:
    o = getattr(adsk.fusion, 'MotionLinkInput')
    out['MotionLinkInput'] = [v for v in dir(o) if not v.startswith('_')]
except Exception as e:
    out['MotionLinkInput'] = 'ERR'
print(json.dumps(out))
try:
    print('ML_CREATE=' + str(adsk.fusion.MotionLinks.createInput.__doc__))
except Exception as e:
    print('ML_CREATE ERR')
try:
    print('ML_SET=' + str(adsk.fusion.MotionLink.setMotionData.__doc__))
except Exception as e:
    print('ML_SET ERR')
