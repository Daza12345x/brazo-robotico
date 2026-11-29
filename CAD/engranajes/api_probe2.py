# Sonda API: miembros de AsBuiltJointInput, firma de motionLinks.createInput.
import json
rep = {}
try:
    o = getattr(adsk.fusion, 'AsBuiltJointInput')
    rep['AsBuiltJointInput'] = [v for v in dir(o) if not v.startswith('_')]
except Exception as e:
    rep['AsBuiltJointInput'] = 'ERR ' + str(e)[:80]
for cls_name in ('AsBuiltJoints', 'MotionLinks', 'JointGeometry'):
    try:
        o = getattr(adsk.fusion, cls_name)
        rep[cls_name] = [v for v in dir(o) if not v.startswith('_')]
    except Exception as e:
        rep[cls_name] = 'ERR ' + str(e)[:80]
try:
    rep['createInput_doc'] = str(adsk.fusion.AsBuiltJoints.createInput.__doc__)
except Exception as e:
    rep['createInput_doc'] = 'ERR ' + str(e)[:80]
try:
    rep['MLcreateInput_doc'] = str(root.motionLinks.createInput.__doc__)
except Exception as e:
    rep['MLcreateInput_doc'] = 'ERR ' + str(e)[:80]
print('API_PROBE ' + json.dumps(rep))
