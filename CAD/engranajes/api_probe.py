# Introspeccion de API disponible (solo lectura).
import json
print('MATRIX=' + json.dumps([x for x in dir(adsk.core.Matrix3D) if not x.startswith('_')]))
print('JOINTS=' + json.dumps([x for x in dir(adsk.fusion.Joints) if not x.startswith('_')][:40]))
print('JINPUT=' + json.dumps([x for x in dir(adsk.fusion.JointInput) if not x.startswith('_')][:60]))
print('JGEO=' + json.dumps([x for x in dir(adsk.fusion.JointGeometry) if not x.startswith('_')][:40]))
