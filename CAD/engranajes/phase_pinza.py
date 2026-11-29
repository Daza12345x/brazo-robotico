# Fasa la pareja de pinza: B gira a -4.5 deg (hueco frente a diente de A).
import math, json
root = component
occs = [o for o in root.allOccurrences if o.component.name in ('G40_pinza_A', 'G40_pinza_B')]
for o in occs:
    t = o.transform.translation
    M = adsk.core.Matrix3D.create()
    if o.component.name == 'G40_pinza_B':
        M.setToRotation(math.radians(-4.5), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    else:
        M.setToRotation(0.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    M.translation = adsk.core.Vector3D.create(t.x, t.y, t.z)
    o.transform = M
print('PINZA_OK A=0 B=-4.5')
