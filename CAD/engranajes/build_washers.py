# Crea 6 arandelas M2 (DIN125: ID 2.2 / OD 5.0 / e 0.3 mm). Solo construye.
import math
root = component
def build_washer(name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component; comp.name = name
    sk = comp.sketches.add(comp.xYConstructionPlane)
    c0 = adsk.core.Point3D.create(0, 0, 0)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, 0.25)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, 0.11)
    prof = None
    for i in range(sk.profiles.count):
        p = sk.profiles.item(i)
        if p.profileLoops.count == 2:
            prof = p
            break
    if prof is None:
        prof = sk.profiles.item(0)
    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(0.015), True)
    ext.add(inp)
    body = comp.bRepBodies.item(0); body.name = name + '_solido'
    return round(body.volume, 4)
vols = []
for i, s in enumerate(['A1', 'A2', 'A3', 'B1', 'B2', 'B3']):
    vols.append(build_washer('Washer_M2_' + s))
print('WASHERS_OK vols=' + str(vols))
