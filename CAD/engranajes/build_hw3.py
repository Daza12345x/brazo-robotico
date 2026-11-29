# Eje M3 (D3 x 14) + 6 arandelas M3 (ID 3.2 / OD 7 / t 0.5). Solo construye.
import math
root = component
def occ_new(nm):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = nm
    return occ
def disc(comp_name, r_out, r_in, thick, bn):
    occ = occ_new(comp_name)
    sk = occ.component.sketches.add(occ.component.xYConstructionPlane)
    c0 = adsk.core.Point3D.create(0, 0, 0)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c0, r_out)
    if r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(c0, r_in)
    prof = sk.profiles.item(0)
    for i in range(sk.profiles.count):
        if sk.profiles.item(i).profileLoops.count == (2 if r_in > 0 else 1):
            prof = sk.profiles.item(i)
            break
    ext = occ.component.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(thick), True)
    ext.add(inp)
    b = occ.component.bRepBodies.item(0)
    b.name = bn
    return round(b.volume, 4)
out = {}
out['axle'] = disc('M3_idler_axle', 0.15, 0.0, 1.4, 'M3x14_shaft')
for s in ['A1', 'A2', 'A3', 'B1', 'B2', 'B3']:
    out['W_' + s] = disc('Washer_M3_' + s, 0.35, 0.16, 0.05, 'Washer_M3_' + s)
print('HW3D ' + str(out))
