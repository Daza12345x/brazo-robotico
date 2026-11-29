# Corrige el grosor del G40 nuevo con la misma llamada que usa scale_body del Add-in.
root = component
target = None
for i in range(root.bRepBodies.count):
    b = root.bRepBodies.item(i)
    if b.name == 'G40_pinza_B_solido':
        target = b
        break
if target is None:
    for occ in root.allOccurrences:
        for i in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(i)
            if b.name == 'G40_pinza_B_solido':
                target = b
                break
        if target is not None:
            break
bodies = adsk.core.ObjectCollection.create()
bodies.add(target)
anchor = adsk.core.Point3D.create(0, 0, 0)
scales = root.features.scaleFeatures
inp = scales.createInput(bodies, anchor, adsk.core.ValueInput.createByReal(1.0), adsk.core.ValueInput.createByReal(1.0), adsk.core.ValueInput.createByReal(2.0))
scales.add(inp)
bb = target.boundingBox
print('FIX_OK zsize=' + str(round(bb.maxPoint.z - bb.minPoint.z, 4)) + ' vol=' + str(round(target.volume, 4)))
