# Prueba minima: solo trasladar G40_pinza_B a (-1,0,0) sin tocar rotacion.
root = component
occ = [o for o in root.allOccurrences if o.component.name == 'G40_pinza_B'][0]
m = occ.transform
m.translation = adsk.core.Vector3D.create(-1.0, 0.0, 0.0)
occ.transform = m
bb = occ.bRepBodies.item(0).boundingBox
print('MOVE_OK cx=' + str(round((bb.minPoint.x + bb.maxPoint.x) / 2, 4)))
