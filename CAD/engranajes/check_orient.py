# Verifica la orientacion real del 40T de entrada (radianes vs grados).
root = component
occ = [o for o in root.allOccurrences if o.component.name == 'GEAR_40T_M05' and abs(o.transform.translation.x + 27.401) < 0.05][0]
bb = occ.bRepBodies.item(0).boundingBox
sx = bb.maxPoint.x - bb.minPoint.x
sy = bb.maxPoint.y - bb.minPoint.y
sz = bb.maxPoint.z - bb.minPoint.z
print('BBOX_OK sx=%.4f sy=%.4f sz=%.4f' % (sx, sy, sz))
for f in occ.bRepBodies.item(0).faces:
    if f.area > 2.0:
        ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
        if ok:
            print('FACE n=%.4f,%.4f,%.4f area=%.3f' % (n.x, n.y, n.z, f.area))
