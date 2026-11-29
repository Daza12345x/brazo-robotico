# Encuesta de transformadas completas y cajas de piezas clave (solo lectura).
import json
root = component
want = ('GEAR', 'GEAR_40T_M05', 'GEAR_34T_M05', 'G40_pinza_B', 'mg996_arm_round',
        'F1', 'F2', 'M1', 'M2', 'G1M', 'G2M', 'G3M', 'mg996R', 'F2C')
out = []
for idx, occ in enumerate(root.allOccurrences):
    if occ.component.name not in want:
        continue
    t = occ.transform.translation
    bbs = []
    for i in range(occ.bRepBodies.count):
        b = occ.bRepBodies.item(i)
        bb = b.boundingBox
        bbs.append([b.name, [round(bb.minPoint.x, 4), round(bb.minPoint.y, 4), round(bb.minPoint.z, 4)],
                    [round(bb.maxPoint.x, 4), round(bb.maxPoint.y, 4), round(bb.maxPoint.z, 4)]])
    out.append({'i': idx, 'comp': occ.component.name, 'vis': occ.isVisible,
                'T': [round(t.x, 4), round(t.y, 4), round(t.z, 4)],
                'M': [round(v, 6) for v in occ.transform.asArray()], 'bodies': bbs})
print(json.dumps(out))
