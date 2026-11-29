# Inventario del ensamble: ocurrencias con transformadas y cajas (unidades: cm).
import json
root = component
out = []
for occ in root.allOccurrences:
    t = occ.transform
    tr = [t.translation.x, t.translation.y, t.translation.z]
    m = [[t.asArray()[r * 4 + c] for c in range(4)] for r in range(3)]
    bodies = []
    for i in range(occ.bRepBodies.count):
        b = occ.bRepBodies.item(i)
        bb = b.boundingBox
        bodies.append({
            'body': b.name,
            'vol': round(b.volume, 4),
            'bbox': [[round(bb.minPoint.x, 4), round(bb.minPoint.y, 4), round(bb.minPoint.z, 4)],
                      [round(bb.maxPoint.x, 4), round(bb.maxPoint.y, 4), round(bb.maxPoint.z, 4)]],
        })
    meshes = []
    for i in range(occ.component.meshBodies.count):
        mb = occ.component.meshBodies.item(i)
        bb = mb.boundingBox
        meshes.append({
            'mesh': mb.name,
            'bbox': [[round(bb.minPoint.x, 4), round(bb.minPoint.y, 4), round(bb.minPoint.z, 4)],
                      [round(bb.maxPoint.x, 4), round(bb.maxPoint.y, 4), round(bb.maxPoint.z, 4)]],
        })
    out.append({
        'comp': occ.component.name,
        'vis': occ.isVisible,
        'T': [round(v, 4) for v in tr],
        'bodies': bodies,
        'meshes': meshes,
    })
print(json.dumps(out))
