# Censo compacto: nombre, visibilidad, traslacion, cuerpos y bbox por ocurrencia.
import json
root = component
out = []
for occ in root.allOccurrences:
    bs = []
    for i in range(occ.bRepBodies.count):
        b = occ.bRepBodies.item(i)
        bb = b.boundingBox
        bs.append([b.name, round(b.volume, 3),
                   [round(bb.minPoint.x, 2), round(bb.minPoint.y, 2), round(bb.minPoint.z, 2)],
                   [round(bb.maxPoint.x, 2), round(bb.maxPoint.y, 2), round(bb.maxPoint.z, 2)]])
    t = occ.transform.translation
    out.append({'comp': occ.component.name, 'vis': occ.isVisible,
                'T': [round(t.x, 2), round(t.y, 2), round(t.z, 2)], 'bodies': bs})
print(json.dumps({'design': design.parentDocument.name if hasattr(design, 'parentDocument') else '?', 'count': len(out), 'occ': out}))
