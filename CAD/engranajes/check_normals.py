# Mide normales de caras planas grandes de los engranajes colocados.
import math
root = component
for name in ('GEAR_40T_M05', 'GEAR_34T_M05', 'G40_pinza_A'):
    for o in root.allOccurrences:
        if o.component.name != name:
            continue
        t = o.transform.translation
        b = o.bRepBodies.item(0)
        ns = []
        for f in b.faces:
            if f.area > 1.5:
                ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
                if ok:
                    ns.append((round(n.x, 4), round(n.y, 4), round(n.z, 4), round(f.area, 3)))
        print('%s @%.2f,%.2f,%.2f normals=%s' % (name, t.x, t.y, t.z, str(ns[:4])))
