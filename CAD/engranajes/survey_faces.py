# Levanta caras planas y cilindricas de cuerno y piezas de muneca (solo lectura).
import json, math
root = component
targets = []
for idx, occ in enumerate(root.allOccurrences):
    if occ.component.name in ('mg996_arm_round', 'F2', 'M1', 'M2', 'G1M'):
        targets.append((idx, occ))
out = []
for idx, occ in targets:
    R = occ.transform.asArray()
    faces = []
    for i in range(occ.bRepBodies.count):
        b = occ.bRepBodies.item(i)
        for f in b.faces:
            g = f.geometry
            gt = g.classType()
            if 'Plane' in gt:
                ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
                p = f.pointOnFace
                if ok and f.area > 0.3:
                    faces.append({'k': 'P', 'n': [round(n.x, 4), round(n.y, 4), round(n.z, 4)],
                                  'p': [round(p.x, 4), round(p.y, 4), round(p.z, 4)], 'a': round(f.area, 3)})
            elif 'Cylinder' in gt:
                ax = g.axis
                r = g.radius
                if 0.08 < r < 1.3:
                    o = g.origin
                    faces.append({'k': 'C', 'ax': [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)],
                                  'r': round(r, 4),
                                  'p': [round(o.x, 4), round(o.y, 4), round(o.z, 4)], 'a': round(f.area, 3)})
    out.append({'i': idx, 'comp': occ.component.name, 'faces': faces})
print(json.dumps(out))
