# Planos actuales de los 5 engranajes + mejor candidato a taladro.
import math, json
root = component
a = (0.110158, -0.993914, 0.0)
def dot(u, v): return u[0]*v[0]+u[1]*v[1]+u[2]*v[2]
for name in ('G40_in', 'G34_idler', 'G40_ou', 'G40_pinza_A', 'G40_pinza_B'):
    for o in [x for x in root.allOccurrences if x.component.name == name]:
        t = o.transform.translation
        b = o.bRepBodies.item(0)
        ns = []
        cyls = []
        for f in b.faces:
            try:
                g = adsk.core.Cylinder.cast(f.geometry)
            except Exception:
                g = None
            if g is None:
                continue
            ax = g.axis
            cyls.append([round(g.radius, 4), [round(ax.x,3), round(ax.y,3), round(ax.z,3)], round(abs(dot((ax.x,ax.y,ax.z),a)),4)])
            if f.area > 1.5:
                ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
                if ok: ns.append([round(n.x,3), round(n.y,3), round(n.z,3)])
        print('%s @%.2f,%.2f,%.2f normals=%s cyls=%s' % (name, t.x, t.y, t.z, str(ns[:2]), json.dumps(cyls[:6])))
