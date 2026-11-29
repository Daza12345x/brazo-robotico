# Diagnostico del 40T de entrada: normal real, histograma de puntas, centro.
import math, json
root = component
c1 = ((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
cands = [o for o in root.allOccurrences if o.component.name == 'GEAR_40T_M05']
info = []
for o in cands:
    b = o.bRepBodies.item(0); bb = b.boundingBox
    cx = (bb.minPoint.x+bb.maxPoint.x)/2; cy = (bb.minPoint.y+bb.maxPoint.y)/2; cz = (bb.minPoint.z+bb.maxPoint.z)/2
    ns = []
    for f in b.faces:
        if f.area > 1.5:
            ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
            if ok: ns.append([round(n.x,3), round(n.y,3), round(n.z,3)])
    angs = []
    for v in b.vertices:
        g = v.geometry
        dx = g.x-cx; dy = g.y-cy; dz = g.z-cz
        r = math.sqrt(dx*dx+dy*dy)
        if r > 0.99: angs.append(round(math.atan2(dy,dx)*180.0/math.pi,1))
    angs.sort()
    info.append({'T': [round(o.transform.translation.x,3), round(o.transform.translation.y,3), round(o.transform.translation.z,3)],
                 'c': [round(cx,3), round(cy,3), round(cz,3)], 'normals': ns[:4], 'ntips': len(angs), 'angs': angs[:45]})
print(json.dumps(info))
