# Bboxes y traslaciones de todos los componentes. Solo lectura.
import json
root = component
rep = {}
for nm in sorted(set(o.component.name for o in root.allOccurrences)):
    occs = [o for o in root.allOccurrences if o.component.name == nm]
    o = occs[0]
    t = o.transform.translation
    try:
        if o.bRepBodies.count == 0:
            bb = None
        else:
            xs, ys, zs = [], [], []
            for i in range(o.bRepBodies.count):
                b = o.bRepBodies.item(i); bmin = b.boundingBox
                xs += [bmin.minPoint.x, bmin.maxPoint.x]
                ys += [bmin.minPoint.y, bmin.maxPoint.y]
                zs += [bmin.minPoint.z, bmin.maxPoint.z]
            bb = [[round(min(xs),3),round(min(ys),3),round(min(zs),3)],[round(max(xs),3),round(max(ys),3),round(max(zs),3)]]
    except Exception as e:
        bb = 'ERR '+str(e)[:40]
    rep[nm] = {'trasl': [round(t.x,3),round(t.y,3),round(t.z,3)], 'bbox': bb}
print('ZONES ' + json.dumps(rep))
