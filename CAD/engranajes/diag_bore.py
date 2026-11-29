# Lista caras cilindricas del G40_in (diagnostico, solo lectura).
import math, json
root = component
o=[x for x in root.allOccurrences if x.component.name=='G40_in'][0]
out=[]
for i in range(o.bRepBodies.count):
    b=o.bRepBodies.item(i)
    for f in b.faces:
        try:
            g=adsk.fusion.Cylinder.cast(f.geometry)
        except Exception as e:
            out.append(['ERR',str(e)[:60]]); continue
        if g is None:
            continue
        ax=g.axis
        out.append([round(g.radius,4),[round(ax.x,3),round(ax.y,3),round(ax.z,3)],round(f.area,3)])
print('CYL '+json.dumps(out[:40])+' count='+str(len(out)))
print('CLASS '+str(adsk.fusion.Cylinder.__doc__)[:0])
