# Ejes por ocurrencia + caras planas de F/G para TCP. Solo lectura.
import math, json
root = component
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
CYL=[]; PLN=[]
for idx,occ in enumerate(root.allOccurrences):
    cn=occ.component.name
    for i in range(occ.bRepBodies.count):
        b=occ.bRepBodies.item(i)
        for f in b.faces:
            g=f.geometry
            gt=g.classType()
            if 'Cylinder' in gt and f.area>0.03:
                try:
                    ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o=(g.origin.x,g.origin.y,g.origin.z)
                except Exception: continue
                n=vnorm(ax)
                if n==(0.0,0.0,0.0): continue
                if not (0.06<=r<=6.0): continue
                CYL.append({'i':idx,'c':cn,'b':b.name,'d':[round(v,4) for v in n],'r':round(r,4),
                            'p':[round(v,4) for v in o],'a':round(f.area,2)})
            elif 'Plane' in gt and cn in ('F1','F2','G1M','G2M','G3M') and f.area>1.0:
                try:
                    ok,n=f.evaluator.getNormalAtPoint(f.pointOnFace)
                    if not ok: continue
                    p=f.pointOnFace
                    PLN.append({'i':idx,'c':cn,'n':[round(n.x,3),round(n.y,3),round(n.z,3)],
                                'p':[round(p.x,2),round(p.y,2),round(p.z,2)],'a':round(f.area,2)})
                except Exception: pass
print(json.dumps({'cyl':CYL,'pln':PLN}))
