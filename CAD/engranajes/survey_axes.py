# Encuesta de ejes: agrupa caras cilindricas coaxiales en ejes candidatos.
# Solo lectura. Unidades cm. r en [0.06,2.5], area>0.03.
import math, json
root = component
SKIP = ('GEAR', 'G40_', 'G34_', 'G25_', 'G21_', 'Washer_', 'M2_idler', 'M3_idler', 'F2C', 'Externo3', 'GEAR40', 'GEAR34')
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def hemi(v):
    m=max(range(3),key=lambda i: abs(v[i]))
    return tuple(-x if v[m]<0 else x for x in v)
def dist_pt_line(p,lp,d):
    v=vsub(p,lp); t=vdot(v,d)
    return math.sqrt(max(0.0,vdot(v,v)-t*t)), t
faces=[]
for idx,occ in enumerate(root.allOccurrences):
    cn=occ.component.name
    if cn.startswith(SKIP): continue
    for i in range(occ.bRepBodies.count):
        b=occ.bRepBodies.item(i)
        for f in b.faces:
            if f.area<0.03: continue
            g=f.geometry
            if 'Cylinder' not in g.classType(): continue
            try:
                ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o=(g.origin.x,g.origin.y,g.origin.z)
            except Exception: continue
            n=vnorm(ax)
            if n==(0.0,0.0,0.0): continue
            if not (0.06<=r<=2.5): continue
            faces.append({'c':cn,'b':b.name,'d':[round(v,4) for v in hemi(n)],'r':round(r,4),
                          'p':[round(v,4) for v in o],'a':round(f.area,3)})
clusters=[]
for fc in faces:
    placed=False
    for cl in clusters:
        import math as _m
        d1=tuple(fc['d']); d2=tuple(cl['d'])
        dot=abs(d1[0]*d2[0]+d1[1]*d2[1]+d1[2]*d2[2])
        if dot<0.995: continue
        v=(fc['p'][0]-cl['p'][0],fc['p'][1]-cl['p'][1],fc['p'][2]-cl['p'][2])
        t=v[0]*d2[0]+v[1]*d2[1]+v[2]*d2[2]
        dist=math.sqrt(max(0.0,v[0]*v[0]+v[1]*v[1]+v[2]*v[2]-t*t))
        if dist<0.2:
            cl['members'].append([fc['c'],fc['b'],fc['r'],fc['a']])
            comps=set(m[0] for m in cl['members'])
            cl['ncomp']=len(comps)
            cl['comps']=sorted(comps)
            placed=True
            break
    if not placed:
        clusters.append({'d':fc['d'],'p':fc['p'],'members':[[fc['c'],fc['b'],fc['r'],fc['a']]],'ncomp':1,'comps':[fc['c']]})
clusters.sort(key=lambda c:(-c['ncomp'],-len(c['members'])))
print(json.dumps({'nfaces':len(faces),'nclusters':len(clusters),'clusters':clusters[:60]}))
