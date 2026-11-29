# DH Fase 1 FINAL: verifica ejes, calcula DH, TCP y FK. Solo lectura.
import math, json
root = component
def vsub(a,b):
    return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def vadd(a,b):
    return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def vmul(s,a):
    return (s*a[0], s*a[1], s*a[2])
def vdot(a,b):
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[2])
def vnorm(a):
    n=math.sqrt(vdot(a,a))
    if n>0:
        return (a[0]/n,a[1]/n,a[2]/n)
    return (0.0,0.0,0.0)
def angvec(u,v,ax):
    return math.degrees(math.atan2(vdot(vcross(u,v),ax),vdot(u,v)))
def occ(idx):
    return list(root.allOccurrences)[idx]
def cyls(idx,r0,r1,amin=0.05):
    out=[]
    o=occ(idx)
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for f in b.faces:
            if f.area<amin:
                continue
            g=f.geometry
            if 'Cylinder' not in g.classType():
                continue
            try:
                ax=(g.axis.x,g.axis.y,g.axis.z)
                r=g.radius
                o0=(g.origin.x,g.origin.y,g.origin.z)
            except Exception:
                continue
            if r<r0 or r>r:
                continue
            out.append({'d':vnorm(ax),'r':round(r,4),'p':[round(v,3) for v in o0]})
    return out
def feet(p1,d1,p2,d2):
    r=vsub(p1,p2)
    a=vdot(d1,d1); b=vdot(d1,d2); c=vdot(d2,d2); d=vdot(d1,r); e=vdot(d2,r)
    D=a*c-b*b
    if abs(D)>1e-9:
        sc=(b*e-c*d)/D
        tc=(a*e-b*d)/D
        return (vadd(p1,vmul(sc,d1)),vadd(p2,vmul(tc,d2)))
    t=vdot(vsub(p2,p1),d1)
    f1=vadd(p1,vmul(t,d1))
    v=vsub(p2,f1)
    v=vsub(v,vmul(vdot(v,d2),d2))
    return (f1,vadd(f1,v))
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
rep={}
rep['J1_ring']=[(c['d'],c['r'],c['p']) for c in cyls(1,2.5,6.0) if abs(c['d'][2])>0.99][:4]
rep['servo']={}
for nm,ii in [('Sa',4),('Sb',5),('Sc',8),('Sd',10)]:
    rep['servo_'+nm]=cyls(ii,0.25,0.35)
rep['horn']={}
for nm,ii in [('H1',9),('H2',13),('H3',18)]:
    rep['horn_'+nm]=cyls(ii,0.2,0.35)
rep['horn4']=[c for c in cyls(14,0.2,0.35) if abs(c['d'][2])>0.99]
rep['M_bores']=[c for ii in (6,7) for c in cyls(ii,1.9,2.1)][:8]
rep['F_big']=[c for c in cyls(2,0.9,2.2) if abs(c['d'][2])<0.1][:8]
rep['G1M']=cyls(15,1.0,1.2)
tips={}
for nm,ii in [('Ga',24),('Gb',17)]:
    o=occ(ii); xs=[]
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for v in b.vertices:
            g=v.geometry
            xs.append((g.x,g.y,g.z))
    xmin=min(p[0] for p in xs)
    sel=[p for p in xs if p[0]<xmin+0.3]
    n=len(sel)
    cx=sum(p[0] for p in sel)/n; cy=sum(p[1] for p in sel)/n; cz=sum(p[2] for p in sel)/n
    tips[nm]={'n':n,'c':[round(cx,2),round(cy,2),round(cz,2)],'xmin':round(xmin,2)}
rep['tips']=tips
piv=[]
cands=[]
for ii in (2,3,15,16,17,24):
    o=occ(ii)
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for f in b.faces:
            g=f.geometry
            if 'Cylinder' not in g.classType():
                continue
            try:
                ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o0=(g.origin.x,g.origin.y,g.origin.z)
            except Exception:
                continue
            if 0.05<=r<=0.3 and abs(ax[2])<0.2:
                cands.append((o.component.name,round(r,3),(round(o0[0],2),round(o0[1],2),round(o0[2],2))))
seen=set()
for a in cands:
    for b in cands:
        if a>=b:
            continue
        import math as _m
        d=_m.sqrt(sum((x-y)**2 for x,y in zip(a[2],b[2])))
        if 1.9<=d<=2.1 and (a[0],b[0]) not in seen and (b[0],a[0]) not in seen:
            seen.add((a[0],b[0]))
            piv.append([a[0],a[1],list(a[2]),b[0],b[1],list(b[2]),round(d,2)])
rep['finger_pivots']=piv[:8]
print(json.dumps(rep))
