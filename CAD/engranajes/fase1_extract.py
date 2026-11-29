# Fase1-final: ejes, pivotes, TCP. Solo lectura. Salida compacta.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def occ(i): return list(root.allOccurrences)[i]
def cyls(idx,r0,r1,amax=9e9):
    out=[]
    o=occ_by_idx(idx)
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for f in b.faces:
            if f.area<0.03: continue
            g=f.geometry
            if 'Cylinder' not in g.classType(): continue
            try: ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o0=(g.origin.x,g.origin.y,g.origin.z)
            except Exception: continue
            if not (r0<=r<=r1): continue
            out.append({'d':[round(v,4) for v in vnorm(ax)],'r':round(r,3),'p':[round(v,3) for v in o0],'a':round(f.area,2)})
    return out
def occ_by_idx(i): return list(root.allOccurrences)[i]
rep={}
rep['J1_ring']=[c for c in cyls(1,2.5,6.0) if abs(c['d'][2])>0.99][:4]
rep['J1_seat']=[c for c in cyls(0,4.5,5.5) if abs(c['d'][2])>0.99][:2]
rep['servo_shaft']={}
for idx,nm in [(4,'Sa'),(5,'Sb'),(8,'Sc'),(10,'Sd')]:
    rep['servo_shaft'][nm]=cyls(idx,0.25,0.35)[:3]
rep['horn_bore']={}
for idx,nm in [(9,'H1'),(13,'H2'),(18,'H3')]:
    rep['horn_bore'][nm]=cyls(idx,0.25,0.35)[:3]
rep['horn4_bore']=[c for c in cyls(14,0.25,0.35) if abs(c['d'][2])>0.9][:3]
rep['M_bores']=[c for c in cyls(6,1.9,2.1)+cyls(7,1.9,2.1)][:8]
rep['B_bores']=[c for c in cyls(11,1.9,2.1)+cyls(12,1.9,2.1)][:4]
rep['F2_big']=[c for c in cyls(3,1.0,2.2) if abs(c['d'][2])<0.1][:4]
rep['G1M_drum']=[c for c in cyls(15,1.0,1.2) if abs(c['d'][2])<0.1][:2]
rep['tips']={}
for idx,nm in [(24,'Ga'),(17,'Gb')]:
    try: o=occ_by_idx(idx)
    except Exception: continue
    best=[]; xmin=1e9
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for v in b.vertices:
            g=v.geometry
            if g.x<xmin: xmin=g.x
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for v in b.vertices:
            g=v.geometry
            if g.x<xmin+0.3: best.append((round(g.x,2),round(g.y,2),round(g.z,2)))
    if best:
        cx=sum(p[0] for p in best)/len(best); cy=sum(p[1] for p in best)/2 if False else sum(p[1] for p in best)/len(best); cz=sum(p[2] for p in best)/len(best)
        rep['tips'][nm]={'n':len(best),'c':[round(cx,2),round(cy,2),round(cz,2)],'xmin':round(xmin,2)}
rep['finger_pivots']=[]
cand=[]
for ii in (2,3,15,16,17,24):
    try: o=occ_by_idx(ii)
    except Exception: continue
    for i in range(o.bRepBodies.count):
        b=o.bRepBodies.item(i)
        for f in b.faces:
            g=f.geometry
            if 'Cylinder' not in g.classType(): continue
            try: ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o0=(g.origin.x,g.origin.y,g.origin.z)
            except Exception: continue
            if 0.05<=r<=0.3 and abs(ax[2])<0.2: cand.append((o.component.name,round(r,3),tuple(round(v,2) for v in o0)))
seen=set(); pairs=[]
for a in cand:
    for b in cand:
        if a>=b: continue
        import math as _m
        d=_m.sqrt(sum((x-y)**2 for x,y in zip(a[2],b[2])))
        if 1.9<=d<=2.1 and (a[0],b[0]) not in seen and (b[0],a[0]) not in seen:
            seen.add((a[0],b[0])); pairs.append([a[0],a[1],list(a[2]),b[0],b[1],list(b[2]),round(d,2)])
rep['finger_pivots']=pairs[:12]
try:
    b0=list(root.allOccurrences)[0].bRepBodies.item(0); bb=b0.boundingBox
    rep['base_bottom_z']=round(bb.minPoint.z,2)
except Exception: rep['base_bottom_z']=None
print(json.dumps(rep))
