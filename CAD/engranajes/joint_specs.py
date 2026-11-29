# Fase 1: ejes J1..J4, tornillo M3, puntas G3M, pivotes de dedos. Solo lectura.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def hemi(v):
    m=max(range(3),key=lambda i: abs(v[i])); return tuple(-x if v[m]<0 else x for x in v)
def occ_by_idx(i):
    return list(root.allOccurrences)[i]
out={}
def cyls(idxs,r0,r1,amin=0.03):
    res=[]
    for ii in idxs:
        try: occ=occ_by_idx(ii)
        except Exception: continue
        for i in range(occ.bRepBodies.count):
            b=occ.bRepBodies.item(i)
            for f in b.faces:
                if f.area<amin: continue
                g=f.geometry
                if 'Cylinder' not in g.classType(): continue
                try: ax=(g.axis.x,g.axis.y,g.axis.z); r=g.radius; o=(g.origin.x,g.origin.y,g.origin.z)
                except Exception: continue
                n=vnorm(ax)
                if not (r0<=r<=r1): continue
                res.append({'i':ii,'c':occ.component.name,'d':[round(v,4) for v in hemi(n)],'r':round(r,4),'p':[round(v,3) for v in o],'a':round(f.area,2)})
    return res
SERVO={4:'S_a',5:'S_b',8:'S_c',10:'S_d'}
out['servo_shafts']={}
for idx,nm in SERVO.items():
    out['servo_shafts'][nm]=[c for c in cyls([idx],0.25,0.35) if abs(c['d'][0])+abs(c['d'][1])>0.5 or True][:6]
out['horn_bores']={}
for idx,nm in [(9,'H_1'),(13,'H_2'),(18,'H_3')]:
    out['horn_bores'][nm]=[c for c in cyls([idx],0.25,0.35) if abs(c['d'][2])<0.5][:6]
out['horn4_bore']=[c for c in cyls([14],0.2,0.35) if abs(c['d'][2])>0.9][:6]
out['ring_J1']=[c for c in cyls([1],2.5,6.0) if abs(c['d'][2])>0.9][:6]
out['seat_J1']=[c for c in cyls([0],4.0,6.0) if abs(c['d'][2])>0.9][:4]
out['M_link_bores']=[c for c in cyls([6,7],1.9,2.1) if abs(c['d'][0])+abs(c['d'][1])>0.5][:10]
out['M_link_small']=[c for c in cyls([6,7],0.07,0.5) for c_ in [c] if abs(c['d'][2])<0.1][:20]
out['B_rocker_bores']=[c for c in cyls([11,12],1.9,2.1)][:8]
out['F2_big']=[c for c in cyls([3],1.0,2.1) if abs(c['d'][2])<0.1][:8]
out['G1M_drum']=[c for c in cyls([15],1.0,1.2) if abs(c['d'][2])<0.1][:4]
def planes(idxs,amin=0.2):
    res=[]
    for ii in idxs:
        try: occ=occ_by_idx(ii)
        except Exception: continue
        for i in range(occ.bRepBodies.count):
            b=occ.bRepBodies.item(i)
            for f in b.faces:
                if f.area<amin: continue
                g=f.geometry
                if 'Plane' not in g.classType(): continue
                try:
                    ok,n=f.evaluator.getNormalAtPoint(f.pointOnFace)
                    if not ok: continue
                    p=f.pointOnFace
                    res.append({'i':ii,'c':occ.component.name,'n':[round(n.x,3),round(n.y,3),round(n.z,3)],'p':[round(p.x,2),round(p.y,2),round(p.z,2)],'a':round(f.area,2)})
                except Exception: pass
    return res
out['G3M_faces']=planes([17,24],0.2)
out['F1_faces']=planes([2],1.0)
print(json.dumps(out))
