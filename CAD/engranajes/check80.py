# Verifica planos y fase del tren m0.8 (solo lectura).
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<=-math.pi: a+=2*math.pi
    return a
a=vnorm((0.110158,-0.993914,0.0))
e1=(-0.993914,-0.110158,0.0)
e2=vcross(a,e1)
def center_of(nm):
    o=[x for x in root.allOccurrences if x.component.name==nm][0]
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
def normal_of(nm):
    o=[x for x in root.allOccurrences if x.component.name==nm][0]
    b=o.bRepBodies.item(0); best=None
    for f in b.faces:
        if f.area>1.0:
            ok,n=f.evaluator.getNormalAtPoint(f.pointOnFace)
            if ok and (best is None or f.area>best[1]): best=([round(n.x,3),round(n.y,3),round(n.z,3)],f.area)
    return best[0] if best else None
def resid(nm,c,tgt,pitch,want_gap,thr):
    o=[x for x in root.allOccurrences if x.component.name==nm][0]
    tw=vsub(tgt,c)
    phi=math.atan2(vdot(tw,e2),vdot(tw,e1))
    ref=phi-(pitch/2.0 if want_gap else 0.0)
    b=o.bRepBodies.item(0); best=1e9
    for v in b.vertices:
        g=v.geometry
        u=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e1); w=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e2)
        if u*u+w*w>thr*thr:
            d=abs(wrap(math.atan2(w,u)-ref))
            if d<best: best=d
    return round(best*180.0/math.pi,2)
c1=center_of('G25_in'); cm=center_of('G21_idler'); c2=center_of('G25_ou')
p25=2*math.pi/25.0; p21=2*math.pi/21.0
rep={'n_in':normal_of('G25_in'),'n_id':normal_of('G21_idler'),'n_ou':normal_of('G25_ou')}
rep['r_in']=resid('G25_in',c1,cm,p25,False,0.99)
rep['r_id']=resid('G21_idler',cm,c1,p21,True,0.84)
rep['r_ou']=resid('G25_ou',c2,cm,p25,True,0.99)
ca=center_of('G25_pinza_A'); cb=center_of('G25_pinza_B')
ra=resid('G25_pinza_A',ca,cb,p25,False,0.99)
rb=resid('G25_pinza_B',cb,ca,p25,True,0.99)
rep['r_AB']=[ra,rb]
print('CHECK80 '+json.dumps(rep))
