# Verificacion final del tren: centros, distancias, coplanaridad, residuos.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<=-math.pi: a+=2*math.pi
    return a
a=vnorm((0.110158,-0.993914,0.0))
e1=(-0.993914,-0.110158,0.0)
e2=vcross(a,e1)
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2,(bb.minPoint.y+bb.maxPoint.y)/2,(bb.minPoint.z+bb.maxPoint.z)/2)
def resid(occ,c,tgt,pitch,want_gap,thr):
    tw=vsub(tgt,c)
    phi=math.atan2(vdot(tw,e2),vdot(tw,e1))
    ref=phi-(pitch/2.0 if want_gap else 0.0)
    b=occ.bRepBodies.item(0); best=1e9
    for v in b.vertices:
        g=v.geometry
        u=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e1); w=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e2)
        if u*u+w*w>thr*thr:
            d=abs(wrap(math.atan2(w,u)-ref))
            if d<best: best=d
    return best*180.0/math.pi
p40=2*math.pi/40.0; p34=2*math.pi/34.0
gs={}
for o in root.allOccurrences:
    if o.component.name=='GEAR_40T_M05': gs.setdefault('40',[]).append(o)
    if o.component.name=='GEAR_34T_M05': gs.setdefault('34',[]).append(o)
c1=center_of(gs['40'][0]); c2=center_of(gs['40'][1])
if math.dist(c1,(-27.4,-3.1,-0.6))>math.dist(c2,(-27.4,-3.1,-0.6)): c1,c2=c2,c1
o_in=[o for o in gs['40'] if math.dist(center_of(o),c1)<0.01][0]
o_ou=[o for o in gs['40'] if math.dist(center_of(o),c2)<0.01][0]
o_id=gs['34'][0]
cm=center_of(o_id)
rep={'c_in':[round(v,4) for v in c1],'c_id':[round(v,4) for v in cm],'c_ou':[round(v,4) for v in c2],
'd_in_id_mm':round(math.dist(c1,cm)*10,3),'d_id_ou_mm':round(math.dist(cm,c2)*10,3),
'coplanar_mm':round(abs(vdot(vsub(c2,c1),a))*10.0,3),
'res_in_deg':0.0}
mid=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
rep['res_in_deg']=round(resid(o_in,c1,mid,p40,False,0.99),3)
rep['res_id_deg']=round(resid(o_id,cm,c1,p34,True,0.84),3)
rep['res_ou_deg']=round(resid(o_ou,c2,mid,p40,True,0.99),3)
print('FINAL_OK '+json.dumps(rep))
