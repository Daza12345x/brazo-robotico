# Estado final: residuos por pareja e interferencia por pareja.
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
def occ_near(comp_name,c):
    return min([o for o in root.allOccurrences if o.component.name==comp_name],key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2]))
def center_of(o):
    b=o.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2.0,(bb.minPoint.y+bb.maxPoint.y)/2.0,(bb.minPoint.z+bb.maxPoint.z)/2.0)
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
o_in=occ_near('GEAR_40T_M05',c1); o_id=occ_near('G34_idler',m); o_ou=occ_near('GEAR_40T_M05',c2)
o_pa=occ_near('G40_pinza_A',(1.0,0.0,0.0)); o_pb=occ_near('G40_pinza_B',(-1.0,0.0,0.0))
p40=2*math.pi/40.0; p34=2*math.pi/34.0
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
def resid_xy(occ,c,tdeg,pitch,want_gap,thr):
    ref=math.radians(tdeg)-(pitch/2.0 if want_gap else 0.0)
    b=occ.bRepBodies.item(0); best=1e9
    for v in b.vertices:
        g=v.geometry; u=g.x-c[0]; w=g.y-c[1]
        if u*u+w*w>thr*thr:
            d=abs(wrap(math.atan2(w,u)-ref))
            if d<best: best=d
    return best*180.0/math.pi
def pair_interf(oA,oB):
    try:
        boc=adsk.core.ObjectCollection.create()
        for o in (oA,oB):
            for i in range(o.bRepBodies.count): boc.add(o.bRepBodies.item(i))
        res=design.analyzeInterference(design.createInterferenceInput(boc))
        if res is None: return 'n=0'
        return 'n=%d vol=%s'%(res.count,str([round(res.item(i).interferenceBody.volume,4) for i in range(res.count)]))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:60]
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou)
rep={'d_in_id_mm':round(math.dist(cc1,cm)*10,3),'d_id_ou_mm':round(math.dist(cm,cc2)*10,3),
'r_in':round(resid(o_in,cc1,cm,p40,False,0.99),2),'r_id':round(resid(o_id,cm,cc1,p34,True,0.84),2),'r_ou':round(resid(o_ou,cc2,cm,p40,True,0.99),2),
'r_A':round(resid_xy(o_pa,(1.0,0.0,0.0),180.0,p40,False,0.99),2),'r_B':round(resid_xy(o_pb,(-1.0,0.0,0.0),0.0,p40,True,0.99),2),
'if_in_id':pair_interf(o_in,o_id),'if_id_ou':pair_interf(o_id,o_ou),'if_AB':pair_interf(o_pa,o_pb)}
print('ESTADO_OK '+json.dumps(rep))
