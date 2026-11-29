# Prueba de movimiento: la entrada gira y el loco/salida la siguen con su relacion.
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
def rodrigues(axis,th):
    x,y,z=axis; c=math.cos(th); s=math.sin(th); C=1.0-c
    return ((c+x*x*C,x*y*C-z*s,x*z*C+y*s),(y*x*C+z*s,c+y*y*C,y*z*C-x*s),(z*x*C-y*s,z*y*C+x*s,z*z*C))
def m33mul(A,B):
    return tuple(tuple(sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def axis_angle(R):
    tr=R[0][0]+R[1][1]+R[2][2]
    v=max(-1.0,min(1.0,(tr-1.0)/2.0))
    phi=math.acos(v); s=2.0*math.sin(phi)
    n=((R[2][1]-R[1][2])/s,(R[0][2]-R[2][0])/s,(R[1][0]-R[0][1])/s)
    return (vnorm(n),phi)
a=vnorm((0.110158,-0.993914,0.0))
e1=(-0.993914,-0.110158,0.0)
e2=vcross(a,e1)
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
def occ_near(comp_name,c):
    return min([o for o in root.allOccurrences if o.component.name==comp_name],key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2]))
o_in=occ_near('GEAR_40T_M05',c1); o_id=occ_near('GEAR_34T_M05',m); o_ou=occ_near('GEAR_40T_M05',c2)
o_pa=occ_near('G40_pinza_A',(1.0,0.0,0.0)); o_pb=occ_near('G40_pinza_B',(-1.0,0.0,0.0))
ZC=(0.0,0.0,1.0)
def spin(occ,ax,cen,deg):
    mt=occ.transform
    r0=(mt.getCell(0,0),mt.getCell(0,1),mt.getCell(0,2)); r1=(mt.getCell(1,0),mt.getCell(1,1),mt.getCell(1,2)); r2=(mt.getCell(2,0),mt.getCell(2,1),mt.getCell(2,2))
    Rt=m33mul(rodrigues(ax,math.radians(deg)),(r0,r1,r2))
    (N,Phi)=axis_angle(Rt)
    M=adsk.core.Matrix3D.create()
    M.setToRotation(Phi,adsk.core.Vector3D.create(N[0],N[1],N[2]),adsk.core.Point3D.create(0,0,0))
    M.translation=adsk.core.Vector3D.create(cen[0],cen[1],cen[2])
    occ.transform=M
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
def resid_xy(occ,c,tgt_deg,pitch,want_gap,thr):
    ref=math.radians(tgt_deg)-(pitch/2.0 if want_gap else 0.0)
    b=occ.bRepBodies.item(0); best=1e9
    for v in b.vertices:
        g=v.geometry
        u=g.x-c[0]; w=g.y-c[1]
        if u*u+w*w>thr*thr:
            d=abs(wrap(math.atan2(w,u)-ref))
            if d<best: best=d
    return best*180.0/math.pi
def interfere():
    try:
        boc=adsk.core.ObjectCollection.create()
        for o in (o_in,o_id,o_ou,o_pa,o_pb):
            for i in range(o.bRepBodies.count):
                boc.add(o.bRepBodies.item(i))
        inp=design.createInterferenceInput(boc)
        res=design.analyzeInterference(inp)
        if res is None: return 'n=0'
        vols=[]
        for i in range(res.count):
            r=res.item(i)
            vols.append(round(r.interferenceBody.volume,4))
        return 'n=%d vol=%s'%(res.count,str(vols))
    except Exception as e:
        return 'ERR '+str(e).splitlines()[0][:80]
p40=2*math.pi/40.0; p34=2*math.pi/34.0
def check_train(tag):
    r1=resid(o_in,c1,m,p40,False,0.99); r2=resid(o_id,m,c1,p34,True,0.84); r3=resid(o_ou,c2,m,p40,True,0.99)
    return tag+(' in=%.2f id=%.2f ou=%.2f'%(r1,r2,r3))
def check_pinza(tag):
    ra=resid_xy(o_pa,(1.0,0.0,0.0),180.0,p40,False,0.99); rb=resid_xy(o_pb,(-1.0,0.0,0.0),0.0,p40,True,0.99)
    return tag+(' A=%.2f B=%.2f'%(ra,rb))
out=[]
out.append(check_train('base:')+'; '+check_pinza('pinza_base:')+'; interf['+interfere()+']')
spin(o_in,a,c1,45.0); spin(o_id,a,m,-45.0*40.0/34.0); spin(o_ou,a,c2,45.0)
out.append(check_train('giro+45:')+'; interf['+interfere()+']')
spin(o_in,a,c1,22.0); spin(o_id,a,m,-22.0*40.0/34.0); spin(o_ou,a,c2,22.0)
out.append(check_train('giro+67:')+'; interf['+interfere()+']')
spin(o_in,a,c1,-67.0); spin(o_id,a,m,67.0*40.0/34.0); spin(o_ou,a,c2,-67.0)
out.append(check_train('vuelta0:')+'; interf['+interfere()+']')
spin(o_pa,ZC,(1.0,0.0,0.0),9.0); spin(o_pb,ZC,(-1.0,0.0,0.0),-9.0)
out.append(check_pinza('pinza+-9:')+'; interf['+interfere()+']')
spin(o_pa,ZC,(1.0,0.0,0.0),-9.0); spin(o_pb,ZC,(-1.0,0.0,0.0),9.0)
out.append(check_pinza('pinza_vuelta:')+'; interf['+interfere()+']')
print('MOTION '+' | '.join(out))
