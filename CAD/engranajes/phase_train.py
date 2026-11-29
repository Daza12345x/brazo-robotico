# Fasa los 3 engranajes del tren (correccion por valor absoluto) y verifica.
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
a=vnorm((0.110158,-0.993914,0.0))
e1=(-0.993914,-0.110158,0.0)
e2=vcross(a,e1)
c1=((-28.915+-25.8869)/2.0,(-3.3557+-2.8238)/2.0,(-2.1078+0.9168)/2.0)
c2raw=((-32.1385+-29.1798)/2.0,(-4.0752+-3.5509)/2.0,(-0.3145+2.6402)/2.0)
off=vdot(vsub(c2raw,c1),a)
c2=(c2raw[0]-off*a[0],c2raw[1]-off*a[1],c2raw[2]-off*a[2])
m=((c1[0]+c2[0])/2.0,(c1[1]+c2[1])/2.0,(c1[2]+c2[2])/2.0)
def set_mat(occ,R,t):
    mt=adsk.core.Matrix3D.create()
    for i in range(3):
        for j in range(3): mt.setCell(i,j,R[i][j])
    mt.translation=adsk.core.Vector3D.create(t[0],t[1],t[2])
    occ.transform=mt
def occ_near(comp_name,c):
    return min([o for o in root.allOccurrences if o.component.name==comp_name],key=lambda o: abs(o.transform.translation.x-c[0])+abs(o.transform.translation.y-c[1])+abs(o.transform.translation.z-c[2]))
def tip_angles(occ,c,thr):
    angs=[]; b=occ.bRepBodies.item(0)
    for v in b.vertices:
        g=v.geometry
        u=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e1); w=vdot((g.x-c[0],g.y-c[1],g.z-c[2]),e2)
        if u*u+w*w>thr*thr: angs.append(math.atan2(w,u))
    return angs
def align(occ,c,tgt,pitch,want_gap,thr):
    tw=vsub(tgt,c)
    phi=math.atan2(vdot(tw,e2),vdot(tw,e1))
    ref=phi-(pitch/2.0 if want_gap else 0.0)
    tips=tip_angles(occ,c,thr)
    tstar=min(tips,key=lambda t: abs(wrap(t-ref)))
    rho=-wrap(tstar-ref)
    Ra=rodrigues(a,rho)
    mt=occ.transform
    Rcur=((mt.getCell(0,0),mt.getCell(0,1),mt.getCell(0,2)),(mt.getCell(1,0),mt.getCell(1,1),mt.getCell(1,2)),(mt.getCell(2,0),mt.getCell(2,1),mt.getCell(2,2)))
    set_mat(occ,m33mul(Ra,Rcur),(mt.translation.x,mt.translation.y,mt.translation.z))
    return rho
p40=2*math.pi/40.0; p34=2*math.pi/34.0
o_in=occ_near('GEAR_40T_M05',c1); o_id=occ_near('GEAR_34T_M05',m); o_ou=occ_near('GEAR_40T_M05',c2)
r_in=align(o_in,c1,m,p40,False,0.99)
r_id=align(o_id,m,c1,p34,True,0.84)
r_ou=align(o_ou,c2,m,p40,True,0.99)
def center_of(occ):
    b=occ.bRepBodies.item(0); bb=b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2, (bb.minPoint.y+bb.maxPoint.y)/2, (bb.minPoint.z+bb.maxPoint.z)/2)
cc1=center_of(o_in); cm=center_of(o_id); cc2=center_of(o_ou)
rep={'d_in_id':round(math.dist(cc1,cm),4),'d_id_ou':round(math.dist(cm,cc2),4),'d_in_ou':round(math.dist(cc1,cc2),4),
'coplanar_mm':round(abs(vdot(vsub(cc2,cc1),a))*10.0,3),
'fase_deg':[round(r_in*180/math.pi,3),round(r_id*180/math.pi,3),round(r_ou*180/math.pi,3)]}
print('PHASE_OK '+json.dumps(rep))
