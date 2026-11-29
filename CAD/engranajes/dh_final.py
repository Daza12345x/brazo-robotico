# DH Craig final + FK check + TCP. Solo lectura.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vadd(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def vmul(s,a): return (s*a[0],s*a[1],s*a[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[2])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def angvec(u,v,ax):
    return math.degrees(math.atan2(vdot(vcross(u,v),ax),vdot(u,v)))
def feet(p1,d1,p2,d2):
    r=vsub(p1,p2); a=vdot(d1,d1); b=vdot(d1,d2); c=vdot(d2,d2); d=vdot(d1,r); e=vdot(d2,r); D=a*c-b*b
    if abs(D)>1e-9:
        sc=(b*e-c*d)/D; tc=(a*e-b*d)/D
        return vadd(p1,vmul(sc,d1)),vadd(p2,vmul(tc,d2))
    t=vdot(vsub(p2,p1),d1)
    f1=vadd(p1,vmul(t,d1))
    v=vsub(p2,f1); v=vsub(v,vmul(vdot(v,d2),d2))
    return f1,vadd(f1,v)
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
J1p=(-19.012,-5.45,0.0)
P2=(-19.323,-2.642,-12.9)
P3=(-24.975,-3.364,-5.868)
P4=(-30.11,-8.769,1.163)
F01,F12=feet(J1p,Z0,P2,A)
x1=vnorm(vsub(F12,F01))
O0=(J1p[0],J1p[1],-20.4)
x0=tuple(x1)
O1=tuple(F12)
d1=vdot(vsub(O1,O0),Z0)
a0=math.sqrt(vdot(vsub(F12,F01),vsub(F12,F01)))
th1=angvec(x0,x1,Z0)
def proj_plane(pt,org,n):
    v=vsub(pt,org); return vadd(pt,vmul(-vdot(v,n),n))
O2t=proj_plane(P3,O1,A)
x2=vnorm(vsub(O2t,O1))
O2=tuple(O2t)
d2=vdot(vsub(O2,O1),A)
a1=math.sqrt(vdot(vsub(O2,O1),vsub(O2,O1)))
O3t=proj_plane(P4,O2,A)
x3=vnorm(vsub(O3t,O2))
O3=tuple(O3t)
d3=vdot(vsub(O3,O2),A)
a2=math.sqrt(vdot(vsub(O3,O2),vsub(O3,O2)))
th2=angvec(x1,x2,A)
th3=angvec(x2,x3,A)
al0=angvec(Z0,A,x1)
al1=angvec(A,A,x2)
al2=angvec(A,A,x3)
TCP=(-34.17,-6.905,0.26)
zT=vnorm(vsub(TCP,O3))
xT=vnorm(A)
yT=vnorm(vcross(zT,xT))
def dh(a,al,d,th):
    ar=math.radians(al); tr=math.radians(th)
    ca=math.cos(ar); sa=math.sin(ar); ct=math.cos(tr); st=math.sin(tr)
    return [[ct,-st,0,a],[ca*ct,-ca*st,sa,-sa*d],[sa*ct,-sa*st,-ca,-ca*d],[0,0,0,1]]
def matmul(A,B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
T01=dh(a0,al0,d1,th1); T12=dh(a1,al1,d2,th2); T23=dh(a2,al2,d3,th3)
def coords_in_frame(v,org,x,y,z):
    w=vsub(v,org); return [vdot(w,x),vdot(w,y),vdot(w,z)]
y3=vnorm(vcross(A,x3))
T34=[[vdot(xT,x3),vdot(yT,x3),vdot(zT,x3),vdot(vsub(TCP,O3),x3)],[vdot(xT,y3),vdot(yT,y3),vdot(zT,y3),vdot(vsub(TCP,O3),y3)],[vdot(xT,A),vdot(yT,A),vdot(zT,A),vdot(vsub(TCP,O3),A)],[0,0,0,1]]
T05=matmul(matmul(matmul(T01,T12),T23),T34)
fk=[T05[0][3]*10,T05[1][3]*10,T05[2][3]*10]
tcpmm=[v*10 for v in TCP]
err=math.sqrt(sum((fk[i]-tcpmm[i])**2 for i in range(3)))
out={'DH_mm_deg':{'row1_J1':[round(a0*10,2),round(al0,2),round(d1*10,2),round(th1,2)],'row2_J2':[round(a1*10,2),round(al1,2),round(d2*10,2),round(th2,2)],'row3_J3':[round(a2*10,2),round(al2,2),round(d3*10,2),round(th3,2)]},'q0deg':[round(th1,2),round(th2,2),round(th3,2)],'O_mm':{'O0':[round(v*10,2) for v in O0],'O1':[round(v*10,2) for v in O1],'O2':[round(v*10,2) for v in O2],'O3':[round(v*10,2) for v in O3]},'TCP_mm':[round(v,1) for v in tcpmm],'FK_check_mm':[round(v,1) for v in fk],'FK_err_mm':round(err,3)}
print(json.dumps(out))
