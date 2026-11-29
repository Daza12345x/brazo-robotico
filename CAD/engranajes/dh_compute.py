# DH Craig + verificacion FK(q0)==TCP. Solo lectura.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vadd(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def vmul(s,a): return (s*a[0],s*a[1],s*a[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[2])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<=-math.pi: a+=2*math.pi
    return a
def feet(p1,d1,p2,d2):
    r=vsub(p1,p2); a=vdot(d1,d1); b=vdot(d1,d2); c=vdot(d2,d2); d=vdot(d1,r); e=vdot(d2,r); D=a*c-b*b
    if abs(D)>1e-9:
        sc=(b*e-c*d)/D; tc=(a*e-b*d)/D
        return vadd(p1,vmul(sc,d1)),vadd(p2,vmul(tc,d2))
    t=vdot(vsub(p2,p1),d1)
    f1=vadd(p1,vmul(t,d1))
    return f1,vadd(p1,vmul(t,d1))
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
L1p=(-19.323,-2.642,-12.9); L1d=A
L2p=(-24.975,-3.364,-5.868); L2d=A
L3p=(-30.11,-8.769,1.163); L3d=A
J1p=(-19.012,-5.45,0.0); J1d=(0.0,0.0,1.0)
def angvec(u,v,ax):
    return math.atan2(vdot(vcross(u,v),ax),vdot(u,v))
F01,F12=feet(J1p,J1d,L1p,L1d)
x0=vnorm(vsub(F12,F01))
O0=(J1p[0],J1p[1],-20.4)
x0=vnorm([F12[0]-O0[0],F12[1]-O0[1],0.0])
O1=tuple(F12); x1=vnorm(vsub(F12,F01))
th1=math.degrees(angvec(x0,x1,Z0))
o2raw,tmp=feet(L1p,L1d,L2p,L2d)
Fb,Fa=feet(L1p,L1d,L2p,L2d)
x2=vnorm(vsub(Fb,Fa)); O2=tuple(Fb)
d2=vdot(vsub(O2,O1),L1d); a1=math.sqrt(vdot(vsub(O2,Fa),vsub(O2,Fa)))
Fb2,Fa2=feet(L2p,L2d,L3p,L3d)
x3=vnorm(vsub(Fb2,Fa2)); O3=tuple(Fb2)
d3=vdot(vsub(O3,O2),L2d); a2=math.sqrt(vdot(vsub(O3,Fa2),vsub(O3,Fa2)))
th2=math.degrees(angvec(x1,x2,L1d))
th3=math.degrees(angvec(x2,x3,L2d))
al0=math.degrees(angvec(Z0,L1d,x1)); al1=math.degrees(angvec(L1d,L2d,x2)); al2=math.degrees(angvec(L2d,L3d,x3))
d1=vdot(vsub(O1,O0),Z0)
TCP=(-34.175,-6.905,0.26)
def dh(a,al,d,th):
    ar=math.radians(al); tr=math.radians(th); ca=math.cos(ar); sa=math.sin(ar); ct=math.cos(tr); st=math.sin(tr)
    return [[ct,-st,0,a],[ca*ct,-ca*st,sa,-sa*d],[sa*ct,-sa*st,-ca,-ca*d],[0,0,0,1]]
def mm(T):
    def row(i,j): return T[i][j]
    return T
def matmul(A,B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
T01=dh(math.sqrt(vdot(vsub(O1,F01),vsub(O1,F01))),al0,d1,th1)
T12=dh(a1,al1,d2,th2)
T23=dh(a2,al2,d3,th3)
def frame_mat(x,y,z,o):
    return [[x[0],y[0],z[0],o[0]],[x[1],y[1],z[1],o[1]],[x[2],y[2],z[2],o[2]],[0,0,0,1]]
y1f=vcross(Z0,x0); y1f=vnorm(y1f); F0=frame_mat(x0,y1f,Z0,O0)
y1=vcross(L1d,x1); y1=vnorm(y1); F1m=frame_mat(x1,y1,L1d,O1)
y2=vcross(L2d,x2); y2=vnorm(y2); F2m=frame_mat(x2,y2,L2d,O2)
y3=vcross(L3d,x3); y3=vnorm(y3); F3m=frame_mat(x3,y3,L3d)
def matinvT(M):
    R=[[M[0][0],M[0][1],M[0][2]],[M[1][0],M[1][1],M[1][2]],[M[2][0],M[2][1],M[2][2]]]
    Rt=[[R[j][i] for j in range(3)] for i in range(3)]
    p=[M[0][3],M[1][3],M[2][3]]
    q=[-(Rt[0][0]*p[0]+Rt[0][1]*p[1]+Rt[0][2]*p[2]),-(Rt[1][0]*p[0]+Rt[1][1]*p[1]+Rt[1][2]*p[2]),-(Rt[2][0]*p[0]+Rt[2][1]*p[1]+Rt[2][2]*p[2])]
    return [[Rt[0][0],Rt[0][1],Rt[0][2],q[0]],[Rt[1][0],Rt[1][1],Rt[1][2],q[1]],[Rt[2][0],Rt[2][1],Rt[2][2],q[2]],[0,0,0,1]]
iF3=matinvT(F3m)
pl=[TCP[0]-O3[0],TCP[1]-O3[1],TCP[2]-O3[2]]
pt=[iF3[0][0]*pl[0]+iF3[0][1]*pl[1]+iF3[0][2]*pl[2]+iF3[0][3],iF3[1][0]*pl[0]+iF3[1][1]*pl[1]+iF3[1][2]*pl[2]+iF3[1][3],iF3[2][0]*pl[0]+iF3[2][1]*pl[1]+iF3[2][2]*pl[2]+iF3[2][3]]
xT=vnorm(L3d)
zT=vnorm(vsub(TCP,O3))
yT=vcross(zT,xT); yT=vnorm(yT)
xT2=vcross(yT,zT); xT2=vnorm(xT2)
T34=[[xT[0],yT[0],zT[0],pt[0]],[xT[1],yT[1],zT[1],pt[1]],[xT[2],yT[2],zT[2],pt[2]],[0,0,0,1]]
T05=matmul(matmul(matmul(T01,T12),T23),T34)
fk=[T05[0][3]*10,T05[1][3]*10,T05[2][3]*10]
tcpmm=[v*10 for v in TCP]
err=math.sqrt(sum((fk[i]-tcpmm[i])**2 for i in range(3)))
out={'axes':{'J1':list(J1p),'J2':list(L1p),'J3':list(L2p),'J4':list(L3p)},
'DH_mm_deg':{'row1':[round(math.sqrt(vdot(vsub(O1,F01),vsub(O1,F01)))*10,2),round(al0,2),round(d1*10,2),round(th1,2)],
'row2':[round(a1*10,2),round(al1,2),round(d2*10,2),round(th2,2)],
'row3':[round(a2*10,2),round(al2,2),round(d3*10,2),round(th3,2)]},
'q0deg':[round(th1,2),round(th2,2),round(th3,2)],
'TCP_mm':[round(v,1) for v in tcpmm],
'tool_in_F3_mm':[round(v,2) for v in [pt[0]*10,pt[1]*10,pt[2]*10]],
'FK_check_mm':[round(v,1) for v in fk],'FK_err_mm':round(err,3),
'link_mm':{'L1_J2J3':round(math.sqrt(sum((a-b)**2 for a,b in zip([0,0,0],[0,0,0]))),2)}}
out['link_mm']={'L1':round(math.sqrt(sum((a-b)**2 for a,b in zip(Fb,Fa)))*10,2),'L2':round(math.sqrt(sum((a-b)**2 for a,b in zip(Fb2,Fa2)))*10,2)}
print(json.dumps(out))
