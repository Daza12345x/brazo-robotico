# Verifica la matematica de composicion (solo calculo, sin tocar nada).
import math
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n)
def rodrigues(axis,th):
    x,y,z=axis; c=math.cos(th); s=math.sin(th); C=1.0-c
    return ((c+x*x*C,x*y*C-z*s,x*z*C+y*s),(y*x*C+z*s,c+y*y*C,y*z*C-x*s),(z*x*C-y*s,z*y*C+x*s,z*z*C))
def m33mul(A,B):
    return tuple(tuple(sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def det3(R):
    return R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])-R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])+R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0])
def ortho_err(R):
    e=0.0
    for i in range(3):
        for j in range(3):
            s=sum(R[i][k]*R[j][k] for k in range(3))
            want=1.0 if i==j else 0.0
            e=max(e,abs(s-want))
    return e
a=vnorm((0.110158,-0.993914,0.0))
rx=vnorm((0.993914,0.110158,0.0))
R0=rodrigues(rx,math.pi/2.0)
Ra=rodrigues(a,math.radians(3.684))
P=m33mul(Ra,R0)
print('detR0=%.15f detRa=%.15f detP=%.15f'%(det3(R0),det3(Ra),det3(P)))
print('ortR0=%.2e ortRa=%.2e ortP=%.2e'%(ortho_err(R0),ortho_err(Ra),ortho_err(P)))
print('R0Z=(%.6f,%.6f,%.6f) want a=(%.6f,%.6f,%.6f)'%(R0[0][2],R0[1][2],R0[2][2],a[0],a[1],a[2]))
