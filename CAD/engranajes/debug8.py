# DEBUG8: intermedios de th1 y al1 con el mismo codigo del DH.
import math
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def angvec(u,v,ax):
    return math.degrees(math.atan2(vdot(vcross(u,v),ax),vdot(u,v)))
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
x1=vnorm(vcross(Z0,A))
x0=tuple(x1)
c=vcross(x0,x1)
print('DEBUG8 x0='+str(x0)+' x1='+str(x1)+' cross='+str(c)+' d1='+str(vdot(c,Z0))+' d2='+str(vdot(x0,x1))+' th1='+str(angvec(x0,x1,Z0)))
