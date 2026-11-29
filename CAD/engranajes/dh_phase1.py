# Fase1: ejes, DH Craig, TCP, verificacion FK. Solo lectura.
import math, json
root = component
def vsub(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def vadd(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def vmul(s,a): return (s*a[0],s*a[1],s*a[2])
def vdot(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[2])
def vnorm(a):
    n=math.sqrt(vdot(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def angvec(u,v,axis):
    return math.degrees(math.atan2(vdot(vcross(u,v),axis),vdot(u,v)))
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
J1P=(-19.012,-5.45,0.0)
P2=(-19.323,-2.642,-12.9)
P3=(-24.975,-3.364,-5.868)
P4=(-30.699,-3.813,1.162)
# __PART2__
print('PART1_OK')