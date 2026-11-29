# Fase 1: ejes J1..J4, longitudes, DH Craig, TCP y verificacion FK(q0).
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
A=vnorm((-0.1102,0.9939,0.0))
Z0=(0.0,0.0,1.0)
A1={'p':(-19.012,-5.45,0.0),'d':(0.0,0.0,1.0)}
L2={'p':(-19.323,-2.642,-12.9),'d':A}
L3={'参考':0}
