# DHV3 RUN FRESCO. Todo renombrado, marcador, intermedios y FK.
import math as _m, json as _j
_root = component
def _vs(a,b): return (a[0]-b[0],a[1]-b[1],a[2]-b[2])
def _va(a,b): return (a[0]+b[0],a[1]+b[1],a[2]+b[2])
def _vm(s,a): return (s*a[0],s*a[1],s*a[2])
def _vd(a,b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def _vx(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def _vn(a):
    n=_m.sqrt(_vd(a,a)); return (a[0]/n,a[1]/n,a[2]/n) if n>0 else (0.0,0.0,0.0)
def _an(u,v,ax):
    return _m.degrees(_m.atan2(_vd(_vx(u,v),ax),_vd(u,v)))
def _pp(pt,org,n):
    w=_vs(pt,org); return _va(pt,_vm(-_vd(w,n),n))
_AA=_vn((-0.1102,0.9939,0.0))
_ZZ=(0.0,0.0,1.0)
_xx1=_vn(_vx(_ZZ,_AA))
_xx0=tuple(_xx1)
_OO1=(-19.012,-5.45,-12.9)
_OO0=(-19.012,-5.45,-20.4)
_dd1=_vd(_vs(_OO1,_OO0),_ZZ)
_thA=_an(_xx0,_xx1,_ZZ)
_PP3=(-24.975,-3.364,-5.868)
_PP4=(-30.11,-8.769,1.163)
_OO2t=_pp(_PP3,_OO1,_AA)
_xx2=_vn(_vs(_OO2t,_OO1))
_OO2=tuple(_OO2t)
_aa1=_m.sqrt(_vd(_vs(_OO2,_OO1),_vs(_OO2,_OO1)))
_OO3t=_pp(_PP4,_OO2,_AA)
_xx3=_vn(_vs(_OO3t,_OO2))
_OO3=tuple(_OO3t)
_aa2=_m.sqrt(_vd(_vs(_OO3,_OO2),_vs(_OO3,_OO2)))
_thB=_an(_xx1,_xx2,_AA)
_thC=_an(_xx2,_xx3,_AA)
_alA=_an(_ZZ,_AA,_xx1)
_TCP=(-34.17,-6.905,0.26)
print('DHV3 thA='+str(_thA)+' alA='+str(_alA)+' thB='+str(_thB)+' thC='+str(_thC)+' a1mm='+str(round(_aa1*10,2))+' a2mm='+str(round(_aa2*10,2))+' d1mm='+str(round(_dd1*10,2)))
