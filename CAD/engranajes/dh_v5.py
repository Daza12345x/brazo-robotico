# DHV5 FINAL FRESCO: DH Craig + tool + FK check. Todo verificado a mano.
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
_OO2=tuple(_pp(_PP3,_OO1,_AA))
_xx2=_vn(_vs(_OO2,_OO1))
_dd2=_vd(_vs(_OO2,_OO1),_AA)
_aa1=_m.sqrt(_vd(_vs(_OO2,_OO1),_vs(_OO2,_OO1)))
_OO3=tuple(_pp(_PP4,_OO2,_AA))
_xx3=_vn(_vs(_OO3,_OO2))
_dd3=_vd(_vs(_OO3,_OO2),_AA)
_aa2=_m.sqrt(_vd(_vs(_OO3,_OO2),_vs(_OO3,_OO2)))
_thB=_an(_xx1,_xx2,_AA)
_thC=_an(_xx2,_xx3,_AA)
_alA=_an(_ZZ,_AA,_xx1)
_alB=_an(_AA,_AA,_xx2)
_alC=_an(_AA,_AA,_xx3)
_TCP=(-34.17,-6.905,0.26)
_zzT=_vn(_vs(_TCP,_OO3))
_xxT=_vn(_AA)
_yyT=_vn(_vx(_zzT,_xxT))
_yy3=_vn(_vx(_AA,_xx3))
def _dh(a,al,d,th):
    ar=_m.radians(al); tr=_m.radians(th)
    ca=_m.cos(ar); sa=_m.sin(ar); ct=_m.cos(tr); st=_m.sin(tr)
    return [[ct,-st*ca,st*sa,ct*a],[st,ct*ca,-ct*sa,st*a],[0,sa,ca,d],[0,0,0,1]]
def _mm(M,N):
    return [[sum(M[i][k]*N[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
_T01=_dh(0.0,_alA,_dd1,_thA); _T12=_dh(_aa1,_alB,_dd2,_thB); _T23=_dh(_aa2,_alC,_dd3,_thC)
_T34=[[ _vd(_xxT,_xx3),_vd(_yyT,_xx3),_vd(_zzT,_xx3),_vd(_vs(_TCP,_OO3),_xx3)],[_vd(_xxT,_yy3),_vd(_yyT,_yy3),_vd(_zzT,_yy3),_vd(_vs(_TCP,_OO3),_yy3)],[_vd(_xxT,_AA),_vd(_yyT,_AA),_vd(_zzT,_AA),_vd(_vs(_TCP,_OO3),_AA)],[0,0,0,1]]
_T05=_mm(_mm(_mm(_T01,_T12),_T23),_T34)
_fk=[_T05[0][3]*10,_T05[1][3]*10,_T05[2][3]*10]
_tcpmm=[v*10 for v in _TCP]
_err=_m.sqrt(sum((_fk[i]-_tcpmm[i])**2 for i in range(3)))
_out={'DHV5_mm_deg':{'J1':[0.0,round(_alA,2),round(_dd1*10,2),round(_thA,2)],'J2':[round(_aa1*10,2),round(_alB,2),round(_dd2*10,2),round(_thB,2)],'J3':[round(_aa2*10,2),round(_alC,2),round(_dd3*10,2),round(_thC,2)]},'O_mm':{'O0':[round(v*10,2) for v in _OO0],'O1':[round(v*10,2) for v in _OO1],'O2':[round(v*10,2) for v in _OO2],'O3':[round(v*10,2) for v in _OO3]},'TCP_mm':[round(v,1) for v in _tcpmm],'FK_mm':[round(v,1) for v in _fk],'FK_err_mm':round(_err,3)}
print(_j.dumps(_out))
