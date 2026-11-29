# Tren de muneca completo: asienta entrada, coloca loco+salida, fasa los 3 y verifica.
import math, json
root = component

def vadd(a, b): return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def vsub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def vmul(s, a): return (s*a[0], s*a[1], s*a[2])
def vdot(a, b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def vcross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def vnorm(a):
    n = math.sqrt(vdot(a, a)); return (a[0]/n, a[1]/n, a[2]/n)
def rodrigues(axis, th):
    x, y, z = axis; c = math.cos(th); s = math.sin(th); C = 1.0 - c
    return ((c+x*x*C, x*y*C-z*s, x*z*C+y*s),
            (y*x*C+z*s, c+y*y*C, y*z*C-x*s),
            (z*x*C-y*s, z*y*C+x*s, z*z*C))
def m33mul(A, B):
    return tuple(tuple(sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def wrap(a):
    while a > math.pi: a -= 2*math.pi
    while a <= -math.pi: a += 2*math.pi
    return a

a = vnorm((0.110158, -0.993914, 0.0))
rx = vnorm(vcross((0.0, 0.0, 1.0), a))
R0 = rodrigues(rx, math.pi/2.0)
e1 = vnorm(vcross(a, (0.0, 0.0, 1.0)))
e2 = vcross(a, e1)

c1 = ((-28.915 + -25.8869)/2.0, (-3.3557 + -2.8238)/2.0, (-2.1078 + 0.9168)/2.0)
c2raw = ((-32.1385 + -29.1798)/2.0, (-4.0752 + -3.5509)/2.0, (-0.3145 + 2.6402)/2.0)
off = vdot(vsub(c2raw, c1), a)
c2 = vsub(c2raw, vmul(off, a))
m = vmul(0.5, vadd(c1, c2))

def set_mat(occ, R, t):
    mt = adsk.core.Matrix3D.create()
    for i in range(3):
        for j in range(3):
            mt.setCell(i, j, R[i][j])
    mt.translation = adsk.core.Vector3D.create(t[0], t[1], t[2])
    occ.transform = mt

def occ_by(comp_name, pred=None):
    cands = [o for o in root.allOccurrences if o.component.name == comp_name]
    if pred: cands = [o for o in cands if pred(o)]
    return cands[0]

o_in = occ_by('GEAR_40T_M05', lambda o: abs(o.transform.translation.x) < 0.05 and abs(o.transform.translation.y) < 0.05 and abs(o.transform.translation.z) < 0.05)
o_id = occ_by('GEAR_34T_M05')
o_ou = occ_by('GEAR_40T_M05', lambda o: abs(o.transform.translation.x - 3.755) < 0.05)
set_mat(o_in, R0, c1)
set_mat(o_id, R0, m)
set_mat(o_ou, R0, c2)

def tip_angles(occ, c, thr):
    angs = []
    b = occ.bRepBodies.item(0)
    for v in b.vertices:
        g = v.geometry
        u = vdot(vsub((g.x, g.y, g.z), c), e1); w = vdot(vsub((g.x, g.y, g.z), c), e2)
        if u*u + w*w > thr*thr:
            angs.append(math.atan2(w, u))
    return angs

def align(occ, c, tgt, pitch, want_gap, thr):
    tw = vsub(tgt, c)
    phi = math.atan2(vdot(tw, e2), vdot(tw, e1))
    ref = phi - (pitch/2.0 if want_gap else 0.0)
    tips = tip_angles(occ, c, thr)
    d = min((wrap(t - ref), t) for t in tips)[0]
    rho = -d
    Ra = rodrigues(a, rho)
    mt = occ.transform
    Rcur = ((mt.getCell(0,0), mt.getCell(0,1), mt.getCell(0,2)),
            (mt.getCell(1,0), mt.getCell(1,1), mt.getCell(1,2)),
            (mt.getCell(2,0), mt.getCell(2,1), mt.getCell(2,2)))
    set_mat(occ, m33mul(Ra, Rcur), (mt.translation.x, mt.translation.y, mt.translation.z))
    return rho

p40 = 2*math.pi/40.0; p34 = 2*math.pi/34.0
r_in = align(o_in, c1, m, p40, False, 0.99)
r_id = align(o_id, m, c1, p34, True, 0.84)
r_ou = align(o_ou, c2, m, p40, True, 0.99)

def center_of(occ):
    b = occ.bRepBodies.item(0); bb = b.boundingBox
    return ((bb.minPoint.x+bb.maxPoint.x)/2, (bb.minPoint.y+bb.maxPoint.y)/2, (bb.minPoint.z+bb.maxPoint.z)/2)
def thin_along_a(occ):
    b = occ.bRepBodies.item(0); bb = b.boundingBox
    cs = [(bb.minPoint.x, bb.minPoint.y, bb.minPoint.z), (bb.maxPoint.x, bb.minPoint.y, bb.minPoint.z),
          (bb.minPoint.x, bb.maxPoint.y, bb.minPoint.z), (bb.minPoint.x, bb.minPoint.y, bb.maxPoint.z),
          (bb.maxPoint.x, bb.maxPoint.y, bb.minPoint.z), (bb.maxPoint.x, bb.minPoint.y, bb.maxPoint.z),
          (bb.minPoint.x, bb.maxPoint.y, bb.maxPoint.z), (bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)]
    ps = [vdot(c, a) for c in cs]
    return max(ps)-min(ps)

cc1 = center_of(o_in); cm = center_of(o_id); cc2 = center_of(o_ou)
rep = {'c_in': [round(v,4) for v in cc1], 'c_id': [round(v,4) for v in cm], 'c_ou': [round(v,4) for v in cc2],
       'd_in_id_cm': round(math.dist(cc1, cm), 4), 'd_id_ou_cm': round(math.dist(cm, cc2), 4),
       'd_in_ou_cm': round(math.dist(cc1, cc2), 4),
       'coplanar_mm': round(abs(vdot(vsub(cc2, cc1), a))*10.0, 3),
       'thin_in_cm': round(thin_along_a(o_in), 4),
       'fase_deg': [round(r_in*180/math.pi,3), round(r_id*180/math.pi,3), round(r_ou*180/math.pi,3)]}
print('TRAIN_OK ' + json.dumps(rep))
