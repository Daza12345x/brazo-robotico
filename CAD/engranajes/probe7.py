# PROBE integridad: literales, sin helpers, marcador unico.
import math
u = (-0.99392, -0.1102, 0.0)
v = (-0.99392, -0.1102, 0.0)
c = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
d = u[0]*v[0]+u[1]*v[1]+u[2]*v[2]
ang = math.degrees(math.atan2(c[2], d))
print('PROBE7 cross=' + str(c) + ' dot=' + str(d) + ' ang=' + str(ang))
