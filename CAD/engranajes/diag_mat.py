# Diagnostica setCell: roundtrip de la matriz actual + asignacion sanitizada.
import math
root = component
o_id = [o for o in root.allOccurrences if o.component.name == 'GEAR_34T_M05'][0]
mt = o_id.transform
cells = [[mt.getCell(i, j) for j in range(3)] for i in range(3)]
print('CELLS=' + repr(cells))
t = (mt.translation.x, mt.translation.y, mt.translation.z)
print('TRANS=' + repr(t))
det = (cells[0][0]*(cells[1][1]*cells[2][2]-cells[1][2]*cells[2][1])-cells[0][1]*(cells[1][0]*cells[2][2]-cells[1][2]*cells[2][0])+cells[0][2]*(cells[1][0]*cells[2][1]-cells[1][1]*cells[2][0]))
print('DET=%.12f' % det)
m2 = adsk.core.Matrix3D.create()
for i in range(3):
    for j in range(3):
        m2.setCell(i, j, cells[i][j] + 0.0)
m2.translation = adsk.core.Vector3D.create(t[0], t[1], t[2])
try:
    o_id.transform = m2
    print('ROUNDTRIP_OK')
except Exception as e:
    print('ROUNDTRIP_FAIL %s' % str(e).splitlines()[0])
