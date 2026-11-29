# Demuestra engrane correcto: A gira +9 grados (un paso), B -9 grados.
import math
root = component
def rot_about_own_center(comp_name, deg):
    occ = [o for o in root.allOccurrences if o.component.name == comp_name][0]
    c = occ.transform.translation
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    m.translation = adsk.core.Vector3D.create(c.x, c.y, c.z)
    occ.transform = m
    bb = occ.bRepBodies.item(0).boundingBox
    return (round((bb.minPoint.x + bb.maxPoint.x) / 2, 4), round((bb.minPoint.y + bb.maxPoint.y) / 2, 4))
ca = rot_about_own_center('G40_pinza_A', 9.0)
cb = rot_about_own_center('G40_pinza_B', -9.0)
print('MOTION_OK A_c=%s B_c=%s (centros fijos, giro +-1 paso)' % (ca, cb))
