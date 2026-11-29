# Mide el eje delgado (normal del disco) de los 3 engranajes colocados.
import math
root = component
a = (0.110158, -0.993914, 0.0)
def thin_and_center(occ):
    b = occ.bRepBodies.item(0); bb = b.boundingBox
    lo = (bb.minPoint.x, bb.minPoint.y, bb.minPoint.z); hi = (bb.maxPoint.x, bb.maxPoint.y, bb.maxPoint.z)
    cs = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    ps = [c[0]*a[0]+c[1]*a[1]+c[2]*a[2] for c in cs]
    return (max(ps)-min(ps), ((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, (lo[2]+hi[2])/2))
for name in ('GEAR_40T_M05', 'GEAR_34T_M05', 'G40_pinza_B', 'G40_pinza_A'):
    for o in root.allOccurrences:
        if o.component.name == name:
            th, c = thin_and_center(o)
            print('%s thin_a=%.3f c=%.3f,%.3f,%.3f' % (name, th, c[0], c[1], c[2]))
