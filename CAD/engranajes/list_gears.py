# Depura: lista todas las ocurrencias de engranajes con su traslacion.
root = component
for o in root.allOccurrences:
    if 'GEAR' in o.component.name or 'G40' in o.component.name:
        t = o.transform.translation
        print('OCC %s T=%.4f,%.4f,%.4f' % (o.component.name, t.x, t.y, t.z))
