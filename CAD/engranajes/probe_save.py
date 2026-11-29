# Sonda API para guardar componentes como archivos (solo lectura).
import json
out = {}
o = []
for n in dir(adsk.core.Document):
    if 'sav' in n.lower() or 'export' in n.lower():
        o.append(n)
out['Document_save'] = o
o = []
for n in dir(adsk.core.Documents):
    if 'add' in n.lower():
        o.append(n)
out['Documents_add'] = o
o = []
for n in dir(adsk.core.ImportManager):
    if not n.startswith('_'):
        o.append(n)
out['ImportManager'] = o[:30]
out['DocumentTypes'] = [x for x in dir(adsk.core.DocumentTypes) if not x.startswith('_')][:20]
print(json.dumps(out))
