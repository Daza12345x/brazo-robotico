# Enumera enums Joint* disponibles (solo lectura).
import json
names=[x for x in dir(adsk.fusion) if 'oint' in x]
out={}
for n in names:
    try:
        o=getattr(adsk.fusion,n)
        vals=[v for v in dir(o) if not v.startswith('_')][:24]
        out[n]=vals
    except Exception as e:
        out[n]='ERR'
print(json.dumps(out))
