# Re-exporta los 2 dedos G3M con nombres unicos y parcha el URDF.
import json
root = component
BASE = r'C:\Users\dazar\brazo-robotico'
occs = [o for o in root.allOccurrences if o.component.name == 'G3M']
rep = {'n': len(occs)}
expo = design.exportManager
nombres = []
for k, o in enumerate(occs):
    fn = 'meshes/tool_G3M_%s.stl' % ('AB'[k] if k < 2 else str(k))
    fp = BASE + '\\urdf\\' + fn.replace('/', '\\')
    opt = expo.createSTLExportOptions(o, fp)
    try: opt.isBinary = True
    except Exception: pass
    try:
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.SearchRefinementMedium
    except Exception: pass
    expo.execute(opt)
    nombres.append(fn)
rep['archivos'] = nombres
p = BASE + '\\urdf\\brazo.urdf'
txt = open(p, encoding='utf-8').read()
vieja = '<geometry><mesh filename="package://brazo/meshes/tool_G3M.stl" scale="0.01 0.01 0.01"/></geometry>'
partes = txt.split(vieja)
rep['reemplazos'] = len(partes) - 1
if len(partes) == 3:
    txt = partes[0] + vieja.replace('tool_G3M.stl', 'tool_G3M_A.stl') + partes[1] + vieja.replace('tool_G3M.stl', 'tool_G3M_B.stl') + partes[2]
    open(p, 'w', encoding='utf-8').write(txt)
    rep['parchado'] = True
    try:
        import xml.dom.minidom as _x
        _x.parse(p)
        rep['xml_ok'] = True
    except Exception as e:
        rep['xml_ok'] = 'ERR ' + str(e)[:100]
else:
    rep['parchado'] = False
print('FIX_G3M ' + json.dumps(rep))
