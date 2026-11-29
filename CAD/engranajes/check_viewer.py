# Valida sintaxis del visor y XML final del URDF.
import py_compile, json
py_compile.compile(r'C:\Users\dazar\brazo-robotico\linux_viz\viewer.py', doraise=True)
import xml.dom.minidom as _x
d = _x.parse(r'C:\Users\dazar\brazo-robotico\urdf\brazo.urdf')
joints = [j.getAttribute('name') for j in d.getElementsByTagName('joint')]
links = [l.getAttribute('name') for l in d.getElementsByTagName('link')]
print(json.dumps({'compile_ok': True, 'joints': joints, 'links': links}))
