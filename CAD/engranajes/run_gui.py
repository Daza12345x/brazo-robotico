# Ronda 4: compila GUI (sintaxis) + corre toda la suite en Fusion.
import sys, io, unittest, importlib, py_compile
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
base = r'C:\Users\dazar\brazo-robotico'
for f in ['gui\\__init__.py', 'gui\\nucleo.py', 'gui\\vista3d.py',
          'gui\\ventana.py', 'gui\\app.py', 'tests\\test_gui.py']:
    py_compile.compile(base + '\\' + f, doraise=True)
print('COMPILE OK')
import robot.cinematica as C
importlib.reload(C)
import robot.cinematica_inversa as CI
importlib.reload(CI)
import gui.nucleo as GN
importlib.reload(GN)
import tests.test_fk as F
importlib.reload(F)
import tests.test_ik as T
importlib.reload(T)
import tests.test_gui as G
importlib.reload(G)
suite = unittest.TestSuite([
    unittest.defaultTestLoader.loadTestsFromModule(F),
    unittest.defaultTestLoader.loadTestsFromModule(T),
    unittest.defaultTestLoader.loadTestsFromModule(G)])
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
