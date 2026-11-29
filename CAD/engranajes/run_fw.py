# Ronda 5: compila GUI (sintaxis) + suite completa + gemelo firmware.
import sys, io, unittest, importlib, py_compile
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
base = r'C:\Users\dazar\brazo-robotico'
for f in ['gui\\nucleo.py', 'gui\\ventana.py', 'tests\\test_firmware.py']:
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
import tests.test_firmware as FW
importlib.reload(FW)
suite = unittest.TestSuite([
    unittest.defaultTestLoader.loadTestsFromModule(F),
    unittest.defaultTestLoader.loadTestsFromModule(T),
    unittest.defaultTestLoader.loadTestsFromModule(G),
    unittest.defaultTestLoader.loadTestsFromModule(FW)])
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
