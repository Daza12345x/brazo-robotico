# Ronda 5b: suite completa + gemelo firmware (con recarga).
import sys, io, unittest, importlib, py_compile
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
base = r'C:\Users\dazar\brazo-robotico'
py_compile.compile(base + '\\tests\\test_firmware.py', doraise=True)
print('COMPILE OK')
import tests.test_firmware as FW
importlib.reload(FW)
suite = unittest.defaultTestLoader.loadTestsFromModule(FW)
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
