# Bootstrap fresco: recarga el modulo editado desde disco y corre las pruebas.
import sys, io, unittest, importlib
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
import robot.cinematica as C
importlib.reload(C)
import tests.test_fk as T
importlib.reload(T)
suite = unittest.defaultTestLoader.loadTestsFromModule(T)
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=2).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
