# Bootstrap fresco con recarga (ronda 3): corre IK + regresion FK en Fusion.
import sys, io, unittest, importlib
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
import robot.cinematica as C
importlib.reload(C)
import robot.cinematica_inversa as CI
importlib.reload(CI)
import tests.test_ik as T
importlib.reload(T)
import tests.test_fk as F
importlib.reload(F)
suite = unittest.TestSuite([
    unittest.defaultTestLoader.loadTestsFromModule(T),
    unittest.defaultTestLoader.loadTestsFromModule(F)])
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
