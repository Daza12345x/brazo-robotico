# Bootstrap fresco: corre tests IK (+ regresion FK) en Fusion.
import sys, io, unittest
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
suite = unittest.defaultTestLoader.loadTestsFromNames(
    ['tests.test_ik', 'tests.test_fk'])
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
