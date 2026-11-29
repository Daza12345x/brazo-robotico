# Bootstrap: corre tests/test_fk.py del repo dentro de Fusion. Solo lectura del repo.
import sys, io, unittest
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
suite = unittest.defaultTestLoader.loadTestsFromName('tests.test_fk')
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=2).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
