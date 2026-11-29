# Ronda 6b: suite completa con recarga (sim usa reloj de pared).
import sys, io, unittest, importlib
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico\firmware\sim')
import robot.cinematica as C
importlib.reload(C)
import robot.cinematica_inversa as CI
importlib.reload(CI)
import robot.comunicacion as KM
importlib.reload(KM)
import gui.nucleo as GN
importlib.reload(GN)
import firmware_sim as SIM
importlib.reload(SIM)
import tests.test_fk as F
importlib.reload(F)
import tests.test_ik as T
importlib.reload(T)
import tests.test_gui as G
importlib.reload(G)
import tests.test_firmware as FW
importlib.reload(FW)
import tests.test_comms as CM
importlib.reload(CM)
suite = unittest.TestSuite([
    unittest.defaultTestLoader.loadTestsFromModule(F),
    unittest.defaultTestLoader.loadTestsFromModule(T),
    unittest.defaultTestLoader.loadTestsFromModule(G),
    unittest.defaultTestLoader.loadTestsFromModule(FW),
    unittest.defaultTestLoader.loadTestsFromModule(CM)])
buf = io.StringIO()
res = unittest.TextTestRunner(stream=buf, verbosity=1).run(suite)
print(buf.getvalue())
print('RESUMEN tests=%d fallos=%d errores=%d ok=%s' % (res.testsRun, len(res.failures), len(res.errors), str(res.wasSuccessful())))
