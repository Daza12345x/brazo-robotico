# Diagnostico: trayectoria real del sim en 4 s de pared.
import sys, time
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico')
sys.path.insert(0, r'C:\Users\dazar\brazo-robotico\firmware\sim')
from robot import comunicacion as K
import firmware_sim as SIM
pc, fw = K.crear_loopback()
sim = SIM.SimFirmware(fw)
sim.start()
cli = K.ClienteBrazo(pc, timeout=3.0)
for j in range(4):
    c = SIM.MAPA_REAL[j]
    print('cal', j, cli.calibrar(j, c['adc_min'], c['adc_max'], c['deg_min'], c['deg_max']))
print('mover', cli.mover((20.0, -15.0, 10.0, 30.0)))
t0 = time.monotonic()
n = 0
while time.monotonic() - t0 < 4.0:
    t = cli.telemetria(timeout=1.0)
    n += 1
    if t:
        print('t=%.1f q=%s pwm=%s est=%d ms_sim=%d' % (
            time.monotonic() - t0, t['datos']['q_real'],
            t['datos']['pwm'], t['datos']['estado'], sim.ms))
    cli.ping()
print('iters aprox telemetria:', n)
sim.detener()
