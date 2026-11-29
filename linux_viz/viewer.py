#!/usr/bin/env python3
"""Visor del brazo en Linux (referencia visual, no control).

Requiere: pip install pybullet
Uso:  python3 viewer.py   (desde esta carpeta o desde la raiz del repo)

Sliders q1..q4 en grados (0 = pose CAD). El dedo/loco siguen a q4 con la
relacion real 1:1 y -25/21. Si esta dentro del repo, muestra el TCP con la
FK validada de robot/cinematica.py.
"""
import math
import os
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
if RAIZ not in sys.path:
    sys.path.insert(0, RAIZ)
try:
    from robot import cinematica as C
    HAVE_FK = True
except Exception:
    HAVE_FK = False

import pybullet as p

URDF = os.path.join(RAIZ, 'urdf', 'brazo.urdf')
if not os.path.isfile(URDF):
    sys.exit('no se encuentra %s' % URDF)

p.connect(p.GUI)
p.setGravity(0, 0, -9.81)
try:
    p.resetDebugVisualizerCamera(cameraDistance=0.9, cameraYaw=60,
                                 cameraPitch=-20,
                                 cameraTargetPosition=[-0.27, -0.06, -0.05])
except Exception:
    pass
robot = p.loadURDF(URDF, useFixedBase=True)
idx = {}
for i in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, i)
    idx[info[1].decode('utf-8')] = i
for necesario in ('J1', 'J2', 'J3', 'J4', 'gear_in', 'gear_idler'):
    if necesario not in idx:
        sys.exit('falta joint %s en el URDF' % necesario)
sl = [p.addUserDebugParameter(n, -170.0, 170.0, 0.0)
      for n in ('J1', 'J2', 'J3', 'J4')]
print('Mueve los sliders q1..q4. Ctrl+C para salir.')
ult = 0.0
try:
    while True:
        q = [p.readUserDebugParameter(s) for s in sl]
        qr = [math.radians(v) for v in q]
        p.resetJointState(robot, idx['J1'], qr[0])
        p.resetJointState(robot, idx['J2'], qr[1])
        p.resetJointState(robot, idx['J3'], qr[2])
        p.resetJointState(robot, idx['J4'], qr[3])
        p.resetJointState(robot, idx['gear_in'], qr[3])
        p.resetJointState(robot, idx['gear_idler'], qr[3] * (-25.0 / 21.0))
        ahora = time.monotonic()
        if HAVE_FK and ahora - ult > 2.0:
            ult = ahora
            print('q=%s TCP=%s' % (
                [round(v, 1) for v in q],
                [round(v, 1) for v in C.fkine(*q)['tcp']]))
        p.stepSimulation()
        time.sleep(1.0 / 240.0)
except KeyboardInterrupt:
    pass
p.disconnect()
