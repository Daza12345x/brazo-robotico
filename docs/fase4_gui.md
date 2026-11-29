# FASE 4 — Interfaz gráfica + visualización 3D

## Módulos (paquete `gui/`)
- [nucleo.py](../gui/nucleo.py): sin Qt, 100 % probado. `DatosEscena`
  (segmentos/puntos/ejes desde FK), `EstadoRobot` (q actual + estela TCP),
  `Protocolo` (líneas JSON validadas PC↔ESP32) y `ValidadorTrayectoria`
  (IK + interpolación articular verificada con FK).
- [ventana.py](../gui/ventana.py): 5 pestañas (Cartesiano, Articular, 3D, PID,
  Comunicación) en PySide6. Requiere `pip install -r requirements-gui.txt`.
- [vista3d.py](../gui/vista3d.py): canvas matplotlib 3D con la geometría real
  (caja cúbica, ejes J1–J4 opcionales, estela de trayectoria); aviso si falta
  matplotlib. [app.py](../gui/app.py): entrada (`python -m gui.app`).
- J5 aparece como pendiente (sin geometría en el CAD); PID y comunicación
  quedan cableados para las fases 5–6.

## Pruebas
[tests/test_gui.py](../tests/test_gui.py): 8 pruebas del núcleo.
Suite total **23/23 en verde** (8 FK + 7 IK + 8 GUI) en el Python de Fusion
(aquí no hay Python/PySide6 instalables; la ventana se compila pero su
render solo corre en tu PC con `requirements-gui.txt`).
