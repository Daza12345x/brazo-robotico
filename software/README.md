# brazo_bridge + interfaz web XYZ

Puente entre el ESP32 (`pid_all`: J1+J2+J3 en una placa, protocolo `J1 50` /
`S` / `raw` a 115200) y ROS 2, más interfaz web con perillas 0–100 %,
vista 3D y cajas X/Y/Z con cinemática inversa.

## Contenido

- `brazo_bridge/` — paquete Python: `joint_bridge` (nodo ROS 2),
  `webui` (interfaz web), `proto` (parseo serie), `limits` (anticolisión),
  `index.html` (página).
- `config/joints.yaml` — un solo puerto serie + `jid` por eje, topes raw y
  ángulos supuestos (`supuesto: true`, pendientes de medir con móvil).
- `ik_brazo.py` — FK/IK analítica J1–J3 con J4 fijo (auto-test incluido).

## Instalar (una vez)

```bash
pip install --user pyyaml pyserial
cp -r software ~/ros2_ws/src/brazo_bridge   # o clona el repo entero
cd ~/ros2_ws
colcon build --packages-select brazo_bridge
source install/setup.bash
```

## Correr

Nodo ROS (publica `joint_states`, acepta `goal_joint`, `estop`/`resume`):

```bash
ros2 run brazo_bridge joint_bridge --ros-args -p config:=$(pwd)/src/brazo_bridge/config/joints.yaml
```

Interfaz web (sin ROS):

```bash
cd software
python3 -m brazo_bridge.webui --port 8090
# abrir http://localhost:8090 : perillas 0-100 %, vista 3D, XYZ, STOP
```

Perillas 0–100 % (escala directa del firmware, con topes y zona válida):
`POST /api/pct {"J2": 75}`. Solo un programa abre el puerto a la vez.

## Calibración supuesta (pendiente medir)

`q_at_0/q_at_100` son supuestos 1:1 (4096 cuentas = 360°, recorrido centrado).
Para fijarlos: SP 0 y SP 100 por monitor serie, medir el ángulo real con el
móvil y sustituir. Verificar el signo con `F1`/`R1` + `RAW1` antes del primer
SP de cada eje.
