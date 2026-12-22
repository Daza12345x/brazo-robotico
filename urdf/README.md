# Modelo del brazo para Linux: URDF + STL por eslabón.

- `brazo.urdf`: 7 links, 6 joints (J1–J4 + 2 de engranes con `mimic`).
  Ejes, pivotes y longitudes de `config/geometria.json` (Fase 1, medido).
  Pivotes sobre los ejes medidos: J1 y J2 en O1, J3 en O2, J4 en O3
  (residuo < 0.01 mm). Ejes locales: J1 `(0,1,0)`; J2/J3/J4 `(0,0,1)`.
  Límites: `limites_cad_deg` de `config/geometria.json`. Son del CAD, no topes
  físicos medidos (fase 8). En J4 están referidos al cero de este URDF, que no es
  el del límite en Fusion (diferencia de 79,8°).
- `meshes/`: un STL por ocurrencia, con `scale 0.001` en el URDF (STL en mm → m).
  Se descarta `F2C` (invisible) y las ocurrencias repetidas de G3M se nombran
  `tool_G3M_A` / `tool_G3M_B`. No se visualizan los 4 cuerpos de servo MG996R
  (quedan los cuernos `arm_4pad` / `arm_round`, que son los acoplamientos).
  `MB1M` es la base fija (`base_link`); la torreta `MB1R` + `B1`/`B2` gira en J1.
- En ROS las rutas usan `package://brazo/meshes/`.

## Flujo de trabajo

1. En Fusion 360, consola Python del ensamble: ejecutar `CAD/engranajes/export_urdf.py`
   con `BRAZO_BASE` apuntando a la raíz del repo (por defecto, la carpeta `brazo-robotico` dentro de tu usuario).
   El script usa la transformada real de cada ocurrencia, exporta `urdf/meshes/*.stl`
   y reescribe `urdf/brazo.urdf`. La pose del ensamble al exportar pasa a ser q=0:
   si no es la misma, hay que volver a referir los límites. También sincroniza el URDF y las mallas con
   `ros2/brazo/` (en este repo) y con `../ros2_ws/src/brazo/` si existe.
2. Para ROS 2 Humble: copiar `ros2/brazo` a `<ws>/src/brazo`, luego
   `cd <ws> && colcon build --packages-select brazo && source install/setup.bash`.
3. `ros2 launch brazo display.launch.py` abre RViz2 con
   `joint_state_publisher_gui` para mover J1–J4, gear_in y gear_idler.
4. Verificación: en q=0 las 22 piezas coinciden con su transformada medida;
   cada joint mueve su subárbol como una rotación exacta alrededor del eje medido
   (error < 0.005 mm).

Sin ROS: `pip install pybullet`, `cd linux_viz`, `python3 viewer.py`.
