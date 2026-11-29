# Modelo del brazo para Linux: URDF + STL por eslabón.

- `brazo.urdf`: 7 links, 6 joints (J1–J4 + 2 de engranes con `mimic`).
  Ejes y distancias de `config/geometria.json` (Fase 1, medido, FK 52/52).
  Límites ±180° PLACEHOLDER: medir topes reales (fase 8).
- `meshes/`: un STL por ocurrencia (cm, `scale 0.01`), marco = link real.
- Pinza G25 y arandelas M3 son mallas sin sólido: no exportables; los dedos
  G3M sí están. Para ROS, anteponer `package://brazo/` a las rutas.

En Linux: `pip install pybullet`, `cd linux_viz`, `python3 viewer.py`.
