# Brazo robótico articulado de 4 ejes + pinza

Brazo de sobremesa diseñado en **Fusion 360**, con cinemática directa e inversa
propia en Python, firmware para ESP32, interfaz gráfica y modelo URDF para ROS 2.

[![El brazo toma un cubo de 20 mm y lo deja en otro sitio](docs/demo_cubo.gif)](docs/demo_cubo.mp4)

*Toma un cubo de 20 mm, gira la base 90° y lo deja en otro punto de la mesa.
[Ver el video en MP4](docs/demo_cubo.mp4) (12,7 s, 1280×720).*

El video es una **animación cinemática** del modelo CAD: la cinemática inversa
calcula los ángulos de cada eje y los engranajes de la muñeca giran con su
relación real (25:21:25). El recorrido se revisó cada 0,1 s sin encontrar choques
nuevos entre piezas, mesa y cubo. No simula física: el cubo se mueve unido a la pinza.

## Qué incluye

| Parte | Qué hace | Dónde |
|---|---|---|
| Diseño mecánico | Ensamble con 4 ejes y tren de engranajes en la muñeca | [`CAD/`](CAD) |
| Cinemática | Directa e inversa analítica, solo con la biblioteca estándar de Python | [`robot/`](robot) |
| Firmware | PID por eje, calibración y paradas de seguridad para ESP32 | [`firmware/`](firmware) |
| Banco de pruebas | Programas para probar motores y potenciómetros eje por eje | [`platformio/`](platformio) |
| Interfaz | Control cartesiano y por eje, vista 3D y simulador del firmware | [`gui/`](gui) |
| ROS 2 | Modelo URDF para RViz y puente serie con interfaz web | [`ros2/`](ros2), [`urdf/`](urdf), [`software/`](software) |
| Pruebas | 56 pruebas de cinemática, comunicación, firmware simulado e interfaz | [`tests/`](tests) |

## Ejes y límites de giro

Base giratoria seguida de tres ejes paralelos en serie: hombro, codo y muñeca.
Eslabones de 90,5 mm; el hombro queda a 75 mm de la base.

| Eje | Movimiento | Límite en el CAD | En el URDF |
|---|---|---|---|
| J1 | Base | −90° a +90° | −90° a +90° |
| J2 | Hombro | −40° a +115° | −40° a +115° |
| J3 | Codo | −145° a +25° | −145° a +25° |
| J4 | Muñeca | −115° a +65° | −35,2° a +144,8° |

La muñeca tiene el mismo recorrido en ambos, pero el URDF usa otra pose como
cero. Los límites evitan choques al mover un eje a la vez; no cubren todas las
combinaciones. Son límites de diseño, no topes medidos en un brazo construido.

## Cómo probarlo

```bash
# Pruebas (Python 3.8 o posterior, sin dependencias)
python -m unittest discover -s tests

# Interfaz gráfica; incluye un simulador, no hace falta el hardware
pip install -r requirements-gui.txt
python -m gui.app
```

Para ver el modelo en RViz, sigue [`urdf/README.md`](urdf/README.md).

### Abrir el CAD

- **Cualquier programa CAD:** importa `CAD/BrazoRobotico.step` (26 piezas visibles).
- **Fusion 360:** `CAD/BrazoRobotico.f3d` es la primera versión del ensamble, sin
  los engranajes actuales ni los límites de giro. La versión actual está en el STEP.

## Estado

- **Hecho:** diseño CAD, cinemática directa e inversa, interfaz, modelo URDF y
  firmware validado con un simulador en Python.
- **Pendiente:** medir los topes reales, afinar los PID con hardware y completar
  la pinza, a la que le falta el servo en el CAD. En el video, los dedos se deslizan
  2,5 mm cada uno como interpretación de su forma.

## Despiece

![Hoja de contacto de las piezas del brazo](docs/despiece_piezas.png)

Medidas de cada pieza en [docs/BOM.md](docs/BOM.md). El despiece y la lista son de
la primera versión, anterior a los engranajes actuales de la muñeca.

## Documentación

[Geometría](docs/fase1_geometria.md) ·
[Cinemática directa](docs/fase2_fk.md) ·
[Cinemática inversa](docs/fase3_ik.md) ·
[Interfaz](docs/fase4_gui.md) ·
[Firmware](docs/fase5_firmware.md) ·
[Comunicación](docs/fase6_comunicacion.md) ·
[Integración](docs/fase7_integracion.md) ·
[Calibración](docs/fase8_calibracion.md) ·
[Engranajes](docs/transmision_engranajes.md)
