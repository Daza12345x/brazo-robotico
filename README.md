<h1 align="center">Brazo robótico de 4 ejes con pinza</h1>

<p align="center">
Diseño mecánico, cinemática, firmware e interfaz de control de un brazo de sobremesa.
</p>

<p align="center">
  <img alt="Fusion 360" src="https://img.shields.io/badge/CAD-Fusion%20360-f37021">
  <img alt="Python 3.8+" src="https://img.shields.io/badge/Python-3.8%2B-3776ab">
  <img alt="ESP32" src="https://img.shields.io/badge/Firmware-ESP32%20%2F%20C%2B%2B-00599c">
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314e">
</p>

![Render del brazo robótico, con el tren de engranajes de la muñeca](docs/brazo_render.png)

<p align="center">
  <a href="#demostración">Demostración</a> ·
  <a href="#construcción-del-prototipo">Prototipo</a> ·
  <a href="#especificaciones">Especificaciones</a> ·
  <a href="#cómo-funciona">Cómo funciona</a> ·
  <a href="#cómo-probarlo">Cómo probarlo</a> ·
  <a href="#estado-del-proyecto">Estado</a>
</p>

## Demostración

[![El brazo toma un cubo de 20 mm y lo deja en otro sitio](docs/demo_cubo.gif)](docs/demo_cubo.mp4)

El brazo toma un cubo de 20 mm, gira la base 90° y lo deja en otro punto de la mesa.
[**Ver en MP4**](docs/demo_cubo.mp4) (12,7 s, 1280×720).

> Es una **animación cinemática** del modelo CAD, no una simulación física. La cinemática
> inversa calcula los ángulos y los engranajes giran con su relación real. El recorrido se
> revisó cada 0,1 s sin encontrar choques nuevos entre piezas, mesa y cubo.

## Construcción del prototipo

<table>
  <tr>
    <td width="42%" rowspan="2" align="center">
      <img src="docs/fotos/prototipo.jpg" alt="Prototipo del brazo robótico impreso en 3D, con los tres engranajes de la muñeca a la vista"><br>
      <sub>Brazo armado, con el tren de engranajes 25-21-25 de la muñeca</sub>
    </td>
    <td align="center">
      <img src="docs/fotos/servos_modificados.jpg" alt="Dos servos abiertos dentro de una pieza impresa, con el motor DC y el potenciómetro cableados"><br>
      <sub>Servos modificados: acceso directo al motor DC y al potenciómetro</sub>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/fotos/banco_de_trabajo.jpg" alt="El brazo sobre la mesa de trabajo junto a la electrónica en protoboard"><br>
      <sub>Banco de trabajo, con el ESP32 y los puentes H en protoboard</sub>
    </td>
  </tr>
</table>

Las piezas se imprimieron en 3D a partir del modelo CAD y se unieron con tornillos. A los
servos se les retiró la electrónica original, de modo que cada eje queda como un motor DC con
sensor de posición, listo para un control PID propio.

## Lo más destacado

- **Diseño mecánico** en Fusion 360, con límites de giro por eje y piezas exportadas a STEP y STL.
- **Prototipo construido** con piezas impresas en 3D y servos modificados.
- **Transmisión de muñeca** por engranajes 25-21-25: lleva el giro del servo, alojado en el
  antebrazo, hasta el eje de la muñeca con relación 1:1.
- **Cinemática directa e inversa analítica** en Python, solo con la biblioteca estándar.
- **Firmware para ESP32** con un PID por eje, calibración, detección de fallos del sensor
  y paro de emergencia, probado contra un simulador.
- **Interfaz de control** en PySide6 con modos cartesiano y articular y vista 3D.
- **Integración con ROS 2**: modelo URDF para RViz y puente serie con interfaz web.
- **56 pruebas automatizadas** de cinemática, comunicación, firmware simulado e interfaz.

## Especificaciones

| Característica | Valor |
|---|---|
| Ejes de giro | 4 (base, hombro, codo y muñeca), más pinza de dos dedos |
| Longitud de brazo y antebrazo | 90,5 mm cada uno |
| Altura del hombro sobre la base | 75 mm |
| Alcance aproximado | 220 mm |
| Actuadores | 4 × MG996R; SG90 para la pinza |
| Controlador | ESP32 |
| Engranajes de la muñeca | Módulo 0,8, de 25, 21 y 25 dientes |

| Eje | Movimiento | Límite en el CAD | En el URDF |
|---|---|---|---|
| J1 | Base | −90° a +90° | −90° a +90° |
| J2 | Hombro | −40° a +115° | −40° a +115° |
| J3 | Codo | −145° a +25° | −145° a +25° |
| J4 | Muñeca | −115° a +65° | −35,2° a +144,8° |

La muñeca tiene el mismo recorrido en ambos, pero el URDF usa otra pose como cero.
Son límites de diseño comprobados eje por eje; no cubren todas las combinaciones.

## Cómo funciona

```mermaid
flowchart LR
    A["Interfaz<br/>posición XYZ"] --> B["Cinemática inversa<br/>Python"]
    B --> C["Mensajes JSON<br/>puerto serie"]
    C --> D["ESP32<br/>PID por eje"]
    D --> E["Puente H<br/>y servos"]
    E -. potenciómetro .-> D
    D -. telemetría .-> A
```

Sin hardware, un simulador ocupa el lugar del ESP32 y de los servos.

## Muñeca y pinza

![Primer plano de la pinza de dos dedos y los tres engranajes](docs/brazo_muneca.png)

## Cómo probarlo

```bash
# Pruebas (Python 3.8 o posterior, sin dependencias)
python -m unittest discover -s tests

# Interfaz gráfica; incluye el simulador, no hace falta el hardware
pip install -r requirements-gui.txt
python -m gui.app
```

Para ver el modelo en RViz, sigue [`urdf/README.md`](urdf/README.md).

### Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`CAD/`](CAD) | Ensamble en STEP y engranajes en STL y F3D |
| [`robot/`](robot) | Cinemática directa e inversa y comunicación |
| [`firmware/`](firmware) | Firmware del ESP32 y su simulador |
| [`platformio/`](platformio) | Programas para probar motores y potenciómetros eje por eje |
| [`gui/`](gui) | Interfaz gráfica |
| [`ros2/`](ros2), [`urdf/`](urdf), [`software/`](software) | Modelo URDF, puente serie e interfaz web |
| [`config/`](config) | Geometría medida y límites |
| [`tests/`](tests) | Pruebas automatizadas |

### Archivos CAD

- **Cualquier programa CAD:** importa `CAD/BrazoRobotico.step`, la versión actual.
- **Fusion 360:** `CAD/BrazoRobotico.f3d` es la primera versión del ensamble, sin los
  engranajes actuales ni los límites de giro.

## Estado del proyecto

- **Hecho:** diseño CAD, construcción del prototipo, cinemática, interfaz, modelo URDF y
  firmware validado con un simulador en Python.
- **Próximos pasos:** calibrar los ejes, medir los topes reales, afinar los PID y añadir al
  CAD el servo de la pinza. En la animación, el movimiento de los dedos es una
  interpretación de su forma.

<details>
<summary><b>Despiece</b></summary>

![Hoja de contacto de las piezas del brazo](docs/despiece_piezas.png)

Medidas en [docs/BOM.md](docs/BOM.md). El despiece y la lista son de la primera versión,
anterior a los engranajes actuales de la muñeca.
</details>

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
