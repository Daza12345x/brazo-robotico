# FASE 1 — Geometría real del ensamble CAD

Fuente de verdad: ensamble abierto de Fusion 360 ("emsamble"): 94 ocurrencias,
91 cuerpos, masa del modelo 6376 g (densidad supuesta por el CAD, solo referencia).
Unidades del CAD: cm. Entregables: este documento + [geometria.json](../config/geometria.json).
Nada aquí es inventado: cada número viene de una medición del modelo; lo no medible
queda marcado como pendiente.

## 1. Ejes de articulación (medidos, no supuestos)

Dirección común de cabeceo (ejes J2, J3, J4), unitaria en el modelo:

`A = (-0.1102, 0.9939, 0)` (eje Y del modelo girado ~6.3° hacia −X).

| Eje | Recta (punto en mm + dirección) | Evidencia |
|---|---|---|
| J1 base | (−190.1, −54.5, z), dir (0,0,1) | anillos r = 3.65/3.25/2.85 coaxiales verticales |
| J2 hombro | (−193.2, −26.4, −129.0), dir A | cuerno H_2 + eje servo S_c + perforaciones r = 2.0 de B1/B2/M1/M2 sobre la recta (residuo ≤ 1 mm) |
| J3 codo | (−249.8, −33.6, −58.7), dir A | cuerno H_1 + eje servo S_b + perforaciones r = 2.0 de M1/M2/F sobre la recta (residuo ≤ 1 mm) |
| J4 muñeca | (−301.1, −87.7, 11.6), dir A | tambor G1M + alojamientos F r = 1.1/1.05 + centros de engranes de salida e idler sobre la recta (residuo ≤ 1 mm) |

J1 y J2 son concurrentes (la torreta está centrada sobre la base; offset < 0.5 mm,
límite del redondeo). J2 ∥ J3 ∥ J4 ⊥ J1: brazo plano de 3R sobre torreta giratoria.

## 2. Emparejamiento servo ↔ articulación (verificado)

Coaxialidad eje-cuerno + separación axial 15–18 mm (buje del cuerno):

| Articulación | Servo (eje en mm) | Axial cuerno–eje |
|---|---|---|
| J1 | S_d vertical (−191.1, −55.3, −173.4), rotor = torreta vía plato de 4 patas | 16.7 mm |
| J2 | S_c (−191.3, −44.1, −129.0), estator en torreta, rotor en M vía H_2 | 17.7 mm |
| J3 | S_b (−248.1, −48.9, −58.7), estator en M, rotor en antebrazo vía H_1 | 15.3 mm |
| J4 | S_a (−271.9, −50.0, −6.0), tren 40T–34T–40T 1:1 verificado, rotor en salida vía H_3 | 16.7 mm |

El lado carcasa/cuerno es asignación por criterio constructivo (confirmar con la
tornillería visible); no afecta al DH, solo al signo del mando (fase 5).

## 3. Arquitectura mecánica resultante: SERIE 4R + gripper

M1 y M2 tienen geometría idéntica (vectores hombro→codo iguales al 0.01 mm) y ambos
cuelgan del eje J2 y cargan el eje J3: son un eslabón doble en paralelo, es decir,
cinemáticamente UN solo eslabón rígido (sobrerrestringido pero consistente, sin
lazos de 4 barras: hay un solo eje en cada extremo). B1/B2 son las mejillas de la
torreta que alojan el eje del hombro. Conclusión: cadena serial J1→J2→J3→J4.

## 4. Tabla Denavit–Hartenberg (Craig clásico, q = 0 = pose CAD)

Marco {0}: origen en el plano de montaje supuesto (−190.1, −54.5, −204.0);
x0 = dirección canónica Z0 × A congelada (cero de torreta = pose CAD).
O2 y O3 se toman en el plano ⊥ al eje que pasa por el origen anterior
(d2 = d3 = 0 por construcción).

| Fila | a (mm) | α (°) | d (mm) | θ₀ = q₀ (°) |
|---|---|---|---|---|
| J1 | 0.0 | +90.0 | 75.0 | 0.0 |
| J2 | 90.5 | 0.0 | 0.0 | 50.99 |
| J3 | 90.51 | 0.0 | 0.0 | −0.02 |

Longitudes invariantes a la pose: d1 = 75.0 mm, L1 (J2↔J3) = 90.5 mm,
L2 (J3↔J4) = 90.51 mm. Alcance radial muñeca→TCP = 39.4 mm.
T_tool en marco {3}: t = (17.1, −35.43, 2.24) mm; ver ejes y matriz R en
[geometria.json](../config/geometria.json) (reconstruir R desde los ejes en fase 2).

TCP = (−341.7, −69.0, 2.6) mm, punto medio de las puntas de los dedos G3M
(evidencia fina, precisión ~1 mm — REQUIERE CONFIRMACIÓN).
Apertura del gripper ≈ 29.5 mm.

## 5. Verificación FK (cierra)

T05(q0) = (152.3, −2.2, 206.6) en marco {0} = TCP expresado en marco {0}.
Cierre exacto salvo redondeo de lectura (≤ 0.1 mm). Scripts de evidencia en
`CAD/engranajes/`: `dh_v3.py`, `dh_v5.py`, `debug8.py`, `probe7.py`.

## 6. Faltantes y banderas (no inventar: medir)

1. MG995 (pliego) vs MG996R (CAD): confirmar hardware real (puentes H y fuente).
2. SG90 del gripper ausente del CAD → J5 sin geometría, excluido del modelo.
3. Pieza S1 ausente → plano de montaje supuesto en z = −204.0.
4. Límites mecánicos J1–J4 desconocidos → barrido manual con ADC (fase 8).
5. Pivotes de los dedos del gripper no identificados en el CAD → J5 TBD.
6. Colores de cable y valores de potenciómetro sin verificar (fase 5 los mide).
7. Lados carcasa/cuerno y atornillado del eje de salida: confirmar visualmente.
8. Masas por eslabón: pesar en báscula (el CAD no da material fiable).

## 7. Propuesta de arquitectura (resumen; detalle en el pliego)

PID por articulación en el ESP32 (5 lazos, muestreo ≥ 100 Hz); la PC envía
referencias y recibe telemetría por JSON serie. GUI Python + PySide6 con los 5
módulos pedidos; planificador trapezoidal/S-curve en la PC verificando toda la
trayectoria. IK de 4 ejes (posición + parámetro de ángulo de muñeca), numérica
(Jacobiano/amortiguada) si la analítica no conviene.

## 8. Plan fase 2 (modelo + FK)

Reconstruir R_tool desde los ejes (no copiar la matriz redondeada), implementar
`fkine(q)` con esta tabla y comprobar q = 0 → TCP del CAD; luego barrer 3 poses
independientes contra el modelo (posiciones de codos/cuernos leídas del CAD).
Criterio de avance: error ≤ 1 mm en las 3 poses.
