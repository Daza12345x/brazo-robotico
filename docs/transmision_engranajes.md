# Transmisión por engranajes — brazo compacto (video AIsVlgopqJc)

Diseño verificado contra el ensamble `BrazoRobotico` y los minutos del video
que indicaste (pinza 0:40 y 6:27, muñeca 7:31, antebrazo 8:49).

## 1. Qué se entrega

- `CAD/engranajes/G40_m0p5_z40_b6_piloto2p0.stl` — engranaje 40T (usar 3 copias).
- `CAD/engranajes/G34_m0p5_z34_b6_M2.stl` — engranaje 34T loco (1 copia).
- `CAD/engranajes/gen_gears.ps1` — generador evolvente (reproducible).
- `CAD/engranajes/verificar.ps1` — verificación geométrica y cinemática.

Necesitas 4 coronas en total: 2×40T pinza + 1×40T muñeca + 1×34T antebrazo.
El `GEAR` actual (Ø23×2, solo 2 uds.) no sirve: es demasiado delgado y faltan
2 coronas. Sustitúyelo por estos archivos.

## 2. Parámetros (mismo módulo para engranar)

| Parámetro | G40 (×3) | G34 (×1) |
|---|---|---|
| Módulo | 0.5 mm | 0.5 mm |
| Dientes | 40 | 34 |
| Presión | 20° | 20° |
| Ø primitivo | 20.0 mm | 17.0 mm |
| Ø punta | 21.0 mm | 18.0 mm |
| Ø raíz | 18.75 mm | 15.75 mm |
| Espesor | 6 mm | 6 mm |
| Taladro | Ø2.0 piloto | Ø2.2 M2 |
| Arandelas | — (van con tornillo) | 6× M2 DIN125 (Ø5/Ø2.2×0.3), 3 por lado |

## Juego actual: dientes grandes m0.8 con taladro 3 mm

A pedido: mismo tamaño exterior, dientes 60 % más grandes, taladro
Ø3.0 en ambos engranajes.

| Parámetro | G25 (×3) | G21 (×1) |
|---|---|---|
| Módulo | 0.8 mm | 0.8 mm |
| Dientes | 25 | 21 |
| Ø primitivo | 20.0 mm | 16.8 mm |
| Ø punta | 21.6 mm | 18.4 mm |
| Espesor / taladro | 6 mm / Ø3.0 | 6 mm / Ø3.0 |
| Distancia | 20.0 pinza | 18.4 tren |
| Contacto | 1.61 | 1.59 |

Archivos: [G25 STL](C:\Users\dazar\brazo-robotico\CAD\engranajes\G25_m0p8_z25_b6_bore3p0.stl),
[G21 STL](C:\Users\dazar\brazo-robotico\CAD\engranajes\G21_m0p8_z21_b6_bore3p0.stl),
[G25 F3D](C:\Users\dazar\brazo-robotico\CAD\engranajes\GEAR_25T_M08.f3d),
[G21 F3D](C:\Users\dazar\brazo-robotico\CAD\engranajes\GEAR_21T_M08.f3d).
En el ensamble quedaron montados G25_in, G25_ou, G21_idler,
G25_pinza_A/B con eje M3 (Ø3×14) y 6 arandelas M3 (Ø7/Ø3.2×0.5),
3 por lado. Verificado en vivo: distancias 18.81/18.74/20.0 mm,
interferencia cero en todas las parejas, ensamble guardado.

Perfil evolvente real con backlash 0.08 mm (espesor 0.705 mm frente a
0.785 nominal) para que el PLA no se agarrote. Sin socavado (z > 17).

## 3. Distancias entre centros (cotas de taladrado)

| Pareja | Cota |
|---|---|
| 40–40 pinza | 20.0 mm |
| 40–34 antebrazo | 18.5 mm |
| Tren servo–eje en línea | 37.0 mm |

Holgura de fondo 0.125 mm (= 0.25·m, estándar). Relación del tren del
antebrazo 40→34→40 = 1:1 (el loco 34T solo transmite, no reduce); la salida
gira en el mismo sentido que el servo. Pareja de pinza 40–40 = −1 (apertura
simétrica de los dos dedos).

## 4. Montaje según video

- **Pinza 2×40T (0:40, 6:27):** taladra el piloto Ø2.0 a tu tornillo,
  o pega. Distancia entre ejes de dedos 20.0 mm.
- **Muñeca 1×40T (7:31):** va sobre el cuerno redondo del MG996R n.º 4.
  Taladra el centro a Ø6.1 + 4×Ø2.0 en Ø14 mm para atornillar al cuerno
  (Ø21×6), o pega. Espesor 6 mm = altura del cuerno, queda a ras.
- **Antebrazo 1×34T loco (8:49):** tornillo M2×8 como eje muerto,
  3 arandelas M2 a cada lado (Ø2.2/Ø5/0.3). El taladro Ø2.2 ya lleva
  0.2 mm de juego para giro suave. Aprieta solo hasta que gire libre.

Impresión: 0.2 mm capa, 2 paredes, 15 % relleno, PLA o nailon. Limpia
los flancos antes de montar.

## 5. Verificación con servos (medida en tus archivos)

- 4× MG996R presentes (60×21×44) + 3 cuernos round Ø21×6 + 1 cuerno 4pad.
- G40 Ø21 = Ø del cuerno round: asienta perfecto encima.
- M2 Ø2.0 vs taladro 34T Ø2.2: juego 0.2, giro libre con arandelas.
- Pila 6 + 6×0.3 ≈ 7.8 mm: el M2×8 del video vale si las paredes son
  finas; si tu horquilla es gruesa usa M2×12.
- Relación de contacto medida: 40–40 = 1.71, 40–34 = 1.70 (> 1.4,
  contacto continuo). Caja STL medida: 21.0×21.0×6 y 18.0×18.0×6.
- Faltantes en tu STEP (no es culpa de los engranajes): no hay SG90 de
  pinza ni base S1M, y `MB3M` sigue colgante. Añade el SG90 (37×32×17)
  en F1/F2 o la pinza no se moverá.

## 6. Trabajo ya hecho en tu ensamble abierto (`emsamble`)

El 27/11 se hizo directamente en el archivo abierto de Fusion 360:

- Juego completo en el archivo: 4×40T + 1×34T (módulo 0.5, 2 mm).
  Se creó el 40T faltante (`G40_pinza_B` y `G40_pinza_A`, sólidos nativos
  evolventes, vol 0.607 cm³, Ø21.0×2.0 mm medidos en vivo).
- 40T de entrada asentado coaxial en el cuerno round de la muñeca
  (centro −27.401, −3.090, −0.596 cm, verificado en vivo).
- Pareja de pinza engranada a 20.0 mm en el origen (centros −1.0/+1.0 cm,
  coplanares) y demostrada con contrarrotación ±9° (un paso) sin
  desplazamiento de centros.
- El loco 34T queda en el origen pendiente del eje de salida de muñeca:
  el eje de salida no se pudo identificar sin ambigüedad a ciegas
  (los dos GEAR viejos están a 37.8 mm con 3.6 mm de desfase axial,
  no engranan), así que no se movió nada a una posición dudosa.
- Falta en el archivo: el micro servo SG90 de la pinza (sin él los dos
  40T no tienen accionamiento) y las juntas de revolución finales.
- Tren de muñeca colocado y verificado en vivo el 27/11: entrada sobre el
  cuerno (−27.401, −3.090, −0.596), loco en el punto medio, salida sobre
  el eje del tambor (−30.699, −3.455, 1.163). Distancias 18.776/18.776 mm
  (nominal 18.5), coplanares 0.0 mm, fase de dientes < 1.3°.
- Pareja de pinza engranada a 20.0 mm en el origen y fasada diente-hueco
  (A a 0°, B a −4.5°).
- Estado final verificado en vivo (todo en una pasada): centros de tren
  en su sitio, distancias 18.776/18.776 mm, planos correctos (normales
  = eje), fase < 0.5° en los 5 engranajes, interferencia cero entre
  entrada-loco y solo 0.001 mm³ residuales entre loco-salida y pinza
  (contacto de flancos despreciable frente a tolerancias de impresión).
  Prueba de giro por código (27/11): entrada +45° → loco −52.94°
  (relación 40/34, sentido contrario) → salida +45° (relación total
  1:1, mismo sentido que la entrada), y +22° adicionales, con residuos
  de fase < 3° e interferencia ~0 en cada paso. Verificación estática
  final en una sola pasada: centros en su sitio, distancias
  18.776/18.776/20.0 mm, planos correctos (normales = eje), fases
  < 0.5°, interferencia nula salvo 0.001 mm³ residuales.
  Nota: no se dejó acoplamiento permanente por código. Se intentó
  de dos formas en este mismo ensamble: la junta de revolución regular
  desplaza el engranaje ~12 mm fuera de su centro verificado al crearla,
  y la junta as-built creada por código deja las piezas en el origen;
  ambas se revirtieron dejando el tren intacto y verificado (centros
  18.776/18.776/20.0, fases < 0.5°, interferencia ~0, medido en vivo y
  guardado). Motion Link sí existe en la API, pero exige juntas previas
  que no se pueden crear por código sin romper el engrane. Por eso las
  3 juntas y los 2 Motion Links quedan como paso manual en Fusion
  (5 min, sin riesgo porque las piezas ya están en su sitio): Ensamblar
  > Junta > Revolución (o as-built) sobre el taladro de cada engranaje,
  luego Ensamblar > Vínculo de movimiento con relación 40:34 invertido
  (entrada-loco) y 34:40 invertido (loco-salida). Además se observó que
  las posiciones decaen al origen entre operaciones: ante cualquier
  duda, reejecutar restore_all.py y guardar; no editar el archivo
  mientras otro proceso lo tenga abierto.

## 7. Cómo montarlo en Fusion

1. Importa cada STL (Insertar → Malla → convertir a B-Rep).
2. Sustituye las 2 copias de `GEAR` por 3× G40 + 1× G34.
3. Crea los ejes a 20.0 / 18.5 / 37.0 mm según el punto 3.
4. Restringe servo→40T como rígido al cuerno, 34T como libre sobre M2.
5. Gira el servo ±90°: la muñeca debe seguir ±90° en el mismo sentido,
   y la pinza abrir/cerrar simétrico.
