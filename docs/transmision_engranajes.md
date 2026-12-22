# Transmisión de la muñeca por engranajes

El servo de la muñeca está alojado en el antebrazo. Tres engranajes rectos llevan su giro
hasta el eje de la muñeca, con relación 1:1 y en el mismo sentido:

**entrada** (25 dientes, sobre el disco del MG996R) → **intermedio** (21 dientes, sobre un
eje de 3 mm) → **salida** (25 dientes, en la muñeca)

## Piezas

| Engranaje | Cantidad | Para imprimir | Para editar |
|---|---|---|---|
| 25 dientes | 2 | [STL](../CAD/engranajes/G25_m0p8_z25_b6_bore3p0.stl) | [F3D](../CAD/engranajes/GEAR_25T_M08.f3d) |
| 21 dientes | 1 | [STL](../CAD/engranajes/G21_m0p8_z21_b6_bore3p0.stl) | [F3D](../CAD/engranajes/GEAR_21T_M08.f3d) |

[`gen_gears_v2.ps1`](../CAD/engranajes/gen_gears_v2.ps1) vuelve a generar los dos STL en su
propia carpeta (PowerShell).

## Parámetros

| Parámetro | 25 dientes | 21 dientes |
|---|---|---|
| Módulo | 0,8 mm | 0,8 mm |
| Ángulo de presión | 20° | 20° |
| Diámetro primitivo | 20,0 mm | 16,8 mm |
| Diámetro exterior | 21,6 mm | 18,4 mm |
| Diámetro de raíz | 18,0 mm | 14,8 mm |
| Espesor | 6 mm | 6 mm |
| Taladro | 3,0 mm | 3,0 mm |

Perfil evolvente con 0,08 mm de holgura en cada diente, pensado para impresión 3D.
Distancia nominal entre centros: **18,4 mm**, con una relación de contacto calculada de 1,59.

## Movimiento

| Al girar la entrada +30° | Giro |
|---|---|
| Intermedio | −35,7° |
| Salida y muñeca | +30° |

En Fusion 360 se modela con vínculos de movimiento 21:25 y 25:21, y la muñeca va unida a la
salida con una restricción de ángulo. Probado de −90° a +90°, el error máximo fue de 0,001°
y los dientes no se solaparon en las posiciones revisadas.

## Antes de fabricar

- **Distancia entre centros:** en el CAD está a 18,7–18,8 mm, no a 18,4. Así habrá más
  holgura y menos contacto entre dientes; conviene ajustarla.
- **Fijación:** los engranajes solo tienen un taladro liso. La entrada necesita tornillos o
  pegamento sobre el disco del servo, y la salida necesita tornillos, chaveta o pegamento
  para arrastrar la muñeca.
- **Impresión sugerida:** capa de 0,2 mm, 2 paredes, 15 % de relleno, PLA o nailon.

Referencia usada para el montaje: video `AIsVlgopqJc` (muñeca 7:31, antebrazo 8:49).
