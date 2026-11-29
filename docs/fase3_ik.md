# FASE 3 — Cinemática inversa analítica

## Módulo
[robot/cinematica_inversa.py](../robot/cinematica_inversa.py):
`ikine(x, y, z, gamma=-90.0, q_actual=(0,0,0,0), limites=None)` → dict con
`alcanzable`, `q`, `motivo`, `rama`, `soluciones`, `error_fk_mm`.

Método (marco {0}): q1 por restricción axial `(T−O1)·u(q1) = tz` (2 ramas);
centro de muñeca con el parámetro γ (ángulo absoluto en el plano del brazo,
−90° = herramienta hacia abajo); 2R clásico (2 ramas codo); q4 por cierre de
orientación. Se evalúan 4 combinaciones, se filtra por límites y se elige la
más cercana a `q_actual`. Sin solución: `alcanzable=False` con motivo
(base / codo fuera del alcance / límite).

## Pruebas
[tests/test_ik.py](../tests/test_ik.py) + regresión FK: **15/15 en verde**.
Roundtrip sobre una malla de 36 poses (incluye q4 ≠ 0), recuperación exacta
con semilla, ejemplo del pliego (150, 100, 200) correctamente declarado
inalcanzable (está a ~498 mm, alcance máximo ~220 mm), punto lejano, punto
sobre el eje J1, filtro de límites (se encontró y corrigió un bug real del
filtro durante las pruebas) y selección de solución cercana.

## Notas
- `limites=None` por defecto porque el JSON los trae `null` (sin medir no se
  inventan); el filtro queda operativo para la fase 8.
- J5 sin geometría: fuera del modelo.
