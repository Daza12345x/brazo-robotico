# FASE 2 — Modelo matemático y cinemática directa

## Módulo
[robot/cinematica.py](../robot/cinematica.py) (solo biblioteca estándar; grados y mm):
`cargar_geometria`, `construir_modelo` (marcos + DH + herramienta reconstruida
desde los ejes), `fkine(q1..q4)` (giros relativos a la pose CAD; q4 = muñeca,
0 por defecto), `ejes_modelo` (rectas J1–J4 para la fase 3). `fkine` devuelve
TCP, T05, orígenes O1–O3 y el eje J4 actual en marco del modelo.

## Pruebas
[tests/test_fk.py](../tests/test_fk.py): 8 pruebas, todas en verde
(`python -m unittest discover -s tests -v`; ejecutadas en el Python de Fusion
ante la falta de Python local):
q0→TCP (< 0.5 mm), orígenes q0, longitudes 90.5/90.51 invariantes en 5 poses,
movimiento plano con q1 fijo, círculo de J1, radio 39.41 mm sobre el eje J4
actual, herramienta ortonormal, límites aún `null`.

## Notas
- Sin Python local (solo stub de Store): la validación corrió en Fusion;
  el módulo corre en cualquier Python 3.8+.
- Límites articulares siguen `null` hasta la medición física (fase 8).
- J5 sin geometría: fuera del modelo hasta medirlo.
