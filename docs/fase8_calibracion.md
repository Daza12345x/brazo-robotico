# FASE 8 — Calibración, precisión y validación

## Asistente
[robot/asistente_calibracion.py](../robot/asistente_calibracion.py):
`validar_medicion(j, adc_min, adc_max, deg_min, deg_max)` revisa rango ADC
(≥500 cuentas), recorrido (≥10°), signo consistente y canal 0..3, y arma el
comando `calibrar`. Probado en
[tests/test_calibracion.py](../tests/test_calibracion.py).

## Precisión medida (simulador)
Repetibilidad del objetivo demo 3 veces: dispersión del TCP < 4 mm.
Límite honesto del diseño actual: la zona muerta de 1°/eje permite reposar
hasta ~1° por articulación, apilable en ~8 mm de TCP. Opciones: bajar la zona
muerta a 0.3° tras calibrar con hardware (riesgo de oscilación) o aceptar
~8 mm. Las ganancias PID son punto de partida, no sintonía.

## Pendiente con hardware real (no inventable aquí)
1. Medir ADC en topes físicos por canal + grados reales → `calibrar`.
2. Barrer límites J1–J4 con el ADC y volcarlos a `geometria.json`
   (hoy `limites_articulares_deg` sigue `null`; el filtro ya está operativo).
   `limites_cad_deg` guarda los límites del ensamble de Fusion: sirven para el
   URDF, pero no sustituyen esta medición.
3. Confirmar MG995 vs MG996R, cableado, divisor a 3.3 V, puentes H y fuente.
4. Sintonía PID por canal (respuesta al escalón) y re-medir precisión.
5. J5: geometría del gripper + actuador, luego integrarlo.
6. Probar la serie real (`pip install pyserial`, `python -m gui.app`).
