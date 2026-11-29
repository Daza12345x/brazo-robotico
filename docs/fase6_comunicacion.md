# FASE 6 — Comunicación PC ↔ firmware

## Módulos
- [robot/comunicacion.py](../robot/comunicacion.py): `ClienteBrazo` sobre
  transporte inyectable (`TransporteSerie` con pyserial perezoso,
  `crear_loopback` para pruebas). Transacciones mover/home/pid/calibrar/
  paro/rearmar/ping, lectura de telemetría con reensamblado de líneas,
  `descartar_entrada()` (la telemetría a 10 Hz se acumula si no se lee:
  hallazgo de las pruebas) y `perdida()` para detectar caída del enlace.
- [firmware/sim/firmware_sim.py](../firmware/sim/firmware_sim.py): simulador
  del `main.cpp` en un hilo (mismo protocolo, lazo 10 ms, timeout 1 s,
  telemetría 10 Hz, reloj de pared como `millis()`).
- GUI: pestaña Comunicación con serie real, simulador y seguimiento por
  telemetría cada 500 ms; `mover_al_punto` envía al firmware si hay conexión.

## Verificación
[tests/test_comms.py](../tests/test_comms.py): 9 pruebas contra el simulador
(ping, mover+convergencia, home, paro latch + rearme, timeout que corta PWM,
pérdida del lado PC, línea corrupta, trayectoria cartesiana completa).
**Suite total: 52/52 en verde.**

## Hallazgos aplicados al firmware real
- Arranque sin calibrar = apagado seguro SIN latch (antes hacía latch de
  FALLO al primer ciclo). Corregido igual en `main.cpp` y simulador.
- La GUI debe descartar cola antes de leer estado fresco.
- Precision honesta del lazo: zona muerta 1°/eje ≈ hasta 8 mm de TCP
  (ver fase 8). Sin hardware: serie real pendiente de probar en campo.
