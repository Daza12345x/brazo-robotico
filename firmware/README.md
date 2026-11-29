# Firmware ESP32 — 5 lazos PID independientes

Proyecto PlatformIO (`esp32dev`, framework Arduino). La PC envía referencias
por serie (JSON por línea, ver [fase4](../docs/fase4_gui.md)); el ESP32 cierra
cada lazo a 100 Hz con el potenciómetro interno del servo como realimentación.

## Estructura

- `platformio.ini` — entorno `esp32dev`.
- `include/config.h` — pines, PID iniciales, tiempos, umbrales. AJUSTAR al
  cableado real antes de energizar.
- `src/nucleo/` — lógica pura ISO C++ (sin Arduino): `pid`, `calibracion`
  (mapa ADC↔grados + fallos), `seguridad` (paro/fallo latch, timeout,
  bloqueo), `protocolo` (JSON), `articulacion` (canal completo).
- `src/main.cpp` — único archivo Arduino: ADC (12 bit, 11 dB), PWM+dirección,
  NVS (Preferences) para PID/calibración, serie a 115200.
- `host_test/test_main.cpp` — banco en PC del núcleo (planta simulada +
  inyección de fallos). Requiere toolchain C++ (aquí no hay: se validó con
  el gemelo `tests/test_firmware.py`, misma matemática y umbrales).

## Cableado (defecto, verificar)

| Canal | Pot (ADC1) | H-bridge DIR_A / DIR_B / PWM |
|---|---|---|
| J1 | GPIO32 | 25 / 26 / 27 |
| J2 | GPIO33 | 14 / 12 / 13 |
| J3 | GPIO34 | 16 / 17 / 18 |
| J4 | GPIO35 | 19 / 21 / 22 |
| J5 | GPIO36 | 23 / 5 / 15 (deshabilitado: sin geometría ni calibración) |

Solo ADC1 (sin WiFi). Potenciómetros a 3.3 V (si van a 5 V, divisor antes del
ADC o se quema la entrada). Puentes H y fuente según corriente real de los
MG995/MG996R (picos de arranque/bloqueo: medir, no alimentar desde el ESP32).

## Calibración (obligatoria por canal)

1. Mover el eje al mínimo físico, leer ADC → `adc_min`, `deg_min` (medidos).
2. Repetir al máximo → `adc_max`, `deg_max`.
3. Enviar `{"tipo":"calibrar","datos":{"j":0,"adc_min":..,"adc_max":..,
   "deg_min":..,"deg_max":..}}`. Sin calibrar, el canal no se mueve.
4. Repetir por canal; J5 queda pendiente (fase 8 + hardware del gripper).

## Protocolo (resumen; ver `protocolo.h`)

PC→ESP: `mover {q:[..]}`, `home`, `pid {j,kp,ki,kd}`, `calibrar {...}`,
`paro`, `rearmar`, `ping`. ESP→PC: `telemetria`, `ack`, `error`.
Timeout 1000 ms sin comando → PWM 0 (recuperable). `paro` y fallos hacen
latch; `rearmar` solo habilita si la causa se resolvió.

## Compilar y subir (PC con toolchain)

```sh
cd firmware
pio run -t upload && pio device monitor
```
