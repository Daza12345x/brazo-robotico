# Proyectos PlatformIO — PID por eje (banco de pruebas)

Workspace PlatformIO con un programa por prueba. Cada `.cpp` de `src/` es un
firmware independiente (se elige con `build_src_filter` en `platformio.ini`).

## Programa actual

`src/pid_all.cpp` (entorno `pid_all`, por defecto): J1+J2+J3 en **una sola
placa ESP32** — pot 36 + TB6612 canal A (base), pot 39 + canal B, pot 34 +
canal C. PID siempre activo en J2/J3; la base apaga motor al llegar.
Protocolo serie (115200): `J1 50` = ir a % | `S`/`S1` = estado |
`RAW` = crudas | `F1`/`R1` = jog 0.8 s | `X` = sostener todo | `L` | `H`.

Subirlo: `pio run -e pid_all -t upload` (placa en
`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`).

## Programas anteriores (un eje por placa, de referencia)

- `pid_manual34_39.cpp`, `pid_manual35_39.cpp`, `pid_manual36.cpp`,
  `pid_manual39_360.cpp`, `pid_manual39.cpp` (+ pruebas `eje*_*.cpp`,
  `*_sweep`, `*_adc_scan`, `pid_base`, `pid_repeat`, `sinpid39`, `main`).
- `include/joint_calibration.h`: topes medidos por eje.

## Nota

Es la vía de prototipado rápido por eje; la arquitectura objetivo del repo
vive en `../firmware/` (5 lazos PID + protocolo JSON). No mezclar pines:
este banco usa pot 36/39/34 con TB6612 A/B/C según `pid_all.cpp`.
