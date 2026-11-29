# FASE 5 — Firmware ESP32 + PID por articulación

## Entregable
Proyecto PlatformIO en [firmware/](../firmware) (`esp32dev`): núcleo ISO C++
testeable (`pid` con anti-windup e zona muerta, `calibracion` ADC↔grados con
detección de sensor desconectado/fuera de rango/bloqueado, `seguridad` con
paro y fallos latcheados, timeout recuperable y detección de bloqueo como
proxy de sobrecorriente, `protocolo` JSON compatible con la GUI,
`articulacion` por canal) + `main.cpp` Arduino (ADC 12 bit/11 dB, PWM,
NVS, serie 115200). J5 nace deshabilitado (sin geometría ni calibración).

## Verificación
- Aquí no hay toolchain C++ (MSVC sin SDK, sin gcc) ni PlatformIO, y el
  `main.cpp` solo compila para ESP32: el núcleo se validó con un gemelo
  conductual exacto en [test_firmware.py](../tests/test_firmware.py):
  **10/10 en verde**, más prueba cruzada real del protocolo contra
  `gui/nucleo.py` en ambas direcciones.
- Suite total del proyecto: **33/33 en verde** (8 FK + 7 IK + 8 GUI + 10 FW).
- Compilar y afinar ganancias en PC con toolchain (`pio run`); las ganancias
  actuales son punto de partida, no sintonía (fase 8). Calibración física
  obligatoria por canal antes de mover (ver [firmware/README.md](../firmware/README.md)).
