# FASE 7 — Integración de los actuadores

## Alcance
Cadena completa con el simulador como planta: IK → `ValidadorTrayectoria` →
`ClienteBrazo` → firmware → telemetría → FK/GUI.

## Verificación
[tests/test_integracion.py](../tests/test_integracion.py): secuencia de poses
(pose CAD, demo con números redondos, HOME), rechazo de J5 (`calibrar j=4`
→ error), PID remoto (ok + canal inválido → error), `EstadoRobot` de la GUI
siguiendo la telemetría, repetibilidad (ver fase 8). Integrado en la suite:
**52/52 en verde.**

## Demo verificada de punta a punta
Objetivo `X=-260, Y=-65, Z=-40, γ=-60°` → IK rama válida → mover →
convergencia a ≤1°/eje → TCP a <8 mm del pedido → HOME. Todo contra el
simulador; con hardware real el único cambio es el transporte serie.
