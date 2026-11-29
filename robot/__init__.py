"""Modelo cinematico del brazo robotico de 5 ejes (fases 1-2).

Fuente de verdad: config/geometria.json (levantamiento real del ensamble CAD).
Solo biblioteca estandar. Angulos en grados, longitudes en mm.
q = (q1..q4) son giros relativos a la pose CAD (q = 0 es la pose del modelo).
J5 (gripper) no tiene geometria en el CAD y queda fuera del modelo.
"""
