# Hito 3 — Supervisor con salida segura

Estado: **programado y probado en el gemelo (7 dic 2026). Falta en el robot (con el instructor).**

## Qué vigila (`reto/supervisor.py`, dentro de nivel1.py y calibrar_camara.py)
| Causa (PDF §10) | Cómo | Límite (config) |
|---|---|---|
| Giro del cuerpo | yaw de la IMU desde el inicio de la tirada | 5° (`seguridad.yaw_max_deg`) |
| Inclinación | roll/pitch de la IMU | 10° |
| Paso | una junta de la pierna se aparta de donde estaba (con rt/lowcmd las piernas están en postura fija) | 5° (`supervisor.paso_deg`) |
| Choque | consigna − medida en el brazo | 10° |
| Fuerza | FORCE_ACT de cualquier dedo | 1200 gf |
| Cámara | sin fotogramas 1 s, o tapada (brillo < 20 o profundidad válida < 20 %) | |
| Mano | no responde por Modbus | |
| Cuerpo | arnes.py congelado / amortiguado / brazos ya no prestados / rt/lowstate callado | |
| Excepción, Ctrl+C | en el programa | |

Salida segura: 1) congelar el brazo, 2) subir las manos 10 cm (IK), 3) abrir las manos, 4) pose de espera, 5) devolver
los brazos al operador (equivale a "bajar el peso a 0": arnes.py los sostiene). **Subir antes de abrir** (8 dic): con
la yema a ~1 cm de la mesa, al abrir la mano los dedos cerrados barrían hacia abajo y golpeaban el tablero (gemelo:
653 y 1152 gf, 3 contactos no previstos; tras el cambio, 39 gf y 0). Si no se puede subir (cuerpo congelado), una mano
a menos de 5 cm de la mesa no se abre, y se anota. En el gemelo el límite de "cámara sin fotogramas" es ×3 (la
cámara virtual es lenta: 2 falsas salidas en 10 tiradas); en el robot, 1 s. Registro a 50 Hz en `supervisor.csv`, eventos en `supervisor_eventos.csv`.

## Pruebas en el gemelo (robot_real, pulgar derecho averiado, d = 0.18, cámara calibrada)
| Prueba | Resultado |
|---|---|
| Normal, 4 tiradas | 16/16 dianas, sin falsas alarmas. Máximos: giro 1.7°, pierna 0.8°, seguimiento 1.6° |
| Tapar la cámara al bajar | salta en < 1 s: congela, abre, sube, espera, devuelve |
| Giro de 6° en la IMU | salta: congela, abre, (ya arriba) espera, devuelve |
En el robot: tapar la cámara con un cartón; `nivel1.py --simular-giro S` (el supervisor ve 6° a los S s).

## Deriva del yaw de la IMU (resuelto en el gemelo)
La IMU del robot real deriva hasta 3.5°/min (equipo anterior): en una tirada de 2–4 min pasaría de 5° sin que el
cuerpo gire. El supervisor mide el giro con la CÁMARA: el rumbo (desde el torso) de cada ArUco de la mesa visible
(la mesa no se mueve; basta con uno: la mano izquierda en la pose de espera tapa el 2). Si no ve ninguno, usa la IMU
menos la deriva estimada. Gemelo: un salto de 6° en la IMU con el cuerpo quieto ya NO para la tirada (cámara 0.48°,
deriva estimada 7.1°); el giro simulado (`--simular-giro`) sí. Tirada normal: giro máximo 0.44° (antes, por la
deriva, 1.7°).
