# Hito 2 — Calibración cámara–torso (y la mano)

Estado: **programada y probada en el gemelo (7 dic 2026). Falta en el robot.**

PDF §5: "Calibración: poses de las juntas + detecciones del marcador de la mano → transformación cámara-torso y su
error residual. Fichero de calibración con fecha; el resto del sistema no lleva ninguna transformación en el código".

## Método (`reto/calibracion.py`, `herramientas/calibrar_camara.py`)
- ArUco DICT_4X4_50 de 5 cm en el dorso de cada mano (ID 0 izquierda, 1 derecha; los del equipo anterior).
- ~15 poses por mano, generadas en el momento: dorso hacia la cámara (hasta 30° de inclinación), alcanzables (IK),
  sin choques con la mesa medida (≥ 5 cm) ni con el robot, marcador entero en la imagen; ordenadas por cercanía.
- En cada pose: 8 s de movimiento, 1 s quieto, juntas **medidas** (no las consignas, PDF §6.1.4) y 3 fotogramas:
  centro del marcador (px) y su profundidad (mediana dentro del marcador).
- Incógnitas: pose de la cámara en el torso (6) y centro de cada marcador en su muñeca (3 + 3).
  Mínimos cuadrados robustos (soft-L1) con el residuo de píxel y el de profundidad (1 mm ≈ 0.3 px).
- Salida: `datos/calibracion_<fecha>/calibracion.json` y `datos/calibracion.json` (fecha, R, t, centros de los
  marcadores, residuo en px y mm, muestras). Se usa con `--camara calibracion` en medir_mesa, nivel1 y ver_camara.

## Resultados en el gemelo (cámara verdadera = la del equipo anterior; arranque desde la nominal, 3.5 cm y 4.5° mal)
| Prueba | Muestras | Error de la cámara | Residuo |
|---|---|---|---|
| Sintética (render sin dinámica, 1 mrad de ruido en juntas) | 30/30 | 2.3 mm, 0.11° | 0.49 px, 0.7 mm |
| Gemelo completo (de pie en el arnés, brazos prestados, ~5 min) | 30/30 | **1.4 mm, 0.07°** | 0.07 px, 0.3 mm |
Centros de los marcadores recuperados a < 1 mm de donde están pegados en el gemelo.

Nivel 1 con esta calibración (d = 0.18, robot_real + pulgar derecho averiado): 3 tiradas, 12/12 dianas, error
0.47–0.76 cm, fuerza ≤ 52 gf.

## La mano
`nivel1.py --probar-mano izquierda|derecha`: táctil y FORCE_ACT del índice en vivo para calibrar los umbrales de
contacto con la báscula. Pendiente: tabla por objeto (nivel 2) y curva de pasos (§6.3).
