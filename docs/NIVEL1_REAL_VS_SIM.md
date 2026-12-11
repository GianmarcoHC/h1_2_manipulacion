# Nivel 1: por qué salió distinto en el robot que en el gemelo (sesión del 10-11 dic 2026)

En el gemelo el nivel 1 daba 4/4 con < 1 cm desde el principio. En el robot, la primera tirada tocó la mesa antes de
empezar a bajar y a ~5 cm de la cruz. Estas son las diferencias encontradas, con su dato y su arreglo. Tirada final
(la del informe): `datos/informe/nivel1_final_robot_20261211_035709/`, 4/4, < 1 cm, 42–91 gf.

| # | Diferencia | Cómo se vio (dato) | En el gemelo | Arreglo |
|---|---|---|---|---|
| 1 | **Mano–cámara en altura** | Al tocar, la yema MEDIDA (ángulos medidos + modelo) estaba 3.5–4.3 cm SOBRE la mesa que ve la cámara (7 contactos, media 3.9) | Cámara y brazo cuadran por construcción | `camara.correccion_torso_m` z = +3.9 cm (solo pose `provisional`) |
| 2 | **Mano–cámara en planta** | Con la altura ya bien, toques 1–4 cm hacia el robot y a la derecha (regla) mientras el modelo decía +0.4 x, +2 y | Ídem | x +1.5, y +3.3 cm (dos iteraciones con la regla) |
| 3 | **Brazo derecho** | Tras (1)–(2) la izquierda acertaba y la derecha tocaba 2–4 cm a la izquierda; el modelo decía que acertaba | Los dos brazos son el modelo | `nivel1.correccion_mano_m.derecha` = (−0.6, +2.8, 0) cm (solo `--robot`) |
| 4 | **El brazo se queda atrás** | Consigna − medida en la yema: 1–4 cm (0.9–2.9° por junta), sobre todo hacia abajo (peso) y al cruzar | Sin error: la compensación del peso usa el mismo modelo | kp 80/40 → 120/60; corrección EN VIVO sobre cada diana y otra a 2 cm de la mesa (jacobiana en cada punto de la bajada, para que baje recta) |
| 5 | **Movimiento a tirones** | Visto por el operador; error de seguimiento de hasta 5° | Sin fricción en los brazos | Más kp; movimientos 12–16 s |
| 6 | **Deriva del yaw de la IMU** | 1.35 °/min en línea recta con las piernas quietas (0.03°): salida segura a los ~4 min por "giro 5°" | 0.7 °/min (medido 8 dic) | Supervisor: giro del torso sobre los pies por las juntas de las piernas (no deriva); la IMU de respaldo |
| 7 | **Anular derecho** | Lee ~350 gf moviéndose en vacío; con FORCE_SET 300 se paraba (no formaba "señalar") → las dianas derechas sin plan o con la mano izquierda cruzando | Sensores ideales | `manos_ajuste.derecha.force_set_min` 650 en ese dedo |
| 8 | **Latido al escribir MOVER** | El cuerpo recuperaba los brazos a los 2 s mientras el operador escribía | En el gemelo no se pide la palabra | Latido mientras se espera la palabra |

## El gemelo ahora reproduce el robot
`sim/gemelo/imperfecciones/robot_real_11dic.yaml` (usar con `IMP=robot_real_11dic sim/pruebas/tirada.sh 1 ...`):
deriva del yaw 1.35 °/min, par de los brazos ×0.85 y fricción de 1 N·m por junta del brazo. Con eso el gemelo da el
mismo comportamiento que el robot: el brazo se queda atrás 1–1.5 cm y se desvía al bajar.

| Gemelo con `robot_real_11dic`, semilla 3 | Error de la yema a la cruz |
|---|---|
| Corrección del retraso solo arriba | 1.8–2.2 cm |
| Corrección arriba y a 2 cm de la mesa (`nivel1.corregir_cerca_m`) | 0.1–1.7 cm |

## Lo que queda por medir en el robot
- Volver a medir la corrección mano–cámara si se mueve la cámara o la mesa (las de la tabla valen para esta montura).
- Repetir con las cruces en otras posiciones: la del 11 dic con posiciones nuevas paró por la deriva de la IMU (ya
  arreglado), con 1 cm en las dos primeras.
