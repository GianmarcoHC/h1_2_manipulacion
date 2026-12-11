# Nivel 1 — Tocar dianas con la yema del índice

Estado: **funciona en el gemelo (7 dic 2026). No probado en el robot**. En el robot va después de los hitos 2
(calibración cámara–brazo) y 3 (simulacro), como pide el PDF §8.

PDF §4: cuatro cruces de 2 cm al azar en la zona de recogida; el robot toca el centro de cada una con la yema del
índice, **detecta él mismo el contacto**, se retira y pasa a la siguiente. Error de la yema ≤ 2 cm, fuerza ≤ 300 gf,
ningún paso.

## Cómo está hecho

| Pieza | Archivo | Qué hace |
|---|---|---|
| Brazos prestados | `reto/brazos.py`, `arnes.py` tecla `[p]` | El cuerpo (único que publica `rt/lowcmd`) presta los brazos por UDP local: `mover`, `camino` (varios puntos de paso con una sola mínima sacudida), `detener`, `latido`, `devolver`. Si el programa calla 2 s, los brazos se detienen y vuelven al operador |
| Mano | `reto/mano.py` (`Mano`) | `preforma` escribe FORCE_SET **antes** de los ángulos (PDF §5); `tactil_indice` lee la punta (4110, 9 taxeles) y la yema (4128, 96) |
| Percepción | `reto/dianas.py` | Plano del tablero con la profundidad; cinta clara sobre la mesa negra; forma de cruz (llenado y tamaño) y dentro de la zona de recogida; centro = cruce de las dos tiras; rayo contra el plano |
| Planificación | `reto/tocar.py`, `reto/choques.py` | IK de la yema del índice (`cinematica.tcp_indice_*`) con el dedo 35–75° hacia abajo; el punto de contacto es el vértice más bajo de la falange; bajada en recta por puntos de paso; holgura del resto de la mano ≥ 1.5 cm; mano de su lado o la otra si no llega |
| Programa | `herramientas/nivel1.py` | Mira → planifica → por cada diana: sobre ella (8 s), reposo del táctil, baja en recta (8 s) leyendo el táctil y FORCE_ACT, **detiene al tocar**, sube (8 s). Al final, brazos a la espera, manos abiertas, brazos devueltos |
| Gemelo G2 | `sim/gemelo/manos.py` | Servidor Modbus por mano con los registros de la Inspire, dedos con par, fuerza por dedo y táctil del índice; cada toque de la yema se registra con su fuerza y su distancia a la diana (verdad) |

Contacto: cualquiera de estos tres (config `nivel1`): un taxel +15 sobre el reposo, la suma de todos +75 (4 sigma
del ruido; detecta toques de ~20 gf), o FORCE_ACT del índice +80 gf. Las unidades del táctil en el gemelo son inventadas (1 por gf): **hay que medirlas en la
mano real** (Hito 2, con la báscula).

## Resultados en el gemelo

Robot de pie en el arnés (operador automático), mesa a d = 0.20 del robot de pie, cámara virtual siguiendo al torso.

| Prueba | Dianas tocadas | Error de la yema (verdad del gemelo) | Fuerza máxima |
|---|---|---|---|
| Semilla 3, sin imperfecciones | 4 de 4 | 0.2–0.4 cm | 46–54 gf |
| Semilla 3, imperfecciones `robot_real` (cámara de referencia) | 4 de 4 | 0.6–0.7 cm | 44–55 gf |
| Semilla 0, `robot_real` (una diana al límite del alcance) | 4 de 4 | 0.5–0.6 cm | 22–37 gf |

Duración: ~25 s por diana (8 s ir + 8 s bajar + 8 s subir) + 8 s por cambio de mano: ~2 min las cuatro.

## Lo que se encontró por el camino

- **Los dedos del gemelo no tenían fuerza** (rango de par [0, 0] desde el G1): el índice colgaba y tocaba 5 cm
  atrás. Ahora ±1 N m por junta, y los dedos de una misma mano no chocan entre sí (las mallas se interpenetraban).
- **Alcance**: con la pelvis a 0.98 m, el índice llega al tablero hasta x ≈ 0.58–0.61 m del torso (más lejos cuanto
  más inclinado hacia delante está el torso: de pie en el gemelo, ~6°). La zona de recogida con d = 0.20 llega a
  x ≈ 0.60: las dianas del fondo están **al límite**. Ahí la bajada apunta solo 0.6 cm bajo la mesa y el toque es
  suave (~20 gf). Si en el robot no llegan, bajar d a 0.17 (mínimo por el muslo) acerca la zona 3 cm.
- De pie, la pelvis del gemelo queda ~5.5 cm detrás de donde colgaba: la mesa se coloca respecto al robot DE PIE
  (lo hace `medir_mesa` en el robot; en las pruebas del gemelo, `--mesa -5.5 0 0`).
- La pose de la cámara manda: con la nominal (5 cm de error) el nivel 1 falla. Hace falta la provisional (plano +
  regla, ~2 mm) o, mejor, la calibración del Hito 2.

## Cómo probarlo en el gemelo (4 terminales)

```
./sim/gemelo.sh --escena dianas --semilla 3 --imperfecciones robot_real --mesa -5.5 0 0 --hz-lowstate 100 --sincrono 100
./camara.sh sim --gemelo --escena dianas --semilla 3 --imperfecciones robot_real --mesa -5.5 0 0
./pc.sh herramientas/arnes.py --sim --sincrono --hz 100        # Hito 0 hasta [e], luego [v] y [p] (prestar)
./pc.sh herramientas/nivel1.py --sim --camara referencia
```

## Pendiente

- Hito 2: calibración cámara–brazo con el ArUco de la mano (sustituye a `--camara referencia/provisional`).
- Medir el táctil y FORCE_ACT de la mano real contra la báscula (umbrales en gf de verdad).
- Hito 3: el supervisor completo (abortar al tapar la cámara o al girar el cuerpo) y el registro a 50 Hz.
