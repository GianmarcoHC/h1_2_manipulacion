# Hito 1 — Espacio de trabajo: mapa de alcance, distancia d y mesa fijada

Estado: **preparado y probado en el gemelo (7 dic 2026). Falta hacerlo en el robot** (procedimiento en
`PROCEDIMIENTO_ROBOT.md`, sección "El Hito 1 en el robot").

PDF R40-RT-H1_2-0002, §8: *"mapa de alcance en el PC con el URDF y el IK. Entregable: mapa de alcance sobre el
tablero, distancia d elegida y justificada, y mesa fijada"*. Preguntas que responde: §6.1.1 (qué parte de la mesa
alcanza cada mano, palma abajo y de lado, y cómo cambia con d) y §6.1.2 (qué parte ve la cámara, a qué distancia,
y cuánto ruido tiene la profundidad sobre el tablero vacío).

## 1. La cámara

La D435i va **en la cabeza, fija al torso**: se mueve con el robot. Todo se mide en el marco del torso (x adelante,
y a la izquierda, z arriba; origen en la pelvis, que coincide con `torso_link` con la cintura a 0).

| Pose de la cámara | Posición (m) | Inclinación | De dónde sale |
|---|---|---|---|
| Nominal (`camara` en `reto.yaml`) | (0.110, 0, 0.680) | 52.3° | Altura e inclinación del reto del seguidor; x de la malla de la cabeza |
| Referencia (equipo anterior) | (0.101, 0.029, 0.697) | 48.5° | Su calibración con los ArUco de las manos (32 poses, 1.7 mm) |
| Provisional (Hito 1) | se mide | se mide | `medir_mesa.py --ajustar-plano --regla` (abajo) |

La x nominal antigua ("la puntera 2 cm detrás de la vertical de la cámara") daba 0.21–0.27 m: por delante del pecho
(0.074), imposible. La cara de la cabeza está en x = 0.125 a la altura de la cámara.

## 2. Medir la mesa con la cámara (`reto/mesa.py`, `herramientas/medir_mesa.py`)

1. Profundidad → nube de puntos; **plano del tablero** por RANSAC con los puntos a ±8 cm de la altura esperada.
2. **ArUco** de las esquinas (4X4_50, 4 cm; IDs 2/3 al fondo, 4/5 delante) en el color; el rayo de su centro se corta
   con el plano (no se usa la profundidad del papel).
3. **Marco de la mesa**: ajuste rígido 2D entre los ArUco vistos y su sitio en la mesa. Con un solo ArUco, el giro
   sale del **borde del fondo** en la profundidad; sin ninguno, de los bordes (fondo y laterales).
4. Resultado en el torso: borde cercano, **d** (desde el pecho), lateral, giro, altura de la mesa, inclinación del
   plano, ruido, y la parte del tablero que ve la cámara.

Con la cámara en x ≈ 0.10–0.11 solo se ven los **dos ArUco del fondo**, en los bordes de la imagen; los cercanos
quedan fuera del color. Si la mesa está girada unos 3° se pierde uno: la herramienta lo avisa y no da la mesa por
colocada hasta ver los dos.

### Validación en el gemelo (cámara virtual con verdad conocida)

| Caso | Error del borde | Error lateral | Error de giro |
|---|---|---|---|
| Gemelo perfecto, 8 colocaciones (±6 cm, ±6°) | ≤ 0.7 cm | ≤ 0.1 cm | ≤ 0.12° |
| Imperfecciones (ruido de profundidad 4 mm a 1 m, 5 % sin dato) con la cámara correcta | ≤ 0.1 cm | ≤ 0.1 cm | ≤ 0.08° |
| Imperfecciones, midiendo con la cámara **nominal** (la verdadera es la de referencia) | 4–5 cm | 5.6 cm | 1.2° |

Profundidad del tablero visto: 0.77–1.00 m; ruido del plano 2.7 mm (gemelo con ruido); tiempo de una medida con 5
fotogramas: ~0.1 s en la laptop.

## 3. Pre-calibración de la cámara para el Hito 1 (plano + regla)

Hasta la calibración con las manos (Hito 2), la pose de la cámara se corrige con la propia mesa:

- **Plano** (`--ajustar-plano`, con `--imu` para la inclinación del torso): la mesa tiene que salir horizontal y
  a 0.86 m → corrige la inclinación y la altura de la cámara.
- **Regla** (`--regla D LATERAL GIRO`): d, desplazamiento lateral y giro medidos a mano → corrige x, y y el giro.
  Guarda `datos/camara_provisional.json`.

| Gemelo, de pie en el arnés (torso a 5.8°), cámara verdadera = referencia | Borde | Lateral | Giro |
|---|---|---|---|
| Nominal | −4.6 cm | −5.2 cm | +1.2° |
| + plano | +0.6 cm | −2.0 cm | +1.3° |
| + regla (d, lateral, giro) | 0.0 cm | 0.0 cm | 0.0° |
| Cámara recuperada frente a la verdadera | 1.6 mm | | 0.17° |

En el robot, la precisión la pone la regla (±0.5 cm, ±0.5°). Después de esto, el resto de colocaciones (otra d,
bandejas) se miden con la cámara a ~1 mm.

## 4. Mapa de alcance (`herramientas/mapa_alcance.py`)

IK propia (pinocchio) en una rejilla de 2.5 cm con el TCP a 5 cm sobre el tablero, palma abajo (0/20/35° de
inclinación, 12 giros) y de lado; cada solución se comprueba en MuJoCo contra mesa, **labio y asas del carrito**,
bandejas y el propio robot (holgura 1 cm). Pelvis a 0.98 m (postura de FSM 201).

**Zona útil** = zona de recogida (40 × 25 cm, centrada en el tablero) que se ve en color y alcanza alguna mano
con la palma abajo.

| d (m) | 0.10 | 0.12 | 0.14 | 0.15 | 0.16 | 0.17 | 0.18 | 0.20 | 0.22 | 0.25 | 0.30 | 0.35 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Zona útil, cámara de referencia | 60 % | 68 % | 68 % | 68 % | 68 % | 68 % | 68 % | 68 % | 58 % | 48 % | 28 % | 8 % |
| Zona útil, cámara nominal | 80 % | | | 88 % | | | | 68 % | | 48 % | 28 % | 8 % |

- **Línea de las bandejas** (y = ±0.30): la mano de su lado llega con la palma abajo hasta **x = 0.55**, con
  cualquier d (es el brazo, no la mesa). La mano contraria **no llega** a las bandejas del otro lado con ninguna d
  (pregunta del PDF §4).
- La franja útil en x es **0.40–0.55**: abajo empieza lo que ve el color, arriba acaba el alcance con la palma abajo
  (lo más lejano solo se coge de lado). El equipo anterior midió 0.40–0.52 en el robot.

![mapa d = 0.20](hito1/mapa_d20_camara_referencia.png)

## 5. Elección (provisional hasta medir en el robot)

- **d = 0.20 m** (borde cercano en x = 0.274):
  - la zona útil es la misma entre 0.12 y 0.20 (68 % con la cámara de referencia) y baja a partir de 0.22;
  - por abajo limita el **muslo contra el carrito**: el equipo anterior lo midió en el robot real en x ≥ 0.24 m
    (d ≥ 0.17; el modelo, con un tablero liso de 3 cm, no lo ve). 0.20 deja 3 cm de margen;
  - dentro de 10–35 cm (PDF).
- **Bandejas**: y = ±0.30 (PDF); en x, **B y D en 0.53** (2 cm dentro del alcance de 0.55) y **A y C en 0.37**
  (16 cm entre centros). Con la x por defecto (±8 cm del centro de la mesa) B y D quedaban en 0.60: fuera de alcance.
  Las cercanas (A, C) no se ven enteras en el color: para soltar no hace falta verlas.

## 6. Lo que hay que medir en el robot (y cambiar en `config/reto.yaml`)

| Qué | Cómo | Dónde va |
|---|---|---|
| Altura de la pelvis de pie | `grabar_estado.py` + `altura_pelvis.py` | `cinematica.altura_pelvis` |
| Pose de la cámara | `medir_mesa.py --imu robot --ajustar-plano --regla ...` | `datos/camara_provisional.json` |
| Carrito: labio, asas, medidas | regla | `escena.carrito`, `escena.mesa` |
| ArUco: IDs y a cuánto del borde | regla | `escena.aruco` |
| Muslo y base del pórtico contra el carrito | acercar el carrito con el robot de pie | decide el mínimo de d |
| ¿Se ven los dos ArUco del fondo? | `medir_mesa.py --vivo` | si no, moverlos hacia dentro |

Después: `./pc.sh herramientas/mapa_alcance.py --camara provisional --d 0.17 0.20 0.22 --altura-pelvis <medida>`.

## 7. Límites conocidos

- La percepción usa solo el **color** (y la profundidad alineada a él): no ve los ArUco cercanos. El IR ve más cerca
  (el equipo anterior leía el 4 y el 5 en el IR); se puede añadir al servidor de cámara si hace falta.
- El giro por el borde (cuando solo hay un ArUco) puede errar ~1.5° en el gemelo en marcha.
- La pre-calibración atribuye a la cámara todo lo que el plano tenga de inclinado: necesita la IMU bien (`--imu`) y
  la mesa a nivel.
