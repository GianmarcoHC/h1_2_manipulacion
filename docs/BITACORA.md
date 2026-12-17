# Bitácora del reto

Lo medido, lo decidido y lo que cambió, con fecha. Es la base del informe final: cada número del informe tiene
que poder rastrearse hasta aquí y hasta un registro en `datos/`.

## 2026-12-06 — Preparación

- **Decisión:** cuerpo entero por `rt/lowcmd` con el robot en el arnés (no `rt/arm_sdk`). Motivo: con
  `arm_sdk` la marcha de Unitree da pasos al mover los brazos .
  Pendiente: confirmarlo con el instructor.
- Repositorio creado con la estructura de este README; entorno de la laptop instalado en `.deps/`
  (`herramientas/comprobar_entorno.py`: todo bien).
- Escena del simulador (`sim/escena/escena_reto.xml`) con mesa a 86 cm, zona de recogida 40×25, cuatro bandejas
  12×12 a ±30 cm y cuatro objetos de ejemplo. Distancia `d` de la mesa provisional: 0.20 m.
- Prueba de lectura de `rt/lowstate` contra el simulador con la escena: ~550 mensajes/s. Sin comandos el robot
  cuelga flojo de la banda y se inclina ~50° sobre la mesa (esperado).

## 2026-12-06 — Modelo con manos y viabilidad del gemelo propio

- El modelo con manos copiado al principio (`h1_2_inspire_description`) no era nuestro: se quitó. Se usa el
  **oficial de Unitree** (`modelo/h1_2_manos_oficial/`, de xr_teleoperate, Apache 2.0): 51 juntas (27 del cuerpo +
  24 de los dedos, sin acople), base flotante. Mallas tomadas de la copia del curso (Descargas).
- Medida de velocidad en la laptop (CPU ~1.4 GHz, batería): ese modelo + mesa + 2 objetos, física a 2 ms con PD en
  las 51 juntas → **~7 veces el tiempo real** (3400–3800 pasos/s). Los dedos necesitan armadura (0.002) y
  amortiguación (0.05); sin ellas la simulación diverge a los 12 ms.

## 2026-12-06 — Gemelo propio, etapa G1 (cuerpo, arnés, DDS)

- `sim/gemelo/`: física MuJoCo del H1-2 oficial con manos + estación del reto (`sim/mundo.py`, compartida con la
  escena de `unitree_mujoco`). Rangos, pares máximos y fricción de las 27 juntas tomados de `unitree_mujoco`
  (el modelo oficial tiene otros rangos de rodilla, ±0.26/2.05 frente a −0.12/2.19, y de flexión de muñeca).
  Cinemática de los dos modelos: iguales a ≤ 2 mm.
- Tres procesos (física, `rt/lowstate`, `rt/lowcmd`) con memoria compartida: publicar un LowState en Python cuesta
  ~2.5 ms en la laptop (0.6 ms rellenar + CRC, 1.9 ms `Write`), con la CPU a 0.4–0.8 GHz.
- Medido: tiempo real ×1.00; `rt/lowstate` a 250 Hz (≈215 Hz con la ventana abierta); colgado, la cuerda lleva
  650–660 N (peso 661 N).
- `probar_gemelo.py` a 100 Hz: codo izquierdo 0.89 → 1.20 rad en 4 s con kp 80 → error máximo 3.7°, sostenido
  1.0°; con `mode = 0` el brazo cae. Con 1.2 rad y el resto del brazo a 0, la mano toca la mesa.
- Bajando el polipasto con las piernas en PD fijo (kp 300): el peso pasa a los pies (88 % a −8 cm) y el torso se
  inclina hacia delante (pitch 5°): péndulo invertido, como encontró la referencia. Es el problema de la fase D.
- 11 pruebas automáticas (`tests/test_base.py`, `tests/test_gemelo.py`).

## 2026-12-06 — Fase C: cinemática y mapa de alcance (provisional)

- `reto/cinematica.py`: FK e IK propias (Levenberg-Marquardt, 7 juntas por brazo, límites del URDF − 0.05 rad)
  sobre el URDF oficial con manos. TCP a 20 cm de la muñeca y 4 cm hacia la palma (provisional). 99/100 posturas
  al azar recuperadas, 1.5 ms por IK. `H1_2_ArmIK` del curso pide una pose exacta y resuelve los dos brazos a la
  vez con un optimizador: para un mapa con bandas de orientación hacía falta algo propio.
- `reto/geometria.py`: cámara con la pose **nominal** del PDF §3 (reto del seguidor: 1.66 m, 52.3° bajo la
  horizontal respecto del torso, roll −0.67°, puntera 2 cm detrás): ve la mesa desde x ≈ 0.45 m del torso.
  la referencia, ya calibrado, medía desde 0.36–0.40 m.
- Medido en el modelo: frente del pecho en x = 0.074 m (no 0.10 como se supuso); puntera en x = 0.188 m.
- **El alcance depende mucho de dos cosas** (mano izquierda, y = 0.15, TCP 5 cm sobre la mesa):

  | Pelvis | Palma horizontal | Inclinada 20° | Inclinada 35° |
  |---|---|---|---|
  | 0.98 m | 0.50 | 0.56 | 0.56 |
  | 1.03 m | 0.42 | 0.50 | 0.52 |
  | 1.08 m | — | 0.42 | 0.46 |

  Inclinar la palma 20–35° gana ~10 cm; 5 cm más de pelvis quitan ~8 cm. Con pelvis 0.98 m y palma inclinada
  sale lo que midió la referencia en el robot (0.56 m).
- `herramientas/mapa_alcance.py` (rejilla de 3 cm, palma abajo con 0/20/35° de inclinación, choques con mesa y
  bandejas en MuJoCo con 1 cm de holgura). Zona de recogida útil (se ve y se coge con la palma abajo), según el
  borde de la mesa (`d` real = x_borde − 0.074):

  | Borde en x | d real | Pelvis 1.03 | Pelvis 0.98 | Bandejas alcanzables (pelvis 0.98) |
  |---|---|---|---|---|
  | 0.20 | 0.13 | 28 % | 47 % | A, B, C, D (cada una con la mano de su lado) |
  | 0.25 | 0.18 | 32 % | 53 % | A, C |
  | 0.30 | 0.23 | 32 % | 53 % | A, C |
  | 0.35 | 0.28 | 17 % | 36 % | A, C |
  | 0.40 | 0.33 | 0 % | 15 % | ninguna |

  Ninguna mano alcanza las bandejas del lado contrario en ningún caso. La franja útil está en el lado cercano
  de la zona: la zona de 40×25 centrada en el tablero no se puede usar entera (la referencia la redujo a
  40×16).
- Los muslos: en el modelo, con las piernas rectas, no llegan al tablero (la pierna a esa altura está en
  x = 0.065). Sus geometrías de choque son cilindros de 2 cm: no sirven para esto. La referencia midió que el
  muslo toca si el borde está a menos de 0.28 m de la pelvis: depende de la postura de pie real.
- Decisión provisional: `d = 0.20` (borde en x = 0.274), en la meseta de las dos alturas y donde el equipo
  anterior encontró el límite de los muslos.
- **Pendiente para cerrar el Hito 1 (lunes):** medir la altura de la pelvis y la postura de las piernas de pie
  (`grabar_estado.py` en el robot + `altura_pelvis.py`; validado en el gemelo a 1 mm) y repetir el mapa; con la
  calibración de la cámara (Hito 2) se rehará la parte de lo que se ve.

## 2026-12-06 — La altura de la pelvis la decide la postura de las piernas

- Con `rt/lowcmd` las piernas se fijan en una postura elegida (fase D), así que la altura de la pelvis no es un
  dato desconocido sino una consecuencia de esa decisión. Postura de pie de FSM 201 de referencia
  (cadera −23.9°, rodilla 39.5°, tobillo −21.5°): pelvis a **0.979 m** (`altura_pelvis.altura`). Con las piernas
  rectas, 1.028 m. Por eso el mapa con pelvis 0.98 coincide con lo que la referencia midió en el robot.
- `cinematica.altura_pelvis` pasa a 0.98. El mapa de referencia es `datos/alcance_20261206_160521_pelvis98`
  (zona útil 53 % con el borde entre 0.25 y 0.30 m; d = 0.20 → borde a 0.274).
- La postura es una palanca de diseño: más rodilla doblada baja la pelvis y da más alcance, pero carga más las
  rodillas y el estabilizador. Se parte de la de FSM 201, probada en el robot real.
- El lunes, la grabación de pie (`grabar_estado.py`) sirve para verificar esa postura en este robot.

## 2026-12-06 — Servidor de cámara, datasets y comprobación previa

- Servidor de cámara + `camara.sh`: un proceso aparte abre la cámara (en el robot, con sudo: pyrealsense2 solo la
  ve como root y el DDS no arranca como root) y entrega fotogramas por TCP local (127.0.0.1:5556). Solo
  biblioteca estándar, numpy y pyrealsense2: vale con el python del curso (`teleop_venv`). Color BGR y
  profundidad alineada al color en mm, emisor encendido. Con `sim`, cámara virtual: la estación renderizada en
  MuJoCo desde la pose nominal, a 5 fps; probada (100 % de profundidad válida; el rayo central cae en el suelo
  justo detrás de la mesa, a 2.10 m: la cámara nominal ve la mesa a partir de x ≈ 0.45 m).
- `reto/camara.py`: `FuenteServidor` (en vivo) y `FuenteDataset` (grabado), misma interfaz (PDF §5).
  `herramientas/grabar_dataset.py` graba a `datos/dataset_<fecha>_<nombre>/`.
- `reto/robot.py` (lector de `rt/lowstate`), `reto/mano.py` (manos por Modbus, solo lectura, cada grupo de
  registros por separado).
- `herramientas/comprobar.py` (solo lectura): `rt/lowstate` (Hz, mode_machine, fallos, temperatura, IMU), quién
  publica en `rt/lowcmd`, CheckMode (Debug o servicio `ai`), batería, manos y cámara. Contra el gemelo: LISTO;
  con otro programa publicando `rt/lowcmd` lo avisa (101 mensajes/s).
- La configuración se copia a `config/reto.json` al desplegar, para leerla en el robot sin pyyaml.
- 19 pruebas automáticas.

## 2026-12-06 — Fase 1 (Hito 0) en el gemelo: de pie en el arnés por `rt/lowcmd`

- `reto/dinamica.py`: par = gravedad (base fija en la pelvis, gravedad girada con la IMU) − Jᵀ·F de los pies.
  **Primer intento con la fuerza del suelo en el tobillo: el robot caía hacia delante en 0.5 s.** El centro de
  masas queda por delante del tobillo; con el pie plano el suelo empuja en el centro de presión, bajo el centro
  de masas, y eso exige par en el tobillo (peso × distancia). Con la fuerza aplicada en el centro de presión, de
  pie sin cuerda y sin estabilizador aguanta (5.4–6.0° de pitch durante 4 s).
- Postura de FSM 201 con los pies planos → torso a 5.9° hacia delante en el modelo (la referencia: "6°
  adelantado en el URDF"). Esa es la referencia del estabilizador; en el robot real hay un desfase de ~5° a medir.
- Estabilizador de tobillos: signo comprobado (+: tobillo pitch += kp·(pitch − ref) + kd·giro). De pie sin cuerda,
  con los dos brazos adelante y atrás en 8 s y un empujón de 15 N 0.3 s:

  | Estabilizador | Pitch |
  |---|---|
  | sin | 3.4 … 8.0° |
  | **100/8** | **4.3 … 7.3°** |
  | 150/10 | 4.2 … 7.6° |
  | 300/15 | oscila a 250 Hz |

  Igual a 250 y a 100 Hz. Se queda 100/8.
- `reto/cuerpo.py` (lazo con reloj real, paradas por lowstate callado, L2+B y L1) y `herramientas/arnes.py`
  (consola del operador + `--operador-auto` con la manivela simulada del gemelo, puerto UDP).
- **En la laptop, Python no da para todo a la vez:** recibir un LowState cuesta ~2 ms y publicar un LowCmd ~2 ms
  (CPU a 0.4–1.3 GHz). Con el lazo intentando 500 Hz (llegaba a 285) y el gemelo a 250 Hz, la consola se quedaba
  sin turno (3 vueltas/s). Además la manivela del gemelo en un hilo aparte respondía tarde. Arreglos: lazo a 100 Hz
  en `--sim`, gemelo a 100 Hz (`--hz-lowstate 100`), manivela atendida dentro del bucle de física.
- **Procedimiento completo automático en el gemelo (58 s):** tomar (kp 0→1) → postura de pie → bajar el polipasto
  hasta 75 % → estabilizador y sostén "de pie" → brazo adelante y vuelta → colgar. De pie, pitch 4.7–5.9°; con el
  brazo, 5.2–6.4°; roll ≤ 0.2°; error de juntas ≤ 4.7°. Registro: `datos/arnes_20261206_170923_sim/`.
- 24 pruebas automáticas (`tests/test_cuerpo.py`: sostén, centro de presión, de pie con empujón).
- **Pendiente antes del robot:** el desfase modelo–robot (~5°) y la integral en el gemelo (G4); "nivelar" con
  referencia fija; probar primero solo colgado; `ReleaseMode()` (sin probar).
- Ctrl+C en `arnes.py`: el primero **congela** (sostiene la postura), el segundo **amortigua y sale** (como el
  referencia). Probado en el gemelo con el robot de pie: tras el primero sigue de pie (pies 101 %, pitch 6.0°);
  tras el segundo cae en la cuerda (cuerda 570 N, pies 11 %). Para probar señales en segundo plano hace falta
  `set -m`: sin control de trabajos, un proceso en segundo plano ignora SIGINT.

## 2026-12-06 — Seguridad en el código del Cuerpo y procedimiento en el robot

- Vigilante en `reto/cuerpo.py` (cada vuelta). **Amortigua** con: lowstate callado o de dos fuentes, L2+B, motor en
  fallo, temperatura, inclinación > 10° de pie, excepción en el lazo (sigue publicando amortiguación). **Congela**
  con: L1, error de seguimiento > 0.25 rad durante 0.3 s. Además: no arranca si otro publica `rt/lowcmd`; kp de
  brazos ≤ 150; consignas recortadas a los límites; duración alargada para ≤ 0.5 rad/s (brazos ≥ 8 s); par
  recortado al máximo de cada motor. `arnes.py --robot` pide `MOVER` (y `SOLTAR` para `ReleaseMode`). 8 pruebas en
  `tests/test_seguridad.py`; una encontró un fallo real (el cronómetro del error se reiniciaba con t = 0.0).
- **Incidente en las pruebas:** tras matar un gemelo con `kill`, sus procesos hijos (publicadores DDS) quedaron
  huérfanos publicando para siempre el último estado (robot caído en la cuerda, pitch −4°). El Cuerpo recibía ese
  estado mezclado con el bueno y controlaba a ciegas: errores de 29°, roll 7.6°. Arreglos: el gemelo cierra sus
  hijos (SIGTERM como Ctrl+C; los hijos salen si muere el padre); `LectorRobot` cuenta los retrocesos del `tick`
  (dos fuentes) y el vigilante amortigua / `comprobar.py` da FALLA. Probado con dos gemelos: "llega de DOS fuentes".
- Procedimiento completo de nuevo con el vigilante: sin paradas falsas, mismos números que antes.
- `docs/PROCEDIMIENTO_ROBOT.md`: cómo desplegar, cámara, comprobar y el Hito 0 en el robot.

## 2026-12-06 — Medidas de seguridad tomadas de referencia, asistente con ENTER e imperfecciones (G4)

- Revisado `herramientas/arnes.py` y `manip/cuerpo.py` de referencia; adoptado (con código propio):
  amortiguar con **rampa** (kp y par a 0 en 0.5 s, queda el kd: frena); inclinación de pie fuera de límites →
  **estabilizador fuera y postura sostenida** (no amortiguar: las piernas seguirían firmes y la cuerda lo recoge);
  estabilizador fuera solo si la carga baja de 0.35; **tara** de la carga colgado; `parar()` solo deja de publicar
  ya amortiguado; tope del par total del tobillo (50 N m pitch, 30 roll); `[e]` solo con los pies entre 40 y 90 %;
  **SSH cortado → sigue, congela, y termina cuando el robot cuelga**; `eventos.csv`; teclas sin mayúsculas.
- `arnes.py`: **ENTER = siguiente paso** con lo que hay que hacer escrito en pantalla (t, e, b, v, c).
- **G4, mecanismo**: el gemelo es perfecto por defecto; `--imperfecciones robot_real` carga
  `sim/gemelo/imperfecciones/robot_real.yaml` (IMU pitch −5.4°, deriva del yaw 0.5°/min, ruido 0.02°, sesgo del
  tobillo +13 N m, par medido ×1.22, desfases de encoder por junta). Comprobado: inclinación real −0.2°, publicada −5.7°.
- **G4, primera prueba** (procedimiento automático con imperfecciones): se queda de pie pero con el torso real a
  **11°** (en vez de 5.9°): el estabilizador lleva la inclinación MEDIDA a la referencia, y la medida tiene 5.4° de
  desfase. Además la carga estimada se desvía (escala y sesgo) y apagó el estabilizador una vez sin estar colgado.
  Pendiente: referencia por "nivelar" (o `desfase_pitch_deg`) y una estimación de carga robusta.
- 34 pruebas.

## 2026-12-06 — Salida ordenada (`q`) y la mesa

- `q` ahora: solo con la carga **estimada** de los pies < 15 % (antes miraba la mandada: salió con los pies al 87 %
  y, al estirar las piernas, el robot volvió a apoyarse); lleva **solo los brazos** a "colgando" (codo 80°, hombro
  roll ±5°, de referencia) en 10 s y después amortigua. Las piernas no se mueven (estirarlas alarga ~5 cm y
  los pies tocan el suelo).
- Con la mesa delante, al bajar los brazos el meñique choca con el tablero (~10 N, mano a 0.92 m): el vigilante
  congeló por error de seguimiento (16° en la muñeca), como debía. Paso que faltaba (la referencia lo hacía):
  **retirar la mesa antes de soltar**. En el robot, `q` pide confirmarlo; el gemelo tiene `--sin-mesa` para practicar.
- Probado sin mesa: brazos a 80°, amortiguación, salida limpia.

## 2026-12-06 — Nivelar y dos poses de brazos
- `[n]` NIVELAR (obligatorio antes de `[e]`): desfase = IMU − inclinación que dan las juntas medidas con los pies
  planos (`Dinamica.inclinacion_pies_planos`), media de 2 s; rechaza si se mueve, si los pies no coinciden en pitch
  (> 1.5°) o si pasa de 8°. Referencia del estabilizador = inclinación de la postura + desfase (pitch y roll).
- Gemelo con `--imperfecciones robot_real`: mide −5.4° (el desfase puesto) y el torso real queda en ~7.5–9° en vez de
  ~11°. Queda un error fijo de 3–4°: el sesgo de +13 N·m del tobillo con un estabilizador solo proporcional (ki = 0).
- Poses: ESPERA (L, codo −15°, hombro 10°: 21 cm del tablero, 11 cm del cuerpo) para `[t]` y `[v]`; SOLTAR (codo 60°,
  hombro 10°) solo para la salida `[q]`, que siempre pide confirmar que la mesa está retirada.
- Estabilizador afinado en el gemelo (prueba limpia: de pie y quieto 20 s, luego brazo adelante; con imperfecciones):
  ki 0/kd 8: error +2.7°, balanceo 2.2° pico a pico (~0.5 Hz). ki 20/kd 8: error 0–0.5° pero balanceo 4.5°; ki 50
  inestable. kd 16 quita el balanceo (0.27°). Elegido **ki 20, kd 16, tope integral 25 N·m**: error → 0, balanceo
  0.1–0.3° (perfecto: 0.13°). En el robot real el kd usa el giróscopo (ruido): vigilar vibración en los tobillos.
- Gemelo: `--escena objetos|dianas|vacia` y `--semilla N` (también `./camara.sh sim --escena dianas --semilla N`).
  Dianas del nivel 1: 4 pegatinas de 2 cm con cruz, al azar en la zona de recogida, separadas ≥ 6 cm, con un sitio
  `diana_<i>` en el centro (verdad para medir el error de la yema).
- Balanceo que crecía (prueba del usuario 22:16): estable hasta que se subió el polipasto con el robot de pie (pies
  58–89 %, luego 0–103 %: rebotaba). Prueba larga (2.5 min de pie, cuerda floja): estable con el sostén instantáneo
  (balanceo → 0.00°). Sostén con inclinación filtrada 2 s (como en la referencia, kp 300): inestable aquí (18°) →
  `sosten_filtro_s: 0`. Con la cuerda a medias el integral se cargaba (−13 N·m): ahora solo suma con la carga
  estimada ≥ 0.75 (`integral_carga_min`; no 0.9 porque con imperfecciones la estimación da 0.86 con los pies al
  100 %), y `arnes.py` avisa si de pie la cuerda lleva peso (< 0.70). Imperfecciones: error → 0.02°, balanceo 0.27°;
  cuerda a medias: balanceo 0.13°, integral +8 N·m (el sesgo real, no acumulación).
- 7 dic, prueba del usuario (imperfecciones, cuerda sin aflojar, pies 81–93 %): oscilación de ~0.8 Hz que crece sola
  desde los 85 s; el estabilizador se apagó solo en un vaivén (carga instantánea < 0.35) y el robot siguió 3–9° sin él.
  NO reproducida: a 230/100/60/40 Hz, con ventana, con arnes.py real en terminal: 0.1–0.4° estable 2.5 min.
  Arreglo: el vigilante y el integral usan la carga FILTRADA (`filtro_carga_s: 0.5`). Pendiente: si vuelve a pasar,
  guardar el registro y anotar qué se hizo (ventana del gemelo, ratón, teclas).
- Error mío en las pruebas "limpias" anteriores: el lazo iba a ~230 Hz (config hz 500, la laptop no llega), no a 100.

## 2026-12-07 — Paradas recuperables: lazo lento y rt/lowstate callado
- Oscilaciones del Hito 0 en el gemelo (00:12, 00:17, 06:15): todas empiezan cuando el lazo cae (100 -> 64-88 Hz,
  pasos de 25-41 ms; laptop con el cargador debil). Con el lazo lento el estabilizador empuja a destiempo.
- Vigilante LAZO LENTO (`vigilante.lazo_lento_*`): de pie, periodo filtrado (0.3 s) por debajo de 0.8 x hz pedido
  durante 0.5 s -> estabilizador fuera + congelar. Un salto suelto de 40 ms no lo dispara. [n] y [e] no se aceptan
  con el lazo lento. Probado con todos los nucleos ocupados: salto a los 0.2 s (34 Hz).
- rt/lowstate CALLADO (> 0.1 s): antes amortiguaba (los brazos caian por un corte breve). Ahora CONGELA, sigue
  mandando la ultima consigna y el estabilizador sigue (par constante con el estado viejo, integral parado); al
  volver los datos corrige de nuevo y sigue congelado hasta que el operador decide. `lowstate_callado_amortiguar_s`
  (0 = nunca solo). Probado pausando 3 s los procesos DDS del gemelo: de pie, pitch 5.5-6.8, error < 1 grado.
  (Pausar el gemelo entero no vale como prueba: al reanudar su fisica corre a ~8x y nada aguanta.)
- CONGELADO es recuperable: [c] descongela (piernas a la postura de pie, brazos quietos), pies al 40-90 %, ENTER ->
  [n] y [e]. Mientras esta congelado no se aceptan [n] [e] [b] [v] (antes [b]/[v] descongelaban). AMORTIGUADO = fin.
  El operador automatico se para si el robot congela.
- Pendiente: congelado por lazo lento o inclinacion, el robot queda de pie sin estabilizador y cae en la cuerda
  (con la CPU saturada se balanceo +-9). Con cuerda floja de ~6 cm la cuerda lo recoge; valorar mas adelante.
- 40 tests.

## 2026-12-07 — Hito 1 (laptop): medir y colocar la mesa con la cámara
- **La cámara va en la cabeza, fija al torso**: se mueve con el robot. Todo se mide en el marco del torso.
- **Pose nominal de la cámara corregida**: la regla "puntera 2 cm detrás de la vertical de la cámara" daba x = 0.21
  (piernas rectas) o 0.27 (postura de pie): por delante del pecho (0.074), imposible. La cara de la cabeza en la malla
  está en x = 0.125 a z 0.68–0.70 → `camara.x_torso: 0.11`. La referencia la calibró en (0.101, 0.029, 0.697),
  48.5° (la nuestra: 52.3°): queda en `camara.referencia_aruco` para comparar.
- **Gemelo G3**: la mesa es un cuerpo con labio, asas (`escena.carrito`, medidas de referencia, VERIFICAR) y
  los cuatro ArUco 4X4_50 de 4 cm con textura (`escena.aruco`); `--mesa DX DY GIRO` la descoloca (gemelo y cámara).
  La cámara virtual (`camara_servidor.py --sim --gemelo`) sigue al torso del gemelo (le pide la qpos por UDP) y con
  `--imperfecciones robot_real` usa como cámara verdadera la de referencia y mete ruido de profundidad
  (4 mm a 1 m, z²) y 5 % de píxeles sin dato.
- **`reto/mesa.py`**: plano RANSAC en la banda de altura esperada → ArUco en el color, rayo ∩ plano → ajuste rígido
  2D con las esquinas. Con 1 solo ArUco, el giro sale del **borde del fondo** de la mesa en la profundidad; sin
  ninguno, con los bordes (fondo + laterales). Con la cámara en x ≈ 0.11 los ArUco lejanos quedan en los bordes de la
  imagen y los cercanos fuera: con la mesa girada 3° se pierde uno.
- **Cierre en el gemelo** (8 colocaciones, ±6 cm, ±6°): perfecto → ≤ 0.7 cm / 0.12°; con imperfecciones y la cámara
  correcta → ≤ 1 mm / 0.08°; con la **nominal** → sesgo de 5 cm (borde), 5.6 cm (lateral), 1.2°. El plano lo
  delata: la mesa sale inclinada −3.8/−2.4° y a 0.848 m.
- **Pre-calibración del Hito 1** (`medir_mesa.py --ajustar-plano --regla D LAT GIRO`): el plano corrige la
  inclinación y la altura de la cámara (con la inclinación del torso de la IMU, `--imu`), la regla corrige x, y y giro.
  Gemelo: nominal 4.8/5.6 cm/1.14° → plano 0.9/2.1/1.07 → regla (d) 0.2/2.2/1.1 → regla (d, lateral, giro) ≤ 1 mm y
  0.02° en otras 5 colocaciones; la cámara recuperada a 1 mm y 0.04°. Guarda `datos/camara_provisional.json`.
- **Prueba integrada**: gemelo de pie en el arnés (operador automático), cámara siguiendo al torso, mesa descolocada:
  `medir_mesa --imu sim --ajustar-plano` coincide con la verdad en el marco de torso_link (cinemática completa) a
  ≤ 0.5 cm y 0.5° aun con el robot moviéndose (~0.5°/s de giro mientras captura). Ese giro NO era del gemelo: en esa
  prueba quedaba vivo el gemelo anterior, `arnes.py` vio rt/lowstate de dos fuentes y amortiguó (bien), y el robot
  colgado giraba en la cuerda. De pie y con un solo gemelo el yaw se queda en ±0.6° todo el procedimiento.
- `medir_mesa.py --vivo`: instrucciones ("ACERCA 3.0 cm", "mueve 1.9 cm a la DERECHA", "gira ... el lado IZQUIERDO
  hacia ATRÁS") y vista MJPEG en :5001 con la mesa objetivo (verde), la medida (rojo), las bandejas (A–D) y lo que ve
  la cámara (amarillo).
- `reto/mesa.py` no depende de `sim/` (no se despliega al robot). 46 tests.
- **Mapa del Hito 1** (cámara de referencia y nominal, con labio y asas): zona útil 68 % plana entre d 0.12 y 0.20
  (referencia), baja a 58 % en 0.22. En la línea de las bandejas (y ±0.30) la mano de su lado llega con la palma
  abajo hasta **x = 0.55** con cualquier d; la contraria nunca. Las bandejas pasan a x fijas en el torso:
  `bandeja.x_cerca: 0.37`, `x_lejos: 0.53` (antes ±8 cm del centro de la mesa: B y D en 0.60, fuera de alcance).
  **d = 0.20 provisional** (el muslo toca el carrito con x_borde < 0.24 según la referencia). `docs/HITO1.md`.
- Cámara virtual: ocultas las mallas del torso (la cámara va dentro de la cabeza: se veía la carcasa por dentro).
- `arnes.py --auto-de-pie S` (operador automático: más tiempo de pie, para medir la mesa).
- Prueba integrada final (gemelo de pie, cámara con imperfecciones, plano + regla): mesa a 0.0 cm / 0.0° de la
  verdad; cámara a 1.6 mm y 0.17°. El giro del borde sigue ~1.4° desviado en el gemelo en marcha (estático: ≤ 0.5°):
  con un solo ArUco la herramienta avisa y no da la mesa por colocada.

### 7 dic 2026 — medir_mesa: visor y reconexión; bandejas sobre la mesa en el gemelo
- Visor de `medir_mesa --vivo`: la raíz es un HTML que recarga `/ultima.jpg` cada 0.5 s (el MJPEG directo daba
  "Corrupted Content" / página negra en Firefox). `/flujo` sigue siendo el MJPEG.
- `FuenteServidor`: no guarda una meta vacía (servidor recién arrancado) y `reiniciar()`; `medir_mesa` reconecta si
  se reinicia la cámara (antes: ConnectionRefusedError / KeyError 'fx').
- Gemelo y cámara virtual: zona de recogida y bandejas son parte del cuerpo "mesa" (se mueven con `--mesa`).
- Ojo: con `--imperfecciones robot_real` y la cámara nominal, `--mesa 5 5 -1` sale "EN SU SITIO": el error de la
  cámara (≈ −5 cm, −5 cm) compensa justo el desplazamiento. Por eso hace falta plano + regla.

### 7 dic 2026 — Nivel 1 en el gemelo: tocar dianas con la yema del índice
- Nuevo: `reto/brazos.py` (arnes presta los brazos, tecla [p], UDP, latido 2 s), `Cuerpo.camino_brazos` y
  `detener_brazos`, `reto/mano.py` `Mano` (FORCE_SET antes, táctil del índice), `reto/dianas.py`, `reto/choques.py`
  (va en el robot), `reto/tocar.py`, `herramientas/nivel1.py`, `sim/gemelo/manos.py` (G2: Modbus por mano).
  `cinematica.tcp_indice_*` (yema medida en la malla). Dianas y bandejas dentro del cuerpo "mesa".
- BUG del gemelo desde el G1: los dedos tenían el par limitado a [0, 0] (sin fuerza, colgando). El índice tocaba
  ~5 cm detrás de lo que decía el modelo. Ahora ±1 N m y sin choques entre dedos de la misma mano.
- Resultados (verdad del gemelo): semilla 3 sin imperfecciones 4/4 a 0.2–0.4 cm, ≤ 54 gf; semilla 3 robot_real
  (cámara de referencia) 4/4 a 0.6–0.7 cm, ≤ 55 gf; semilla 0 robot_real 4/4 a 0.5–0.6 cm, ≤ 37 gf. ~2 min.
- Alcance: el índice llega al tablero hasta x ≈ 0.58–0.61 (torso ~6° adelante). Dianas del fondo al límite: bajada
  menos honda (0.6 cm) y criterio de contacto por la suma del táctil (toques de ~20 gf).
- De pie, la pelvis del gemelo queda ~5.5 cm detrás: pruebas con `--mesa -5.5 0 0`.
- Umbrales del táctil SIN calibrar contra la mano real. Pendiente: Hito 2 (calibración), Hito 3 (supervisor).

### 7 dic 2026 — Oscilación de pie en la laptop y gemelo paso a paso (`--sincrono`)
- Barrido (sin escena, robot_real): con el lazo a ritmo constante es estable a 50/100/150/250 Hz (0.3–0.5° pico a
  pico). Oscila o congela cuando la laptop se atasca (lowstate a 250 Hz le roba tiempo a arnes: bajó a 77 Hz).
- Nuevo `gemelo.py --sincrono HZ`: la física avanza 1/HZ s solo con una orden calculada con el último estado
  (eco en LowCmd.reserve[0], solo en sim; LowState.reserve[0] = instante de la simulación en ms). Con la CPU
  cargada: normal congeló (87 Hz); sincrono, 79 s de pie estable (0.49° pp, par 0.13 N m std).
- `arnes.py --sincrono` (con el gemelo `--sincrono 500`): el reloj del cuerpo es el de la simulación
  (`Cuerpo.reloj()`, LowState.reserve[0]) y el lazo da una vuelta por estado nuevo. Probado a 500 Hz (robot_real,
  sin escena, operador automático): procedimiento entero sin paradas, lazo a 500 Hz exactos en tiempo de
  simulación, gemelo a ~0.6x del tiempo real; de pie asentado 0.47° pico a pico, par del estabilizador 0.14 N m std.
  En el robot no cambia nada (reloj de pared).
- Gemelo `--sincrono`: nunca por delante del tiempo real (ancla) y manos simuladas a 100 Hz (antes en cada vuelta:
  frenaban el gemelo a x0.5). A 100 Hz síncrono: x1.00, de pie 0.46° pp. Nivel 1 síncrono (semilla 3, robot_real):
  4/4 a 0.5–0.6 cm, 26–34 gf. Con la CPU saturada a propósito (7 procesos) la simulación baja a x0.13 pero no se
  desestabiliza.
- Reiniciar el gemelo (Retroceso) con arnes controlando lo descontrolaba (robot de vuelta colgado con las juntas a 0,
  arnes mandando la postura de pie con todo el kp; en síncrono, además, el reloj vuelve a 0). Ahora arnes detecta
  que el reloj del gemelo retrocede y AMORTIGUA ("el gemelo se reinició"): hay que relanzar arnes. Probado en
  normal y en síncrono (orden {"reiniciar": 1} por el puerto de la manivela).
- Brazos prestados: el latido de 2 s contaba desde [p], así que había que lanzar nivel1.py en menos de 2 s. Ahora
  cuenta desde la primera orden del programa (un "estado", como el de --solo-plan, no lo conecta). Antes, los
  brazos prestados esperan quietos lo que haga falta.

### 7 dic 2026 — Nivel 1: pulgar derecho averiado, árbitro del gemelo y prueba larga
- Imperfección nueva (`robot_real.yaml`, `manos.averiados`): pulgar derecho (DOF 4 y 5) no obedece, quieto abierto
  (1000; donde se quedó de verdad: POR MEDIR). nivel1.py forma "señalar" ANTES de planificar y el plan usa los
  ángulos MEDIDOS (un dedo abierto entra en el modelo de choques). La palabra MOVER se pide antes de mover las manos.
- Árbitro del gemelo (`{"arbitro": "empezar"}`): pie movido, giro, inclinación, velocidad del brazo, fuerza por dedo,
  contactos no previstos con la mesa; nivel1.py lo pide al empezar y al acabar.
- Lote d = 0.20 (10 semillas, robot_real + pulgar): 34 toques, error medio 0.59 cm (máx 1.01), fuerza ≤ 38 gf, pie
  1.1 cm, giro ≤ 0.9°, brazo ≤ 0.32 rad/s. PERO en 5 de 10 tiradas la diana del fondo y centro (x ≈ 0.59–0.61 del
  torso) quedó SIN CONTACTO: al límite del alcance el dedo se queda a milímetros. Un roce del meñique (27 gf) →
  holgura 1.5 → 2 cm.
- Lote d = 0.17 (las 5 que fallaron + otra): 24 de 24, error medio 0.54 cm (máx 0.82), fuerza ≤ 47 gf, sin
  contactos no previstos (el muslo no toca en el gemelo). RECOMENDACIÓN: d = 0.17 (decide el usuario; el muslo real
  hay que comprobarlo en el robot).

### 7 dic 2026 — Hito 2: calibración cámara–torso con los ArUco del dorso
- `reto/calibracion.py`, `herramientas/calibrar_camara.py` (ver docs/HITO2.md). Marcadores en el gemelo con MjSpec
  (`sim/gemelo/modelo.compilar`, gemelo.yaml `marcadores_mano`). `mesa.pose_camara("calibracion")`.
- Gemelo completo: 30/30 muestras, cámara a 1.4 mm y 0.07° de la verdadera (desde la nominal, 3.5 cm y 4.5° mal).
  Nivel 1 con ella a d = 0.18: 12/12, 0.47–0.76 cm, ≤ 52 gf. d = 0.18 en total: 24/24 en 6 sorteos.
- Gemelo --sincrono: el vigilante de rt/lowstate callado tolera 10 veces más (si el gemelo se atasca, su física
  también se para). En el robot, igual que antes.
- docs/Sesion_robot_hasta_nivel1.pdf: la sesión en el robot, en orden, hasta el nivel 1.

### 7 dic 2026 — Hito 3: supervisor con salida segura y métricas
- `reto/supervisor.py` (ver docs/HITO3.md), integrado en nivel1.py y calibrar_camara.py; `nivel1.py --simular-giro`.
  Pruebas del gemelo: camara_servidor orden "T"/"D" (tapar), gemelo {"giro_imu_deg": X}.
- nivel1.py: latido desde otro hilo durante percepción y planificación (máx. 30–60 s): con el supervisor leyendo la
  cámara, la percepción tardaba > 2 s y el cuerpo recuperaba los brazos.
- Gemelo: normal 4 tiradas 16/16 sin falsas alarmas; tapar → salida segura en < 1 s; giro 6° → salida segura.
- `herramientas/metricas.py`: métricas §9 por tirada (regla o verdad del gemelo, pasos, yaw, fuerzas, tiempos).
- Riesgo: deriva del yaw real (hasta 3.5°/min) → corregir con los ArUco de la mesa.
- Rampas (PDF §10: 12 s de entrada y ≥ 5 s de salida, pensadas para el peso de rt/arm_sdk; caja_cuadrado.py las
  subió a 12 s porque la política de Unitree daba pasos con 5 s). Con rt/lowcmd, como en la referencia: entrada
  t_toma_s = 3 s (robot colgado, sin política); salida NORMAL (q, colgado) ahora t_soltar_fin_s = 5 s; parada o
  fallo t_soltar_s = 0.5 s (no seguir empujando con la orden que falló).
- Supervisor: el giro del cuerpo se mide con los ArUco del fondo de la mesa (la cámara no deriva) cuando se ven; si
  no, IMU menos la deriva estimada. Herramientas nuevas de datos: medir_quieto.py, curva_pasos.py, fuerza_mano.py,
  analizar_contacto.py, datos_pendientes.py; la calibración guarda también las consignas (§6.1.4).
- Orden: generadores de PDF a herramientas/pdf/; README e INTERFACES actualizados; los datos del gemelo de estas
  semanas, archivados en datos/_archivo_gemelo_hasta_20261207/.

## 2026-12-08 — Primera lectura en el robot; mano derecha desmontada
- `comprobar.py` (solo lectura): lowstate 490 Hz de una fuente, mode_machine 6, 27/27 motores sin fallo (max 51 C),
  nadie en `rt/lowcmd`, CheckMode `ai` ([t] pedirá SOLTAR). Cámara D435i a 5000 Mbps.
- Batería: `rt/lf/bmsstate` llega a 19 Hz pero **entero a cero** (también `motor_state[].vol`): el robot no la informa.
  `comprobar.py` ya no da FALLA por eso (AVISO: mirarla en el mando/batería).
- Mano izquierda OK (ángulos 1000 1000 1000 1000 0 988). La **derecha la desmontaron** (pulgar): nueva clave
  `red.manos.conectadas: [izquierda]`; nivel1, calibrar_camara (2× poses con una mano) y comprobar solo usan las montadas.
- Alcance solo con la izquierda (zona 40×25, rejilla 4×7): d 0.17 → 20/28; 0.18 → 17/28; 0.20 → 17/28. No llega a
  la parte derecha-lejana: cruces en la mitad izquierda/cercana, o pedir al instructor desplazar la mesa.
- Entorno del robot: `teleop_venv` no tiene pinocchio, mujoco, scipy ni casadi (nivel1 y calibración los necesitan).
  El robot tiene internet: `./instalar_entorno.sh` crea `.venv` propio.
- Código en el robot: `~/retos_Pastor_Humpiri/manipulacion/` (comun.sh).
- IMU con el robot colgado-sentado y QUIETO (piernas 0.007° en 120 s; `datos/estado_20261208_103542_imu_colgado_sentado.csv`):
  roll 1.35° / pitch 0.44°, deriva ≈ 0 y ruido 0.02°. **Yaw: deriva +0.68 °/min**, ruido 0.04° (de 22.1° a las 10:18
  a 28.7° a las 10:36 ≈ +0.4 °/min de media). Giróscopo z con sesgo +0.56 °/s (el filtro de la IMU lo corrige casi
  todo). Con 5° de umbral, solo IMU, saltaría a los ~7 min: el supervisor usa el giro de la mesa (ArUco).
- De pie con el control de Unitree (`ai`; juntas quietas a 0.01° en 90 s): `medir_quieto.py --camara referencia`
  (`datos/quieto_20261208_104345`). Profundidad válida 95 %; ruido: residuo del plano 3.1 mm, temporal 2.5 mm a
  0.8–1.0 m y 3.8 mm a 1.0–1.2 m (el gemelo usa 4 mm a 1 m: bien). Yaw IMU +0.73 °/min, roll/pitch std 0.017°.
  Cámara: 0.1–0.2 px entre fotogramas y quieta los primeros 60 s; a los 60–90 s los dos ArUco se movieron ~5–10 px
  a la vez sin moverse ninguna junta (alguien tocó la mesa o el robot).
- **ArUco de la mesa real ≠ config**: en el borde lejano se ven el **4 a la izquierda y el 2 a la derecha**
  (config: lejana 2 izq / 3 der, cercana 4 izq / 5 der). Por eso mesa.medir dio d = 297 cm y giro_mesa = NaN.
  Mesa girada 90° o marcadores cambiados: POR CONFIRMAR antes del Hito 1.
- Gemelo (`robot_real.yaml`): deriva_yaw 0.5 → 0.7 °/min (medida).
- Mesa real medida: 50×80×86, labio 2 cm; ArUco 6 cm (papel 7); asas a 50 cm del centro, 10 cm de alto, Ø 4 cm;
  6 recuadros 18×20 cm a 24 cm (no se modelan). Cruces de ahora: cinta 2 cm, tiras de 5 cm → dianas.py calcula el
  llenado esperado de la cruz desde la config (antes fijo 0.25–0.70: descartaba las de 5 cm, llenado ~0.64).
- **Calibración provisional (Hito 1) con regla**, offline desde `datos/dataset_20261208_112852_mesa_cruces` (robot de
  pie con Unitree: roll 0.89°, pitch 1.76°, pelvis 1.024 m): d 17 cm en los dos extremos y el centro (giro 0); lateral
  −7.5 cm (pecho-izq → borde izq 23 cm; pecho-der → borde der 38 cm). Cámara en el torso **(0.108, 0.044, 0.696)**,
  51.3° (referencia: (0.101, 0.029, 0.697), 48.5°). Antes, "al ojo" daba y = 0.074: la mesa estaba descentrada.
  `datos/camara_provisional.json` (la anterior en `camara_provisional_20261208_ojo.json`). Residuo ArUco 5.7 mm.
- Con esa pose se detectan las 2 cruces visibles; las otras 2 quedan **fuera de la imagen** (la cámara ve el
  tablero desde x ≈ 0.35 m del torso; el borde cercano está en 0.244).
- `medir_quieto` sin nadie cerca (`datos/quieto_20261208_112913`, 60 s): vibración de la cámara 0.03–0.06 px
  (0.05–0.09 mm; máx 0.7 mm); cuerpo por cámara 0.003 °/min; **deriva IMU 0.32 °/min**; giro de la mesa std 0.014°;
  profundidad válida 96 %, ruido 3.05 mm (plano) / 2.6 mm (temporal a 0.8–1 m).
- **Primer [t] en el robot real (arnes_20261208_113330 y _113523)**: paso a Debug (ReleaseMode) OK, 500 Hz, postura de
  pie colgado OK (pitch 3°, roll 1°), [a] y [q] OK. La **tara se rechazó**: carga estimada colgado −18/−19 % estable y
  la condición era |carga| ≤ 0.15. Negativa = menos que colgado: no puede ser pies apoyados, es desfase del par
  medido. Ahora se acepta de `tara_min` (−0.40) a `tara_max` (+0.15). Gemelo: `par_medido.sesgo_Nm` {3: 8, 9: 8} lo
  reproduce (reparto sin medir); arnes.py registra ya tau y q de caderas y rodillas para medirlo.
- Lote gemelo con la config real (d 0.17, cruces 5 cm, ArUco 6 cm, asas medidas, dos manos): 10 tiradas, 32/32
  dianas, error máx 1.16 cm, 0 pasos; 2 falsas salidas seguras por "cámara sin fotogramas" (cámara virtual lenta →
  límite ×3 solo en el gemelo). En una de ellas la salida segura **abrió la mano a 1 cm de la mesa** y los dedos
  golpearon el tablero (653 y 1152 gf): ahora la salida segura **sube antes de abrir** (probado: 39 gf, 0 contactos).
- **Pruebas largas en el gemelo (8 dic, madrugada)**, config real, `robot_real`:
  - Nivel 1, 20 semillas: **80/80 dianas**, error máx 0.89 cm, 0 pasos, 0 falsas salidas seguras.
  - Hito 3: cámara tapada al bajar (2) y justo tras un contacto (3), giro simulado (2): **7/7 salidas seguras**;
    salto de 6° en la IMU (2): no para (bien), 8/8 dianas.
  - Solo mano izquierda (3): 12/12, error máx 1.33 cm. Calibración Hito 2 (2): 1.4–1.6 mm, 0.08–0.09°.
  - **Error en el par aplicado** (`par_aplicado` en el gemelo, nuevo): piernas al 85 % con sesgo y al 115 %: 4/4 cada
    una, tara −0.03/−0.16, pitch std ≤ 0.54°. Peor caso (80 %, sesgos de 10–18 N·m en el tobillo): no se pone de pie,
    **congela** en [t] (tobillo 16°): falla de forma segura. El robot real hizo [t] sin congelar → está mejor.
  - Al 115 %, la salida [q] congelaba por "error de seguimiento 15° en left_wrist_pitch". Causa: las pruebas
    automáticas NO retiran la mesa, y la pose de soltar deja la yema en x 0.26, z −0.30 del torso: dentro de la mesa
    (borde en x 0.244, tablero en z −0.12). Las manos empujan el canto (error 12–14° en TODAS las tiradas; al 115 %
    pasa de 14.3°). Con `--sin-mesa`: muñecas bien, error máx 8–9° (tobillos colgando). En el robot: **retirar la mesa
    antes de [q]** (ya lo pide); si se olvida, el error de seguimiento congela y amortigua.
  - arnes.py registra ya `err_junta` (la junta con más error) junto a `err_max_deg`.
- **Primera tirada del usuario en el gemelo (8 dic, 11:46): 4 × "SIN CONTACTO".** La percepción estaba bien (cruces a
  < 1 cm de la verdad). Causa: con la ventana del gemelo, la cámara virtual y ver_camara con detección a la vez, la
  simulación iba al **17 % del tiempo real** (223 s simulados en 22 min). `esperar_quieto` cortaba cada bajada a los
  4·T+3 = 35 s **de pared** (~6 s simulados; la yema llega a la mesa al 75 % de 8 s). Ahora, en el gemelo, ese límite
  se cuenta con el **reloj del cuerpo** (`reloj` en la respuesta "estado" de brazos.py), con un tope de pared ×20.
  Lo mismo en la salida segura del supervisor y en calibrar_camara (`brazos.esperar_movimiento`). En el robot, sin
  cambios. (Los toques contra el canto que anotó el gemelo eran de antes de lanzar arnes.py: colgado, brazos sueltos.)
- **ArUco de la mesa: solo hay dos**, al fondo: 4 izquierda, 2 derecha. Quitados los cercanos de la config (el gemelo
  ya solo dibuja esos dos). ver_camara etiqueta los del dorso de las manos (0 izquierda, 1 derecha) en celeste.

## 8 dic (tarde): solo la mano izquierda y el nivel 2

- **La mano derecha del robot real falla: se usa solo la izquierda.** `red.manos.conectadas: [izquierda]`. Backup del
  código con las dos manos en `../reto_manipulacion_backups/dos_manos_20261208/` (para volver basta la config).
  Tanda del nivel 1 con la izquierda en el gemelo: ver abajo.
- **Alcance de la izquierda:** NO llega a las bandejas C y D (IK con palma abajo, cualquier giro, 6–15 cm de alto). Para
  coger (palma abajo), hasta x = 0.52–0.53 m del torso: el 73 % de la mitad izquierda de la zona; la franja del fondo
  (x 0.55–0.62) no se alcanza (d = 0.17 es el mínimo por el muslo). → Con una mano, el nivel 2 solo con los objetos de A y B.
- **Percepción de objetos** (`reto/objetos.py`): plano de la mesa + lo que sobresale (1.2–20 cm) en la zona, grupos
  por conexión Y por tono (dos objetos pegados de distinto color se separan), centro de la cara de arriba, rectángulo
  mínimo (giro, ancho, largo), identidad por tono + tamaño con reparto uno a uno. Fuera: bordes de bandeja y manos
  (modelo del robot). Gemelo, cámara robot_real, 20 escenas al azar: **80/80 reconocidos, error 0.13 cm medio, 0.43 máx**.
- **Banco de agarre** (`sim/banco_agarre.py`): el modelo del gemelo con la pelvis soldada al mundo, brazos PD +
  gravedad, manos del gemelo. Rápido (~2 s por agarre). Fallo encontrado: reescribir la pelvis en cada paso falseaba la
  gravedad de los brazos (3–4 cm de error); soldada, < 0.1°.
- **Gemelo, manos:** el límite de fuerza bloqueaba el dedo para siempre (dejaba de apretar: los agarres se soltaban al
  levantar). Ahora, como el servo de la Inspire: se para mientras pasa FORCE_SET, sigue cerrando si baja, y cede si
  pasa 1.25×. Con esto el cubo llegó a la bandeja; sin esto, nunca.
- **Planificador** (`reto/agarre.py`) y **programa** (`herramientas/nivel2.py`) con máquina de estados explícita; el
  gemelo da la verdad de objetos y bandejas y coloca los objetos al azar (semilla) en el lado de su bandeja, dentro del
  alcance.
- Revisión de cumplimiento (seguridad, arquitectura, preguntas del §6): `docs/CUMPLIMIENTO.md`.
- **Tanda del nivel 1 SOLO CON LA IZQUIERDA (gemelo, robot_real, 8 dic 14:00–15:15):** 15 semillas: **58/58 dianas
  vistas tocadas**, error máx 1.50 cm, 0 pasos, 0 falsas salidas (en 2 tiradas una cruz quedó en el borde de la
  imagen y se vieron 3). Hito 3: tapar al bajar (2), tapar tras un contacto (2), giro simulado (2): **6/6 salidas
  seguras**. Motores al 115 %: 8/8. Calibración (Hito 2) con 30 poses de la izquierda: 0.9 mm y 0.05° de la verdadera.
- Nivel 2 en el gemelo: ver `docs/NIVEL2.md` (cadena hecha; agarre aún no fiable: el objeto gira en la pinza y se
  tumba al soltarlo; siguiente: agarre lateral). Pruebas automáticas: 58 (6 nuevas del nivel 2).
- **Agarre lateral SIN PULGAR (8 dic, tarde)**, la mano derecha solo tiene el pulgar averiado: banco con el pulgar
  derecho bloqueado como en robot_real (`{4: 1000, 5: 1000}`: abierto y sin rotar). Planificador lateral hecho
  (`agarre.py`, tipo "lateral": bajar al lado, entrar en horizontal, cerrar 4 dedos, apartarse antes de subir; derecha =
  espejo). Búsqueda en el banco, cubo con la izquierda en esa misma condición: **0/648**: el pulgar abierto sin rotar
  sobresale ~3 cm delante de la palma, hace de tope y el objeto no llega a la palma (la mano lo empuja 1–2.6 cm al
  entrar; los dedos cierran en el aire). Falta saber en qué posición está DE VERDAD el pulgar derecho del robot.
- El pulgar derecho real queda ABIERTO (palma estirada por defecto): como en robot_real. Se decide centrarse en la
  mano IZQUIERDA (bandejas A y B). Agarre lateral con la izquierda y su pulgar rotado abierto, a medias o plegado
  (144 pruebas): 0 sujetan, IGUAL con las tres posiciones del pulgar: con la palma de lado y los dedos hacia abajo
  (50–70°, los únicos con IK) el MEÑIQUE choca con la mesa (800–1100 gf) antes de llegar y los dedos cierran por
  encima del objeto. El agarre lateral no cabe en la mesa con objetos de 6 cm. Queda la pinza desde arriba (sujeta,
  pero el objeto gira y se tumba al soltar).

### 8 dic (noche): CAUSA RAÍZ del agarre del nivel 2 (mano izquierda, bandejas A y B)
Diagnóstico con los contactos sobre el cubo (`diag_contactos`: qué toca, dónde, con qué fuerza) y búsquedas en el banco:
1. **Simulador**: los contactos de MuJoCo estaban con cono de rozamiento PIRAMIDAL e `impratio` 1 (y condim 3, sin
   rozamiento de giro). Una pinza no se sostenía: el objeto giraba 22–90° y resbalaba, y el resultado cambiaba de forma
   caótica con la fuerza. Con lo que recomienda MuJoCo para agarres (`gemelo.yaml contacto_mano`: cono elíptico,
   impratio 10, noslip 5, condim 4 en mano y objetos) el giro bajó a 1–11°. El rozamiento de giro solo no cambiaba nada.
   Efecto en el nivel 1 (regresión, semilla 5): 4/4, fuerza de contacto 95–132 gf (antes 35–57; límite 300); de pie
   pitch std 0.36° (antes 0.24).
2. **Fuerza**: los 4 dedos empujan el objeto contra el pulgar y el pulgar recibe la SUMA: con FORCE_SET 300 en todos,
   el pulgar 1000–3000 gf (por encima del corte de 1200). Con FORCE_SET POR DEDO (dedos 100–200, pulgar 300): 330–860.
3. **Posición de la mano**: baja y atrás, la base del pulgar se encajaba contra el objeto (9 N, el brazo lo empujaba y lo
   volcaba sobre su arista al cerrar) y la punta del pulgar abierto (6 cm bajo el TCP) chocaba con la mesa. Con la mano
   2 cm más alta y 2 cm más adelante (dz, dh) queda holgura a los dos lados.
Resultado (banco, mano izquierda): los 4 objetos se cogen con inclinación 1–3° al cerrar, levantar y transportar, y
337–857 gf. Agarre lateral descartado (el meñique choca con la mesa).
- **Nivel 2 en el gemelo COMPLETO** (nivel2.py + arnés + cámara virtual + supervisor; mano izquierda; 4 escenas con
  cubo→A y esfera→B y 4 con cilindro→A y prisma→B):
  | Tanda | Cambio | Colocados | Cortes del supervisor |
  |---|---|---|---|
  | 1 | agarres nuevos (banco) | 7/16 | 7/8 (pulgar al BAJAR a la bandeja) |
  | 2 | parar la bajada al notar el apoyo con la mano (+250 gf) | 7/16 | 7/8 (ahora al ABRIR dentro de la bandeja) |
  | 3 | soltar en dos tiempos (aflojar a 750, subir, abrir) | 4/16 | 3/8 (aflojar arrastraba el objeto) |
  | 4 | parar al apoyar, subir 1.5 cm, abrir del todo, subir | **11/16** (11/14 alcanzables) | 4/8 (cubo/esfera, al abrir) |
  Colocados: a 0.2–2.7 cm del centro de su bandeja. 2 "sin plan" por alcance. 0 pasos (pie ≤ 0.1 cm), giro ≤ 1.1°.
  Al abrir, con objetos de 6 cm la mano queda más metida en la bandeja: subir 3 cm antes de abrir.
- **Tanda 5** (subir antes de abrir POR OBJETO: bajos 3 cm, altos 1.5) y **tanda de CONFIRMACIÓN con escenas nuevas**
  (semillas 21–24, no usadas para ajustar): cubo 3/4, esfera 3/4, prisma 3/4, **cilindro 0/4** (se escurre al
  levantarlo: con FORCE_SET 100/200, bajado para no pasar del corte, queda flojo). **9/16**. Colocados a 0.1–3.4 cm
  del centro. 0 pasos (pie ≤ 0.2 cm), giro ≤ 1.0°. 2 cortes del supervisor en 8 tiradas (fuerza 1315–1402 gf).
  Con 3 cm los altos caían y se tumbaban (cilindro/prisma 2/8); con 1.5 los bajos barrían el fondo.
  Pendiente: el cilindro (equilibrio fuerza-sujeción), y el margen frente al corte de 1200 gf.

### 8 dic (noche, 2): el cilindro y la mano DERECHA con el pulgar averiado
- **Cilindro (causa raíz):** nivel2 registra ahora el error del TCP al cerrar (juntas medidas − consigna). En el gemelo
  la mano quedaba 9–22 mm más ALTA con el cilindro (6–8 con el prisma): apoyaba en su tapa al bajar. El banco no lo
  reproducía (5/5) porque tenía el torso RECTO; el gemelo de pie va inclinado ~5.7° (la mesa vista desde el torso sube
  0.1 m/m; tablero a −0.079 en x 0.41 y −0.068 en x 0.53). Banco con `pitch_deg=5.7`: el cilindro bajó a 2/5 →
  reproducido. **Corrección:** el agarre se orienta y se mueve respecto de la MESA MEDIDA (normal del plano de la
  cámara), no del torso (`agarre.planificar(..., normal=res.normal_torso)`). Banco inclinado: cilindro colocado en las
  escenas que fallaban. En el robot real la inclinación del torso tampoco se conoce: esto también protege allí.
- **Fallo del programa encontrado:** con la CPU cargada la percepción pasaba de 2 s sin latido y el cuerpo recuperaba
  los brazos ("los brazos ya no están prestados"). nivel2 da latidos desde otro hilo al mirar y planificar (como nivel1).
- **Mano DERECHA con el pulgar averiado** (queda abierto, sin rotar: así es en el robot): búsqueda amplia en el banco
  (1024 orientaciones): funciona con la palma casi abajo, los dedos adelante y el objeto 2–3 cm hacia el pulgar: el
  índice y el medio lo aprietan contra el pulgar FIJO (pinza lateral). Bien: cubo 133/486, cilindro 135, prisma 102,
  esfera la sujeta. `agarre_derecha` en la tabla (con `pinza: lateral`) y `comprobacion_derecha` (sin exigir el pulgar).
  Ciclo completo en el banco inclinado: cilindro 5/6, cubo 5/6, esfera 3/6, prisma 0/6: con la pinza lateral la mano
  tiene que girar como el prisma y la muñeca derecha, con la palma abajo, solo llega a ~±30° → el prisma solo si está
  más o menos alineado.
- **Tanda DEFINITIVA en el gemelo completo** (9 dic, madrugada; todas las correcciones; escenas nuevas 31–34):
  | Configuración | cubo | esfera | cilindro | prisma |
  |---|---|---|---|---|
  | Solo izquierda, cubo→A y esfera→B | 4/4 | 4/4 | — | — |
  | Solo izquierda, cilindro→A y prisma→B | — | — | 3/4 | 1/4 (2 sin plan: alcance) |
  | **Dos manos** (izq A, B; der C, D, pulgar derecho averiado) | 4/4 | 4/4 | 3/4 (der) | 1/4 (der) |
  **Semilla 32 con dos manos: los 4 colocados = nivel 2 completo.** Colocados a 0–2.7 cm del centro. 0 pasos (pie
  ≤ 0.2 cm), giro ≤ 1.2°. Cortes del supervisor: 3/12 (pulgar izquierdo 1223–1439 gf, sobre todo con el cilindro).
  El cubo queda dentro pero apoyado ~17° en el borde (cae inclinado al abrir). Prisma con la derecha: se escurre
  (solo el índice lo sujeta contra el pulgar fijo) o no se alcanza girado.

## 9 dic: apagón, fallo de puertos del gemelo y tandas limpias
- La PC se apagó a mitad de la tanda; el scratchpad (scripts y salidas de prueba) se borró. Los scripts de prueba ahora
  viven en el repo: `sim/pruebas/tirada.sh` (una tirada: gemelo + cámara + arnés automático + nivel; NIVEL 1, 2, 3,
  tapar, giro), `sim/pruebas/lote.sh` (varias), `sim/pruebas/resumen.py`.
- **Fallo del entorno de pruebas (no del robot):** las manos simuladas usaban 5611/5610 + (dominio − 1): la IZQUIERDA de
  un dominio era la DERECHA del siguiente. Con dos gemelos a la vez, un programa podía mandar a la mano del otro gemelo.
  Ahora 5711/5710 + 2·(dominio − 1). Resultados anteriores obtenidos con dos gemelos en paralelo (asignaciones del 9 dic
  de madrugada, primeras tiradas del nivel 3) quedan EN DUDA y se repiten. Además, `tirada.sh` toma la carpeta de
  registro que imprime su propio programa (antes, la más reciente: con varios dominios se cruzaban).
- Nuevo en el código: nivel 3 (`nivel2.py --nivel3`: mirar en cada vuelta, directo o relevo por la mesa, vecinos como
  obstáculos en `reto/choques.py`, holgura relajada si todos bloqueados); derecha cierra solo índice y medio (cilindro
  6/8 frente a 3/8 en el banco); `corr_suelta` por objeto (desfase medido de la suelta); asignación por defecto cubo A,
  prisma B, cilindro C, esfera D; latidos al conectar.
- **Tandas limpias (gemelo, robot_real, 3 dominios a la vez con los puertos ya separados):**
  - Nivel 1, solo izquierda, 8 escenas: **32/32 dianas**, error máx 1.38 cm, pie ≤ 0.11 cm.
  - Hito 3: cámara tapada 2/2 salidas seguras; salto de 6° en la IMU: AHORA PARA (falsa alarma segura): el supervisor no
    ve ningún ArUco (la mesa real solo tiene el 4 y el 2; la mano izquierda en la pose de espera tapa el 2) y usa la IMU.
    En el robot la deriva medida (0.3–0.7 °/min) no llega a 5° en una tirada. Opción: ArUco en las esquinas cercanas.
  - Nivel 2, dos manos, 10 escenas: 23/40 (9 válidas: cilindro 9/9, cubo 6/9, prisma 5/9, **esfera (der.) 3/9**); los
    4 en 2 escenas; 0 cortes; pie ≤ 0.24 cm.
  - Nivel 3, 5 escenas: 10/20; tres escenas con 3/4; 1 corte (pulgar izq. 1404 gf).

## 9 dic (tarde): las dos manos por defecto, herramientas de agarre y ROZAMIENTO
- `red.manos.conectadas: [izquierda, derecha]` por defecto (nivel 1 con las dos: el índice derecho funciona; el
  pulgar averiado entra en el plan con sus ángulos medidos). Solo izquierda: `[izquierda]`.
- **Herramientas nuevas para probar agarres reales:**
  - `herramientas/probar_agarre.py --robot --mano M --objeto O [--fuerza f1,...,f6]`: SOLO la mano (no mueve el
    brazo; vale con el robot colgado). Preforma → tú pones el objeto → Enter cierra → en vivo ángulos, fuerzas y
    "AGARRADO" → Enter abre. Guarda `datos/agarre_<fecha>/pruebas.csv`. Con la báscula: §6.4.2.
  - `nivel2.py --robot --probar-agarre O [--mano M] [--agarre dz=0.01,dh=0.02,alfa=40,fuerza=150,pulgar=300]`:
    coge ese objeto, lo levanta, lo sostiene 3 s, lo devuelve a su sitio y abre. Imprime si lo sujetó, fuerzas y
    error del TCP. Para ajustar la tabla `nivel2.objetos` con los objetos reales. (Gemelo: esfera con la derecha,
    sujeta, 251 gf, TCP 6 mm.)
- **ROZAMIENTO (objetos impresos en PLA):** el gemelo usa 1.0 entre la mano y los objetos; el PLA contra la goma de la
  Inspire puede ser ~0.5. Banco (ciclo completo, 5–6 escenas): con 0.7–0.5 el CILINDRO y la ESFERA con la derecha caen
  a 0/5 (con 1.0: 3/6 y 2/6); cubo y prisma (izquierda) aguantan mejor (3/5, 1–2/5). En curso: 0.5 con más fuerza
  (`sim/pruebas/fuerza_alta.yaml`): ver `sim/pruebas/salida/friccion_0.5_fuerza_alta.txt`.
  **En el robot:** probar cada objeto con `probar_agarre.py` y tirar de él; si resbala, subir FORCE_SET (≤ 800) o
  dar más agarre a los objetos (cinta antideslizante / goma en las caras de agarre; los objetos son del equipo).
- Resultados que siguen corriendo (si la sesión se corta, quedan en disco):
  `sim/pruebas/salida/lote_1_d7.txt` (nivel 1, dos manos, 8 escenas) y `friccion_*.txt`. Resumen de los lotes:
  `./pc.sh sim/pruebas/resumen.py sim/pruebas/salida/lote_1_d7.txt`.

## 9–10 dic: objetos reales, nueva asignación, detección de contacto, aperturas vigiladas
- **Objetos = los reales** (`config/reto.yaml` nivel2.objetos y `sim/mundo.py`): cubo 6 cm 60.5 g blanco; esfera
  Ø7 cm ~66 g gris; cilindro Ø5×8 cm 33 g azul; prisma tumbado 10×4×4 cm 48 g naranja. **Confirmar en el robot peso,
  color y medidas de los impresos.**
- **Asignación** `nivel2.bandejas: {cubo: A, prisma: B, cilindro: C, esfera: D}` (cubo con la izquierda, más fuerza):
  banco a rozamiento 0.5: 26/32 (cubo con la derecha: 1/8).
- **Percepción:** objetos sin color (cubo blanco, esfera gris): `tono: null` y una pista de forma nueva, `relleno` (área de
  la envolvente / rectángulo mínimo: caja ~1.0, círculo ~0.79). Confianza de la esfera 0.0–0.07 → 0.56–0.64.
- **Nivel 1:** contacto por fuerza (|Δf| > 10 gf, 3 lecturas) o por posición (yema medida 1 cm bajo el plano de la mesa);
  gemelo 16/16, error máx 1.65 cm. El evento imprime "yema medida mínima": con eso se ajusta `correccion_altura_mesa_m`.
- **Manos:** cerrar a SPEED 150; FORCE_SET = fuerza del objeto + base con la mano abierta; `probar_agarre.py --vacio`
  calibra el cierre en vacío (tope del índice sobre el pulgar) → `datos/manos_vacio.json` (**hacerlo en el robot con cada
  mano**). Escape en el transporte (todos los dedos < 25 % de FORCE_SET). Apertura vigilada (un dedo > 600 gf al abrir se
  queda quieto). Bajada a la bandeja: parar también con > 1000 gf absolutos. Subida antes de abrir vigilada (> 1100 gf:
  parar y abrir ahí; el pulgar izquierdo con el cubo llegaba a 1201: corte), también la de 1.5 cm al soltar un agarre
  fallido para reintentar (1294 gf: corte).
- **Gemelo (rozamiento 1.0):** ronda 6 nivel 2 15/24 y 0 cortes; ronda 7 (relleno, prisma corr_suelta 0) **nivel 2 17/24**
  (cubo 5/6, esfera 6/6, cilindro 6/6, prisma 0/6), nivel 3 6/16; ronda 8 (otras semillas) nivel 2 14/24 sin cortes, nivel 3
  7/16 con 1 corte (subida de reintento, ya vigilada).
- **Límite conocido, el prisma con su lado largo hacia delante** (giro del cuerpo 60–75°): la pinza izquierda debe ir a psi
  60–75° y la muñeca no llega (sin IK con alfa 0–60; desvíos de 45–60° lo cogen por la arista y lo vuelcan). Si el prisma
  está de lado (lado largo hacia y), la izquierda lo coge bien. La derecha no llega al lado izquierdo.

## 11 dic (robot real): NIVEL 1 SUPERADO
- Tirada del informe: `datos/informe/nivel1_final_robot_20261211_035709/` (LEEME.md): 4/4 dianas, error < 1 cm (regla),
  fuerza 42–91 gf, contacto detectado por fuerza, sin pasos.
- Camino: tocaba la mesa antes de bajar (la yema medida a +3.9 cm de la mesa de la cámara) → `camara.correccion_torso_m`
  z +3.9 cm; error horizontal de cámara → x +1.5, y +3.3 cm; brazo derecho ~3 cm a la izquierda de su modelo →
  `nivel1.correccion_mano_m`; brazo 1–4 cm atrás de la consigna → kp 120/60 y corrección en vivo sobre cada diana (con la
  jacobiana en cada punto de la bajada, para que baje recta); latido mientras se escribe MOVER; anular derecho: sensor de
  fuerza desviado (~350 gf en vacío) → FORCE_SET mínimo 650. Pulgar derecho: no dobla más de ~400 (sin resolver; no se usa).

## 11-12 dic (sin robot): simulaciones con lo medido en el robot
- Gemelo `robot_real_11dic` (sim/gemelo/imperfecciones/): deriva del yaw 1.35 °/min, par de brazos x0.85, fricción 1 N·m
  en los brazos. Reproduce el robot: el brazo se queda atrás y se desvía ~2 cm al bajar.
- Nivel 1: segunda corrección del retraso a 2 cm de la mesa (`nivel1.corregir_cerca_m`): 1.8–2.2 → 0.1–1.7 cm. Contacto
  también por OTRO dedo (> 200 gf, `umbral_otros_dedos_gf`): el meñique derecho doblado tocaba la mesa y daba 1274 gf.
  Supervisor: giro por las piernas (IMU 3.4°, piernas 0.0°, sin parada).
- Hito 2 en el gemelo con imperfecciones (ArUco del dorso, 30 posturas): residuo 0.6 mm, error 0.8 mm / 0.06°; nivel 1
  con esa calibración 11/11, error máx. 1.64 cm. (Calibración anterior del gemelo: datos/calibracion_gemelo_antes_11dic.json.)
- Nivel 2, mano derecha (banco, rozamiento 0.5, bandejas reales): solo el CILINDRO con la pinza lateral (FORCE_SET 150 → 300:
  3/8 → 5/8; se ladeaba 17–20° en la mano y caía tumbado). Prisma 0 (no lo levanta aunque tenga plan), cubo 0–2/8; doblar el
  pulgar empeora (esfera 6/8 → 0/8). Barrido de 12 asignaciones con la esfera a la izquierda: máx. 19/32 (el segundo objeto
  de la derecha falla siempre).
- Si el GIRO del pulgar derecho (DOF 5) funcionara: agarre normal en espejo, esfera 8/8, cubo 5/8 → asignación original
  (cubo A, prisma B, cilindro C con pinza lateral, esfera D con agarre normal). NUNCA se le mandó girar: primera prueba
  de la próxima sesión: `probar_dedo.py --lado derecha --dedo 5 --objetivos 500,0,1000`.

## 11 dic (2a sesión) — pulgar derecho sin órdenes
- `probar_dedo.py --lado derecha --dedo 5`: el giro fue 986→0→986 sin trabarse (corriente 100–200, sin errores);
  abierto se queda en 986 con −630 gf. Los técnicos dicen que ese pulgar se queda atorado → decisión: **no mandarle
  órdenes**. `manos_ajuste.derecha.sin_ordenes: [4, 5]`: `Mano.angulos()` manda -1 a esos DOF y `esperar()` los ignora.
- Esfera con la mano IZQUIERDA (`probar_agarre`, robot): 4/5 agarradas (la 1a no). El programa decía AGARRADO también
  en la 1a: el pulgar marcaba 118 gf (residuo en vacío 87), en las buenas 282–767. Nueva regla
  `comprobacion.fuerza_pulgar_min_gf: 190` (probar_agarre y nivel2). Repetida sobre todos los datos reales de la
  izquierda: coincide con lo que se vio (la 1a esfera y la tirada con Enter pegado pasan a NO; cubo pasa a SÍ).
- Esfera izquierda, 2a tanda (`agarre_20261211_215602`, aún sin la regla nueva en el robot): vistas 1 sí, 2 no, 3 no,
  4 sí, 5 sí, 6 se escapó. La regla del pulgar (>190 gf) coincide en las 6 (fallos: pulgar 112, 137, 127 gf). Total
  esfera izquierda 7/11 con FORCE_SET [150×4, 300, 300]. Siguiente: probar pulgar más fuerte (450).
- `nivel2.py --probar-agarre O --en-el-aire` (sin mesa ni cámara): objeto virtual, plan con destino en el mismo sitio
  (`relevo`: la bandeja no limita), pausas con Enter para poner/soltar/recoger el objeto. Probado en el gemelo.
- **Temperatura de los tobillos (11 dic, noche)**: arnes amortiguó 2 veces por 75 °C (a los 286 s y a los 102 s de
  pie). Registros: de pie el robot se inclina hacia delante (pitch medio 2.6–2.7°, referencia 0.6–1.3°) y el
  estabilizador queda saturado (~21–25 N m extra en tobillo pitch el 75–90 % del tiempo). El 11 dic de madrugada tenía
  el mismo extra (22.6 N m, 1.5 h de pie) sin calentarse, con pitch medio 0.0°: hoy se suma la inclinación hacia
  delante (más par de gravedad en los tobillos) y que el robot ya venía caliente de la sesión de otra persona.
  Colgado se enfría (74 → 53 °C). Los dos sensores de cada motor coinciden; los motores pequeños marcan ~50 °C en
  reposo (temperatura interna, no la de la carcasa). arnes muestra ahora `T <max>C <junta>` en la línea de estado y
  "CALIENTE: COLGAR" a 70 °C. Antes de cada arranque: cuerda vertical (polipasto justo encima) y pies 70–90 %.
- Percepción en el robot (fotos `fotos_20261211_231103_cubo_mesa`, `..._231348_cubo_mesa2`): el cubo blanco al fondo
  (x 0.52) salía "esfera": relleno de su cara de arriba 0.76 (profundidad irregular). Subir el umbral de altura del
  relleno lo empeora. Nuevos pesos `percepcion.pesos` relleno 0.3, alto 2.0: aciertan las 2 fotos reales y la del
  gemelo (prisma 0.36 → 0.60). Objetos al fondo (x ≥ 0.52) sin IK: colocar a x 0.40–0.45.
- **Nivel 2 real, 1ª tirada (`nivel2_20261211_232531`)**: cubo → A dejado. Esfera: NO agarrada (dedos parados a ~800
  sobre ella, pulgar a 35; TCP medido − consigna [−13, 14, −19] mm); 2º intento sin plan (un trozo de la esfera con nombre
  "cubo" a 2 cm). Cilindro: el programa dijo AGARRADO y "dejado", pero NO lo cogió (dedos [1, 102, 253, 98]; TCP
  [−15, −6, −24] mm). Prisma: sin plan (x 0.47–0.50, partido en dos). Cambios: `comprobacion_derecha` dedos_min 3 y
  margen_tope 100; cualquier objeto a < 5 cm del centro es un trozo (no obstáculo); altura_seguridad 0.12, levantar
  0.15, holgura_suelta 0.035 (rozaba la bandeja); `ver_camara.py --objetos` (detección en vivo).
  PENDIENTE: el nivel 2 no compensa el retraso del brazo (1.5–2.4 cm), el nivel 1 sí (corregir_retraso).
- **Fotos para la detección (11 dic, 23:51–00:00)**: `datos/serie_20261211_235156` (54: cada objeto solo) y
  `datos/serie_20261211_235740` (35: pares y los 4). Evaluación con la percepción actual (`provisional`): 29/88 fotos
  enteras bien; cilindro 33/33, esfera 31/34, cubo 29/45, prisma 6/35. Problemas: (1) el PRISMA está DE PIE en la
  mayoría (alto ~10 cm, la tabla solo lo tiene tumbado → "?"); (2) la esfera sale partida en dos (el trozo se lleva
  "cubo" o "cilindro"); (3) objetos cerca del robot (x < 0.40) quedan cortados por el borde de abajo de la imagen.
  `021_qq` mal etiquetada (se ignora). Siguiente: corregir eso en la laptop con estas fotos.

## 12 dic (sin robot): SOLO MANO IZQUIERDA, detección y esfera
- **Decisión del usuario:** la mano derecha queda fuera (sin pulgar). Nivel 2 con la izquierda en DOS RONDAS con las dos
  bandejas de la izquierda (A cerca, B lejos): `nivel2.solo_izquierda.rondas: [[cubo, esfera], [prisma, cilindro]]`.
  Entre rondas el operador quita A y B (con sus objetos) y pone las de los otros dos colores; el programa espera Enter
  (en el gemelo lo hace un "operador": mensaje `cambiar_bandejas`; las bandejas son cuerpos libres de ~10 kg para que la
  cámara virtual lo vea). El prisma va DE PIE (`escena.prisma_de_pie`, `orientaciones`, `agarre_orientaciones`).
- **Detección** (89 fotos reales etiquetadas, `herramientas/evaluar_deteccion.py`): 29/88 → 76/84 (sin las 4 fotos con la
  mano del operador). Cambios: unir trozos (`_fusionar`), objetos cortados por el borde de la imagen (solo color y
  altura), orientaciones de la tabla (prisma de pie), un objeto sin color no puede ser uno de color, colores reales
  (esfera gris AZULADA tono 102 sat 65; cilindro tono 104), pesos sat 1.0 alto 1.0 relleno 0.3, coste_max 4.
- **Alcance de la izquierda** (`herramientas/mapa_plan.py`, plan completo hasta la bandeja A/B): x 0.34–0.52, y −0.12..+0.26
  (los 4 objetos parecido). Colocar en x 0.38–0.50 (la cámara no ve por debajo de 0.36), y −0.08..+0.20.
- **Retraso del brazo** compensado también en el nivel 2 (sobre el objeto y sobre la bandeja), como el nivel 1.
- **Cierre por fases** (`agarre.fases_cierre`) para la esfera; barrido de estrategias en el banco.
- **12 dic, gemelo de dos rondas (solo izquierda)** con `--mesa-despues` (la mesa aparece con el robot de pie: antes los
  brazos barrían los objetos cercanos al ponerse de pie y el robot giraba 32° en la cuerda; tirada.sh MESA=0 0 0 para
  estas tiradas). Lecciones: (1) objetos bajo el antebrazo izquierdo (cerca y a la izquierda) no se ven; (2) con la mano
  ABIERTA hacen falta ~15 cm entre objetos → `preforma_estrecha_dedos: 650` si los vecinos no dejan; (3) al abrir
  dentro de la bandeja los dedos chocaban con las paredes (4.5 cm) y tumbaban el cilindro → `abrir_suelta_delta: 400`
  (abrir lo justo; del todo ya fuera); (4) si un dedo no puede abrir: subir 1.5 cm y abrir otra vez (antes enganchaba la
  esfera: 1244 gf, corte); (5) suelta por contacto (`holgura_suelta: 0`, `subir_antes_de_abrir: 0.005`; esfera 0.02).
- **Esfera:** alfa 45 y el agarre envolvente (envolver con los dedos a 800, menique primero: `fases_cierre`):
  banco 7/8 (alfa 30: 2/4). **Cubo:** pinza (pulgar contra índice y medio) 4/8 frente a 3/8; los fallos acaban DENTRO
  de la bandeja pero inclinados (el banco no para al tocar el fondo: pesimista).
- **Gemelo, tanda final (semillas 13–18)**, dos rondas con la izquierda: 0 cortes; esfera 6/6, prisma de pie 4/6 de pie
  (6/6 dentro), cubo 2/6 de pie (6/6 dentro, a veces volcado), cilindro 2/6. Arreglos del día: suelta por contacto (bajar
  hasta tocar; esfera y cilindro a 1.5 cm), abrir lo justo, aliviar dedos atascados antes de subir, preforma estrecha si
  hay vecinos, cubo sin corr_suelta, cilindro 250/400 gf, esfera alfa 45 + envolver/meñique primero.

## 11 dic (noche, sin robot): cilindro de pie frente a ECHADO (banco, solo cilindro, mano izquierda, rozamiento 0.5)
- Nueva opción `banco_ciclo.py --echado`: el cilindro tumbado, percibido como caja 8 x 5 x 5 (orientación 1), cogido desde
  arriba con los dedos cruzando el eje. Tanda `sim/pruebas/cilindro_echado.sh` (8 semillas por variante):
  | Variante | Colocados | Notas |
  |---|---|---|
  | de pie, actual (250/400 gf) | 1/8 | 4 llegan a la bandeja pero TUMBADOS (no cuenta: "sin tumbar") |
  | de pie, dedos 45° | 1/8 | |
  | de pie, 2 cm más bajo | 0/8 | |
  | de pie, fuerte (350/500) | 2/8 | se escapa en el transporte |
  | echado, 30° (250/400) | 1/8 | 2 sin plan; se escapa en el transporte |
  | echado, 45° | 1/8 | 4 sin plan |
  | echado, 1 cm más bajo | 1/8 | 4 sin plan |
  | **echado, suave (200/400)** | **4/8** (4/6 con plan) | 2 se escapan en el transporte; 2 sin plan (semillas 3 y 8: sin IK con los dedos cruzando el eje) |
- Lectura: de pie, el cilindro se tumba al soltarlo; echado y con fuerza moderada es el mejor. Ojo: los objetos los
  coloca el instructor; el agarre echado solo sirve si el cilindro está echado (consultar).
- Segunda tanda `cilindro_echado2.sh` (12 semillas): echado suave y 150/300, con más giros de mano (psi ±10..40).
- Segunda tanda (12 semillas, psi hasta ±40): echado 200/400 **2/12**, echado 150/300 **2/12**. Las semillas 1 y 6, que
  en la primera tanda se colocaron con 200/400, ahora fallan: la simulación del cilindro es muy sensible (o no
  determinista entre corridas) y 8 semillas no bastan para separar variantes. Fallos: se escapa en el transporte
  (cae a 10–45 cm) o queda apoyado contra la pared de la bandeja (46–56°). Ninguna variante resuelve el cilindro
  (~15–35 %). Siguiente: ver con BANCO_TRAZA en qué momento se escapa (fuerza del pulgar en el transporte) y probar
  en el robot con la mano sola (`probar_agarre.py --mano izquierda --objeto cilindro`, de pie y echado).
- Trazas (`BANCO_TRAZA=1`, ahora con dedos, fuerzas y objeto en el marco del TCP; `salida/cilindro_traza/`): el
  cilindro queda solo bajo índice y medio + pulgar; MEÑIQUE y ANULAR cierran en vacío (ángulo 0). El pulgar no dobla
  (queda en 1000 apretando estirado). De pie el cilindro pivota en la mano al subir (24→44°) y cae o se tumba al soltar;
  echado se resbala a media subida cuando el pulgar baja de ~1700 a ~500 gf.
- Desplazar la mano de lado ±1.5 cm (`dl`, `cilindro_lateral.sh`): de pie 0/8 y 0/8 (los dedos apoyan ENCIMA del
  cilindro: mano 4.5–6 cm sobre su base); echado 1/8 y 1/8 (3 sin plan). Hipótesis descartada.
- Conclusión de la noche: en el banco ninguna variante pasa de ~1/3 con el cilindro; la simulación es muy sensible.
  Antes de seguir ajustando: probar en el robot con la mano sola (de pie y echado). Idea pendiente: que el pulgar
  doble de verdad (preforma con el pulgar ya algo doblado / rotación distinta).

## 12 dic (madrugada, sin robot): prueba de agarre en el aire y NIVEL 3 con solo la izquierda
- `nivel2.py --probar-agarre cilindro --en-el-aire`: nuevas `--echado` y `--giro G` (cilindro echado, 8 x 5 x 5, dedos
  cruzando el eje; solo en memoria). Gemelo (dominio 7): el brazo llega a la pose en los tres casos (de pie psi 0, echado
  giro 0 → psi −70, giro 90 → psi 0). **Fallo arreglado:** tras levantar en el aire usaba una variable inexistente
  (`bajada`) → NameError y salida segura con el objeto arriba; repetido de pie: agarrado, sujeto 3 s, bajado y abierto.
- En el banco el pulgar izquierdo SÍ dobla en vacío (llega a 0); con el cilindro queda en 1000 porque lo toca desde el
  principio (no es avería simulada).
- **Nivel 3 con solo la izquierda** (`nivel2.py --nivel3`): antes, con `solo_izquierda`, habría mandado cubo y prisma a A
  en la misma pasada. Ahora va por las rondas del nivel 2 (cada ronda solo sus dos objetos, los otros son obstáculos;
  mira la mesa antes de cada agarre; cambio de bandejas entre rondas; sin relevo con la derecha). Gemelo:
  `contrarios_sim` también con solo izquierda (2 objetos en la mitad derecha, y −0.12..−0.03; `sim/pruebas/nivel3_izq.yaml`).
- Tanda (`lote.sh 3 7 sim/pruebas/nivel3_izq.yaml 1 2 3`, robot_real_11dic, instructor moviendo un objeto):
  | Semilla | Cubo | Esfera | Cilindro | Prisma de pie | Nota |
  |---|---|---|---|---|---|
  | 1 | — | — | — | — | corte del supervisor (índice 1415 gf) con el cubo, ronda 1 |
  | 2 | sí | sí (inclinada) | no (se escapa; acaba a y −0.19, fuera de alcance) | no (no agarrado, tumbado) | |
  | 3 | sí | sí | no (dentro de B pero tumbado) | sin plan (y −0.15: "el brazo choca consigo") | |
  Ronda 1 bien (4/6 y 0 en la del corte); la ronda 2 falla por los mismos motivos del nivel 2 (cilindro) y por objetos
  del lado contrario que quedan más allá de y −0.12 (alcance de la izquierda). Para el robot: pedir que los "contrarios"
  queden cerca de la línea media; preguntar al instructor si el nivel 3 puntúa con una sola mano ("uso de las dos manos").

## 13 dic (robot real, madrugada): altura del agarre, en el aire y calibración de la altura de la mano
- `--en-el-aire` en el robot: cilindro de pie **sujeto** (agarrado, 3 s arriba); cubo sujeto. Luego, cogido de la MESA: cilindro
  "perfecto", sin girar. El usuario: los dedos tocaban la mesa → se coge por la parte de ARRIBA: `agarre.altura_dedos`
  (fracción del alto a la que baja la mano; `altura_de: pinza` = medida en las yemas de índice y medio, el pulgar ≥ 1 cm de
  la mesa) y bajada con la mano MEDIO CERRADA (cubo 800, cilindro y prisma de pie 750: hueco pulgar-dedos 9 / 8.4 cm).
  Valores: cubo 0.50 pinza (índice/medio a 3.0–3.4 cm), cilindro 0.55, prisma de pie 0.55, esfera 0.20.
- Fallos arreglados: (1) cogiendo más arriba, levantar 15 cm quedaba fuera de alcance con psi 0 → el cubo acabó con la muñeca
  a psi −80 (lo vio el usuario): ahora la subida termina a la misma altura que antes (`levantar_min` 8 cm). (2) El modo en el
  aire probaba el prisma TUMBADO: ahora de pie, en x 0.44 (a x 0.40, cogido arriba, solo con psi −80). (3) El modo en el aire
  no compensaba el retraso del brazo (la mano bajaba ~2 cm más que en la mesa). (4) `--agarre` del prisma cambia el de pie.
- Banco (rozamiento 0.5): prisma de pie 7/8; cubo 5/8 (0.55) y 4/8 (mezcla); cilindro 0/8 con 0.55 (en el robot: perfecto);
  esfera 0.35 → 2/8, 0.25 → 4/8, 0.20 → 5/8, a ras de mesa 8/8.
- **Temperatura**: arnes amortiguó a 75 °C a los 45 min de pie (estabilizador 23–27 N·m extra en tobillos; pitch ~1.7–2°). No
  fue el prisma. Colgar cada ~30 min.
- Nueva `nivel2.py --calibrar-altura OBJ` (mesa vacía): la mano con la pose de agarre a varias alturas; el operador mide pulgar
  e índice con cinta. Primera medida (x 0.42, y +0.10): índice modelo 8.1 / medido 8.0 cm; **pulgar modelo 5.8 / medido
  8.7 cm** → el pulgar real "abierto" no cuelga 2 cm bajo el índice como en el modelo (a confirmar con más paradas).
- La calibración salió por **falsa alarma de giro**: mientras se esperaba la medida (2.5 min) el supervisor no medía; la IMU
  derivó 6.8° (2.7 °/min) sin seguir su deriva y al volver "discrepaba de las piernas" (0.01°) → −7.3° > 5°. Ahora
  `pedir()` vigila (latido + supervisor cada 0.3 s) mientras espera. Probado en el gemelo.

## 17 dic (robot real, madrugada): un objeto cada vez a su bandeja
- **Calibración de altura** (`--calibrar-altura`, 4 paradas, el usuario mide pulgar e índice con cinta): el ÍNDICE real
  coincide con el modelo (+0.3…+0.7 cm); el PULGAR real queda +3.2…+4.3 cm sobre el modelo (en el modelo cuelga 1.8 cm
  bajo el índice; en el robot queda por encima). → `nivel2.correccion_altura_mesa_m: -0.005` y cubo, cilindro y
  prisma de pie miden la altura con índice y medio (`altura_de: pinza`, `altura_dedos: 0.50`).
- Con eso, `--probar-agarre ... --etapa bandeja`: **cilindro bien, prisma de pie bien** (el brazo giraba raro),
  cubo 1/3 bien (los otros: detección mala, conf 0.00–0.14, alto 4.1 cm en vez de 6, giro que cambia entre miradas).
- **Giro raro**: cerca de la línea media la izquierda no tiene IK con psi > ~7°; con el cubo a giro +27 y el prisma a
  −71 se saltaba a la otra cara (psi −63 / −71, el brazo retorcido). Además `tcp_sobre_dedos` usaba la IK 15 cm sobre
  el objeto y fallaba con psi positivos (descartaba candidatos buenos). → `tcp_sobre_dedos` sin IK (la mano es rígida:
  vértices de los dedos en el marco del TCP, girados a R; mismo resultado donde había IK) y `psi_minimo_giro` +
  `psi_desvios: [10, 20]` en cubo y prisma de pie: se ordena por giro de la mano + desvío de la cara (cubo giro 27 → psi
  7; prisma −71 → psi −1).
- **Desvío a la izquierda**: después de corregir el retraso ARRIBA, al cerrar la mano real seguía 1.0–1.6 cm a la
  izquierda de lo planificado (3 de 5; medido con las juntas). → `afinar()`: segunda corrección, solo en horizontal,
  junto al objeto (antes de cerrar) y a 3 cm del fondo de la bandeja (`afinar_abajo`, `afinar_suelta_m`).
- **La bandeja se movía al soltar**: bajaba hasta +250 gf en un dedo (el índice oscila hasta +110 antes del contacto).
  → `contacto_suelta_gf: 160` + el afinado sobre la bandeja (que el objeto caiga en el centro).
- **Cubo "NO AGARRADO" estando cogido**: pulgar parado en 545 pero con 140 gf (< 190, la regla del 11 dic: las esferas
  NO cogidas daban 112–137 gf). No se cambia la regla (en la tirada completa reintenta); la causa fue la detección
  (cogido por la esquina).
- **Esfera vista como cubo**: confusión conocida (foto del 11 dic: cubo y esfera intercambiados). Pendiente: serie de
  fotos de hoy (`foto_objetos.py --serie`) y reajustar.
- `--rondas "A,B;A,B"`: qué objeto va a A y cuál a B en cada ronda (si se cambian las bandejas de sitio o de color).
  El programa NO mira el color de las bandejas: las busca en su sitio (A cerca, B fondo).
- Gemelo (semilla 2, dominio 7): ronda 1 esfera y cubo dejados, afinado 1.5 cm junto a los dos; sin errores de código.
- **Esfera gris → "cubo" (arreglo en código, sin probar en el robot)**: con la luz de hoy la esfera puede salir poco
  saturada; con tono 102 y sat < 30 se la penalizaba +3 y además su alto VISTO (~6.1 cm) coincidía con el alto REAL del
  cubo (6.0; visto ~4.2). → `alto_visto` (cubo 0.042, esfera 0.061: lo que mide la cámara, solo para reconocer) y
  `penal_sin_color: 1.5` en la esfera. Fotos del 11 dic: 78/88 (antes 79/88; esfera 31/34 igual, cubo 41/45 igual). Con
  sat ≥ 30 la esfera gana al cubo (antes perdía hasta sat ~50); con sat < 30 sigue saliendo cubo. `ver_camara.py
  --objetos` muestra ahora sat y tono de cada objeto. (Se descartó pintar la esfera de naranja: el PDF pide colores
  distintos entre sí.)
- **Esfera con stickers ROJOS** (el usuario, 17 dic; la gris seguía saliendo "cubo"): `esfera.tono: 3` (rojo),
  `saturacion: 120` PROVISIONAL (mediana de gris + rojo: medirla con `ver_camara.py --objetos`), sin `penal_sin_color`;
  se queda `alto_visto`. Costes con observaciones típicas: esfera roja → esfera 0.8–1.3, prisma ≥ 2.7, cubo ≥ 2.4;
  prisma de pie → prisma 0.34, esfera 3.9. Gemelo: esfera roja.
- **Robot, esfera roja**: se reconoce (conf 0.13–0.26). 2 pruebas: 1 dejada, 1 se cayó al levantar; las dos cogidas
  solo con índice, medio y pulgar (anular/meñique cerraban en vacío). Usuario: bajar más la esfera, centrarla en la
  palma, meñique primero (ya estaba: `fases_cierre`). → esfera `dl: 0.012` (la mano 1.2 cm hacia el meñique; en el
  marco del TCP: índice y +1.2, medio −0.8, anular −2.9, meñique −5.0 cm) y `altura_dedos: 0.08` (dedo más bajo a 0.6 cm
  en el modelo, ~1 cm en el robot). Plan en toda la rejilla x 0.38–0.50, y −0.06…+0.16.
- **Suelta (usuario)**: el cubo bien, pero al abrir dentro de la bandeja la mano chocaba con ella. → `abrir_suelta_delta`
  por objeto: cubo y esfera abren 200 cuentas dentro (antes 400) y del todo ya arriba (15 cm).
- **Esfera (usuario)**: la cogió; bajar un poco más y CENTRAR ANTES de bajar (el afinado de abajo centraba, pero al bajar
  la mano iba descentrada y tocaba la esfera). → al coger (todos los objetos): se baja hasta tener los dedos 1.5 cm
  sobre el objeto (`afinar_sobre_objeto_m`; esfera a 7.5 cm sobre el final, cubo 4.5, cilindro 4.5, prisma de pie 6.0),
  se centra ahí en horizontal (`afinar`) y se baja en vertical con esa corrección; abajo, el afinado final si aún hace
  falta. Esfera `altura_dedos: 0.02` (dedo más bajo ~0.5 cm sobre la mesa en el robot).
- **Cubo "no detectado centrado" (usuario)**: los cambios de la esfera solo tocan el NOMBRE (costes), no la posición.
  El círculo verde de `ver_camara` es la MEDIA DE LOS PÍXELES del grupo (cara de delante incluida), no adonde va la
  mano. → `objetos.dibujar(..., camara=(R, t, meta))`: rectángulo CIAN = la base que usa el programa (lado de la tabla)
  y cruz cian = su centro (adonde va la mano); en `ver_camara`, `nivel2` (mesa_inicio/prueba_*.png). Sobre 12 fotos del
  cubo (11 dic) la base cian cae sobre la del cubo. Si en el robot hoy no cae: corrección de la cámara.
- **Esfera (usuario)**: la mano quedaba ATRÁS (los dedos índice/medio/anular bajaban sobre la esfera y la hacían rodar)
  → `dh` 0.02 → 0.035 (1.5 cm más adelante; la suelta en la bandeja se recentra con el mismo dh). Al soltar tocaba los
  bordes de la bandeja → `holgura_suelta` 0.015 → 0.025 (se suelta con la esfera a 2.5 cm del fondo). Plan en la rejilla
  x 0.38–0.50, y −0.06…+0.16 salvo (0.50, −0.06): la esfera a no más de x 0.48.
- El rectángulo/cruz cian de la planta se QUITÓ (usuario: confuso, no pedido). `dibujar` queda como antes.
- **Esfera (robot, x 0.49)**: el medio tocó la mesa y se escapó (NO AGARRADO); la mano a la izquierda de la esfera →
  `altura_dedos` 0.02 → 0.06, `dl` 0.012 → 0.022 (la mano 1 cm más a la derecha; el eje y del TCP apunta a la derecha
  del robot con la palma abajo).
- **Esfera: agarre "de maravilla"** (usuario) con dh 0.035, dl 0.022, altura_dedos 0.06. Pendiente: que quede centrada
  en la bandeja (dirección por medir).
- **Cubo en la bandeja A (usuario)**: descentrado → `corr_suelta: [0.03, -0.03]` (3 cm al frente, 3 a la derecha). Lo
  empujaba contra el fondo y al abrir la mano caía: con holgura 0 no tocaba al final de lo planificado y seguía ~2.5–3 cm
  hasta +160 gf → cubo `holgura_suelta: -0.015` (vigilando el contacto en toda la bajada), `bajar_extra_m: 0.025`,
  `contacto_suelta_gf: 140` (ahora por objeto en `vigilar_suelta`) y `subir_antes_de_abrir: 0.015`. Si el prisma (también
  a A) cae descentrado lo mismo, la corrección es de la posición de la bandeja A, no del cubo.
- **Esfera en y 0.02 (casi en la línea media) NO AGARRADA** (051403; también 050401/051129 tenían ese plan): corrección
  del retraso arriba (+0.3, −4.4, +3.5 cm), encima −3.4 cm, y abajo la mano a 5.0 cm de lo planificado (> afinar_max:
  no se corrigió); seguimiento 7.9°. La IK pedía hombro izquierdo roll −15° (con −3° y +11…+23° llegaba bien). →
  `nivel2.limites_juntas_deg: {izquierda: {1: [-5, null]}}` (solo nivel 2; nivel2.py lo aplica a `self.cin.lim`). Con
  él, la esfera en (0.46, 0.02) se planifica con psi −30 (otra postura); sin plan en (0.46, −0.06) y (0.50, ≤ −0.02).
- Cubo (051129): cogido y dejado algo centrado en A. Cogido por las aristas: la detección dio giro +81 y luego +62 (el
  error del giro detectado es lo que lo descentra). En la bandeja se deja con el MISMO psi que al coger (la mano no gira
  en el transporte): conserva la orientación de la mesa.
- Fallo `AttributeError: 'int' object has no attribute 'en_el_aire'` (robot, sin mover nada): el bucle de
  `limites_juntas_deg` usaba `a` y pisaba `a = self.args` en `correr()`. Corregido; pyflakes limpio.
- Prisma y cilindro: buen agarre. Suelta: abren 200 dentro de la bandeja y del todo ya arriba (como cubo y esfera).
  Bandeja B: la mano dejaba el objeto 3 cm a la IZQUIERDA → `nivel2.correccion_bandeja_m: {B: [0, -0.03]}` (para todo
  lo que va a B). A sin cambios.
- **Tirada completa (054139)**: cubo dejado en A. Esfera vista al empezar en (0.380, 0.000) — pegada al borde de abajo de
  la imagen y en la línea media, fuera de la zona recomendada — y al ir a por ella "0 objetos": se saltó. → `ciclo()`
  vuelve a mirar `remirar` (2) veces antes de saltar un objeto. (Además un trozo del cubo salió "prisma" conf 0.02.)
- **Tirada completa (055113)**: cubo dejado; al ir a por la esfera, la mirada salió mal (la esfera "?" y 3.5 cm corrida,
  objetos falsos con alto ~20 cm en el borde del fondo de la mesa, un "prisma" conf 0.03 en x 0.70); el cuerpo estable
  (pitch −0.3…−0.5°, roll 0.7°) y la cámara con 92 % de profundidad válida. → MEMORIA (idea del usuario): `self.memoria`
  con lo visto en `mesa_inicio`, actualizada en cada mirada que encuentra el objeto; `elegir()` coge el más cercano a lo
  memorizado y no se cree uno a > 6 cm y conf < 0.2; si tras `remirar` no se ve, se usa la posición memorizada y la mesa
  de aquella mirada (sin los ya dejados). Cubo: `bajar_extra_m: 0` (al final de lo planificado queda ~1.5 cm sobre el
  fondo y se suelta ahí, sin apretar).

### 17 dic — Nivel 2 SUPERADO en el robot (tirada definitiva 090432)
4/4 colocados al primer intento: ronda 1 esfera→B y cubo→A; ronda 2 prisma→A y cilindro→B. Solo con la mano izquierda.
Total 610 s, sin salida segura; yaw 0.10°, fuerza máx. 740 gf. Guardada para el informe en
`datos/informe/nivel2_final_robot_20261217_090432` (LEEME, metricas.json, config y nivel2.py usados).

### 17 dic — Nivel 3 PARCIAL (solo izquierda)
`--nivel3` con `solo_izquierda` ya no usa las vueltas de `correr_nivel3` (no tenían memoria ni remirar): sigue el mismo
flujo del nivel 2 que funcionó en el robot (los cuatro en la mesa a la vez, las rondas del nivel 2, los de la otra ronda
son obstáculos, mirar otra vez antes de cada agarre). Carpeta `datos/nivel3_*`. Memoria: `memoria_max_m` 0.12 y
`memoria_conf_min` 0.1, para aceptar un objeto movido 5–10 cm por el instructor (la esfera se ve con conf ~0.21).
En `ciclo`, si un objeto se queda sin plan y ya no se puede aplazar, se reintenta aceptando rozar un vecino
(`nivel3.holgura_vecinos_relajada`). Sin probar en el gemelo (el usuario lo prueba en el robot).

### 17 dic — Nivel 3 PARCIAL superado en el robot (090432 → 093536)
`--nivel3` con el código del nivel 2 definitivo (las vueltas de `correr_nivel3`; los cambios "nivel 3 parcial por ciclo"
de esta tarde NO llegaron al robot y se descartaron: la laptop vuelve al código que corrió). 4/4 colocados al primer
intento, con el operador moviendo la esfera 14.7 cm, el cilindro 10 + 14 cm y el prisma 12 + 10 cm durante los
transportes. 556 s, sin salida segura, fuerza máx. 805 gf. Guardado en `datos/informe/nivel3_parcial_robot_20261217_093536`.

### 17 dic — Nivel 4: `nivel2.py --nivel4 OBJETO` y `ver_camara.py --nivel4` (sin probar en el robot)
- Modelo (solo IK, sin gemelo): sobre la cruz del centro (0.494, 0) la mano izquierda solo llega a psi −60…−15 (hombro
  roll ≥ −5°). 90° de una vez: 0/18 (cubo y prisma de pie, 3 sitios × 3 giros). En dos pasos de 45° en la propia cruz:
  1/18. **Por un punto intermedio** a la izquierda (en (0.42, 0.10) la muñeca va de −100 a +10): 17/18. El programa
  primero prueba directo; si no, gira g1 en el intermedio libre (`nivel4.intermedios`) y luego lo lleva a la cruz girando
  lo que falta. Antes del segundo agarre vuelve a mirar.
- La suelta sobre el tablero (`nivel4.agarre`): sin `corr_suelta`, el fondo del objeto planificado sobre la mesa, bajar
  hasta 1.5 cm más vigilando el contacto y abrir sin subir.
- La cruz: la diana (detector del nivel 1) más cercana al centro medido del tablero, a ≤ 10 cm y no sobre un objeto
  (`dianas.cruz_central`; `mesa.centro_tablero`/`a_mesa_medida`, compartidas con `ver_camara`). Al final, la cámara mide
  el error (cm y grados; mod 90 si la planta es cuadrada) en `mesa_final`.
- Refactor sin cambio de comportamiento: `confirmar()` y `mesa.a_mesa_medida` (antes métodos de nivel2).
- Puntos intermedios cambiados: (0.38, 0.06) caía a 9 px del borde de abajo de la imagen (con la mesa real, fuera: el
  usuario veía "libres 3/4" con 3 círculos) y los otros a 23–67 px. Ahora (0.48, 0.10) (0.46, 0.12) (0.48, 0.14)
  (0.46, 0.08): modelo 18/18, filas 399–427. `geometria.visible`: nivel2 y ver_camara descartan un punto a menos de
  `intermedio_margen_px` (50) de los bordes (allí el objeto no se volvería a ver bien para el segundo agarre).
- Puntos intermedios más separados (usuario): (0.46, 0.19) (0.44, 0.10) (0.48, 0.15) (0.52, 0.12), a ≥ 4.5 cm entre sí
  (antes 2.8) y a ≥ 51 px del borde de la imagen. Modelo, con ellos en ese orden: 18/18 (cubo y prisma, 9 giros cada
  uno; casi siempre +90 en (0.46, 0.19) y luego a la cruz sin girar).
- Robot (ver_camara --nivel4): solo 3 puntos y uno que aparecía y desaparecía: (0.44, 0.10) quedaba a 52 px del borde
  de abajo (margen 50). → (0.46, 0.11) (modelo 10/12, 66 px). Los puntos descartados por el borde ahora se dibujan
  en gris con "borde".

### 17 dic — Primera tirada del nivel 4 (103145), prisma: no lo sujetó
- El prisma estaba en (0.499, +0.107), casi en el límite del alcance (`alcance_x_max` 0.52). Se agarró con los dedos a
  40° y psi −56; TCP medido − consigna (−29, +10, −38) mm. Al cerrar, el pulgar dio **191 gf** (la regla pide 190: pasó
  justo) y arriba 141 → "YA NO LO SUJETA". En el nivel 2, con el prisma más cerca, el pulgar daba 337–392.
- También se vio un "cubo" (0.516, +0.143) de 4.2 cm de alto con conf 0.21: otro objeto o algo en la mesa.
- El usuario hizo Ctrl+C mientras subía para soltar. La salida segura falló al abrir la mano izquierda: "error escribiendo
  1498: No Response / Unable to decode", porque el Ctrl+C cortó una lectura Modbus a medias. Los brazos sí fueron a la
  espera.
  → `supervisor.salida_segura` reconecta y reintenta abrir 3 veces; `herramientas/abrir_manos.py` para abrirla a mano.

### 17 dic — Nivel 4: cubo NO AGARRADO 2/2 (105456, 105639), prisma agarrado (105222)
- Para girar 90 de una vez el plan cogía con la muñeca en un extremo: psi −75/−77 con el cubo y −71 con el prisma (en el
  nivel 2: −30…+4). El error del brazo real (TCP −17…−22 mm en x) caía de lado, entre el pulgar y los dedos: el pulgar
  cerraba al aire (ángulo 35).
- Ventanas de psi de la mano izquierda (modelo, abajo y arriba): en la zona del objeto, −80…+10; en los intermedios,
  −70…0; en la cruz, −60…−15. → `nivel4.psi_agarre_rango: [-40, 10]` (filtro en `agarre._plan_arriba`): se coge como en
  el nivel 2 y el giro se reparte (−45 en el intermedio y −45 en la cruz; o −60/−30). Prisma de pie: `psi_desvios` hasta
  30 en el nivel 4 (con las caras a +20/−70 solo quedaban 0/+10, sin IK). Modelo: cubo 24/24, prisma 24/24 (4 sitios × 6
  giros).
- Nivel 4 con reintentos como el nivel 2 (`intentos`): si un agarre falla, vuelve a mirar y lo intenta otra vez.

### 17 dic — Informe y presentación
- Informe (`informe/`, 34 páginas) actualizado con los niveles 2 y 3 (parcial) del robot y los intentos del nivel 4:
  tablas por objeto, tiempos por fase, fuerzas de los dedos, cuerpo durante la tirada y mapa de los objetos movidos
  (pgfplots con los CSV de `informe/graficas/datos_niveles.py`). Respuestas de la sección 6 con lo medido en el robot.
- Presentación (`presentacion/`, Beamer 16:9, 21 diapositivas) con el mismo estilo que la del seguidor de línea; roles:
  Gianmarco Humpiri, responsable de desarrollo; Franco Pastor Alatrista, operador de seguridad.
- Las fechas de las carpetas son del reloj del robot, 13 h por delante de Lima (el nivel 2 fue el 16 a las 20:04 en Lima).
- Las rutas en `\cod{}` del informe ya pueden cortarse tras `/` y `_`.
