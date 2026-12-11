# Interfaces entre bloques (borrador v0, 6 de diciembre de 2026)

El PDF del reto (§5) exige separar el sistema en bloques y **declarar por escrito sus interfaces antes de
programar**. Una interfaz es el "contrato" de un bloque: **qué recibe, qué entrega y qué garantiza**. Si el
contrato está claro, cada bloque se prueba por separado: la percepción con imágenes grabadas y sin brazos, la
planificación sin robot, la mano sin cámara.

Analogía de PLC: es como definir el mapa de E/S y las palabras de intercambio entre dos PLC antes de
programarlos. Cada uno puede hacerse y probarse por su lado, mientras respete el mapa.

La versión en código de este documento está en `reto/mensajes.py`. Si se cambia una, se cambia la otra.

---

## Decisión de partida: el cuerpo va por `rt/lowcmd`

Con el robot de pie en el arnés y el cuerpo entero (27 juntas) por `rt/lowcmd` a 500 Hz. **Autorizado por el
instructor** (como al equipo anterior, 15 oct 2026). Justificación: con el control de alto nivel (FSM 201 +
`rt/arm_sdk`) el controlador de equilibrio de Unitree **no sostiene la postura cuando se mueven los brazos**: el
equipo anterior lo midió en 11 intentos en el robot y **en todos dio pasos**, a veces ya durante la rampa de peso sin
mover el brazo; con la pose de observación se echaba atrás y al adelantar una mano daba un paso. El nivel exige
cero pasos, y cambiar ese controlador es un trabajo de aprendizaje por refuerzo aparte. Con `rt/lowcmd` las piernas
las sostiene nuestro propio control (postura fija, par de sostén y estabilizador de tobillos) con el robot sujeto por
el arnés. Esto sustituye las reglas del PDF §10 de usar solo `rt/arm_sdk` y no llamar a `ReleaseMode()`; el resto de
la §10 se mantiene (≥ 8 s por movimiento, ≤ 0.5 rad/s, kp del brazo ≤ 150, FORCE_SET ≤ 800 gf, palabra de
confirmación, salida segura). El PDF prevé `rt/arm_sdk` (FSM 201), así que esto añade un bloque que el PDF no
tiene: **Cuerpo**. Mantiene al robot de pie (piernas) y es el único que publica en `rt/lowcmd`. Los brazos le
piden movimientos a él.

## Mapa de bloques

```
 D435i ──► Percepción ──► Escena ──┐
            ▲                       ▼
     Calibración ──►(fichero)   Planificación ──► Plan ──► Supervisor ◄── Vigilante
                                                              │  │
                                    Trayectoria ◄─────────────┘  └──► OrdenMano ──► Mano ──► Modbus
                                        │
                                        ▼
                     Cuerpo (rt/lowcmd 500 Hz, piernas + brazos) ──► robot
                                        │
                                   EstadoRobot (rt/lowstate) ──► todos
 Registro ◄── todo
```

## Los bloques

| Bloque | Recibe | Entrega | Garantiza (requisito del PDF) |
|---|---|---|---|
| **Cuerpo** (propio) | `Trayectoria` de brazos; `EstadoRobot` | `rt/lowcmd` a 500 Hz | Único que publica en `rt/lowcmd`. Piernas sostenidas siempre. Si no recibe órdenes en 2 s, congela los brazos |
| **Calibración** | Juntas medidas + detecciones del ArUco del dorso de la mano | `Calibracion` (fichero con fecha) | Ninguna transformación escrita en el código; error residual declarado |
| **Percepción** | Fotograma (color + profundidad) + `Calibracion` | `Escena`: lista de `Objeto` en el marco del torso | Igual con cámara en vivo que con datos grabados, sin cambiar código |
| **Planificación** | `Objeto` + `EstadoRobot` | `Plan`: mano, agarre, puntos de paso, suelta (articulares) | Dentro de los límites del URDF; nada por debajo de la altura de seguridad salvo el descenso final |
| **Brazo** | `Plan` (puntos de paso) | `Trayectoria` al Cuerpo | Duración ≥ 8 s y ≤ 0.5 rad/s por tramo, perfil suave |
| **Mano** | `OrdenMano` (preforma, cerrar, soltar) | `EstadoMano` (ángulos, fuerzas, error) | `FORCE_SET` escrito antes de cerrar, ≤ 800 gf |
| **Supervisor** | Todo lo anterior + avisos del Vigilante | Siguiente estado o salida segura | Máquina de estados explícita; único que da un objeto por terminado |
| **Vigilante** (parte del Supervisor) | `EstadoRobot`, `EstadoMano`, cámara | `Parada` con motivo | Comprueba la §10 en cada ciclo |
| **Registro** | Todo | CSV a ≥ 50 Hz, imágenes de cada agarre, resumen JSON por tirada | Basta para reconstruir cada objeto |

## Los mensajes (qué viaja entre bloques)

Unidades: metros, radianes, segundos, gramos-fuerza (gf). Tiempos con `time.monotonic()`.
Marco de referencia de todas las posiciones: **el torso** (`torso_link`), salvo que se diga otro.

| Mensaje | Campos principales | Lo produce → lo usa |
|---|---|---|
| `EstadoRobot` | `t`, `q[27]`, `dq[27]`, `tau[27]`, `imu` (roll, pitch, yaw, giroscopio), `mode_machine`, `motores_en_fallo` | Cuerpo/lector de `rt/lowstate` → todos |
| `EstadoMano` | `t`, `lado`, `angulo[6]` (0–1000), `fuerza[6]` (gf), `force_set[6]`, `error[6]` | Mano → Supervisor, Vigilante, Registro |
| `Calibracion` | `fecha`, `T_torso_camara` (4×4), `residuo_mm`, `n_poses` | Calibración → Percepción |
| `Objeto` | `clase`, `p` (x, y, z), `yaw`, `confianza`, `visible` | Percepción → Planificación |
| `Escena` | `t`, `objetos` | Percepción → Supervisor |
| `PuntoPaso` | `q[7]` (un brazo), `duracion`, `nombre` | Planificación → Brazo |
| `Plan` | `objeto`, `lado`, `agarre`, `puntos` (lista de `PuntoPaso`), `bandeja` | Planificación → Supervisor |
| `OrdenMano` | `lado`, `tipo` (preforma/cerrar/soltar), `angulos[6]`, `force_set[6]` | Supervisor → Mano |
| `Parada` | `motivo`, `t` | Vigilante → Supervisor |

## Lo que queda abierto (se decide en cada fase)

- ~~Cómo viajan las órdenes de los brazos al Cuerpo~~ **Decidido (7 dic, nivel 1)**: proceso aparte. `arnes.py`
  (el Cuerpo) **presta** los brazos con la tecla `[p]` y atiende órdenes por UDP local (`reto/brazos.py`):
  `estado`, `mover` (q de 14 juntas + duración), `camino` (varios puntos de paso con una sola mínima sacudida),
  `detener`, `latido`, `devolver`. El Cuerpo sigue aplicando sus límites (duración mínima, velocidad máxima) y si el
  programa calla 2 s detiene los brazos donde están y los devuelve al operador. Las piernas no dependen del programa.
- Manos: `reto/mano.py` (`Mano`: `preforma` escribe FORCE_SET antes de los ángulos; `tactil_indice`). En el gemelo,
  servidor Modbus propio por mano (`sim/gemelo/manos.py`), mismos registros que la Inspire.
- Formato exacto del fichero de calibración.
- Estados del Supervisor (se dibujan en la fase H).

## Estado de la implementación (7 dic 2026)

| Bloque | Implementado en | Interfaz real |
|---|---|---|
| Cuerpo | `reto/cuerpo.py`, `herramientas/arnes.py`, `reto/brazos.py` | Brazos prestados por UDP local: `mover`, `camino`, `detener`, `latido`, `devolver`, `estado` |
| Calibración | `reto/calibracion.py`, `herramientas/calibrar_camara.py` | `datos/calibracion.json`: `fecha`, `R`, `t` (óptico → torso), `centro_marcador_muneca`, `residuo_px_*`, `residuo_mm_*`, `n_poses`, `muestras`, `con_consignas` |
| Percepción | `reto/dianas.py`, `reto/mesa.py`, `reto/camara.py` | `detectar(fotogramas, cfg, R, t)` → `ResultadoDianas` (dianas en el torso, normal y altura de la mesa); igual con `FuenteServidor` que con `FuenteDataset` |
| Planificación | `reto/tocar.py`, `reto/choques.py`, `reto/cinematica.py` | `elegir(cin, ch, p, normal, q_desde)` → `PlanToque` (mano, `q_alto`, `bajada` en articulares) |
| Mano | `reto/mano.py` | `Mano.preforma(angulos, force_set)` (FORCE_SET primero), `estado()`, `tactil_indice()` |
| Supervisor / Vigilante | `reto/supervisor.py` | `comprobar(fase, lado)` → lanza `SalidaSegura(motivo)`; `salida_segura(motivo, cin, espera)`; `supervisor.csv` a 50 Hz |
| Registro | cada programa en `datos/<programa>_<fecha>/` | CSV ≥ 50 Hz (`supervisor.csv`, `registro.csv` de arnes), imágenes (`dianas.png`), `resumen.json`; métricas con `herramientas/metricas.py` |
