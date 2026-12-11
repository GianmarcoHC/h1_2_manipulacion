# reto_manipulacion — Reto R40-RT-H1_2-0002 con el H1-2

El H1-2, de pie en el arnés delante de una mesa, localiza cuatro objetos con la cámara D435i, los coge con las
manos Inspire y deja cada uno en su bandeja, sin dar un paso. Enunciado: `docs/Reto_Manipulacion_H1_2_Robotics40.pdf`.

**Decisión de partida:** el cuerpo entero (27 juntas) va por `rt/lowcmd` a 500 Hz con el robot en el arnés,
no por `rt/arm_sdk` como prevé el PDF. Ver `docs/INTERFACES.md`.

## Estructura

| Carpeta / archivo | Qué hay |
|---|---|
| `reto/` | Los bloques del PDF §5 (paquete Python): ver la tabla de abajo |
| `config/reto.yaml` | **Todos** los números: red, frecuencias, límites de la §10, medidas de la escena. El código no lleva números sueltos |
| `herramientas/` | Programas sueltos: comprobar el entorno, calibrar, medir, probar un bloque |
| `sim/` | Simulación en la laptop (nunca va al robot): el **gemelo propio** (`sim/gemelo/`), la estación del reto (`sim/mundo.py`) y la escena para `unitree_mujoco` |
| `modelo/` | Modelos del robot: `h1_2_unitree_mujoco/` (el del simulador, sin manos) y `h1_2_manos_oficial/` (el oficial de Unitree con manos Inspire, de xr_teleoperate: URDF para la IK y MJCF para MuJoCo) |
| `referencias/` | Código del curso, **solo para leer** (ver su README) |
| `docs/` | Enunciado, interfaces, hitos (`HITO1-3.md`, `NIVEL1.md`), bitácora, PDF de la sesión en el robot |
| `tests/` | Pruebas automáticas (`./pc.sh -m pytest tests/`) |
| `datos/` | Lo que se graba (no se versiona) |

Bloques (`reto/`):

| Bloque (PDF §5) | Módulos |
|---|---|
| Cuerpo (propio: `rt/lowcmd`) | `cuerpo.py` (lazo 500 Hz, estabilizador, vigilantes), `dinamica.py`, `brazos.py` (presta los brazos) |
| Calibración | `calibracion.py` (Hito 2), `mesa.py` (plano + regla, Hito 1) |
| Percepción | `camara.py`, `mesa.py`, `dianas.py` |
| Planificación | `cinematica.py` (IK), `choques.py`, `tocar.py` |
| Mano | `mano.py` |
| Supervisor | `supervisor.py` (Hito 3: vigilante y salida segura) |
| Comunes | `config.py`, `juntas.py`, `mensajes.py`, `robot.py`, `geometria.py`, `graficas.py` |

Herramientas (`herramientas/`):

| Para qué | Programas | ¿Mueve? |
|---|---|---|
| Comprobar | `comprobar_entorno.py`, `comprobar.py`, `datos_pendientes.py` | No |
| Hito 0 (cuerpo) | `arnes.py` | Sí |
| Cámara y mesa (Hito 1) | `ver_camara.py`, `medir_mesa.py`, `grabar_dataset.py`, `mapa_alcance.py`, `ver_alcance.py`, `grabar_estado.py`, `altura_pelvis.py` | No |
| Hito 2 | `calibrar_camara.py` (brazos), `curva_pasos.py` (brazo), `fuerza_mano.py` (un dedo), `medir_quieto.py` (no) | Sí / No |
| Nivel 1 e Hito 3 | `nivel1.py` (brazos y manos), `metricas.py`, `analizar_contacto.py` (no) | Sí / No |
| Documentos | `pdf/generar_*.py` → `docs/*.pdf` | No |

Lanzadores:

| Lanzador | Dónde corre | Para qué |
|---|---|---|
| `./pc.sh <script.py>` | Laptop | Python con las librerías del reto (`.deps/`) |
| `./camara.sh` | Robot (`sim`: laptop) | Servidor de cámara en segundo plano: `sim`, `estado`, `parar`, `log`, `usb` |
| `./sim/gemelo.sh` | Laptop | **Gemelo propio**: H1-2 con manos, física, arnés y DDS como el robot |
| `./sim/simulador.sh` | Laptop | Alternativa: simulador C++ de Unitree con la escena del reto (sin manos) |
| `./desplegar.sh` | Laptop → robot | Copia el repo a `~/retos_Pastor_Humpiri/manipulacion/` del robot (`--traer`: trae `datos/`) |
| `./ejecutar.sh <script.py>` | Robot | Desde la laptop se reenvía solo por SSH |
| `./instalar_entorno_pc.sh` | Laptop | Instala `.deps/` (ya hecho) |
| `./instalar_entorno.sh` | Robot | Crea el `.venv` propio del robot (**sin probar**) |

`comun.sh` lo cargan todos: rutas, dirección SSH del robot y variables del DDS.

## Primeros pasos

```bash
cd ~/unitree_scripts/reto_manipulacion
./pc.sh herramientas/comprobar_entorno.py     # todo en verde
./pc.sh -m pytest tests/                      # pruebas
./sim/simulador.sh                            # simulador con la mesa (cerrar antes otro unitree_mujoco)
```

## Antes de cada tirada y para grabar

```bash
./camara.sh                                          # robot: servidor de la D435i (sudo). Laptop: ./camara.sh sim
./ejecutar.sh herramientas/comprobar.py              # robot: estado, lowcmd, modo, bateria, manos, camara (solo lectura)
./pc.sh herramientas/comprobar.py --sim              # contra el gemelo y la camara virtual
./ejecutar.sh herramientas/grabar_dataset.py --nombre mesa_vacia --n 20
./ejecutar.sh herramientas/grabar_estado.py --robot --nombre de_pie     # rt/lowstate a CSV
./desplegar.sh --traer                               # datos/ del robot a la laptop
```

La cámara la abre un proceso aparte (el servidor de cámara) porque en el robot `pyrealsense2` solo funciona como
root y el DDS de Unitree no arranca como root. El resto la lee con `reto/camara.py` (`FuenteServidor`), o lee un
dataset grabado con la misma interfaz (`FuenteDataset`).

## De pie en el arnés (fase 1, Hito 0)

```bash
./sim/gemelo.sh --hz-lowstate 100                    # terminal 1 (en la laptop, 100 Hz deja CPU al resto)
./pc.sh herramientas/arnes.py --sim --hz 100         # terminal 2: ENTER = siguiente paso (lo dice en pantalla);
                                                     #  el polipasto con 8/7 en la ventana del gemelo
./pc.sh herramientas/arnes.py --sim --hz 100 --operador-auto   # el procedimiento entero solo (prueba)
```

`reto/cuerpo.py` es el único que publica `rt/lowcmd`: postura con mínima sacudida, par de sostén
(`reto/dinamica.py`: gravedad + peso en los pies aplicado en el centro de presión) y estabilizador de tobillos con
la IMU. L2+B en el mando amortigua (en Debug el robot lo ignora: lo atiende el programa), L1 congela.
En el robot (`./ejecutar.sh herramientas/arnes.py --robot`) está **sin probar**: primero solo colgado, con el
instructor.

## Ver el alcance (fase C)

```bash
./pc.sh herramientas/ver_alcance.py --altura-pelvis 0.98   # el brazo recorre los puntos que alcanza (sin física)
./pc.sh herramientas/mapa_alcance.py                       # mapa completo, ~8 min, en datos/alcance_*
```

## El gemelo (simulación)

```bash
./sim/gemelo.sh                       # ventana; dominio 1, como el simulador de Unitree (no abrir los dos a la vez)
./sim/gemelo.sh --dominio 7           # otro dominio
./pc.sh sim/gemelo/probar_gemelo.py   # prueba: sostiene el cuerpo y mueve un codo (mismo dominio que el gemelo)
```

Habla con tu código igual que el robot: publica `rt/lowstate` (unitree_hg, `mode_machine` 6) y obedece
`rt/lowcmd` con el modelo de motor del robot (`tau = kp·(q*−q) + kd·(dq*−dq) + tau`, recortado al par máximo).
El robot empieza **colgado del arnés** y flojo. Teclas: `7`/`↑` sube el polipasto, `8`/`↓` lo baja (apoya los
pies), `9` quita/pone la cuerda, `Retroceso` reinicia. Cada segundo imprime factor de tiempo real, Hz de
`lowstate`/`lowcmd`, tensión de la cuerda, carga de los pies (% del peso), roll y pitch.

Imperfecciones del robot real (G4): `./sim/gemelo.sh --imperfecciones robot_real` (archivo
`sim/gemelo/imperfecciones/robot_real.yaml`; sin el parámetro, el gemelo es perfecto).

Etapas: **G1 hecho** (cuerpo, arnés, DDS). G2: manos por Modbus. G3: cámara. G4: realismo (ruido, desvíos).
Parámetros del simulador: `sim/gemelo/gemelo.yaml`. Modelo: el oficial de Unitree con manos
(`modelo/h1_2_manos_oficial/`) con rangos, pares y fricción de `unitree_mujoco`.

En la laptop, Python publica `rt/lowstate` a ~250 Hz (no 500): cada mensaje cuesta ~2.5 ms. Por eso el gemelo
usa tres procesos (física, publicador, receptor). Tu código, si también corre en la laptop, debe usar el
"reloj real".

## En el robot

Paso a paso en **`docs/Procedimiento_robot.pdf`** (para imprimir; se regenera con
`python3 herramientas/pdf/generar_procedimiento_pdf.py`) y en `docs/PROCEDIMIENTO_ROBOT.md`.

## Reglas

1. Todo se prueba primero en simulación.
2. Ningún número en el código: va en `config/reto.yaml`.
3. Lo que se mide o se decide se anota en `docs/BITACORA.md` con fecha.
4. En el robot: carpeta propia, nunca `~/robotics40`; nunca con `sudo`; L2+B a mano.
