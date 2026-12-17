# Cumplimiento del reto y estado de las preguntas (8 dic 2026)

Revisión del código contra el PDF del reto (R40-RT-H1_2-0002): seguridad (§10), arquitectura (§5) y las preguntas
que hay que responder con datos (§6). ✅ = cumplido y probado; 🟡 = hecho en el gemelo, falta el robot; ❌ = falta;
⚠️ = desviación que hay que explicar al instructor.

## 0. Hitos y niveles: qué está hecho y qué falta (8 dic, noche)

| Hito / nivel | Gemelo | Robot real | Qué falta en el robot |
|---|---|---|---|
| Hito 0 (nuestro): de pie en el arnés | ✅ | 🟡 [t] probado (8 dic), tara corregida | Ponerlo de pie ([n], [e]) y medir la pelvis de pie |
| Hito 1: alcance, d, mesa fijada | ✅ mapa (dianas y coger) | 🟡 mesa medida, cámara provisional con regla, d = 0.17 | Mover la mesa 7.5 cm a la izquierda; confirmar d con `medir_mesa.py` |
| Hito 2: calibración, curva de pasos, fuerza | ✅ calibración 0.9–1.6 mm | ❌ | `calibrar_camara.py` (30 poses con la izquierda), `curva_pasos.py`, `fuerza_mano.py` con la báscula; tabla de los objetos reales |
| Percepción y planificación sin robot | ✅ dianas; objetos 80/80 | ❌ | Grabar los objetos reales (`grabar_dataset.py`) y probar `nivel2.py --solo-plan` sobre ellos |
| Hito 3: simulacro + salida segura | ✅ tapar / giro, 6/6 con la izquierda | ❌ | Mano abriendo y cerrando en el aire; un movimiento a la pose de observación; tapar la cámara y `--simular-giro` |
| Nivel 1 (8 pts) | ✅ izquierda 58/58, ≤ 1.5 cm | ❌ | Tiradas con regla (`metricas.py`) |
| Nivel 2 (10 pts) | ✅ ROBOT 17 dic: izquierda, A y B en 2 rondas, 4/4 al 1.er intento (`datos/informe/nivel2_final_robot_20261217_090432`) | ❌ | Tabla de los objetos reales; con la izquierda solo A y B (la derecha tiene el pulgar averiado) |
| Nivel 3 (12 pts) | 🟡 PARCIAL robot 17 dic: solo izquierda, 4/4 a la vez con objetos movidos (`datos/informe/nivel3_parcial_robot_20261217_093536`) | ❌ | Dos manos; no es viable con la derecha sin pulgar |
| Nivel 4 (mérito) | ❌ | ❌ | Orientación con el giro de la muñeca |

## 1. Seguridad (§10) — eliminatoria

| Condición del PDF | Cómo se cumple | Estado |
|---|---|---|
| Operador con el mando, L2+B listo | Procedimiento (PDF de sesión); `cuerpo.py` amortigua con L2+B y congela con L1 | ✅ (es del equipo) |
| Nadie al alcance con peso > 0; objetos solo con el supervisor en espera | Procedimiento. nivel2 mira con los brazos en la pose de espera | ✅ (es del equipo) |
| Movimiento ≥ 8 s y ≥ el mínimo medido (§6.3) | `seguridad.duracion_min_movimiento_s: 8`; el cuerpo rechaza menos (`cuerpo.mover_brazos`) | ✅ 8 s; ❌ falta la curva medida |
| Velocidad articular ≤ 0.5 rad/s | `seguridad.velocidad_articular_max`; `camino_brazos` alarga la duración | ✅ |
| kp del brazo ≤ 150 | `cuerpo.py` no arranca si `kp_brazo` > 150 (usa 80/40) | ✅ |
| Rampas de peso 12 s entrada / ≥ 5 s salida | Con rt/lowcmd no hay "peso": toma del control con kp de 0 a 1 en rampa; salida normal `t_soltar_fin_s: 5` | ⚠️ equivalente (rt/lowcmd autorizado) |
| FORCE_SET antes de cada cierre, ≤ 800 gf | `Mano.preforma` escribe FORCE_SET y luego ángulos; `fuerza_max` recorta a `force_set_max_gf: 800`. Nivel 2: 300–500 | ✅ |
| Corte a 1200 gf medidos | `supervisor`: FORCE_ACT de cualquier dedo > `corte_fuerza_gf` → salida segura | ✅ |
| FSM 201 con GetFsmId | No aplica: rt/lowcmd en Debug (autorizado). `comprobar.py` mira que nadie más publique lowcmd, batería y motores | ⚠️ sustituido |
| Palabra de confirmación antes de mover | `MOVER` en arnes [t], nivel1 y nivel2 en el robot; `SOLTAR`/`SI` en las salidas | ✅ |
| Salida segura ante paso, yaw > 5°, roll/pitch > 10°, choque, fuerza, cámara, mano, excepción, Ctrl+C | `reto/supervisor.py` (Hito 3) + vigilante de `cuerpo.py` | 🟡 probado en el gemelo (tapar, giro) |
| Salida segura = congelar, **abrir**, **subir**, bajar el peso | Hacemos congelar, **subir 10 cm**, **abrir**, espera, devolver: abrir a 1 cm de la mesa hacía que los dedos golpearan el tablero (1152 gf en el gemelo, 8 dic) | ⚠️ orden cambiado a propósito |
| Tirada interrumpida → explicarla con el registro | `eventos.csv`, `registro.csv`, `supervisor.csv` de cada programa | ✅ |
| Solo rt/arm_sdk y Modbus; prohibido ReleaseMode y rt/lowcmd | **Usamos rt/lowcmd + ReleaseMode**: autorizado por el instructor: con FSM 201 + arm_sdk el robot daba pasos en los 11 intentos de referencia (`docs/INTERFACES.md`) | ⚠️ AUTORIZADO, tenerlo por escrito |
| No modificar ~/robotics40; carpeta propia | Todo en `~/retos_Pastor_Humpiri/manipulacion` | ✅ |

**Lo que hay que llevar al instructor:** (1) la autorización de rt/lowcmd por escrito; (2) el orden subir→abrir de la
salida segura, con el dato del gemelo; (3) que la "rampa de peso" es la toma de control con kp en rampa.

## 2. Arquitectura (§5)

| Bloque | Dónde | Requisito | Estado |
|---|---|---|---|
| Interfaces por escrito antes de programar | `docs/INTERFACES.md` (6 dic), `reto/mensajes.py` | | ✅ (falta añadir el nivel 2) |
| Calibración | `reto/calibracion.py`, `calibrar_camara.py` → `datos/calibracion.json` con fecha | Sin transformaciones en el código | 🟡 gemelo 1.4–1.6 mm; robot: provisional con regla |
| Percepción | `reto/dianas.py` (nivel 1), `reto/objetos.py` (nivel 2) | Igual con datos grabados que en vivo | ✅ solo recibe Fotogramas (`FuenteServidor` / `FuenteDataset`) |
| Planificación | `reto/tocar.py`, `reto/agarre.py`, `reto/choques.py` | Comprobada sin robot; nada bajo la altura de seguridad salvo el descenso final | ✅ (`holgura_paso_min`, `altura_seguridad`) |
| Brazo | `reto/cuerpo.py` (Camino, mínima sacudida), `reto/brazos.py` | Duración mínima y velocidad máxima en la config | ✅ |
| Mano | `reto/mano.py` | FORCE_SET antes de cerrar | ✅ |
| Supervisor | `reto/supervisor.py` + máquina de estados de `nivel2.py` | Estados explícitos; único que da un objeto por terminado | 🟡 nivel 2: estados explícitos en el registro |
| Registro | CSV ≥ 50 Hz (supervisor), imágenes, resumen JSON | Reconstruir cada objeto | ✅ |
| Configuración separada | `config/reto.yaml` (y `reto.json` en el robot) | | ✅ |
| Pruebas automáticas sobre datos grabados | `tests/` (52 pruebas) | | 🟡 faltan las de percepción de objetos con datos reales |

Un bloque más que el PDF no tiene: **Cuerpo** (arnes.py + cuerpo.py), el único que publica rt/lowcmd.

## 3. Preguntas del §6: qué hay y qué falta

| Pregunta | Con qué se responde | Estado |
|---|---|---|
| 6.1.1 Alcance con palma abajo / de lado, según d | `mapa_alcance.py` (bandas de orientación); mapa de **coger** del nivel 2 (8 dic: hasta x 0.52–0.53, 73 % de la mitad izquierda) | 🟡 falta con la pelvis y la cámara medidas |
| 6.1.2 Qué ve la cámara, fiabilidad de la profundidad | `medir_quieto.py`, `medir_mesa.py` (8 dic: ruido 2.6–3.1 mm, 96 % válida; ve la mesa desde x 0.35) | ✅ robot |
| 6.1.3 Transformación cámara-torso, nº de poses, residuo | `calibrar_camara.py` (30 poses, residuo 0.2 px / 0.4 mm en el gemelo) | 🟡 falta en el robot (Hito 2) |
| 6.1.4 Consignas vs juntas medidas | `calibrar_camara.py` lo calcula (gemelo: 4.7 mm / 0.84°) | 🟡 falta en el robot |
| 6.1.5 Movimiento de la cámara con el robot quieto | `medir_quieto.py` (8 dic: 0.05–0.09 mm, deriva IMU 0.32 °/min) | ✅ robot |
| 6.2.1–6.2.3 Color/profundidad, reconocimiento, centro y orientación | `reto/objetos.py`: plano + lo que sobresale, tono y tamaño, centro de la cara de arriba; gemelo 80/80, error ≤ 0.43 cm | 🟡 falta con los objetos reales y la regla |
| 6.2.4 Distinguir el objeto del brazo/mano/sombra | `objetos.excluir_manos` (modelo del robot) + altura sobre el plano | 🟡 |
| 6.2.5 Oclusión al acercar la mano | Se mide antes del descenso y se confía en la calibración (nivel 1 y 2) | 🟡 falta medir a qué distancia se pierde |
| 6.2.6 Objeto movido; tiempo por fotograma | nivel2 mira otra vez antes de cada agarre; falta medir el tiempo en el PC del robot | ❌ (nivel 3) |
| 6.3.1–6.3.2 Pasos y giro vs duración (5–30 s), tiempo mínimo por objeto | `curva_pasos.py` | ❌ falta en el robot (con rt/lowcmd: la curva es del arnés) |
| 6.3.3 El brazo que no trabaja | Se queda en la pose de espera (no hay política que compensar) | 🟡 explicar |
| 6.3.4 El error de 5° | Con rt/lowcmd: par de sostén (gravedad del modelo) → seguimiento < 2° en el gemelo | 🟡 medir en el robot |
| 6.3.5 Articulares o cartesianas; altura de seguridad | Descensos en recta cartesiana por IK; el resto en articulares; holguras comprobadas con `choques.py` | ✅ |
| 6.3.6 Consigna de la cintura | 0, fija (postura de pie) | ✅ explicar |
| 6.3.7 Desde qué pose es seguro soltar | Pose de soltar (codos 60) colgado; **la mesa retirada** (8 dic: si no, las manos empujan el canto) | ✅ |
| 6.4.1 Agarre por objeto y margen de error | Banco de agarre + tabla `nivel2.objetos`; pinza desde arriba, lateral descartado; tolerancia medida en 5 sitios y giros | 🟡 gemelo; falta con los objetos reales |
| 6.4.2 FORCE_SET vs fuerza real (báscula) | `fuerza_mano.py` | ❌ falta en el robot |
| 6.4.3 Saber que el objeto está entre los dedos | `nivel2.agarre_ok`: dedos parados lejos de 0 con fuerza | 🟡 |
| 6.4.4 Contacto con la mesa: táctil, fuerza o seguimiento | `analizar_contacto.py` sobre las tiradas del nivel 1 | 🟡 gemelo; falta el robot |
| 6.4.5 Orden de abrir y retirar | Parar al apoyar (la mano lo nota), subir 3 cm, abrir del todo, subir. Probado y descartado: abrir dentro de la bandeja (los dedos barren el fondo) y aflojar-subir (arrastra el objeto) | 🟡 gemelo |
| 6.4.6 Entrega mano a mano | No hace falta con dos manos; con una sola mano no se puede | ❌ (nivel 3) |

**Para poder responder lo que falta hace falta el robot** (en este orden): Hito 2 (calibración con las manos), curva
de pasos (`curva_pasos.py`), báscula (`fuerza_mano.py`), los objetos reales del instructor (tabla del nivel 2) y
las tiradas del nivel 1 en el robot (`metricas.py`, `analizar_contacto.py`).

## 4. Con una sola mano (la izquierda)

- **Nivel 1:** se puede entero (las cuatro dianas con la izquierda; gemelo 12/12 y la tanda del 8 dic).
- **Nivel 2:** el PDF pide cada objeto **con la mano de su lado**. La izquierda **no llega** a las bandejas C y D
  (mapa del 8 dic). Con una mano solo se pueden colocar los objetos de A y B: el nivel 2 completo necesita la derecha.
- **Nivel 3:** necesita las dos manos.
