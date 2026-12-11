# Procedimiento en el robot real

Cómo se sube el código al PC del robot y cómo se ejecuta. Todo se lanza **desde la laptop**, en
`~/unitree_scripts/reto_manipulacion/`: los `.sh` que corren en el robot se reenvían solos por SSH
(`comun.sh`) y ejecutan la copia que hay en el robot, en `~/retos_Pastor_Humpiri/manipulacion/`.

Es el mismo patrón que el código del curso y que el del equipo anterior: **desplegar → (cámara) → ejecutar**.

```
  laptop                                         PC del robot (unitree@192.168.0.143)
  ./desplegar.sh   ── rsync ──────────────────►  ~/retos_Pastor_Humpiri/manipulacion/  (código, config, modelo)
  ./camara.sh      ── ssh ── sudo ───────────►  servidor de cámara (root) en segundo plano
  ./ejecutar.sh X  ── ssh ───────────────────►  python X  (usuario unitree, DDS por eth0)
  ./desplegar.sh --traer  ◄── rsync ─────────    datos/  (registros, datasets)
```

## Una sola vez

1. Laptop en la Wi-Fi `UTEC_H1_2`. Probar: `ssh unitree@192.168.0.143` (contraseña: la del curso).
2. Acceso por clave, para que no pida la contraseña en cada orden:
   `ssh-copy-id unitree@192.168.0.143`
3. `./desplegar.sh` (crea la carpeta en el robot y copia todo).
4. `./ejecutar.sh herramientas/comprobar_entorno.py`. Con el python del curso (`teleop_venv`) deberían salir bien
   el SDK, numpy, pymodbus y pyrealsense2; **pinocchio probablemente no** (el bloque Cuerpo lo necesita).
5. Si falta pinocchio: `./instalar_entorno.sh` (crea `~/retos_Pastor_Humpiri/manipulacion/.venv` con internet en el robot;
   **sin probar todavía**: hacerlo con un compañero que ya lo haya hecho).

## Cada sesión

| # | Desde la laptop | Qué hace | ¿Mueve el robot? |
|---|---|---|---|
| 1 | `./desplegar.sh` | Copia lo que cambiaste (y la configuración en JSON) | No |
| 2 | `~/unitree_scripts/camara.sh parar` | Cierra la cámara del curso si estaba abierta (solo uno puede abrirla) | No |
| 3 | `./camara.sh usb` → `./camara.sh` | Velocidad USB (5000 Mbps) y servidor de cámara (pide sudo) | No |
| 4 | `./ejecutar.sh herramientas/comprobar.py` | Estado, quién publica en `rt/lowcmd`, modo, batería, manos, cámara | No |
| 5 | `./ejecutar.sh herramientas/arnes.py --robot` | El Hito 0 (ver abajo) | **Sí** |
| 6 | `./desplegar.sh --traer` | Trae `datos/` a la laptop para analizar | No |

Opcionales de solo lectura: `./ejecutar.sh herramientas/grabar_estado.py --robot --nombre X`,
`./ejecutar.sh herramientas/grabar_dataset.py --nombre X --n 20`.

## El Hito 0 en el robot (`arnes.py --robot`) — SIN PROBAR TODAVÍA

Personas: **una con el mando** (L2+B listo, sin otra tarea), **una en la manivela** del polipasto, **una en el
teclado**. Con el instructor.

1. Robot **colgado** del arnés, pies en el aire. `comprobar.py`: LISTO.
2. **Primera vez: solo colgado.** `[t]`: pide la palabra `MOVER`; si el control de Unitree sigue activo, pide
   `SOLTAR` y hace `ReleaseMode()` (suelta las piernas: el robot cae en la cuerda). Controla los motores con kp de 0 a 1
   y va a la postura de pie. Probar `[espacio]` (congelar), L1, Ctrl+C una vez (congela) y L2+B (amortigua).
   Salir con `[q]` (salida segura).
3. Siguientes veces: bajar el polipasto hasta que los pies lleven 40–90 % → `[n]` (nivelar, quieto 2 s) → `[e]` → de pie → `[b]` / `[v]` (pose de espera) → `[c]`
   y subir el polipasto → retirar la mesa → `[q]` (salida segura: brazos a la pose de soltar).
4. `./desplegar.sh --traer` y mirar `datos/arnes_<fecha>/registro.csv`.

## El Hito 1 en el robot: medir, colocar y fijar la mesa — SIN PROBAR TODAVÍA

Solo cámara (no mueve nada más que lo del Hito 0). Dos terminales en la laptop: en una `arnes.py --robot` (el robot
de pie con los brazos en la pose de espera), en la otra lo de abajo. La imagen anotada se ve en el navegador de la
laptop: `http://192.168.0.143:5001` (verde = dónde debe ir la mesa y las bandejas, rojo = dónde la mide).

1. Robot **de pie** en el arnés (Hito 0 hasta `[e]`, cuerda floja), mesa delante más o menos a su sitio, **sin
   bandejas ni objetos**, los cuatro ArUco pegados (IDs 2/3 al fondo, 4/5 delante; medir con regla dónde quedan:
   `escena.aruco.desde_borde`). Comprobar en `config/reto.yaml` las medidas del carrito (`escena.carrito`).
2. `./camara.sh` y `./ejecutar.sh herramientas/medir_mesa.py --vivo`: acercar la mesa con lo que dice
   (con la pose **nominal** puede equivocarse unos cm: es solo para dejarla cerca).
3. **Regla** (con la mesa quieta y frenada):
   - `d` = del frente del pecho al borde cercano, en el eje del robot (cm);
   - lateral = (distancia de la línea media del robot al lateral IZQUIERDO de la mesa − la del DERECHO) / 2 (cm,
     + = la mesa está corrida a la izquierda). La línea media: cinta en el suelo entre los pies;
   - giro = atan((d_der − d_izq) / ancho), con d_izq y d_der del borde cercano a una cinta en el suelo
     perpendicular al robot (delante de las punteras), en las dos esquinas, y `ancho` la distancia entre esos dos
     puntos (grados, + = el lado izquierdo de la mesa más cerca del robot).
4. `./ejecutar.sh herramientas/medir_mesa.py --imu robot --ajustar-plano --regla D LATERAL GIRO`: corrige la pose
   de la cámara (inclinación y altura con el plano; x, y y giro con la regla) y la guarda en
   `datos/camara_provisional.json` (`--traer` la lleva a la laptop). **Anotar** en la bitácora lo que movió (dice el antes y el después).
5. Colocar de verdad: `./ejecutar.sh herramientas/medir_mesa.py --camara provisional --vivo` hasta
   "MESA EN SU SITIO" (la d elegida en `escena.d_borde_mesa`). Frenos. Comprobar otra vez con la regla.
6. Bandejas sobre sus marcas verdes (A, B a la izquierda; C, D a la derecha). Huellas de los pies con cinta.
7. Grabar la mesa vacía para después: `./ejecutar.sh herramientas/grabar_dataset.py --nombre mesa_vacia --n 20`.
8. `./desplegar.sh --traer` y el mapa definitivo en la laptop:
   `./pc.sh herramientas/mapa_alcance.py --camara provisional --d <la elegida> --altura-pelvis <medida>`.

## Paradas

| Cómo | Efecto |
|---|---|
| Espacio, L1, primer Ctrl+C, SSH cortado | Congela: sostiene donde está (recuperable) |
| Automáticas que congelan | rt/lowstate callado (el estabilizador sigue; si dura > 3 s, amortigua), lazo lento e inclinación (apagan el estabilizador), error de seguimiento |
| Para seguir tras congelar | `[c]` (piernas a la postura de pie, brazos quietos), pies al 40–90 %, ENTER: `[n]` y `[e]` |
| `[a]`, L2+B, segundo Ctrl+C | Amortigua: kp 0, el robot cae despacio en la cuerda. Fin: hay que volver a ejecutar |
| Automáticas que amortiguan | motor en fallo, temperatura, excepción, lowstate de dos fuentes |
| El programa muere | El robot deja de recibir órdenes y los motores quedan sin par a los ~0.2 s: cae en la cuerda |

**La cuerda va siempre puesta.** Es la última red de todas las paradas.
