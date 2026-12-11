# Comandos de la sesión en el robot, paso a paso

Reto R40-RT-H1_2-0002 · Equipo: Franco Pastor y Gianmarco Humpiri · Nivel 2 con **solo la mano izquierda**.

Todo se escribe en la **laptop**, dentro de `~/unitree_scripts/reto_manipulacion`. Los programas con `./ejecutar.sh`
corren en el robot por SSH; los que tienen `./pc.sh` corren en la laptop. Abrir **tres terminales**:

| Terminal | Para qué | Se deja abierta |
|---|---|---|
| T1 | `arnes.py`: el cuerpo (de pie, colgar, prestar los brazos) | Sí, toda la sesión |
| T2 | Cámara en vivo (`ver_camara.py` o `medir_mesa.py`) | Mientras se coloca algo |
| T3 | Todo lo demás (comprobar, pruebas, tiradas) | Sí |

Antes de cualquier movimiento: operador con el mando y **L2 + B** (parada) listo, nadie al alcance de los brazos.

## 0. Antes de empezar

1. Laptop **cargada** y en la Wi-Fi `UTEC_H1_2`.
2. Probar la conexión: `ssh unitree@192.168.0.143 exit` (si pide la contraseña, es la del curso).
3. Si sale *No route to host*, el robot cambió de IP: buscarla en el router o en la pantalla del robot y
   `export ROBOT_SSH=unitree@192.168.0.XXX` (en las tres terminales).

## 1. Llevar el código al robot

```bash
./desplegar.sh
```
Copia el código, la configuración y el modelo a `~/retos_Pastor_Humpiri/manipulacion/` del robot. Hacerlo **siempre**
al empezar y cada vez que se cambie algo en la laptop. Tiene que terminar con *Desplegado en ...*.

## 2. Cámara

```bash
# cierra la cámara del curso si quedó abierta (solo un programa puede usarla)
~/unitree_scripts/camara.sh parar
# tiene que decir 5000 Mbps (si dice 480: reconectar el cable de la D435i)
./camara.sh usb
# arranca el servidor de la cámara del reto (puede pedir la contraseña de sudo)
./camara.sh
# (opcional) ¿corre? y un fotograma de prueba
./camara.sh estado
```
Si en cualquier momento la cámara deja de responder: `./camara.sh` otra vez.

## 3. Comprobar el robot (solo lee, no mueve nada)

```bash
./ejecutar.sh herramientas/comprobar.py
```
Tiene que terminar en **LISTO**. Mirar:
- **rt/lowcmd**: "nadie publica" antes de `arnes.py` (si publica alguien, hay otro programa: no seguir).
- **temperatura**: la máxima de los motores. Por encima de ~60 °C, dejar el robot colgado un rato.
- **manos** y **cámara**: OK.

Sin cámara o sin manos: `./ejecutar.sh herramientas/comprobar.py --sin-manos --sin-camara`.

## 4. Poner el robot de pie (T1, se deja abierta)

**La mesa APARTADA** (al ponerse de pie los brazos barren la zona de la mesa). Robot colgado, pies en el aire.
```bash
./ejecutar.sh herramientas/arnes.py --robot
```
| Tecla | Qué hace | Cuándo |
|---|---|---|
| `[t]` (o ENTER) | toma el control y va a la postura de pie (escribir `MOVER`) | colgado, pies en el aire (< 15 %) |
| — | **bajar el polipasto** hasta que los pies lleven 40–90 % | después de `[t]` |
| `[n]` | nivelar (2 s quieto) | obligatorio antes de `[e]` |
| `[e]` | de pie: enciende el estabilizador | |
| `[v]` | brazos a la pose de espera (en L) | |
| `[p]` | **prestar los brazos** al programa del reto | antes de CADA prueba con brazo |
| `[c]` | colgar (y luego subir el polipasto) | al terminar o si se calienta |
| `[espacio]` | congelar | ante cualquier duda |

La línea de estado muestra la carga de los pies, el estabilizador y la **temperatura** (`T 53C left_ankle_roll`). Si sale
**CALIENTE: COLGAR** (70 °C), `[c]`, polipasto arriba y esperar a que baje (a 75 °C arnes amortigua solo).

Después de cada prueba con brazo, arnes recupera los brazos: **`[p]` otra vez** antes de la siguiente.

## 5. Colocar la mesa (T2, solo cámara)

Con el robot de pie y los brazos en la pose de espera, acercar la mesa.
```bash
./ejecutar.sh herramientas/medir_mesa.py --vivo --camara provisional
```
En el navegador de la laptop: **http://192.168.0.143:5001** (verde = dónde debe ir la mesa, rojo = dónde la mide).
Mover la mesa hasta *MESA EN SU SITIO*. Comprobar con la **regla: 17 cm** del frente del pecho al borde cercano y la mesa
centrada. Frenar la mesa. Ctrl+C para salir.

**No usar `--regla` ni `--ajustar-plano`**: sobrescriben la calibración de la cámara que dio el nivel 1.

## 6. Bandejas y objetos

**Bandejas** (solo las dos de la izquierda del robot; izquierda = la del robot, mirándolo de frente es al revés):

| Ronda | A (cerca del robot) | B (al fondo) |
|---|---|---|
| 1 | **blanca** (cubo) | **roja** (esfera) |
| 2 | **naranja** (prisma de pie) | **azul** (cilindro) |

**Objetos** (todos al alcance de la mano izquierda):
- De **14 a 25 cm** del borde de la mesa que da al robot.
- Desde el centro de la mesa hacia la **izquierda del robot**; como mucho ~8 cm a la derecha del centro.
- **12 cm o más** entre los centros de los objetos.
- **Nada en la esquina cercana izquierda** (la tapa el antebrazo izquierdo a la cámara).
- El **prisma DE PIE**.

## 7. Ver en vivo lo que detecta la cámara (T2)

```bash
./ejecutar.sh herramientas/ver_camara.py --objetos --camara provisional
```
En el navegador: **http://192.168.0.143:5002**. Cada ~1.5 s: el nombre de cada objeto, su confianza, su posición
(x, y en el torso) y su altura; en **rojo** los que están DEMASIADO AL FONDO o sin reconocer ("?"). Mover los objetos
hasta que salgan los cuatro en verde. Ctrl+C para salir.

Otras vistas: `--dianas` (las cruces del nivel 1), `--aruco` (los marcadores), `--sin-profundidad` (más ligera).

## 8. Fotos para la percepción (solo cámara)

```bash
# una foto con lo que ve
./ejecutar.sh herramientas/foto_objetos.py --nombre todos_mesa
# con los objetos DENTRO de las bandejas
./ejecutar.sh herramientas/foto_objetos.py --nombre en_bandejas --bandejas
# serie: Enter = foto; escribir otra etiqueta ("cubo esfera") para cambiarla; q = fin
./ejecutar.sh herramientas/foto_objetos.py --serie cubo
```
Se guardan en `datos/fotos_*` o `datos/serie_*` del robot (traerlas con `./desplegar.sh --traer`).

## 9. Pruebas por etapas, un objeto a la vez (T3)

Orden: **esfera → prisma de pie → cubo → cilindro**. Un solo objeto en la mesa. `[p]` en arnes antes de cada orden que
mueve el brazo; todas piden escribir `MOVER`.

**9.1 Solo la mano** (no hace falta el robot de pie). Primero, una vez por objeto, el cierre en vacío:
```bash
./ejecutar.sh herramientas/probar_agarre.py --robot --vacio --mano izquierda --objeto esfera
# tú pones el objeto en la mano; Enter cierra
./ejecutar.sh herramientas/probar_agarre.py --robot --mano izquierda --objeto esfera
```
Tiene que decir **AGARRADO** y aguantar un tirón suave.

**9.2 Con el brazo:**
```bash
# ¿lo ve y tiene plan? (no mueve)
./ejecutar.sh herramientas/nivel2.py --robot --solo-plan
# baja, cierra, comprueba y abre (no levanta)
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre esfera --etapa cerrar
# además lo levanta y lo sostiene 5 s
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre esfera --etapa sujetar --sostener 5
# el ciclo entero hasta su bandeja
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre esfera --etapa bandeja
```
Cambiar el agarre **solo para una prueba** (sin tocar la tabla): `--agarre fuerza=300,pulgar=500` (fuerza de los dedos y
del pulgar), `--agarre dz=0.01` (agarrar 1 cm más alto), `--agarre alfa=40` (dedos más hacia abajo), `--agarre dh=0.01`.

Qué mirar: que la mano baje **centrada** sin empujar el objeto; si el objeto **se tuerce en la mano** al levantarlo; cómo
**cae** en la bandeja.

**El cilindro** (el más difícil en simulación): si se gira o resbala → `--agarre fuerza=300,pulgar=500`; si la mano roza
la mesa → `dz=0.01`; si lo tumba al bajar → `alfa=40` o `dh=0.01`.

**Sin mesa** (por ejemplo, mientras se coloca): `nivel2.py --robot --probar-agarre esfera --en-el-aire` (la mano baja con
la pose real de agarre y tú le das el objeto; pide Enter en cada paso).

## 10. Tirada completa del nivel 2 (dos rondas, mano izquierda)

1. Bandejas de la **ronda 1** (blanca en A, roja en B) y los cuatro objetos colocados (sección 6).
2. Comprobar: `./ejecutar.sh herramientas/nivel2.py --robot --solo-plan` → los cuatro con *plan ... mano izquierda*.
3. Temperatura (`T` de arnes) por debajo de ~60 °C. `[p]` en arnes.
4. Lanzar la tirada y escribir `MOVER`:

```bash
./ejecutar.sh herramientas/nivel2.py --robot
```

5. Hace la ronda 1 (cubo → A, esfera → B) y se para con **CAMBIA LAS BANDEJAS**: quitar las dos bandejas con sus
   objetos, poner la **naranja en A** y la **azul en B** en las mismas marcas, manos fuera, **Enter**.
6. Ronda 2: prisma → A, cilindro → B.
7. Al terminar: `./desplegar.sh --traer` y anotar qué quedó en cada bandeja.

## 11. Nivel 1 (si hay que repetirlo)

Cuatro cruces en la zona de recogida, sin objetos.
```bash
# T2: ¿se ven las cuatro cruces?
./ejecutar.sh herramientas/ver_camara.py --dianas --camara provisional
# plan sin mover
./ejecutar.sh herramientas/nivel1.py --robot --solo-plan
# la tirada ([p] antes; MOVER)
./ejecutar.sh herramientas/nivel1.py --robot
# para medir con la regla sobre cada cruz
./ejecutar.sh herramientas/nivel1.py --robot --pausa-arriba
```

## 12. Si algo va mal

| Situación | Qué hacer |
|---|---|
| Cualquier movimiento raro | **Ctrl+C** en el programa (detiene los brazos) o **espacio** en arnes; el operador, **L2 + B** |
| *los brazos ya no están prestados* | `[p]` en arnes y repetir |
| *CONGELADO* en arnes | `[c]`, pies al 40–90 %, ENTER: `[n]` y `[e]` otra vez |
| *AMORTIGUADO* en arnes | es el fin: colgar con el polipasto y volver a lanzar `arnes.py` |
| *CALIENTE: COLGAR* / temperatura > 70 °C | `[c]`, polipasto arriba, esperar (comprobar con `comprobar.py --sin-manos --sin-camara`) |
| *SALIDA SEGURA* del programa | el supervisor ya abrió la mano y subió el brazo; mirar el motivo en pantalla |
| La cámara no da fotogramas | `./camara.sh` (o `./camara.sh log` para ver el error) |
| *No route to host* | `export ROBOT_SSH=unitree@<ip nueva>` |
| Un dedo no obedece | `./ejecutar.sh herramientas/comprobar.py` (errores de la mano) y repetir la prueba |

## 13. Cerrar todo al terminar

1. **Traer los datos a la laptop** (registros, fotos, tiradas):
   ```bash
   ./desplegar.sh --traer
   ```
2. **Parar la cámara del robot**:
   ```bash
   ./camara.sh parar robot
   ```
3. **Colgar y apagar el cuerpo** (T1, arnes):
   1. `[c]` colgar.
   2. Subir el polipasto hasta que los pies queden en el aire (< 15 %).
   3. **Retirar la mesa** (al bajar, las manos llegan a la altura del tablero).
   4. `[q]` salida segura y escribir `SI`: los brazos bajan a la pose de soltar y amortigua.
4. Apagar el robot como siempre.
5. En la laptop: `ls datos/` para ver que llegaron las carpetas del día.
