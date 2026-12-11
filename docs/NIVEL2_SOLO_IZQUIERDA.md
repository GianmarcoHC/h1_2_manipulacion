# Nivel 2 con SOLO la mano izquierda (dos rondas)

Decidido el 11 dic: la mano derecha queda fuera (pulgar averiado). La izquierda solo llega a las dos bandejas de su
lado (A cerca del robot, B al fondo), así que el nivel 2 se hace en **dos rondas**:

| Ronda | Bandeja A (cerca) | Bandeja B (fondo) |
|---|---|---|
| 1 | **blanca**: cubo | **roja**: esfera |
| 2 | **naranja**: prisma (de pie) | **azul**: cilindro |

Entre las dos rondas el programa se para y dice: *CAMBIA LAS BANDEJAS*. Entonces tú quitas las dos bandejas (con sus
objetos dentro), pones la naranja en A y la azul en B, en las mismas marcas, retiras las manos y pulsas **Enter**. Los
otros dos objetos no se tocan. (Config: `nivel2.solo_izquierda`; para volver a cuatro bandejas: `activo: false`.)

## Dónde poner los objetos (alcance de la mano izquierda)
Mapa de plan completo (`herramientas/mapa_plan.py`: coger con su agarre y llevar a su bandeja): la izquierda llega en
**x 0.34–0.52 m del torso** e **y de −0.12 (12 cm a la derecha de la línea media) a +0.26 (izquierda)**.

Alcance medido en el gemelo (cm desde el borde de la mesa que da al robot; derecha/izquierda desde la línea media):

| Desde el borde | Hasta la derecha | Hasta la izquierda |
|---|---|---|
| 10–24 cm | 12–14 cm | ≥ 26 cm |
| 26 cm | 8 cm | ≥ 26 cm |
| 28 cm | 4 cm | ≥ 26 cm |
| 30 cm | 0 (la línea media) | ≥ 26 cm |
| 32–34 cm | no llega a la línea media (6–14 cm a la izquierda) | ≥ 26 cm |
| ≥ 36 cm | — | — |

- Los 4 objetos en la **mitad izquierda de la mesa** (la del lado de las bandejas blanca/roja), pudiendo pasar hasta
  ~8 cm a la derecha de la línea media.
- De **14 a 25 cm del borde de la mesa que da al robot** (la cámara no ve lo que está a menos de ~12 cm del borde; más de
  ~27 cm, el brazo no llega).
- **Al menos 12 cm entre los centros de los objetos** (la mano abierta necesita sitio para bajar; con 10 cm, en el gemelo, "la mano pasa a -1 cm de otro objeto" y sin plan).
- **No debajo del antebrazo izquierdo**: con los brazos en la pose de espera, el antebrazo tapa a la cámara la esquina
  cercana del lado izquierdo (menos de ~18 cm del borde de la mesa y a más de ~17 cm a la izquierda de la línea media).
  En una tirada del gemelo (12 dic), un cilindro puesto ahí (x 0.40, y +0.21) no se vio.
- El **prisma DE PIE**.
- Para comprobarlo: `./ejecutar.sh herramientas/ver_camara.py --objetos --camara provisional` → `http://192.168.0.143:5002`
  (en rojo "DEMASIADO AL FONDO" lo que no alcanza) y `nivel2.py --robot --solo-plan` (los 4 con "plan ... mano izquierda").

## Comandos (en orden)
```bash
./desplegar.sh
./camara.sh usb ; ./camara.sh
./ejecutar.sh herramientas/comprobar.py
./ejecutar.sh herramientas/arnes.py --robot            # otra terminal: [t] -> polipasto -> [n] -> [e] -> [v]  (mesa APARTADA)
# acercar la mesa, bandejas blanca (A) y roja (B), los 4 objetos
./ejecutar.sh herramientas/ver_camara.py --objetos --camara provisional     # colocar viendo la deteccion (Ctrl+C luego)
./ejecutar.sh herramientas/nivel2.py --robot --solo-plan                    # 4 planes, todos "mano izquierda"
# [p] en arnes
./ejecutar.sh herramientas/nivel2.py --robot                                # MOVER; ronda 1, CAMBIO DE BANDEJAS (Enter), ronda 2
./desplegar.sh --traer
```
Vigilar la `T` de arnes (aviso a 70 °C). Pruebas por etapas con un objeto: `docs/PRUEBAS_POR_OBJETO.md` (ahora todo
con la mano izquierda: `--probar-agarre prisma --etapa cerrar`, etc.).

## Estado de las simulaciones (12 dic)
Banco (`sim/pruebas/banco_ciclo.py`, solo la izquierda, 8 posiciones, rozamiento 0.5, la suelta como nivel2.py):

| Objeto | Agarre elegido | Banco | Qué falla |
|---|---|---|---|
| Esfera | alfa 45, dedos a 800 envolviéndola, meñique primero; se suelta a 1.5 cm del fondo | 7/8 | la esquina del fondo izquierda |
| Cubo | alfa 30, sin corrección de puntería | 6/8 | acaba ladeado contra la pared |
| Prisma de pie | alfa 30, TCP 3 cm bajo su cara de arriba | 7/8 | — |
| Cilindro | alfa 30, 250/400 gf; se suelta a 1.5 cm del fondo | 0–1/8 | se gira o se escapa en la mano |

**Gemelo, tanda final (semillas 13–18, con todo lo de hoy; dos rondas completas, imperfecciones del robot real, mesa
puesta con el robot de pie): 0 cortes de seguridad.**

| Objeto | Colocado y de pie | Dentro de su bandeja (aunque sea volcado) |
|---|---|---|
| Esfera | 6/6 | 6/6 |
| Prisma de pie | 4/6 | 6/6 |
| Cubo | 2/6 | 6/6 |
| Cilindro | 2/6 | 2/6 |

Mis notas del PDF dicen "dentro de su bandeja" (no dicen de pie): con ese criterio, 20/24. Ojo también: el PDF pide cada
objeto "con la mano de su lado"; confirmar con el instructor que valen las dos rondas con la izquierda.

Antes (semillas 1–12) el gemelo dio 0 a 3 objetos por tirada mientras se iban corrigiendo
fallos (dedos atrapados contra el fondo, objetos bajo el antebrazo, mano sin sitio entre vecinos, dedos contra las
paredes de la bandeja). Límite físico visto: la mano abierta casi no cabe en una bandeja de 12 cm; el "contacto" lo
notan a veces los dedos con la pared y el objeto cae desde ~3 cm.

**Para el robot:** pruebas por etapas (`docs/PRUEBAS_POR_OBJETO.md`) con cada objeto, empezando por esfera y prisma (los
mejores en simulación), luego cubo y por último el cilindro. Mirar sobre todo si el objeto se TUERCE en la mano y cómo
cae en la bandeja.

## Qué cambió (11-12 dic)
- Detección: 29/88 → 76/84 fotos reales bien (prisma de pie, esfera gris azulada, trozos unidos, objetos cortados).
- El brazo se compensa también en el nivel 2: quieto sobre el objeto y sobre la bandeja mide cuánto se queda atrás y
  corrige (como el nivel 1, que acertaba a < 1 cm).
- Más altura de transporte (+3.5 cm) y de suelta (+3 cm): rozaba la bandeja.
- Comprobación del agarre más estricta (el pulgar tiene que apretar > 190 gf).

## El cilindro en el robot (pendiente: en simulación es el punto débil)
En el gemelo se gira o se escapa en la mano (2/6); los compañeros sí lo llevan en el robot real (más rozamiento real).
Probarlo por etapas, solo él en la mesa, del lado izquierdo, y mirar si SE GIRA EN LA MANO:
```bash
./ejecutar.sh herramientas/probar_agarre.py --robot --mano izquierda --objeto cilindro      # en la mano: ¿lo aprieta? tirar suave
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cilindro --etapa cerrar        # baja, cierra, abre
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cilindro --etapa sujetar --sostener 5
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cilindro --etapa bandeja
```
Según lo que pase, cambiar SOLO para esa prueba con `--agarre` (sin tocar la tabla):
- se gira o resbala al levantarlo → más fuerza: `--agarre fuerza=300,pulgar=500`
- la mano roza la mesa al cerrar → agarrar más alto: `--agarre dz=0.01`
- la mano lo empuja o lo tumba al bajar → `--agarre alfa=40` (o `dh=0.01`: la mano menos adelantada)
Lo que funcione se pasa a la tabla (`config/reto.yaml`, `nivel2.objetos.cilindro.agarre`).
