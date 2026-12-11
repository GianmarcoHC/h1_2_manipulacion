# Nivel 2 paso a paso: un objeto a la vez

Orden de objetos: **cubo → prisma → cilindro → esfera**. Con cada objeto se sube de etapa solo si la anterior sale bien
(2–3 veces seguidas). Si una etapa falla, se repite o se ajusta su agarre antes de pasar a la siguiente.

| Etapa | Qué hace | Mueve | Comando |
|---|---|---|---|
| 0. Foto | La cámara mira el objeto en la mesa: ¿lo reconoce? ¿medidas y color bien? | nada | `foto_objetos.py` |
| 1. Mano | Tú pones el objeto entre los dedos; la mano cierra; ¿"AGARRADO"? ¿resbala al tirar? | solo la mano | `probar_agarre.py` |
| 2. Cerrar en la mesa | El brazo baja sobre el objeto, cierra, comprueba y abre (NO levanta) | brazo y mano | `nivel2.py --probar-agarre O --etapa cerrar` |
| 3. Sujetar | Además lo levanta 12 cm, lo sostiene, lo devuelve a su sitio y abre | brazo y mano | `nivel2.py --probar-agarre O --etapa sujetar --sostener 5` |
| 4. Bandeja | El ciclo entero del nivel 2 con ese objeto: hasta SU bandeja | brazo y mano | `nivel2.py --probar-agarre O --etapa bandeja` |
| 5. Foto en la bandeja | ¿Quedó dentro? ¿se distingue dentro de la bandeja? | nada | `foto_objetos.py --bandejas` |

Antes de las etapas 2–4: robot de pie, brazos en la pose de espera y prestados (`arnes.py`: `[v]` y `[p]`), cámara en
marcha (`./camara.sh`), bandejas en sus marcas y **el objeto solo en la mesa**, del lado de su mano (cubo y prisma a la
izquierda; cilindro y esfera a la derecha, salvo que cambie la asignación). Todas piden escribir `MOVER`. Después de
cada prueba, `arnes.py` recupera los brazos: **`[p]` otra vez** antes de la siguiente.

## Comandos (desde la laptop, en `~/unitree_scripts/reto_manipulacion`)

```bash
# 0. Foto del objeto en la mesa (y en cualquier momento, para la percepcion)
./ejecutar.sh herramientas/foto_objetos.py --nombre cubo_mesa

# 1. Solo la mano (no hace falta el robot de pie). Primero, una vez por mano, el cierre en vacio:
./ejecutar.sh herramientas/probar_agarre.py --robot --vacio --mano izquierda --objeto cubo
./ejecutar.sh herramientas/probar_agarre.py --robot --mano izquierda --objeto cubo

# 2-4. Con el brazo (el mismo objeto, subiendo de etapa)
./ejecutar.sh herramientas/nivel2.py --robot --solo-plan                              # ¿lo ve y tiene plan?
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cubo --etapa cerrar
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cubo --etapa sujetar --sostener 5
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre cubo --etapa bandeja

# 5. Foto con el objeto ya en su bandeja
./ejecutar.sh herramientas/foto_objetos.py --nombre cubo_en_bandeja --bandejas

# Al terminar cada objeto (o cuando quieras que lo analice)
./desplegar.sh --traer
```

Cambiar el agarre solo para una prueba (sin tocar la tabla): `--agarre dz=0.01,dh=0.02,alfa=40,fuerza=200,pulgar=400`.
Otra mano: `--mano derecha`. Mirar los resultados: `datos/nivel2_<fecha>/resumen.json` (`prueba_agarre`) y las
fotos en `datos/fotos_<fecha>_<nombre>/` (`anotada.png`, `bandeja_<X>.png`, `objetos.json`).

## Qué mirar en cada etapa
- **0. Foto:** que salga el nombre correcto con confianza > 0.5, y alto/ancho/largo cerca de la tabla (± 1 cm). Si sale
  `?` o el nombre equivocado, pasarme la carpeta: con los fotogramas guardados ajusto la percepción en la laptop.
- **1. Mano:** "AGARRADO" y que no resbale al tirar suavemente. Si resbala: `--fuerza` más alta.
- **2. Cerrar:** que la mano baje centrada sobre el objeto (sin empujarlo) y que diga `al cerrar AGARRADO`.
- **3. Sujetar:** `arriba, N s despues, LO SUJETA`, sin que el objeto se ladee en la mano.
- **4. Bandeja:** `dejado en la bandeja`, el objeto quieto y de pie dentro.

## Probado en el gemelo (11 dic)
- Etapas `cerrar` y `sujetar` con el cubo: bien (AGARRADO; arriba LO SUJETA). Etapa `bandeja`: paró por "fuerza alta al
  levantar" (el pulgar izquierdo del gemelo carga ~950–1060 gf con el cubo; en el robot real la prueba de la mano dio
  ~370 gf: allí no debería pasar; si pasa, bajar la fuerza de los dedos del cubo con `--agarre fuerza=170`).
- `foto_objetos.py` (cámara virtual): los 4 objetos reconocidos con medidas a ± 0.2 cm y confianza 0.64–0.88. OJO: en
  la pose de espera los antebrazos tapan parte de las bandejas; para la foto en la bandeja puede salir "?" el brazo.

## Sin mesa: el agarre EN EL AIRE (11 dic)
Con el robot de pie y los brazos prestados, pero sin mesa ni cámara: la mano baja con la pose REAL de agarre (palma
abajo, dedos 30° como en la mesa) hasta donde estaría el objeto (objeto virtual en `--punto`, por defecto 0.40, ±0.12;
mesa virtual a z −0.079 del torso, la del nivel 1). El programa pide Enter en cada paso:
1. pones el objeto entre los dedos, apoyado en tu mano como si fuera el tablero → cierra y dice AGARRADO o no;
2. (si agarró) retiras tu mano → lo levanta 12 cm y lo sostiene `--sostener` s → LO SUJETA o no; lo baja;
3. pones tu mano debajo → abre; sube y vuelve a la pose de espera.

```bash
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre esfera --mano izquierda --en-el-aire --solo-plan   # sin mover
./ejecutar.sh herramientas/nivel2.py --robot --probar-agarre esfera --mano izquierda --en-el-aire --sostener 5 --agarre fuerza=200,pulgar=450
```
Gemelo (11 dic): recorrido entero sin cortes (sin objeto: "no agarrado", como debe).
