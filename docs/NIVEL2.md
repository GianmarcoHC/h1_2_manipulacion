# Nivel 2 — Coger y colocar

Estado (9 dic 2026): **funciona en el gemelo**. Con dos manos (la derecha con el pulgar averiado): 12/16 objetos
colocados y una escena con los 4 (nivel 2 completo). Solo con la izquierda, cubo y esfera 8/8. Antes: **funciona en el gemelo con la mano izquierda (bandejas A y B)**: cubo y esfera 7/8
colocados en una tanda; en la de confirmación con escenas nuevas, cubo, esfera y prisma 3/4 cada uno y el
cilindro 0/4 (se escurre al levantarlo). 0 pasos. En el robot no se ha probado
(requiere los Hitos 2 y 3 y los objetos reales). La mano derecha (pulgar averiado, queda abierto) no se usa.

## Qué pide el reto (PDF §4)
Los cuatro objetos, uno a uno, cada uno colocado (por el instructor) en el lado de su bandeja. El robot reconoce cuál
es y lo lleva **con la mano de ese lado**. Se evalúa: un agarre por objeto con un solo programa (se admite una tabla
de parámetros por objeto), comprobación del agarre antes de levantar y suelta sin tumbar: el objeto queda quieto
dentro de su bandeja. Bandejas A, B a la izquierda; C, D a la derecha.

**Con solo la mano izquierda** (la derecha falla en el robot): la izquierda no llega a C ni D (mapa del 8 dic), así
que solo se pueden hacer los objetos de A y B. El nivel 2 completo necesita las dos manos. El programa ya lo
contempla: los objetos de una bandeja cuya mano no está en `red.manos.conectadas` se anotan como "sin mano".

## Piezas
| Bloque (§5) | Archivo | Qué hace |
|---|---|---|
| Percepción | `reto/objetos.py` | Plano de la mesa + lo que sobresale; grupos por conexión y por tono; centro de la cara de arriba, giro, alto, ancho, largo; identidad por tono y tamaño (reparto uno a uno) con confianza. Quita bordes de bandejas y manos (modelo) |
| Planificación | `reto/agarre.py` | Orientación del agarre (palma abajo, dedos `alfa` abajo, pinza a lo largo de `psi`), aproximación, descenso en recta, levantar, transporte, descenso a la bandeja, retirada; IK en todos los puntos; holguras con `reto/choques.py` |
| Programa y máquina de estados | `herramientas/nivel2.py` | MIRAR → PLANIFICAR → PREFORMA → APROXIMAR → BAJAR → CERRAR → COMPROBAR → LEVANTAR → COMPROBAR_ARRIBA → TRANSPORTAR → BAJAR_SUELTA → ABRIR → RETIRAR → ESPERA → … → FIN; SALIDA_SEGURA ante cualquier error |
| Tabla por objeto | `config/reto.yaml`, `nivel2.objetos` | Color, medidas, bandeja, agarre (alfa, psi, dz, dh, preforma, cerrar, abrir, FORCE_SET) |
| Banco de agarre | `sim/banco_agarre.py` | El modelo del gemelo con la pelvis soldada: probar agarres en ~2 s |
| Gemelo | `sim/mundo.py`, `sim/gemelo/gemelo.py` | `--escena objetos --semilla N`: objetos al azar en el lado de su bandeja y dentro del alcance; verdad de objetos y bandejas para el árbitro |
| Pruebas | `tests/test_nivel2.py` | Identidad, orientaciones del agarre, plan y alcance contra el modelo |

## Resultados en el gemelo
- **Percepción:** 20 escenas al azar, cámara con las imperfecciones del robot: **80/80 reconocidos**, error de
  posición 0.13 cm medio, 0.43 cm máximo.
- **Alcance para coger (mano izquierda, palma abajo, d = 0.17):** hasta x = 0.52–0.53 m del torso: 73 % de la mitad
  izquierda de la zona de recogida. La franja del fondo (x 0.55–0.62) no se alcanza. La izquierda no llega a C ni D.
- **Integración (gemelo completo, semilla 3):** reconoce los 4 objetos, planifica los de A y B, descarta C y D por "sin
  mano"; cubo: agarre comprobado (pulgar + 2 dedos), levantado y comprobado arriba, transportado y soltado; al retirar
  la mano un dedo se enganchó (1328 gf) y **el supervisor hizo la salida segura** (correcto). El cubo no quedó colocado.
- **Agarre:** la pinza desde arriba (dedos por el lado de allá, pulgar por el de acá) **sujeta** los objetos (búsqueda
  en el banco: cubo, esfera, cilindro y prisma suben 9–14 cm), pero es un EJE: el objeto gira en la mano al
  transportarlo (20–50° en todas las variantes) y al soltarlo se tumba. Probado bajar más para asentarlo: no lo endereza.

## Fallos encontrados y arreglados por el camino
- Banco: reescribir la pelvis en cada paso falseaba la gravedad de los brazos (3–4 cm de error en la mano) → pelvis soldada.
- Gemelo, manos: el límite de fuerza bloqueaba el dedo para siempre y dejaba de apretar (los objetos se soltaban al
  levantar) → servo como la Inspire: se para mientras pasa FORCE_SET, sigue si baja, cede si pasa 1.25×.
- Percepción: dos objetos pegados salían como uno → grupos también por tono. Bordes de bandeja y manos → excluidos.
- Planificador: el cubo girado se cogía por las aristas → pinza perpendicular a las caras; mano derecha = espejo de psi.

## Causa raíz y solución (8 dic, noche)
1. **Simulador**: contactos con cono piramidal e impratio 1: la pinza no se sostenía (el objeto giraba 22–90°).
   → `gemelo.yaml contacto_mano`: cono elíptico, impratio 10, noslip 5, condim 4 (mano y objetos).
2. **Fuerza**: los dedos empujan el objeto contra el pulgar y el pulgar suma: FORCE_SET **por dedo** (dedos 100–150,
   pulgar 200–300).
3. **Posición de la mano**: 2 cm más alta y 2 cm más adelante: la base del pulgar ya no se encaja contra el objeto ni
   su punta choca con la mesa.
4. **Suelta** (PDF §6.4.5): bajar a la bandeja vigilando la mano y **parar al apoyar** (+250 gf); **subir 3 cm**;
   **abrir del todo**; subir en recta. Abrir dentro de la bandeja hacía que los dedos barrieran el fondo
   (1100–1600 gf → corte del supervisor); aflojar y subir arrastraba el objeto.

| Tanda (gemelo completo, mano izquierda) | Colocados | Cortes del supervisor |
|---|---|---|
| Antes de las causas raíz | 0 | — |
| Agarres nuevos | 7/16 | 7/8 |
| + parar al apoyar | 7/16 | 7/8 |
| + aflojar en dos tiempos | 4/16 | 3/8 |
| + subir 1.5 cm y abrir | 11/16 | 4/8 |
| + subir 3 cm y abrir (cubo, esfera) | 7/8 | 0/4 |
| Confirmación, escenas nuevas (subir 3 cm los bajos, 1.5 los altos) | 9/16: cubo 3/4, esfera 3/4, prisma 3/4, cilindro 0/4 | 2/8 |
| **+ agarre respecto de la mesa medida, latido al mirar, mano derecha** (escenas 31–34) | izquierda A/B: cubo 4/4, esfera 4/4, cilindro 3/4, prisma 1/4; **dos manos: 12/16, una escena con los 4** | 3/12 |

## Siguiente paso
1. **Agarre lateral** (palma de lado, el objeto entre la palma y los dedos, pulgar por encima): sujeta sin dejar girar.
   Buscarlo en el banco con el mismo criterio (inclinación < 15° tras moverlo).
2. En el robot, con los objetos reales: medir la tabla (color con `nivel2.py --solo-plan`, medidas con regla, masa y
   FORCE_SET con la báscula), y comprobar el agarre en el aire con la mano (PDF §8, simulacro).
3. Comprobar la colocación con la cámara al final (hoy la da la verdad del gemelo).

## Cómo ejecutarlo
Ver `docs/Nivel2.pdf` (gemelo y robot).

## Asignación de bandejas (9 dic)
Un solo sitio: `nivel2.bandejas` en la config (o `nivel2.py --bandejas cubo=A,...` para una tirada). Las 24
asignaciones en el banco (3 escenas cada una) y las 4 mejores en el gemelo completo (dos manos, 3 escenas):
| Asignación | Gemelo | Cortes |
|---|---|---|
| **cubo A, prisma B, cilindro C, esfera D (elegida)** | **9/12** | 0 |
| cubo A, prisma B, esfera C, cilindro D | 9/12 | 0 |
| cubo B, prisma A, cilindro C, esfera D | 7/12 | 0 |
| cubo D, esfera C, cilindro A, prisma B (la mejor del banco) | 6/12 | 1 |
Regla: lo alto y estrecho, a la mano con pulgar (izquierda); lo redondo, a la derecha (pulgar averiado).
