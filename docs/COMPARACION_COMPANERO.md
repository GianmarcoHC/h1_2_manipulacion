# Comparación con el repositorio del compañero (h1_2_utec, retos_capacitacion/manipulacion)

Leído el 9 dic 2026 (último commit del 2 dic; sesiones en el robot del 16 oct al 19 nov). Fuentes: su `README.md`,
`docs/PLAN.md` y sobre todo `docs/RESULTADOS.md` (95 entradas, ~2800 líneas).

## Resumen

| | Compañero | Nosotros |
|---|---|---|
| Robot real | **Mucho**: ~5 semanas de sesiones, decenas de tiradas | Solo lecturas, la tara y [t] (8 dic) |
| Nivel 1 en el robot | **Hecho** (§52: las 4 cruces, yema a ≤ 9 mm) | Pendiente (jueves) |
| Nivel 2 en el robot | **Hecho** (§88–89: los 4 colocados, varias tiradas) | Pendiente |
| Nivel 3 / 4 | Solo planificados (PLAN §259) | Nivel 3 hecho en el gemelo (relevo, re-percepción, vecinos); nivel 4 no |
| Mano derecha | Con pulgar (antes de la avería) | Con el pulgar averiado: agarre propio (pinza lateral contra el pulgar fijo) |
| Simulación del agarre | Descartada por poco fiable (§71: "más de un día y dudosa") | Física de contacto corregida (cono elíptico, servo de fuerza): banco + gemelo con agarres reales |
| Pruebas automáticas | ~140 | 59 |
| Cámara externa | Sí (BRIO, sincronizada, fotos por evento, vídeo por agarre) | No (vosotros: con una cámara externa) |
| Arquitectura | Igual idea: cuerpo por rt/lowcmd en el arnés, servicio de brazos, supervisor, gemelo MuJoCo | Igual |

**Conclusión:** él tiene lo que a nosotros nos falta: **experiencia medida con el robot real**. Nosotros tenemos más
nivel 3, la mano derecha averiada resuelta en simulación, el estudio del rozamiento y una simulación del agarre que sí
reproduce los fallos. No es "mejor o peor": son complementarios. **Sus lecciones del robot hay que aplicarlas antes del
jueves** (abajo, las ya aplicadas).

## Lo que él midió en el robot y nosotros no sabíamos (y qué hicimos)

| Hallazgo (sección) | Riesgo para nosotros | Hecho (9 dic) |
|---|---|---|
| **El táctil NO responde por Modbus TCP** (§35–36) | El nivel 1 contaba con él | `usar_tactil: false` |
| **Al tocar con el índice estirado, la fuerza BAJA** (−6 a −121 gf; §43) | Esperábamos que subiera 80 gf: nunca se habría notado el contacto y el dedo habría empujado 2 cm | Contacto con \|Δf\| > 10 gf en 3 lecturas + límite por la yema MEDIDA 1 cm bajo la mesa |
| **Lecturas sueltas corruptas** (3187, 1873 gf; §34) | Salidas seguras falsas por el corte de 1200 | El corte pide 3 lecturas seguidas (`persistencia_corte`) |
| **El sobreimpulso crece con la velocidad** (índice: 54 gf a 25, ~3000 a 750; §34) | Cerrábamos a 1000: corte seguro | `velocidad_cerrar: 150`; se espera a que los dedos se paren (≤ 10 s) |
| **Cierran a ~150 cuentas/s a velocidad 100** (~6 s; §35) | Esperábamos 2 s | Idem |
| **FORCE_SET se compara con la fuerza en bruto**; con la mano abierta un dedo ya marca hasta 210 gf: el anular derecho no se movió con 300 (§35) | Nuestras fuerzas de 100–150 gf podrían no mover los dedos | FORCE_SET = el del objeto + la base medida con la mano abierta (≤ 800) |
| **En vacío el índice choca con la punta del pulgar** y se para a ~450–500 con ~200 gf (§35–37) | "AGARRADO" sin objeto | `probar_agarre.py --vacio` calibra el cierre en vacío; `nivel2` lo usa |
| El objeto se escapa en el transporte sin aviso (§57, §85) | Llevar una mano vacía y darla por colocada | Escape: todos los dedos que cierran bajo el 25 % de su FORCE_SET → se abre y se reintenta |
| **El brazo va 8–19 mm por ENCIMA de su consigna** (error estático + rozamiento a saltos; §40, §43, §50) | Agarres y toques ~1 cm altos | PENDIENTE: medirlo el jueves (`nivel2` ya registra "TCP medido − consigna"); él lo resolvió con una bajada guiada que integra el error |
| **La D435i pone la mesa ~10 mm BAJA** (§43–45) | Alturas de toque y de agarre | `correccion_altura_mesa_m` en la config (0 por ahora); falta una herramienta de "tocar la mesa" para medirla |
| El brazo se corre al cerrar la mano (rozamiento; §87) | Agarres descentrados | Pendiente (él: sostener la consigna mientras cierra) |
| El reapriete periódico hace "trepar" los objetos (§84) | — | Nosotros no reapretamos |
| La profundidad no ve tapas saturadas en el IR (prisma naranja; §74–76) y a veces se congela (§68) | Objetos "invisibles" | Pendiente: ver el color real de los objetos; vigilar que la profundidad cambie |
| Cuerda del arnés tirando del torso: inclinación al volver a reposo (§65) | — | Nuestro arnes.py tiene estabilizador; vigilar la integral |
| Los ArUco de la mesa no se ven desde una cámara externa; puso ArUco 6/7 propios (§62–63) | Para medir con la cámara externa | Útil para vuestra cámara externa |

## Sus objetos reales (impresos, medidos y pesados)
| Objeto | Medidas | Masa | Su bandeja y mano | Agarre que le funcionó |
|---|---|---|---|---|
| Cubo blanco | 6 cm | ? | D, derecha | Tres dedos desde arriba, pinza ~1 cm sobre el centro de masas |
| Esfera gris | 6 cm (base aplanada) / 7 cm | 41 g / ~66 g | C, derecha | Tres o cuatro dedos, bajo el ecuador, pulgar más lento |
| Cilindro azul | Ø5 × 8 cm | 33 g | B, izquierda | Dos dedos (índice y pulgar) de pie |
| Prisma naranja | 4 × 4 × 10 cm (tumbado) | 48 g | A, izquierda | Tres dedos tumbado (o dos de pie) |

**Diferencias con nuestro gemelo:** nuestro cilindro es Ø6 × 10 (120 g) y el prisma 5 × 8 × 12 de pie (100 g); las
masas reales son la mitad o menos (bueno para el rozamiento del PLA). **Si vuestros objetos son estos, hay que poner
sus medidas y masas en el gemelo y repetir la búsqueda de agarres** (sobre todo los de la mano derecha sin pulgar).

## Lo que nosotros tenemos y él no
- Nivel 3 en el gemelo (`nivel2.py --nivel3`): re-percepción en cada vuelta, relevo por la mesa, vecinos como
  obstáculos, el "instructor" que mueve un objeto.
- La mano derecha con el pulgar averiado (búsqueda de 1024 orientaciones; pinza lateral contra el pulgar fijo).
- Una simulación del agarre que reproduce los fallos que él vio en el robot (el objeto gira en la pinza, el pulgar
  encajado, los dedos que barren la bandeja al abrir) y el estudio del rozamiento del PLA.
- Asignación de bandejas probada de forma sistemática (24 asignaciones en el banco, las mejores en el gemelo).
- Supervisor con giro por la cámara (ArUco), deriva de la IMU medida, salida segura "subir y luego abrir".
