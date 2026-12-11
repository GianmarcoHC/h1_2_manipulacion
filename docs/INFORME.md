# Informe del reto de manipulación H1-2 (R40-RT-H1_2-0002) — BORRADOR

Equipo: Pastor, Humpiri. Fecha de las tiradas en el robot: _(por completar)_.
Estado del borrador (9 dic 2026): estructura y datos de SIMULACIÓN; los huecos **[ROBOT]** se llenan con las medidas
del robot. Cada dato dice de dónde sale (fichero de registro o herramienta) para que otro equipo pueda repetirlo
(criterio "Informe y registros", PDF §9).

## 0. Resumen
- Niveles intentados: 1 y 2 (y 3 en simulación). Resultado en el robot: **[ROBOT]**.
- Decisiones que se apartan del PDF y su justificación (ver §2): cuerpo por rt/lowcmd en el arnés (autorizado por el
  instructor); salida segura "subir y luego abrir"; mano derecha con el pulgar averiado (agarre propio).

## 1. Arquitectura (PDF §5)
Bloques e interfaces: `docs/INTERFACES.md`. Configuración separada: `config/reto.yaml`. Pruebas automáticas: `tests/`
(59). Un bloque extra, **Cuerpo** (`herramientas/arnes.py`, `reto/cuerpo.py`), único que publica en rt/lowcmd.

## 2. Desviaciones y seguridad (PDF §10)
Tabla completa en `docs/CUMPLIMIENTO.md`. Puntos a declarar:
1. rt/lowcmd + modo Debug en lugar de FSM 201 + rt/arm_sdk: con FSM 201 el robot daba pasos al mover los brazos (11
   intentos del equipo anterior). Autorizado por el instructor **[adjuntar la autorización]**.
2. Salida segura: congelar → **subir 10 cm → abrir** → espera → devolver (el PDF: abrir y luego subir). Abrir a 1 cm
   de la mesa hacía que los dedos golpearan el tablero (gemelo: 1152 gf).
3. Corte a 1200 gf medidos; el programa reacciona antes (950 gf: suelta y reintenta) para no perder la tirada.
4. Mano derecha con el pulgar averiado (queda abierto): agarre propio (§6.4.1).

## 3. Espacio de trabajo y calibración (PDF §6.1)
- **6.1.1 Alcance:** `herramientas/mapa_alcance.py` (tocar) y mapa de COGER (9 dic): con d = 0.17 la mano llega a coger
  hasta x ≈ 0.52 m del torso; cada mano coge en la mitad contraria hasta |y| ≈ 0.05–0.14 m cerca del robot; la izquierda
  no llega a C ni D (y la derecha a A ni B). **[ROBOT: repetir con la pelvis y la cámara medidas]**
- **d elegida:** 0.17 m (mínimo por el muslo; máximo alcance). Mesa medida: 50×80×86 cm, labio 2 cm.
- **6.1.2 Cámara:** ve el tablero desde x ≈ 0.35 m; profundidad válida 96 %, ruido 2.6–3.1 mm (robot, 8 dic,
  `datos/quieto_20261208_112913`).
- **6.1.3 Calibración cámara-torso:** `herramientas/calibrar_camara.py`, 30 poses con la mano izquierda; gemelo:
  residuo 0.25 px, 0.9 mm y 0.05° de la cámara verdadera. **[ROBOT: fichero con fecha y residuo]**
- **6.1.4 Consignas vs juntas medidas:** gemelo 4.8 mm / 0.84°. **[ROBOT]**
- **6.1.5 Movimiento de la cámara quieto:** 0.05–0.09 mm; deriva del yaw de la IMU 0.32–0.73 °/min (robot, 8 dic).

## 4. Percepción (PDF §6.2)
- Dianas (nivel 1): `reto/dianas.py`. Objetos (nivel 2): `reto/objetos.py`: plano de la mesa (RANSAC) + lo que
  sobresale; grupos por conexión y por color; centro de la cara de arriba; identidad por color y tamaño.
- Gemelo, 20 escenas al azar: 80/80 objetos reconocidos, error 0.13 cm medio, 0.43 máx (contra la verdad).
- **[ROBOT] Error contra la regla / cámara externa** (por objeto y por diana; cómo se midió).
- 6.2.4: la mano y el brazo se quitan con el modelo del robot (`objetos.excluir_manos`); las bandejas, por su sitio.
- 6.2.5 Oclusión: se mide antes de bajar y se confía en la calibración. 6.2.6: se mira otra vez antes de cada agarre.

## 5. Brazo, cuerpo y trayectorias (PDF §6.3)
- **6.3.1 Curva de pasos y giro frente a la duración:** `herramientas/curva_pasos.py`. **[ROBOT]**
- Trayectorias: mínima sacudida, ≥ 8 s, ≤ 0.5 rad/s; descensos en recta por IK; nada bajo la altura de seguridad
  salvo los descensos finales (`reto/agarre.py`, `reto/tocar.py`).
- 6.3.4 El error de 5°: con rt/lowcmd y par de sostén del modelo, el seguimiento en el gemelo es < 2°; el nivel 2
  registra el error del TCP al cerrar (`TCP medido - consigna`). **[ROBOT]**
- 6.3.6 Cintura: consigna fija 0. 6.3.7 Soltar el brazo: desde la pose de soltar, colgado y con la mesa retirada.
- **Hallazgo:** el torso de pie va inclinado (~5.7° en el gemelo): el agarre se orienta respecto de la normal de la mesa
  medida, no del torso.

## 6. Mano, contacto y suelta (PDF §6.4)
- **6.4.1 Agarre por objeto:** tabla `nivel2.objetos` (`agarre` izquierda, `agarre_derecha`). Izquierda: pinza desde
  arriba (dedos 30–40° abajo, FORCE_SET por dedo). Derecha (pulgar averiado): pinza lateral contra el pulgar fijo.
  Búsquedas y robustez en `sim/banco_agarre.py` (5 sitios, giros al azar). **[ROBOT: con los objetos reales]**
- **6.4.2 FORCE_SET frente a la fuerza real:** `herramientas/fuerza_mano.py` con la báscula. **[ROBOT]**
- 6.4.3 Agarre comprobado: dedo parado lejos de cerrado con fuerza (pulgar + ≥ 2 dedos; derecha: ≥ 1 dedo).
- 6.4.4 Contacto con la mesa (nivel 1): táctil, fuerza o seguimiento: `herramientas/analizar_contacto.py`. **[ROBOT]**
- 6.4.5 Soltar: bajar hasta notar el apoyo con la mano (+250 gf), subir 1.5–3 cm, abrir, subir.
- 6.4.6 Entrega: relevo por la mesa (nivel 3), no de mano a mano.

## 7. Resultados por nivel (PDF §9)
| Nivel | Gemelo | Robot |
|---|---|---|
| 1 | izquierda 58/58 dianas, error máx 1.5 cm, 0 pasos | **[ROBOT]** `metricas.py --regla ...` |
| 2 | dos manos: 12/16 y escenas con los 4 colocados | **[ROBOT]** |
| 3 | en desarrollo | — |
Métricas por tirada (§9): error de posición (medio y máximo), objetos reconocidos / intentados / cogidos a la primera /
colocados, tiempo por objeto, pasos (huellas) y giro máximo (IMU), fuerza máxima por dedo, contactos no previstos,
intervenciones. **Asignación de bandejas usada y por qué** (§ nivel 2). **Vídeos y fotos** de cada tirada.

## 8. Registros entregados
`datos/arnes_*`, `datos/nivel1_*`, `datos/nivel2_*` (registro.csv, eventos, supervisor.csv, imágenes, resumen.json),
`datos/calibracion.json`, `config/reto.yaml` de la tirada. Bitácora completa: `docs/BITACORA.md`.
