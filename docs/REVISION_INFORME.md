# Revisión del informe frente al enunciado (R40-RT-H1_2-0002 v1.0)

Revisado el 11 dic 2026 sobre `informe/main.pdf` (commit d1f61d8). Alcance del informe: definitivo hasta el nivel 1.
Leyenda: ✅ cumple · ⚠️ cumple a medias / falta un dato · ❌ falta.

## Estructura que pide el enunciado
| Requisito (sección del PDF) | Estado | Dónde / qué falta |
|---|---|---|
| Respuestas con dato y método a las 24 preguntas de §6 | ✅ (24/24 con recuadro) | Huecos de datos abajo |
| Arquitectura de §5, interfaces por escrito, configuración separada | ✅ | §4 del informe, `docs/INTERFACES.md` |
| Resultados por nivel | ✅ nivel 1 · ⚠️ nivel 2 preliminar | §7 |
| Métricas de §9 desde los registros | ⚠️ | §8: ver "Métricas" |
| Seguridad §10 y desviaciones declaradas | ⚠️ | §9: falta la prueba de la autorización de `rt/lowcmd` |
| Reproducibilidad: informe + calibración + registros | ✅ | Apéndice A, `datos/informe/` |

## Preguntas de §6 con datos pendientes (por puntos en juego)
| Pregunta | Criterio §9 (puntos) | Qué falta | Cómo conseguirlo |
|---|---|---|---|
| 6.3.1 curva de pasos y giro frente a la duración (5, 10, 20, 30 s) | Brazo y cuerpo (15): "curva de pasos medida" | No se midió. El informe explica que con `rt/lowcmd` no hay política que dé pasos, pero el criterio pide la curva | En el robot: `herramientas/curva_pasos.py` con 8, 10, 20 y 30 s (5 s está bajo el mínimo de seguridad), midiendo giro, inclinación y movimiento de las piernas. Aunque salga ~0, es la curva medida |
| 6.1.3 calibración cámara–torso con error residual, fichero con fecha | Espacio y calibración (15) | En el robot se usó la pose provisional + corrección; el método con ArUco está solo en el gemelo | `calibrar_camara.py` en el robot (15–30 poses por mano): da fichero con fecha y residuo |
| 6.4.2 FORCE_SET frente a fuerza real con báscula | Mano y contacto (10) | Pendiente | `herramientas/fuerza_mano.py` con la báscula, 3–4 valores de FORCE_SET |
| 6.2.3 centro y orientación: centroide frente a rectángulo, **contra la regla** | Percepción (15) | Explicado, sin cifra contra la regla en el robot | Poner los objetos en sitios medidos con regla y comparar con lo detectado (`ver_camara.py --objetos`) |
| 6.2.5 "¿a qué distancia se pierde el objeto?" | Percepción | La respuesta no da la distancia | Medible en el gemelo o en el robot bajando la mano sobre un objeto |
| 6.4.1 agarre por objeto y margen de error que tolera cada preforma | Mano y contacto | Margen en cm no medido; cilindro sin resolver | Banco: desplazar el objeto ±1, ±2 cm |

## Métricas de §9
| Métrica | Estado |
|---|---|
| Error del nivel 1 con regla, **medio y máximo en cm** | ⚠️ solo "< 1 cm" en las cuatro: la regla no resolvió el milímetro. En la próxima tirada, medir en mm con una regla milimetrada o una foto cenital con escala |
| Error de la percepción contra la regla | ⚠️ solo en el gemelo (0.13 cm medio / 0.43 máx.) |
| Pasos contados con **las huellas** | ⚠️ se midió con las juntas de las piernas; el enunciado pide huellas marcadas con cinta: marcar los pies y anotarlo |
| Yaw máximo de la IMU | ✅ (5.1°, por deriva; explicado) |
| Fuerza máxima por dedo, contactos no previstos, intervenciones | ✅ |

## Hitos (§8)
| Hito | Estado |
|---|---|
| Hito 1: mapa de alcance, d justificada, mesa fijada | ✅ |
| Hito 2: calibración con residuo, curva de pasos, tabla por objeto (peso, medidas, agarre, fuerza) | ⚠️ falta calibración en el robot, curva y báscula; la tabla por objeto está (§2 y §6.4) |
| Percepción sin robot: imágenes de los 4 objetos, error contra la regla, trayectorias sin colisión | ⚠️ falta el error contra la regla |
| Hito 3: registro **en el robot** del supervisor abortando al tapar la cámara y al simular un giro | ⚠️ solo en el gemelo (7/7). En el robot: `nivel1.py --simular-giro` y tapar con un cartón; guardar el registro |

## Seguridad (§10)
- Desviaciones declaradas (`rt/lowcmd` en modo Debug, sin FSM 201, orden "subir y luego abrir" en la salida
  segura): ✅ están en la tabla de §9. ⚠️ Conviene poner **quién autorizó y cuándo** (el informe del compañero
  pone "autorización del instructor, 15 de octubre"); si hay un correo o mensaje, citarlo.

## Lo más rentable para la próxima sesión en el robot (orden sugerido)
1. Hito 3 en el robot (tapar la cámara, simular giro): 10 min, sin objetos.
2. Curva de pasos (8/10/20/30 s): 15 min.
3. Báscula con `fuerza_mano.py`: 15 min, sin mover el brazo.
4. Calibración con los ArUco de las manos: 20 min.
5. Repetir el nivel 1 con regla milimetrada y huellas marcadas, para tener error medio y máximo en mm.
