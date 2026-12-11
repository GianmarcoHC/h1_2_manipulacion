# Entregables del reto (lista de control)

Sacado del PDF del reto (§5, §6, §8, §9, §10). Cada hito lo verifica el instructor antes de pasar al siguiente
(§8). Marcar con [x] al tenerlo ([~] = hecho en el gemelo, falta el robot), con la ruta del fichero o registro que lo demuestra.

## Hito 1 — Preparación y espacio de trabajo

- [x] Interfaces de los bloques por escrito (§5) → `docs/INTERFACES.md`
- [ ] Robot, manos y cámara comprobados (en el PDF: FSM 201; con `lowcmd`: el cuerpo de pie en el arnés)
- [~] Mapa de alcance sobre el tablero, con el URDF y la IK (§6.1.1): hecho con el modelo (`docs/HITO1.md`);
      falta repetirlo con la pelvis y la cámara medidas (`mapa_alcance.py --camara calibracion --altura-pelvis`)
- [~] Distancia `d` elegida y justificada (10–35 cm): recomendado **0.18** (muslo ≥ 0.17 medido por el equipo
      anterior; con 0.20 la diana del fondo queda al límite: 5 fallos de 10 en el gemelo; 0.18: 24/24). Falta fijarla
      en el robot (`medir_mesa.py`)

## Hito 2 — Calibración y caracterización

- [~] Transformación cámara-torso con su error residual: fichero con fecha (§6.1.3) — `calibrar_camara.py`;
      gemelo 1.4 mm / 0.07° (`docs/HITO2.md`); falta en el robot. Incluye consignas frente a medidas (§6.1.4)
- [ ] Vibración de la cámara, ruido de profundidad y deriva del yaw (§6.1.2, §6.1.5) — `medir_quieto.py`
- [ ] Curva de pasos y giro frente a la duración del movimiento: 8, 10, 20 y 30 s (§6.3.1; 5 s está por debajo del
      mínimo de seguridad) — `curva_pasos.py`
- [ ] Fuerza real frente a FORCE_SET con la báscula (§6.4.2) — `fuerza_mano.py`; la tabla por objeto es del nivel 2

## Percepción y planificación sin robot

- [ ] Imágenes con los cuatro objetos detectados y reconocidos
- [ ] Error de posición de la percepción contra la regla
- [ ] Trayectorias sin colisión con la mesa, comprobadas contra el modelo
- [ ] Pruebas automáticas sobre datos grabados

## Hito 3 — Simulacro

- [ ] Sistema completo en el PC del robot con la cámara en vivo; trayectorias reproducidas en MuJoCo, sin
      enviarse al robot; la mano abre y cierra en el aire
- [ ] Un movimiento real a la pose de observación y vuelta, sin objeto
- [~] Registro donde el supervisor aborta con salida segura al tapar la cámara y al simular un giro del cuerpo —
      `reto/supervisor.py`, hecho en el gemelo (`docs/HITO3.md`); en el robot: tapar con un cartón y
      `nivel1.py --simular-giro 40`

## Pruebas por niveles (acumulativos)

- [~] Nivel 1: tocar 4 dianas, yema ≤ 2 cm del centro, ≤ 300 gf, contacto detectado por el robot (8 pts) —
      gemelo: 48/48, < 1 cm, ≤ 57 gf (`docs/NIVEL1.md`); métricas: `metricas.py`; contacto: `analizar_contacto.py`
- [ ] Nivel 2: coger y colocar los 4 objetos uno a uno, cada uno en su bandeja (10 pts)
- [ ] Nivel 3: los 4 a la vez, ≥ 2 en el lado contrario, con un objeto movido 5–10 cm a mitad (12 pts)
- [ ] Nivel 4 (mérito): objeto no redondo sobre la cruz, girado 90°, ≤ 1.5 cm y ≤ 15° (5 pts)
- Primero al doble de la duración mínima medida. Cada tirada fallida se analiza con su registro antes de repetir.

## Cierre

- [ ] **Informe**: método, respuestas con datos a todas las preguntas de §6 (6.1.1 … 6.4.6), resultados por
      nivel y métricas de §9
- [ ] **Código** con la arquitectura de §5, configuración separada y pruebas automáticas
- [ ] **Fichero de calibración**
- [ ] **Registros** de cada tirada: CSV a ≥ 50 Hz, imágenes de cada agarre, resumen JSON

Métricas de §9 que deben salir de los registros: error del nivel 1 (medio y máximo), error de la percepción
contra la regla, objetos reconocidos / intentados / cogidos a la primera / colocados, tiempo por objeto, pasos y
giro máximo, fuerza máxima por dedo, contactos no previstos con la mesa, intervenciones del instructor.

## Evaluación (§9, sobre 100; aprobado con 60 y seguridad apta)

| Criterio | Puntos |
|---|---|
| Seguridad (hitos respetados, salida segura, operador con el mando) | Eliminatorio |
| Espacio de trabajo y calibración | 15 |
| Percepción | 15 |
| Brazo y cuerpo (curva de pasos, cero pasos) | 15 |
| Mano y contacto | 10 |
| Niveles superados | 35 |
| Ingeniería del software | 5 |
| Informe y registros (reproducibilidad) | 5 |

## No lo pide el PDF, pero el equipo anterior lo hizo

- Presentación en la socialización de los retos (24 diapositivas: interpretación del reto, arquitectura, plan,
  hitos 0–3, resultados, síntesis).
- Vídeos de las tiradas (nivel 2 por objeto, nivel 3, simulación).

## Qué datos faltan

`./pc.sh herramientas/datos_pendientes.py` lista lo recogido y lo que falta, con el comando de cada uno.
