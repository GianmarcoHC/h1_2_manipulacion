# Nivel 4 en el robot real — intentos del 16 dic 2026 (21:30–21:57 hora de Lima; 17 dic 10:30–10:57 en el reloj del robot)

`nivel2.py --nivel4 OBJETO`: el robot busca la cruz central del tablero, coge el objeto (no redondo) y lo deja sobre
la cruz girado 90°. Si la muñeca no da el giro de una vez, lo hace en dos pasos con un punto intermedio de la mesa.
Aquí están los intentos completos que se hicieron (el resumen, lo que vio la cámara y la cruz detectada). Los registros
enteros (`registro.csv`, `supervisor.csv`) quedan en `datos/nivel2_20261217_<hora>` de la laptop.

| Tirada | Objeto | Cruz vista (torso, m) | Distancia al centro del tablero | Qué pasó |
|---|---|---|---|---|
| 103057 | prisma | (0.474, +0.004) | 0.6 cm | Sin plan: ni directo ni por los puntos intermedios de entonces |
| 103113 | prisma | (0.474, +0.005) | 0.4 cm | Sin plan (igual) |
| 103145 | prisma | (0.473, +0.004) | 1.0 cm | Plan en 2 pasos (psi −56 al coger, −46 en la cruz). Agarrado con el pulgar justo (191 gf); al levantar se soltó (141 gf). Ctrl+C del operador; salida segura completa |
| 105222 | prisma | (0.465, +0.003) | 2.0 cm | Plan en 2 pasos (psi −71 al coger, −51 en la cruz). Agarrado (pulgar 259 gf). El operador paró con Ctrl+C a los 75 s; salida segura completa |
| 105456 | cubo | (0.457, +0.004) | 0.6 cm | Plan en 2 pasos (psi −75 al coger, −55 en la cruz). No agarrado: el pulgar cerró en el aire (ángulo 37). El cubo quedó a 15.8 cm de la cruz |
| 105639 | cubo | (0.454, +0.002) | 1.7 cm | Plan en 2 pasos (psi −77 al coger, −17 en la cruz). No agarrado (pulgar en ángulo 35). Ctrl+C; salida segura completa |

- La **cruz** se encontró en los 6 intentos, a 0.4–2.0 cm del centro del tablero medido, con confianza 0.65–0.94.
- Ningún intento terminó con el objeto en la cruz: **el nivel 4 no está superado**.
- Causa de los agarres fallidos: para girar 90° de una vez, la muñeca cogía el objeto con un giro extremo (psi −56 a −77°).
  Con ese giro, el error del brazo (~2 cm) cae de lado respecto de la pinza, y el pulgar no alcanza el objeto.
- Cambios hechos después, en el código actual. Están **sin probar en el robot**:
  - `nivel4.psi_agarre_rango` [−40, 10]: solo agarres con la muñeca cerca de su giro natural.
  - El giro se reparte en dos pasos (−45/−45 o −60/−30).
  - En el nivel 4 el prisma admite desvíos de hasta 30°.
  - Reintentos volviendo a mirar.
  - Puntos intermedios separados y comprobados en la imagen.

  En el modelo: cubo 24/24 y prisma 24/24 planes (4 posiciones × 6 giros).
- Seguridad: en las tres salidas seguras por Ctrl+C se congelaron los brazos, se subieron (en la 105639, con la mano
  junto a la mesa), se abrieron las manos, volvieron a la espera y se devolvieron al Cuerpo (`supervisor_eventos.csv`).
  En la 103145 la mano izquierda no respondió por Modbus al abrir. Desde entonces, la salida segura reintenta reconectando, y
  `herramientas/abrir_manos.py` abre las manos a mano.
