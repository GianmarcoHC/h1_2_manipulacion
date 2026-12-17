# Nivel 2 en el robot real — tirada para el INFORME (16 dic 2026, 20:04 hora de Lima; 17 dic 09:04 en el reloj del robot)

Carpeta original: `datos/nivel2_20261217_090432` (copia intacta aquí, más la config y el `nivel2.py` de la laptop, sin
cambios desde la tirada).

Solo con la **mano izquierda** (el pulgar derecho está averiado), así que solo las bandejas del lado izquierdo, en dos
rondas. Entre rondas el operador cambia las bandejas cuando el programa lo pide.

| Ronda | Objeto | Bandeja | Intento | Agarre comprobado | Fuerza máx. (gf) | Tiempo | Resultado |
|---|---|---|---|---|---|---|---|
| 1 | esfera (stickers rojos) | B (roja, lejos) | 1.º | pulgar + 3 dedos | 674 (anular) | 128 s | dejada en la bandeja |
| 1 | cubo (blanco) | A (blanca, cerca) | 1.º | pulgar + 3 dedos | 764 (anular) | 125 s | dejado en la bandeja |
| 2 | prisma (naranja, de pie) | A (naranja, cerca) | 1.º | pulgar + 2 dedos | 572 (índice) | 144 s | dejado en la bandeja |
| 2 | cilindro (azul) | B (azul, lejos) | 1.º | pulgar + 2 dedos | 535 (medio) | 127 s | dejado en la bandeja |

- 4/4 objetos colocados al primer intento. Según el operador, quedan quietos dentro de su bandeja y ninguno se tumba.
- La mesa vuelve a estar vacía al final (`mesa_final.png`: 0 objetos).
- Total 610 s (cambio de bandejas 39 s).
- Cuerpo: yaw máx. 0.10°, roll 0.29°, pitch 0.54°, junta de pierna máx. 1.6° → ningún paso. El supervisor no tuvo que hacer
  ninguna salida segura.
- Fuerza máxima medida en cualquier dedo: 764 gf (anular, con el cubo; 740 gf en el registro del supervisor a 50 Hz). Es menor que el corte de 1200 gf, y el FORCE_SET nunca pasa de 800.
- Seguimiento del brazo máx. 5.3°. Lo compensa `corregir_retraso` sobre el objeto y sobre la bandeja.

Cómo lo hace (ver `config_reto_usada.yaml`, sección `nivel2`, y `nivel2_usado.py`):
- Mira la mesa con los brazos en espera, **memoriza** dónde está cada objeto y **vuelve a mirar antes de cada agarre**. Si
  en esa mirada no ve el objeto, se usa la posición memorizada.
- Un solo programa con una tabla de parámetros por objeto (`nivel2.objetos`): tipo de agarre, ángulo de los dedos,
  preforma, FORCE_SET por dedo, orden de cierre (esfera: el meñique primero) y altura de suelta.
- Bajada en dos tramos. Se para encima del objeto, corrige en horizontal con la cámara (`afinar`) y baja en vertical.
- Comprueba el agarre antes de levantar y otra vez arriba (`agarre_ok`: el pulgar ≥ 190 gf y los dedos detenidos lejos de 0).
- Sobre la bandeja: corrige el retraso, baja hasta 3 cm del fondo y afina, luego sigue bajando. Suelta al notar el apoyo
  o al final de la bajada; abre un poco, sube y entonces abre del todo.
- Límite del hombro izquierdo en roll ≥ −5° (`limites_juntas_deg`): el brazo real no llega más allá y se quedaba corto.

Fotos: `mesa_inicio.png`, `antes_<objeto>_1.png` (la mirada antes de cada agarre) y `mesa_final.png`.
Registros: `registro.csv` (manos), `supervisor.csv` (cuerpo, fuerzas, cámara), `resumen.json` (eventos y estados).
