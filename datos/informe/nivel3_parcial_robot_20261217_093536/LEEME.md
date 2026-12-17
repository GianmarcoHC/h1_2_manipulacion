# Nivel 3 PARCIAL en el robot real — tirada para el INFORME (16 dic 2026, 20:35 hora de Lima; 17 dic 09:35 en el reloj del robot)

Carpeta original: `datos/nivel2_20261217_093536`. El programa es `nivel2.py --robot --nivel3`, que guarda en una carpeta
`nivel2_*`. Aquí hay una copia intacta, más la config y el `nivel2.py` con los que se corrió. Son los mismos que en la
tirada del nivel 2.

**Parcial:** solo con la mano izquierda (el pulgar derecho está averiado), así que solo las bandejas A y B, en las dos
rondas del nivel 2 (entre rondas el operador cambia las bandejas). No se pudo cumplir que dos objetos empiecen en el lado
contrario a su bandeja, ni coger con las dos manos o pasar un objeto de una mano a la otra.

**Lo que sí se cumple:**
- Los cuatro objetos están a la vez en la mesa desde el principio.
- El operador **mueve objetos mientras el robot transporta otro**.
- El robot **vuelve a mirar toda la mesa en cada vuelta** (`vuelta_N.png`): el plan no se calcula una sola vez.

| Ronda | Objeto | Bandeja | Movido por el operador antes de cogerlo | Tiempo | Resultado |
|---|---|---|---|---|---|
| 1 | cubo | A (blanca) | — | 118 s | dejado en la bandeja |
| 1 | esfera | B (roja) | 14.7 cm (mientras llevaba el cubo) | 120 s | dejada en la bandeja |
| 2 | cilindro | B (azul) | 10.1 cm y luego 14.4 cm | 127 s | dejado en la bandeja |
| 2 | prisma | A (naranja) | 11.7 cm y luego 10.1 cm (mientras llevaba el cilindro) | 144 s | dejado en la bandeja |

- 4/4 colocados al primer intento. La mesa vacía al final (`vuelta_6`: 0 objetos). Total 556 s.
- Cuerpo: yaw máx. 0.13°, roll 0.31°, pitch 0.54°, pierna 1.3°: ningún paso. El supervisor no tuvo que hacer ninguna
  salida segura.
- Fuerza máxima medida: 805 gf, en el índice, con el cilindro. Es menor que el corte de 1200 gf; el FORCE_SET nunca pasa
  de 800.
- En la ronda 2, el robot eligió el orden él mismo según el plan de cada vuelta: primero el cilindro y luego el prisma.

Cómo lo hace: en cada vuelta mira toda la mesa y busca qué objetos de la ronda quedan. Planifica cada uno con su agarre del
nivel 2, comprueba la holgura con los vecinos y escoge el mejor candidato; si están todos bloqueados, acepta rozar a un
vecino 1.5 cm. Lo coge, lo deja y vuelve a mirar (`correr_nivel3` y `vueltas_nivel3` en `nivel2_usado.py`).
