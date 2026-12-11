# caja_cuadrado.py — coger la caja, llevarla andando y dejarla en la mesa

Con el robot de pie (FSM 201): sube el brazo izquierdo por `rt/arm_sdk`, espera a que le pongan la caja, la
agarra por fuerza con la mano Inspire, anda hasta la mesa (lado 1), la deja, y termina el rectángulo.
**Funciona en 8 de 13 pruebas** (hasta la sesión 12).

## Cómo se lanza

```bash
~/robotics40/caja.sh --lado 2                      # cuadrado de 2 m, mesa al final del lado 1
~/robotics40/caja.sh --largo 3 --ancho 2
~/robotics40/caja.sh --sin-marcha                  # solo brazo y mano
~/robotics40/caja.sh --sin-caja                    # todo sin coger nada
```

Antes: FSM 201, mesa de 86 cm delante al final del lado 1, alguien que acerque la caja
(25.6 × 12.85 × 5.7 cm) **sin empujar**, y L2 + B a mano. Pide escribir `CAJA`, confirma los dedos flojos y
que la mano sostiene sola antes de andar.

## Opciones útiles

| Opción | Por defecto | |
|---|---|---|
| `--vx` | 0.25 | más lento que `cuadrado.py`: lleva carga |
| `--brazo-derecho` | atras | contrapeso del centro de masas (con él, 0 pasos) |
| `--hombro-der-caja` | 0.85 | cuánto se echa atrás el brazo derecho con la caja |
| `--mesa-lado` | 1 | después de qué lado está la mesa |
| `--corregir-rumbo` | no | con Move empeora (la deja pisando): mejor no |

## Scripts de apoyo

| Lanzador | Script | Qué hace |
|---|---|---|
| `agarre_fuerza.sh` | `agarre_fuerza.py` | Solo la mano izquierda: agarre por `FORCE_SET` y dice dedo a dedo si aprieta |
| `prueba_brazos.sh` | `prueba_brazos_armsdk.py` | `rt/arm_sdk` sin andar: el brazo va a la pose y vuelve, midiendo cuánto gira el cuerpo |
| — | `caja_geometria.py` | En el PC, con MuJoCo: comprueba que la caja no roza las piernas (`--marcha <csv real>`) |

## Lo que hay que saber

- La política de marcha **da pasos si el brazo va rápido**: rampa de peso de 12 s y brazos en 30 s.
- Agarre: `FORCE_SET` 500 gf por dedo y 600 el pulgar, con la consigna **cerrada todo el rato** (si se fija al
  ángulo actual, la caja resbala al andar). Meñique y anular casi siempre quedan flojos.
- **La mesa no se detecta nunca** (0 de 9): el codo baja hasta el tope de 23° y suelta.
- Datos: `datos_caja/caja_<fecha>.csv` (~100 Hz, juntas, IMU, mano) y `.json` con los eventos.
- Tiene su modo `--sim` para MuJoCo (en el PC, con `unitree_mujoco -r h1_2`).
