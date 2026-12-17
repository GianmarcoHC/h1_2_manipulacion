# Nivel 1 en el robot real — tirada para el INFORME (10 dic 2026, 14:57 hora de Lima; 11 dic 03:57 en el reloj del robot)

Carpeta original: `datos/nivel1_20261211_035709` (copia intacta aquí, más la config de la laptop en ese momento).

| Diana | Mano | Error al centro (regla del operador) | Fuerza máx. | Contacto |
|---|---|---|---|---|
| 0 | izquierda | < 1 cm | 44 gf | por fuerza (el robot lo detecta) |
| 1 | izquierda | < 1 cm | 42 gf | por fuerza |
| 3 | derecha | < 1 cm | 91 gf | por fuerza |
| 2 | derecha | < 1 cm | 54 gf | por fuerza |

PDF §4, nivel 1: error ≤ 2 cm, fuerza ≤ 300 gf, ningún paso → **cumple** (pie movido 0.02°; giro del cuerpo máx. 5.1° por la IMU,
sin parada del supervisor).

Configuración clave (ver `config_reto_usada.yaml`):
- Movimientos de 12 s; aproximación a 6 cm sobre la diana; bajada recta en 12 tramos.
- Brazos kp 120/60, kd 3/1.5.
- Corrección mano-ojo de la cámara (`camara.correccion_torso_m`) = [+1.5, +3.3, +3.9] cm, medida tocando la mesa y con regla.
- Corrección del brazo derecho (`nivel1.correccion_mano_m.derecha`) = [-0.6, +2.8, 0] cm.
- Corrección en vivo del retraso del brazo sobre cada diana (`nivel1.corregir_retraso`).
- Anular derecho con FORCE_SET mínimo 650 gf (`manos_ajuste`): su sensor lee ~350 gf en vacío.
