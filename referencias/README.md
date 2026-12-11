# referencias/ — código del curso, solo para leer

Copias (6 de diciembre de 2026) de lo que el PDF del reto (§3) da como punto de partida. **No se modifican
ni se importan**: se leen para tomar sus patrones (§3: "se pueden leer y reutilizar sus patrones; no se
modifican"). Están sin permiso de escritura a propósito.

| Archivo | Origen | Para qué mirarlo |
|---|---|---|
| `caja_cuadrado.py` (+ `README_caja.md`) | `~/unitree_scripts/` | El ejemplo completo: rampa de peso, mínima sacudida, contrapeso del otro brazo, agarre por fuerza, seguridad |
| `caja_geometria.py` | `~/unitree_scripts/` | Comprobación de colisiones en MuJoCo con `mj_collision` |
| `prueba_brazos_armsdk.py` | `~/unitree_scripts/` | Lleva el brazo a una pose y mide cuánto gira el cuerpo (base de la curva de pasos, §6.3) |
| `manos/` | `~/unitree_scripts/manos/` | Manos Inspire por Modbus: registros, fuerza, táctil del pulgar |
| `robot_arm_ik.py` | `~/unitree_scripts/meta/xr_teleoperate/teleop/robot_control/` | `H1_2_ArmIK`: cinemática inversa de la teleoperación (Pinocchio + CasADi) |
| `camara.py` (+ `README_camara.md`) | `~/unitree_scripts/` | Cámara D435i |
| `h1_2_arms_example_reloj_real.py` | `~/unitree_scripts/pc/simulacion_mujoco_h1_2/scripts/` | Bajo nivel por `rt/lowcmd` con el "reloj real" |
| `comun.sh` | `~/unitree_scripts/` | Patrón de los lanzadores que se reenvían por SSH al robot |
