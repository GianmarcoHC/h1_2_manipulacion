"""Las 27 juntas del H1-2 en el orden de rt/lowcmd y rt/lowstate (motor_cmd[0..26]).

Sacado del modelo de unitree_mujoco (modelo/h1_2_unitree_mujoco/h1_2_handless.xml), que coincide
con el orden DDS oficial. motor_cmd tiene 35 posiciones: 27..34 no son motores (en rt/arm_sdk, la 27
es el peso de mezcla).
"""

NOMBRES = [
    # 0-5 pierna izquierda
    "left_hip_yaw", "left_hip_pitch", "left_hip_roll", "left_knee", "left_ankle_pitch", "left_ankle_roll",
    # 6-11 pierna derecha
    "right_hip_yaw", "right_hip_pitch", "right_hip_roll", "right_knee", "right_ankle_pitch", "right_ankle_roll",
    # 12 cintura
    "torso",
    # 13-19 brazo izquierdo
    "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw", "left_elbow",
    "left_wrist_roll", "left_wrist_pitch", "left_wrist_yaw",
    # 20-26 brazo derecho
    "right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw", "right_elbow",
    "right_wrist_roll", "right_wrist_pitch", "right_wrist_yaw",
]
NUM_MOTORES = len(NOMBRES)  # 27

PIERNA_IZQ = list(range(0, 6))
PIERNA_DER = list(range(6, 12))
PIERNAS = PIERNA_IZQ + PIERNA_DER
CINTURA = 12
BRAZO = {"izquierda": list(range(13, 20)), "derecha": list(range(20, 27))}
BRAZOS = BRAZO["izquierda"] + BRAZO["derecha"]

INDICE = {n: i for i, n in enumerate(NOMBRES)}

# Par maximo de cada motor (N m), orden DDS: el del modelo de unitree_mujoco (ctrlrange). El Cuerpo nunca manda mas.
PAR_MAX = [200, 200, 200, 300, 60, 40] * 2 + [200] + [40, 40, 18, 18, 19, 19, 19] * 2
assert len(PAR_MAX) == NUM_MOTORES
