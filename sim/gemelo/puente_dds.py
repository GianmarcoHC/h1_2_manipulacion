"""Puente DDS del gemelo: lo que hace que tu codigo hable con el gemelo igual que con el robot.

Dos procesos aparte del de la fisica (en la laptop, publicar un LowState en Python cuesta ~2.5 ms: en el
mismo proceso que la fisica se estorbarian por el GIL):
  - publicar_lowstate: lee el estado de la memoria compartida y publica rt/lowstate (unitree_hg) a hz fijos.
  - recibir_lowcmd:    se suscribe a rt/lowcmd, comprueba el CRC (el robot ignora un comando con CRC malo)
                       y deja los 27 comandos en la memoria compartida.

Memoria compartida (multiprocessing.Array de doubles, con un Lock):
  ESTADO: t_sim, q[27], dq[27], tau[27], quat[4] (w x y z), gyro[3], acc[3]
  CMD:    seq, t_rx, mode[27], q[27], dq[27], kp[27], kd[27], tau[27]
  STATS:  lowstate publicados, lowcmd recibidos, lowcmd con CRC malo
"""
import math
import multiprocessing as mp
import os
import time

import numpy as np

N = 27
# Desplazamientos en ESTADO
E_T, E_Q, E_DQ, E_TAU, E_QUAT, E_GYRO, E_ACC = 0, 1, 1 + N, 1 + 2 * N, 1 + 3 * N, 5 + 3 * N, 8 + 3 * N
TAM_ESTADO = 11 + 3 * N
# Desplazamientos en CMD
C_SEQ, C_TRX, C_MODE, C_Q, C_DQ, C_KP, C_KD, C_TAU = 0, 1, 2, 2 + N, 2 + 2 * N, 2 + 3 * N, 2 + 4 * N, 2 + 5 * N
C_ECO = 2 + 6 * N         # eco del lowstate con el que se calculo la orden (modo sincrono)
TAM_CMD = 3 + 6 * N
S_PUB, S_RX, S_CRC = 0, 1, 2


class Compartido:
    """Las tres zonas de memoria compartida entre procesos."""

    def __init__(self):
        self.lock = mp.Lock()
        self.estado = mp.Array("d", TAM_ESTADO, lock=False)
        self.cmd = mp.Array("d", TAM_CMD, lock=False)
        self.stats = mp.Array("d", 3, lock=False)
        self.parar = mp.Event()

    def escribir_estado(self, t, q, dq, tau, quat, gyro, acc):
        e = np.frombuffer(self.estado, dtype=np.float64)
        with self.lock:
            e[E_T] = t
            e[E_Q:E_Q + N], e[E_DQ:E_DQ + N], e[E_TAU:E_TAU + N] = q, dq, tau
            e[E_QUAT:E_QUAT + 4], e[E_GYRO:E_GYRO + 3], e[E_ACC:E_ACC + 3] = quat, gyro, acc

    def leer_estado(self):
        with self.lock:
            return np.frombuffer(self.estado, dtype=np.float64).copy()

    def leer_cmd(self):
        with self.lock:
            return np.frombuffer(self.cmd, dtype=np.float64).copy()


def rpy_de_quat(w, x, y, z):
    """roll, pitch, yaw (rad, convencion ZYX) de un cuaternio, como imu_state.rpy del robot."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_de_rpy(roll, pitch, yaw):
    """Cuaternio (w, x, y, z) de roll, pitch, yaw (ZYX), la inversa de rpy_de_quat."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _iniciar_dds(dominio, interfaz):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    ChannelFactoryInitialize(dominio, interfaz)


def publicar_lowstate(comp, dominio, interfaz, hz, mode_machine, sincrono=False):
    """Proceso: publica rt/lowstate a `hz` con el estado de la memoria compartida."""
    _iniciar_dds(dominio, interfaz)
    from unitree_sdk2py.core.channel import ChannelPublisher
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    from unitree_sdk2py.utils.crc import CRC

    pub = ChannelPublisher("rt/lowstate", LowState_)
    pub.Init()
    crc = CRC()
    msg = unitree_hg_msg_dds__LowState_()
    msg.mode_machine = int(mode_machine)
    msg.mode_pr = 0
    for i in range(N):
        msg.motor_state[i].mode = 1
        msg.motor_state[i].temperature = [30, 30]
    periodo = 1.0 / hz
    proximo = time.monotonic()
    tick = 0
    padre = os.getppid()
    while not comp.parar.is_set() and os.getppid() == padre:     # si muere el gemelo, este proceso tambien
        e = comp.leer_estado()
        for i in range(N):
            ms = msg.motor_state[i]
            ms.q, ms.dq, ms.tau_est = float(e[E_Q + i]), float(e[E_DQ + i]), float(e[E_TAU + i])
        w, x, y, z = (float(v) for v in e[E_QUAT:E_QUAT + 4])
        imu = msg.imu_state
        imu.quaternion = [w, x, y, z]
        imu.rpy = list(rpy_de_quat(w, x, y, z))
        imu.gyroscope = [float(v) for v in e[E_GYRO:E_GYRO + 3]]
        imu.accelerometer = [float(v) for v in e[E_ACC:E_ACC + 3]]
        tick += 1
        msg.tick = tick
        # reserve[0]: el instante de la simulacion de este estado (ms). En modo sincrono el control lo devuelve en
        # su LowCmd (reserve[0]) y el gemelo solo avanza cuando la orden se calculo con el ultimo estado.
        msg.reserve = [int(round(float(e[E_T]) * 1000)) & 0xFFFFFFFF, 0, 0, 0]
        msg.crc = crc.Crc(msg)
        pub.Write(msg)
        comp.stats[S_PUB] += 1
        if sincrono:
            # publicar en cuanto haya un estado nuevo (o a hz fijos si no lo hay)
            t_pub = float(e[E_T])
            t_lim = time.monotonic() + periodo
            while time.monotonic() < t_lim and not comp.parar.is_set():
                if comp.leer_estado()[E_T] != t_pub:
                    break
                time.sleep(0.0003)
            continue
        # reloj real: si nos atrasamos no se intenta recuperar (se publica lo que se pueda)
        proximo += periodo
        espera = proximo - time.monotonic()
        if espera > 0:
            time.sleep(espera)
        else:
            proximo = time.monotonic()


def recibir_lowcmd(comp, dominio, interfaz):
    """Proceso: recibe rt/lowcmd y deja los 27 comandos en la memoria compartida."""
    _iniciar_dds(dominio, interfaz)
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    from unitree_sdk2py.utils.crc import CRC

    crc = CRC()
    c = np.frombuffer(comp.cmd, dtype=np.float64)
    buf = np.zeros(6 * N)

    def al_recibir(msg: LowCmd_):
        if msg.crc != crc.Crc(msg):
            comp.stats[S_CRC] += 1
            return
        for i in range(N):
            mc = msg.motor_cmd[i]
            buf[i], buf[N + i], buf[2 * N + i] = mc.mode, mc.q, mc.dq
            buf[3 * N + i], buf[4 * N + i], buf[5 * N + i] = mc.kp, mc.kd, mc.tau
        with comp.lock:
            c[C_MODE:C_MODE + 6 * N] = buf
            c[C_ECO] = float(msg.reserve[0])
            c[C_TRX] = time.monotonic()
            c[C_SEQ] += 1
        comp.stats[S_RX] += 1

    sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    sub.Init(al_recibir, 10)
    padre = os.getppid()
    while not comp.parar.is_set() and os.getppid() == padre:
        time.sleep(0.2)
