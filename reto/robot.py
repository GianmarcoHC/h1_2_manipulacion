"""Lectura del robot (SOLO LECTURA): rt/lowstate convertido a EstadoRobot (reto/mensajes.py).

    from reto.robot import LectorRobot
    rob = LectorRobot("robot")                # o "sim" (gemelo); inicia el DDS si hace falta
    e = rob.esperar(3.0)                      # EstadoRobot o None
    rob.hz(), rob.edad()                      # mensajes por segundo y antiguedad del ultimo (s)

No publica nada. El que escribe rt/lowcmd sera el bloque Cuerpo (fase 1).
"""
import math
import threading
import time

import numpy as np

from reto import config
from reto.mensajes import EstadoRobot, Imu

N = 27
_dds_iniciado = None


def iniciar_dds(modo, dominio=None):
    """ChannelFactoryInitialize una sola vez por proceso (dominio e interfaz de config/reto.yaml)."""
    global _dds_iniciado
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    dom, iface = config.red(modo)
    if dominio is not None:
        dom = dominio
    if _dds_iniciado is None:
        ChannelFactoryInitialize(dom, iface)
        _dds_iniciado = (dom, iface)
    elif _dds_iniciado != (dom, iface):
        raise RuntimeError(f"DDS ya iniciado en {_dds_iniciado}, no se puede cambiar a {(dom, iface)}")
    return _dds_iniciado


def estado_de(msg, t):
    """EstadoRobot de un LowState_ (unitree_hg)."""
    ms = msg.motor_state
    imu = msg.imu_state
    return EstadoRobot(
        t=t,
        q=np.array([ms[i].q for i in range(N)]),
        dq=np.array([ms[i].dq for i in range(N)]),
        tau=np.array([ms[i].tau_est for i in range(N)]),
        imu=Imu(roll=imu.rpy[0], pitch=imu.rpy[1], yaw=imu.rpy[2], gyro=np.array(imu.gyroscope)),
        mode_machine=int(msg.mode_machine),
        motores_en_fallo=[i for i in range(N) if ms[i].motorstate != 0],
    )


class LectorRobot:
    def __init__(self, modo, dominio=None):
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        iniciar_dds(modo, dominio)
        self.lock = threading.Lock()
        self.ultimo = None
        self.msg = None
        self._cuenta, self._t_cuenta, self._hz = 0, time.monotonic(), 0.0
        self._tick = None
        self.cond = threading.Condition(self.lock)   # avisa de cada mensaje nuevo (lazo sincrono con el gemelo)
        self.saltos_tick = 0            # veces que el tick retrocede: dos programas publicando rt/lowstate
        self.sub = ChannelSubscriber("rt/lowstate", LowState_)
        self.sub.Init(self._al_recibir, 10)

    def _al_recibir(self, msg):
        t = time.monotonic()
        with self.lock:
            if self._tick is not None and msg.tick < self._tick:
                self.saltos_tick += 1
            self._tick = msg.tick
            self.msg = msg
            self.cond.notify_all()
            self.ultimo = None                 # se convierte al pedirlo (convertir cuesta en la laptop)
            self._t_msg = t
            self._cuenta += 1
            if t - self._t_cuenta >= 1.0:
                self._hz = self._cuenta / (t - self._t_cuenta)
                self._cuenta, self._t_cuenta = 0, t

    def estado(self):
        with self.lock:
            if self.msg is None:
                return None
            if self.ultimo is None:
                self.ultimo = estado_de(self.msg, self._t_msg)
            return self.ultimo

    def esperar_otro(self, reserva_vista, timeout_s):
        """Espera un mensaje con reserve[0] distinto de `reserva_vista` (gemelo --sincrono: un estado nuevo de la
        simulacion). Devuelve el ultimo mensaje (o None)."""
        with self.cond:
            self.cond.wait_for(lambda: self.msg is not None and int(self.msg.reserve[0]) != reserva_vista, timeout_s)
            return self.msg

    def mensaje(self):
        """El ultimo LowState_ crudo (temperaturas, etc.)."""
        with self.lock:
            return self.msg

    def esperar(self, timeout_s=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            e = self.estado()
            if e is not None:
                return e
            time.sleep(0.02)
        return None

    def hz(self):
        return self._hz

    def edad(self):
        with self.lock:
            return math.inf if self.msg is None else time.monotonic() - self._t_msg
