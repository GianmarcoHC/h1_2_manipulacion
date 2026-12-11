"""Mensajes entre bloques: la version en codigo de docs/INTERFACES.md (borrador v0).

Unidades: m, rad, s, gf. Tiempos con time.monotonic(). Posiciones en el marco del torso.
Si cambias algo aqui, cambialo tambien en docs/INTERFACES.md.
"""
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

LADOS = ("izquierda", "derecha")


class Parada(Exception):
    """Motivo de salida segura: la lanza el Vigilante y la atrapa el Supervisor."""


@dataclass
class Imu:
    roll: float          # rad
    pitch: float
    yaw: float
    gyro: np.ndarray     # rad/s (x, y, z)


@dataclass
class EstadoRobot:
    t: float                     # s, monotonic al recibir rt/lowstate
    q: np.ndarray                # 27 juntas (rad), orden de reto/juntas.py
    dq: np.ndarray               # rad/s
    tau: np.ndarray              # N m estimado
    imu: Imu
    mode_machine: int
    motores_en_fallo: List[int] = field(default_factory=list)


@dataclass
class EstadoMano:
    t: float
    lado: str
    angulo: np.ndarray           # 6 DOF, 0 = cerrado, 1000 = abierto
    fuerza: np.ndarray           # gf medidos
    force_set: np.ndarray        # el ultimo escrito
    error: np.ndarray


@dataclass
class Calibracion:
    fecha: str
    T_torso_camara: np.ndarray   # 4x4: punto en camara -> punto en torso
    residuo_mm: float = float("nan")
    n_poses: int = 0


@dataclass
class Objeto:
    clase: str                   # nombre en la tabla de objetos, o "desconocido"
    p: np.ndarray                # centro (x, y, z) en el torso
    yaw: float                   # orientacion en planta (rad)
    confianza: float             # 0-1
    visible: bool = True


@dataclass
class Escena:
    t: float
    objetos: List[Objeto]


@dataclass
class PuntoPaso:
    q: np.ndarray                # 7 juntas de un brazo (rad)
    duracion: float              # s desde el punto anterior
    nombre: str = ""


@dataclass
class OrdenMano:
    lado: str
    tipo: str                    # "preforma" | "cerrar" | "soltar"
    angulos: List[int]           # 6 consignas 0-1000
    force_set: Optional[List[int]] = None   # obligatorio para "cerrar" (<= 800 gf)


@dataclass
class Plan:
    objeto: Objeto
    lado: str                    # mano que lo coge
    agarre: str                  # nombre del agarre en la tabla de objetos
    puntos: List[PuntoPaso]
    bandeja: str                 # "A".."D"
