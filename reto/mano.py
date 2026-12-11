"""Manos Inspire RH56DFTP por Modbus TCP: LectorMano (solo lectura) y Mano (lectura y ordenes).

Registros (PDF §3 y codigo del curso, ~/unitree_scripts/manos/): 6 DOF por mano, en este orden:
menique, anular, medio, indice, flexion del pulgar, rotacion del pulgar. 0 = cerrado, 1000 = abierto.

    ANGLE_SET 1486, FORCE_SET 1498, SPEED_SET 1522      (escritura: fase 4)
    ANGLE_ACT 1546, FORCE_ACT 1582, CURRENT 1594        (6 registros con signo)
    ERROR 1606, STATUS 1612, TEMP 1618                  (3 registros = 6 bytes, uno por DOF)
    CLEAR_ERROR 1004                                    (escribir 1: fase 4)

OJO (PDF §7): leer 1546..1620 de un bloque devuelve basura (los registros no son contiguos): se lee cada grupo
por separado. Las IP estan al reves que en la doc de Unitree: .211 izquierda, .210 derecha (config/reto.yaml).
Un STATUS 255 con el dedo quieto no es un error.

Tactil (inspire_hand_defaut.py del SDK): indice punta 4110 (9 taxeles), yema 4128 (96). Sin calibrar en gf.

Gemelo: las manos simuladas (sim/gemelo/manos.py) atienden en 127.0.0.1 con los puertos de sim/gemelo/gemelo.yaml;
`Mano(lado, sim=True, dominio=7)`. PDF §5: FORCE_SET se escribe SIEMPRE antes de cerrar (preforma() lo hace).
"""
import time

import numpy as np

from reto import config
from reto.mensajes import EstadoMano

DOF = ("menique", "anular", "medio", "indice", "pulgar", "rot_pulgar")
ANGLE_SET, FORCE_SET, SPEED_SET = 1486, 1498, 1522
ANGLE_ACT, FORCE_ACT, CURRENT = 1546, 1582, 1594
ERROR, STATUS, TEMP = 1606, 1612, 1618
CLEAR_ERROR = 1004
ID_MANO = 1                                   # las dos manos responden como HAND_ID 1


def con_signo(regs):
    a = np.array(regs, dtype=np.int64)
    return np.where(a >= 32768, a - 65536, a)


def bytes_por_dof(regs):
    """3 registros de 16 bits -> 6 bytes (uno por DOF), byte alto primero."""
    return np.array([b for r in regs for b in ((int(r) >> 8) & 0xFF, int(r) & 0xFF)])


TACTIL_INDICE_PUNTA, TACTIL_INDICE_YEMA = 4110, 4128
# Preformas (0 = cerrado, 1000 = abierto): [menique, anular, medio, indice, pulgar, rot_pulgar]
SENALAR = [0, 0, 0, 1000, 0, 1000]          # indice estirado, el resto cerrado, pulgar sobre el medio
ABIERTA = [1000] * 6


def conectadas(cfg):
    """Manos montadas en el robot (config red.manos.conectadas); por defecto las dos."""
    return tuple(cfg["red"]["manos"].get("conectadas") or ("izquierda", "derecha"))


def direccion(lado, sim=False, dominio=None):
    """(ip, puerto) de la mano. En sim, las del gemelo (gemelo.yaml, manos) con el desplazamiento del dominio."""
    if not sim:
        cfg = config.cargar()["red"]["manos"]
        return cfg[lado], cfg["puerto"]
    import os
    import yaml
    with open(os.path.join(config.RAIZ, "sim", "gemelo", "gemelo.yaml"), encoding="utf-8") as f:
        g = yaml.safe_load(f)
    off = 2 * ((dominio if dominio is not None else g["dds"]["dominio"]) - g["dds"]["dominio"])   # como el gemelo
    return "127.0.0.1", g["manos"][f"puerto_{lado}"] + off


class LectorMano:
    """Lee el estado de una mano. No escribe ningun registro."""

    def __init__(self, lado, cliente=None, timeout_s=1.0, sim=False, dominio=None):
        self.lado = lado
        self.ip, self.puerto = direccion(lado, sim, dominio)
        if cliente is None:
            from pymodbus.client import ModbusTcpClient
            cliente = ModbusTcpClient(self.ip, port=self.puerto, timeout=timeout_s)
        self.c = cliente

    def conectar(self):
        return bool(self.c.connect())

    def _leer(self, direccion, n):
        r = self.c.read_holding_registers(direccion, n, ID_MANO)     # por posicion: vale en pymodbus 2 y 3
        if r.isError():
            raise IOError(f"mano {self.lado}: error leyendo {direccion}: {r}")
        return r.registers

    def estado(self):
        t = time.monotonic()
        return EstadoMano(
            t=t, lado=self.lado,
            angulo=con_signo(self._leer(ANGLE_ACT, 6)),
            fuerza=con_signo(self._leer(FORCE_ACT, 6)),
            force_set=con_signo(self._leer(FORCE_SET, 6)),
            error=bytes_por_dof(self._leer(ERROR, 3)),
        )

    def extra(self):
        """Corriente, status y temperatura por DOF."""
        return {"corriente": con_signo(self._leer(CURRENT, 6)), "status": bytes_por_dof(self._leer(STATUS, 3)),
                "temperatura": bytes_por_dof(self._leer(TEMP, 3))}

    def cerrar(self):
        self.c.close()

    def tactil_indice(self):
        """(punta[9], yema[96]) del tactil del indice, en unidades crudas."""
        return (np.array(self._leer(TACTIL_INDICE_PUNTA, 9), float),
                np.array(self._leer(TACTIL_INDICE_YEMA, 96), float))


class Mano(LectorMano):
    """Lectura y ordenes. Nunca escribe SAVE (1005)."""

    def _escribir(self, direccion, valores):
        r = self.c.write_registers(direccion, [int(v) & 0xFFFF for v in valores], ID_MANO)
        if r.isError():
            raise IOError(f"mano {self.lado}: error escribiendo {direccion}: {r}")

    def fuerza_max(self, gf):
        """FORCE_SET de los 6 DOF (gf). PDF §10: nunca mas de seguridad.fuerza_mano_max_gf."""
        cfg = config.cargar()
        tope = cfg["seguridad"]["force_set_max_gf"]
        v = np.broadcast_to(np.asarray(gf, float), (6,)).astype(float)
        # Dedos con el sensor de fuerza desviado (robot 11 dic: el anular derecho marca ~350 gf moviendose en vacio y
        # con FORCE_SET 300 el firmware lo paraba a los 3-5 %; con 800 cierra entero): un minimo por dedo
        minimo = cfg.get("manos_ajuste", {}).get(self.lado, {}).get("force_set_min")
        if minimo is not None:
            v = np.maximum(v, np.asarray(minimo, float))
        v = np.minimum(v, tope)
        self._escribir(FORCE_SET, v)

    def velocidad(self, v):
        self._escribir(SPEED_SET, np.broadcast_to(np.asarray(v, float), (6,)))

    def sin_ordenes(self):
        """DOF de esta mano que NUNCA reciben angulo (manos_ajuste.<lado>.sin_ordenes): se mandan como -1 (no cambiar).
        Robot 11 dic: el pulgar derecho se queda atorado; se decidio no mandarle ordenes."""
        return [int(i) for i in config.cargar().get("manos_ajuste", {}).get(self.lado, {}).get("sin_ordenes", [])]

    def angulos(self, a6):
        """ANGLE_SET (0 cerrado .. 1000 abierto; -1 = no cambiar ese DOF). Los DOF de sin_ordenes van siempre a -1."""
        a6 = [int(v) for v in np.broadcast_to(np.asarray(a6), (6,))]
        for i in self.sin_ordenes():
            a6[i] = -1
        self._escribir(ANGLE_SET, a6)

    def preforma(self, a6, fuerza_gf, velocidad=500):
        """FORCE_SET primero (PDF §5), luego velocidad y angulos."""
        self.fuerza_max(fuerza_gf)
        self.velocidad(velocidad)
        self.angulos(a6)

    def esperar(self, a6, tol=40, timeout_s=3.0, latido=None):
        """Espera a que los DOF pedidos (los que no son -1) lleguen a tol. True si llegaron."""
        a6 = np.array(a6, int)
        a6[self.sin_ordenes()] = -1                         # esos no se mueven: no se espera por ellos
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            act = np.array(con_signo(self._leer(ANGLE_ACT, 6)))
            pedido = a6 >= 0
            if np.all(np.abs(act[pedido] - a6[pedido]) <= tol):
                return True
            if latido is not None:
                latido()
            time.sleep(0.05)
        return False
