"""Prueba del gemelo (no es codigo del robot): comprueba que el gemelo obedece rt/lowcmd como el robot.

Con el gemelo abierto en otro terminal:
    ./pc.sh sim/gemelo/probar_gemelo.py --dominio 7

Hace, publicando rt/lowcmd a --hz con el "reloj real":
  1. Lee rt/lowstate y toma la postura actual.
  2. Sostiene las 27 juntas: las piernas rectas (q = 0) y los brazos donde estaban, con PD.
  3. Lleva el codo izquierdo (indice 16) de su posicion a --codo rad con minima sacudida en --duracion s,
     lo sostiene 2 s y mide el error de seguimiento.
  4. Suelta: manda mode = 0 (motores sin par) y comprueba que el brazo cae.
"""
import argparse
import math
import sys
import threading
import time

import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

N = 27
CODO = 16
KP = np.array([200.0] * 12 + [200.0] + [80.0] * 14)
KD = np.array([5.0] * 12 + [5.0] + [2.0] * 14)


class Lector:
    def __init__(self):
        self.lock = threading.Lock()
        self.q = None
        self.mode_machine = 0
        self.n = 0

    def cb(self, msg: LowState_):
        q = np.array([msg.motor_state[i].q for i in range(N)])
        with self.lock:
            self.q, self.mode_machine = q, msg.mode_machine
            self.n += 1

    def tomar(self):
        with self.lock:
            return None if self.q is None else self.q.copy()


def minima_sacudida(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--interfaz", default="lo")
    ap.add_argument("--hz", type=float, default=100.0)
    ap.add_argument("--codo", type=float, default=1.2, help="rad, consigna final del codo izquierdo")
    ap.add_argument("--duracion", type=float, default=4.0)
    args = ap.parse_args()

    ChannelFactoryInitialize(args.dominio, args.interfaz)
    lec = Lector()
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lec.cb, 10)
    pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    pub.Init()
    crc = CRC()
    t0 = time.monotonic()
    while lec.tomar() is None:
        if time.monotonic() - t0 > 5:
            sys.exit("No llega rt/lowstate: ¿gemelo abierto en ese dominio?")
        time.sleep(0.05)
    q0 = lec.tomar()
    print(f"lowstate recibido. mode_machine = {lec.mode_machine}. Codo izquierdo en {q0[CODO]:.3f} rad")

    cmd = unitree_hg_msg_dds__LowCmd_()
    cmd.mode_pr = 0
    cmd.mode_machine = lec.mode_machine
    objetivo = q0.copy()
    objetivo[:12] = 0.0                                # piernas rectas

    def enviar(q_des, modo=1):
        for i in range(N):
            mc = cmd.motor_cmd[i]
            mc.mode, mc.q, mc.dq, mc.tau = modo, float(q_des[i]), 0.0, 0.0
            mc.kp, mc.kd = float(KP[i]), float(KD[i])
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)

    def fase(nombre, segundos, consigna):
        """Publica consigna(t) durante `segundos` con reloj real; devuelve (vueltas, errores del codo)."""
        periodo, t_ini = 1.0 / args.hz, time.monotonic()
        proximo, vueltas, errores = t_ini, 0, []
        while (t := time.monotonic() - t_ini) < segundos:
            q_des = consigna(t)
            enviar(q_des)
            q = lec.tomar()
            errores.append(q_des[CODO] - q[CODO])
            vueltas += 1
            proximo += periodo
            time.sleep(max(0.0, proximo - time.monotonic()))
        print(f"  {nombre}: {vueltas / segundos:.0f} Hz publicados")
        return np.array(errores)

    print("1. Sosteniendo las 27 juntas 2 s (piernas rectas, brazos donde estaban)")
    fase("sostener", 2.0, lambda t: q0 + (objetivo - q0) * minima_sacudida(t / 2.0))
    ida = q0.copy()
    ida[:12] = 0.0
    print(f"2. Codo izquierdo a {args.codo:.2f} rad en {args.duracion:.1f} s (minima sacudida)")

    def curva(t):
        q = ida.copy()
        q[CODO] = ida[CODO] + (args.codo - ida[CODO]) * minima_sacudida(t / args.duracion)
        return q
    e = fase("mover", args.duracion, curva)
    final = curva(args.duracion)
    e2 = fase("sostener 2 s", 2.0, lambda t: final)
    q = lec.tomar()
    print(f"   error del codo durante el movimiento: max {math.degrees(np.abs(e).max()):.2f}°; "
          f"al final {math.degrees(final[CODO] - q[CODO]):.2f}° (sostenido: {math.degrees(np.abs(e2).mean()):.2f}° medio)")
    print("3. Soltar: mode = 0 (sin par) 2 s")
    for _ in range(int(2 * args.hz)):
        enviar(final, modo=0)
        time.sleep(1.0 / args.hz)
    q = lec.tomar()
    print(f"   codo izquierdo tras soltar: {q[CODO]:.3f} rad (estaba en {final[CODO]:.3f})")
    print(f"lowstate recibidos: {lec.n / (time.monotonic() - t0):.0f} Hz de media")


if __name__ == "__main__":
    main()
