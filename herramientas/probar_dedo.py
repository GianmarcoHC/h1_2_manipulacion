"""Prueba UN dedo de una mano (no mueve los brazos ni los otros dedos: ANGLE_SET -1 en los demas). Para ver si un
dedo averiado se mueve: abre/cierra despacio y registra cada 0.1 s angulo, fuerza, corriente, STATUS y ERROR.

    ./ejecutar.sh herramientas/probar_dedo.py --lado derecha --dedo 1            # anular derecho
    DOF: 0 menique, 1 anular, 2 medio, 3 indice, 4 pulgar (flexion), 5 rotacion del pulgar. 1000 abierto, 0 cerrado.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from reto.mano import Mano, con_signo, bytes_por_dof, ANGLE_ACT, ERROR, STATUS  # noqa: E402

NOMBRES = ["menique", "anular", "medio", "indice", "pulgar", "rot. pulgar"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lado", choices=["izquierda", "derecha"], required=True)
    ap.add_argument("--dedo", type=int, required=True)
    ap.add_argument("--objetivos", default="500,0,1000", help="angulos pedidos, en orden")
    ap.add_argument("--velocidad", type=int, default=200)
    ap.add_argument("--fuerza", type=int, default=300)
    ap.add_argument("--t", type=float, default=4.0, help="s por objetivo")
    a = ap.parse_args()
    m = Mano(a.lado)
    if not m.conectar():
        sys.exit(f"sin la mano {a.lado}")
    k = a.dedo
    print(f"mano {a.lado}, dedo {k} ({NOMBRES[k]}): velocidad {a.velocidad}, FORCE_SET {a.fuerza} gf")
    m.fuerza_max(a.fuerza)
    m.velocidad(a.velocidad)
    try:
        for obj in [int(v) for v in a.objetivos.split(",")]:
            a6 = [-1] * 6
            a6[k] = obj
            m.angulos(a6)
            print(f"--- pedido {obj}")
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.t:
                e = m.estado()
                x = m.extra()
                print(f"  {time.monotonic() - t0:4.1f}s angulo {int(e.angulo[k]):5d}  fuerza {int(e.fuerza[k]):5d} gf  "
                      f"corriente {int(x['corriente'][k]):5d}  status {int(x['status'][k]):3d}  error {int(e.error[k])}"
                      f"   (todos: {[int(v) for v in e.angulo]})")
                time.sleep(0.1 if time.monotonic() - t0 < 1.5 else 0.5)
    finally:
        a6 = [-1] * 6
        a6[k] = 1000
        m.angulos(a6)                     # siempre se deja abierto
        print("dedo abierto (1000)")


if __name__ == "__main__":
    main()
