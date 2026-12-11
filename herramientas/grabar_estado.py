"""Graba rt/lowstate en un CSV. SOLO LECTURA: no publica nada, no puede mover el robot.

Solo necesita el SDK de Unitree (vale con el python del curso, teleop_venv), asi que se puede usar en el
robot desde el primer dia:

    ./ejecutar.sh herramientas/grabar_estado.py --robot --segundos 10 --nombre de_pie
    ./desplegar.sh --traer                                  # trae datos/ a la laptop
    ./pc.sh herramientas/grabar_estado.py --sim --segundos 5   # contra el gemelo

CSV en datos/estado_<fecha>_<nombre>.csv: t (s), mode_machine, tick, roll, pitch, yaw (rad), gx, gy, gz,
y q0..q26, dq0..dq26, tau0..tau26 (orden DDS de reto/juntas.py).
"""
import argparse
import csv
import os
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402

N = 27


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int)
    ap.add_argument("--segundos", type=float, default=10.0)
    ap.add_argument("--nombre", default="estado")
    args = ap.parse_args()

    dominio, interfaz = config.red("sim" if args.sim else "robot")
    if args.dominio is not None:
        dominio = args.dominio
    os.makedirs(config.DATOS, exist_ok=True)
    ruta = os.path.join(config.DATOS, f"estado_{time.strftime('%Y%m%d_%H%M%S')}_{args.nombre}.csv")

    filas, lock = [], threading.Lock()
    t0 = time.monotonic()

    def al_recibir(msg: LowState_):
        imu = msg.imu_state
        f = [time.monotonic() - t0, msg.mode_machine, msg.tick, *imu.rpy, *imu.gyroscope]
        f += [msg.motor_state[i].q for i in range(N)]
        f += [msg.motor_state[i].dq for i in range(N)]
        f += [msg.motor_state[i].tau_est for i in range(N)]
        with lock:
            filas.append(f)

    print(f"DDS: dominio {dominio}, interfaz {interfaz}. Solo lectura. Grabando {args.segundos:.0f} s...")
    ChannelFactoryInitialize(dominio, interfaz)
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(al_recibir, 10)
    time.sleep(args.segundos)
    with lock:
        datos = list(filas)
    if not datos:
        sys.exit("No llego rt/lowstate: revisa dominio e interfaz.")
    cab = ["t", "mode_machine", "tick", "roll", "pitch", "yaw", "gx", "gy", "gz"]
    cab += [f"q{i}" for i in range(N)] + [f"dq{i}" for i in range(N)] + [f"tau{i}" for i in range(N)]
    with open(ruta, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cab)
        w.writerows(datos)
    print(f"{len(datos)} mensajes ({len(datos) / args.segundos:.0f} Hz) en {ruta}")


if __name__ == "__main__":
    main()
