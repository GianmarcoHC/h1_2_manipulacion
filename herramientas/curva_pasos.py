"""PDF §6.3.1: curva de pasos y giro frente a la duracion del movimiento del brazo. MUEVE EL BRAZO.

El mismo movimiento (pose de espera -> mano sobre el fondo de la mesa, a 12 cm, palma abajo -> pose de espera) hecho
en 8, 10, 20 y 30 s (el PDF dice 5, pero el minimo de seguridad es 8). Durante cada uno, y 3 s despues, el supervisor
mide: giro del cuerpo, cambio de roll/pitch, cuanto se aparta la junta de pierna que mas se mueve (un paso) y el
error de seguimiento del brazo. Si algo pasa de los limites de seguridad: salida segura (y queda en la curva).

Necesita el robot DE PIE con los BRAZOS PRESTADOS (arnes.py: [e], [v], [p]) y el servidor de camara (el supervisor
vigila la camara; con --sin-camara no).

    ./ejecutar.sh herramientas/curva_pasos.py --robot --lado izquierda           # pide MOVER
    ./pc.sh herramientas/curva_pasos.py --sim --duraciones 8 20                  # gemelo

Salida en datos/curva_<fecha>/: curva.json, curva.csv y curva.png. Con ella se eligen las duraciones del nivel
(config: nivel1.t_*_s, calibracion.t_mover_s) y el presupuesto de tiempo (§6.3.2).
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np
import pinocchio as pin

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.brazos import ClienteBrazos, puerto_de  # noqa: E402
from reto.cinematica import Cinematica, rotacion  # noqa: E402
from reto.graficas import grafica  # noqa: E402
from reto.supervisor import SalidaSegura, Supervisor  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--lado", choices=("izquierda", "derecha"), default="izquierda")
    ap.add_argument("--duraciones", type=float, nargs="+", default=[8, 10, 20, 30])
    ap.add_argument("--repeticiones", type=int, default=1)
    ap.add_argument("--objetivo", type=float, nargs=3, metavar=("X", "Y", "ALTO"),
                    help="mano en (x, y) del torso a ALTO sobre la mesa (por defecto 0.50, +-0.20, 0.12)")
    ap.add_argument("--puerto-camara", type=int)
    args = ap.parse_args()

    cfg = config.cargar()
    cin = Cinematica(cfg)
    s = 1.0 if args.lado == "izquierda" else -1.0
    x, y, alto = args.objetivo or (0.50, 0.20 * s, 0.12)
    z = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"] + alto
    esp = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    sl = slice(0, 7) if args.lado == "izquierda" else slice(7, 14)
    q_obj, ok, ep, _ = cin.ik(args.lado, pin.SE3(rotacion([1, 0, -0.2], [0, 0, -1]), np.array([x, y, z])),
                              np.array([-0.5, 0.2 * s, 0, 1.0, 0, 0, 0]))
    if not ok:
        print(f"Sin IK para ({x}, {y}, {z:.3f}) (error {ep * 1000:.0f} mm): otro --objetivo")
        return 1
    q_lejos = esp.copy()
    q_lejos[sl] = q_obj
    salida = os.path.join(config.DATOS, "curva_" + time.strftime("%Y%m%d_%H%M%S") + ("_sim" if args.sim else ""))
    os.makedirs(salida)
    brazos = ClienteBrazos(puerto_de(cfg, args.dominio if args.sim else None, args.sim))
    e = brazos.estado()
    if not (e["prestados"] and e["de_pie"]):
        print("Hace falta el robot DE PIE con los brazos PRESTADOS (arnes.py: [e], [v], [p])")
        return 1
    sup = Supervisor(cfg, "sim" if args.sim else "robot", args.dominio if args.sim else None, brazos, {},
                     args.puerto_camara or cfg["camara"]["puerto"], salida)
    if args.robot:
        palabra = cfg["seguridad"]["palabra_confirmacion"]
        if input(f"El brazo {args.lado} va a moverse ({len(args.duraciones) * args.repeticiones * 2} movimientos). "
                 f"Escribe {palabra} para seguir: ").strip() != palabra:
            print("No confirmado.")
            return 1
    filas, error = [], None
    try:
        sup.empezar()

        def tramo(q14, T, nombre):
            r = brazos.mover(q14, T)
            if not r.get("ok"):
                raise SalidaSegura(f"el cuerpo no acepta el movimiento: {r.get('error')}")
            m0 = sup.comprobar(nombre, args.lado)
            ref_r, ref_p = m0.get("roll_deg", 0.0), m0.get("pitch_deg", 0.0)
            mx = {"giro": 0.0, "droll": 0.0, "dpitch": 0.0, "pierna": 0.0, "seguimiento": 0.0}
            t_fin, quieto = time.monotonic() + 4 * r["duracion"] + 3, None
            while time.monotonic() < t_fin:
                m = sup.comprobar(nombre, args.lado)
                mx["giro"] = max(mx["giro"], abs(m.get("dyaw_deg", 0.0)))
                mx["droll"] = max(mx["droll"], abs(m.get("roll_deg", ref_r) - ref_r))
                mx["dpitch"] = max(mx["dpitch"], abs(m.get("pitch_deg", ref_p) - ref_p))
                mx["pierna"] = max(mx["pierna"], m.get("pierna_deg", 0.0))
                mx["seguimiento"] = max(mx["seguimiento"], m.get("seguimiento_deg", 0.0))
                if not m["cuerpo"]["moviendo"]:
                    quieto = quieto or time.monotonic()
                    if time.monotonic() - quieto >= 3.0:          # 3 s despues de llegar
                        break
                time.sleep(0.02)
            return r["duracion"], mx

        for rep in range(args.repeticiones):
            for T in args.duraciones:
                for nombre, q in (("ida", q_lejos), ("vuelta", esp)):
                    Tr, mx = tramo(q, T, f"{T:.0f} s {nombre}")
                    fila = {"pedida_s": T, "real_s": round(Tr, 2), "tramo": nombre, "repeticion": rep + 1,
                            **{f"{k}_max_deg": round(v, 3) for k, v in mx.items()}}
                    filas.append(fila)
                    print(f"  {T:4.0f} s ({Tr:4.1f} s reales) {nombre:6s}: giro {mx['giro']:.2f}°, pierna "
                          f"{mx['pierna']:.2f}°, pitch {mx['dpitch']:.2f}°, roll {mx['droll']:.2f}°", flush=True)
    except SalidaSegura as ex:
        error = str(ex)
    except KeyboardInterrupt:
        error = "Ctrl+C"
    finally:
        if error:
            sup.salida_segura(error, cin, esp)
        else:
            brazos.devolver()
        sup.cerrar()
    if filas:
        with open(os.path.join(salida, "curva.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(filas[0]))
            w.writeheader()
            w.writerows(filas)
        Ts = sorted({f["pedida_s"] for f in filas})
        peor = {k: [max(f[k] for f in filas if f["pedida_s"] == T) for T in Ts]
                for k in ("giro_max_deg", "pierna_max_deg", "dpitch_max_deg", "droll_max_deg")}
        grafica(os.path.join(salida, "curva.png"),
                [("giro del cuerpo", Ts, peor["giro_max_deg"]), ("junta de pierna (paso si > 5)", Ts,
                 peor["pierna_max_deg"]), ("cambio de pitch", Ts, peor["dpitch_max_deg"]),
                 ("cambio de roll", Ts, peor["droll_max_deg"])],
                f"Curva de pasos: brazo {args.lado} a ({x:.2f}, {y:+.2f}) y vuelta", "duracion pedida (s)", "grados")
        res = {"lado": args.lado, "objetivo": [x, y, alto], "duraciones": Ts, "peor_por_duracion": peor,
               "salida_segura": error, "filas": filas}
        with open(os.path.join(salida, "curva.json"), "w") as f:
            json.dump(res, f, indent=1)
        print(f"Curva en {salida} (curva.png)")
    return 0 if not error else 1


if __name__ == "__main__":
    sys.exit(main())
