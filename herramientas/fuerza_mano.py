"""PDF §6.4.2 y §6.4.4: fuerza REAL de un dedo frente a FORCE_SET, con la bascula. MUEVE UN DEDO (no los brazos).

Para cada FORCE_SET pedido (100, 200, 400, 800 gf; nunca mas de seguridad.force_set_max_gf): el dedo cierra contra la
bascula, se espera a que se pare, se leen FORCE_ACT y el tactil (suma de la yema y la punta del indice) y se pide
la lectura de la bascula (gramos). Despues se abre. Responde: cuanto se pasa el firmware de FORCE_SET, que dice
FORCE_ACT frente a la bascula, y cuanto marca el tactil por gramo (los umbrales de contacto del nivel 1).

Montaje: robot colgado o de pie, mano quieta; la bascula sujeta (por una persona o sobre un soporte) de forma que el
dedo, al cerrarse, apriete el plato con la yema.

    ./ejecutar.sh herramientas/fuerza_mano.py --robot --lado izquierda               # indice; pide MOVER
    ./ejecutar.sh herramientas/fuerza_mano.py --robot --lado derecha --dedo 2         # medio
    ./pc.sh herramientas/fuerza_mano.py --sim --sin-bascula                          # gemelo (sin bascula)

Salida en datos/fuerza_<lado>_<fecha>/: fuerza.csv, fuerza.json y fuerza.png.
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.graficas import grafica  # noqa: E402
from reto.mano import ABIERTA, ANGLE_ACT, DOF, FORCE_ACT, Mano, con_signo  # noqa: E402


def leer(m, dedo, n=10):
    fs, ts, angs = [], [], []
    for _ in range(n):
        fs.append(float(con_signo(m._leer(FORCE_ACT, 6))[dedo]))
        angs.append(float(con_signo(m._leer(ANGLE_ACT, 6))[dedo]))
        if dedo == 3:
            punta, yema = m.tactil_indice()
            ts.append(float(punta.sum() + yema.sum()))
        time.sleep(0.05)
    return float(np.median(fs)), (float(np.median(ts)) if ts else float("nan")), float(np.median(angs))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--lado", choices=("izquierda", "derecha"), required=True)
    ap.add_argument("--dedo", type=int, default=3, help="DOF: 0 menique, 1 anular, 2 medio, 3 indice, 4 pulgar")
    ap.add_argument("--fuerzas", type=float, nargs="+", default=[100, 200, 400, 800])
    ap.add_argument("--sin-bascula", action="store_true", help="no preguntar la bascula (prueba)")
    args = ap.parse_args()

    cfg = config.cargar()
    tope = cfg["seguridad"]["force_set_max_gf"]
    if max(args.fuerzas) > tope:
        print(f"FORCE_SET maximo {tope} gf (PDF §10)")
        return 1
    m = Mano(args.lado, sim=args.sim, dominio=args.dominio)
    if not m.conectar():
        print(f"Sin la mano {args.lado} ({m.ip}:{m.puerto})")
        return 1
    salida = os.path.join(config.DATOS, f"fuerza_{args.lado}_" + time.strftime("%Y%m%d_%H%M%S")
                          + ("_sim" if args.sim else ""))
    os.makedirs(salida)
    if args.robot:
        palabra = cfg["seguridad"]["palabra_confirmacion"]
        if input(f"El dedo {DOF[args.dedo]} de la mano {args.lado} va a cerrarse contra la bascula. Escribe {palabra} "
                 "para seguir: ").strip() != palabra:
            print("No confirmado.")
            return 1
    filas = []
    try:
        m.preforma(ABIERTA, min(args.fuerzas), 300)
        m.esperar(ABIERTA)
        f0, t0, _ = leer(m, args.dedo)
        print(f"Reposo (abierto): FORCE_ACT {f0:.0f} gf, tactil {t0:.0f}", flush=True)
        for F in args.fuerzas:
            cerrar = [-1] * 6
            cerrar[args.dedo] = 0
            m.fuerza_max(F)                                   # FORCE_SET antes de cerrar (PDF §5)
            m.velocidad(300)
            m.angulos(cerrar)
            time.sleep(2.5)
            fa, ta, ang = leer(m, args.dedo)
            bas = float("nan")
            if not args.sin_bascula:
                r = input(f"  FORCE_SET {F:.0f} gf: FORCE_ACT {fa - f0:.0f} gf, angulo {ang:.0f}. Bascula (g, ENTER si "
                          "no): ").strip()
                bas = float(r) if r else float("nan")
            filas.append({"force_set_gf": F, "force_act_gf": round(fa - f0, 1), "bascula_g": bas,
                          "tactil_suma": round(ta - t0, 1), "angulo": ang,
                          "exceso_firmware_%": round(100 * (bas - F) / F, 1) if np.isfinite(bas) else None})
            print(f"  FORCE_SET {F:.0f}: FORCE_ACT {fa - f0:.0f} gf, bascula {bas:.0f} g, tactil +{ta - t0:.0f}",
                  flush=True)
            abrir = [-1] * 6
            abrir[args.dedo] = 1000
            m.angulos(abrir)
            time.sleep(1.5)
    except KeyboardInterrupt:
        print("Ctrl+C")
    finally:
        try:
            m.preforma(ABIERTA, min(args.fuerzas), 300)
        except Exception:  # noqa: BLE001
            pass
        m.cerrar()
    if filas:
        with open(os.path.join(salida, "fuerza.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(filas[0]))
            w.writeheader()
            w.writerows(filas)
        Fs = [r["force_set_gf"] for r in filas]
        grafica(os.path.join(salida, "fuerza.png"),
                [("FORCE_SET (pedida)", Fs, Fs), ("FORCE_ACT", Fs, [r["force_act_gf"] for r in filas]),
                 ("bascula", Fs, [r["bascula_g"] for r in filas])],
                f"Mano {args.lado}, dedo {DOF[args.dedo]}", "FORCE_SET (gf)", "gf / g")
        b = [(r["bascula_g"], r["tactil_suma"]) for r in filas if np.isfinite(r["bascula_g"])]
        res = {"lado": args.lado, "dedo": DOF[args.dedo], "filas": filas,
               "tactil_por_g": (round(float(np.polyfit([x for x, _ in b], [y for _, y in b], 1)[0]), 3)
                                if len(b) >= 2 and args.dedo == 3 else None)}
        with open(os.path.join(salida, "fuerza.json"), "w") as f:
            json.dump(res, f, indent=1)
        print(f"En {salida}. Tactil por gramo: {res['tactil_por_g']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
