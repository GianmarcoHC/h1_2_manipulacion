"""PDF §6.4.4: ¿como se detecta el contacto con la mesa al bajar? Compara, en cada bajada del nivel 1, cuando aparece
cada senal: un taxel del tactil, la suma del tactil, FORCE_ACT del indice y el error de seguimiento del brazo.
Solo lee registros (datos/nivel1_<fecha>/registro.csv).

    ./pc.sh herramientas/analizar_contacto.py datos/nivel1_20261207_*

Para cada bajada: el instante en que cada senal pasa su umbral (config nivel1; seguimiento: +1 grado sobre su valor
al empezar a bajar), relativo al primero; y el valor de cada una cuando salto el contacto. Al final, cual aparece
antes y cuantas veces. Escribe contacto.json en cada carpeta.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402

SENALES = ("taxel", "suma", "fuerza", "seguimiento")


def bajadas(ruta):
    with open(ruta) as f:
        filas = [r for r in csv.DictReader(f) if r.get("fase") == "bajando"]
    por = {}
    for r in filas:
        por.setdefault(r["diana"], []).append(r)
    return por


def num(r, k):
    try:
        return float(r.get(k, "nan"))
    except ValueError:
        return float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tiradas", nargs="+")
    ap.add_argument("--seguimiento-deg", type=float, default=1.0, help="umbral sobre el valor inicial")
    args = ap.parse_args()
    c = config.cargar()["nivel1"]
    umbral = {"taxel": c["umbral_tactil"], "suma": c["umbral_tactil_suma"], "fuerza": c["umbral_fuerza_gf"]}
    primeras = {k: 0 for k in SENALES}
    retrasos = {k: [] for k in SENALES}
    for carpeta in args.tiradas:
        ruta = os.path.join(carpeta, "registro.csv")
        if not os.path.exists(ruta):
            continue
        out = []
        for diana, filas in bajadas(ruta).items():
            if "tactil_suma" not in filas[0]:
                print(f"{carpeta}: registro antiguo (sin suma ni seguimiento)")
                break
            t = np.array([num(r, "t") for r in filas])
            v = {"taxel": np.array([num(r, "tactil_max") for r in filas]),
                 "suma": np.array([num(r, "tactil_suma") for r in filas]),
                 "fuerza": np.array([num(r, "fuerza_indice_gf") for r in filas]),
                 "seguimiento": np.array([num(r, "seguimiento_deg") for r in filas])}
            seg0 = np.nanmedian(v["seguimiento"][:5]) if np.isfinite(v["seguimiento"][:5]).any() else np.nan
            u = dict(umbral, seguimiento=seg0 + args.seguimiento_deg)
            cruce = {}
            for k in SENALES:
                idx = np.where(v[k] > u[k])[0]
                cruce[k] = float(t[idx[0]]) if len(idx) else None
            hay = [x for x in cruce.values() if x is not None]
            if not hay:
                out.append({"diana": diana, "sin_contacto": True})
                continue
            t0 = min(hay)
            fila = {"diana": diana, "retraso_s": {k: (round(x - t0, 3) if x is not None else None)
                                                  for k, x in cruce.items()},
                    "al_saltar": {k: round(float(v[k][np.argmin(np.abs(t - t0))]), 2) for k in SENALES}}
            for k, x in cruce.items():
                if x is not None:
                    retrasos[k].append(x - t0)
                    if x == t0:
                        primeras[k] += 1
            out.append(fila)
            print(f"{os.path.basename(carpeta.rstrip('/'))} diana {diana}: " + ", ".join(
                f"{k} {'+%.2f s' % (x - t0) if x is not None else 'no'}" for k, x in cruce.items()))
        with open(os.path.join(carpeta, "contacto.json"), "w") as f:
            json.dump({"umbrales": umbral, "bajadas": out}, f, indent=1)
    print("\nPrimera en saltar: " + ", ".join(f"{k} {n}" for k, n in primeras.items()))
    print("Retraso medio respecto de la primera: " + ", ".join(
        f"{k} {np.mean(r):.2f} s ({len(r)})" if r else f"{k} nunca" for k, r in retrasos.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
