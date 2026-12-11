"""Evaluar la deteccion de objetos sobre las SERIES de fotos etiquetadas (foto_objetos.py --serie). Sin robot.

    ./pc.sh herramientas/evaluar_deteccion.py                         # todas las datos/serie_*
    ./pc.sh herramientas/evaluar_deteccion.py datos/serie_X --detalle # cada foto fallida con lo que mide de cada objeto

La etiqueta de cada foto (el nombre de su carpeta: NNN_cubo_esfera) dice que objetos hay en la mesa. Una foto esta
BIEN si los nombres reconocidos son exactamente esos (los "?" no cuentan como error, pero se cuentan). Por objeto: cuantas
veces se reconoce cuando esta. Sobran: nombres que no estan en la etiqueta (p. ej. un trozo de la esfera llamado "cubo").
"""
import argparse
import collections
import contextlib
import glob
import io
import os
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, dianas, mesa, objetos  # noqa: E402
from reto.camara import FuenteDataset  # noqa: E402


def fotos(carpetas):
    for raiz in carpetas:
        for d in sorted(glob.glob(os.path.join(raiz, "[0-9][0-9][0-9]_*"))):
            yield d, os.path.basename(d).split("_", 1)[1]


def evaluar(cfg, carpetas, camara="provisional", detalle=False, salida=print):
    nombres = set(cfg["nivel2"]["objetos"])
    excl = None
    try:
        from reto.cinematica import Cinematica
        excl = objetos.excluir_manos(Cinematica(cfg), np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"]), cfg)
    except Exception:  # noqa: BLE001
        pass
    R, t = mesa.pose_camara(cfg, camara)
    tot, fallos = collections.Counter(), []
    for d, etiqueta in fotos(carpetas):
        verdad = set(etiqueta.split("_")) & nombres
        if not verdad:
            continue
        f = FuenteDataset(d)
        fs = []
        while (y := f.siguiente()) is not None:
            fs.append(y)
        with contextlib.redirect_stderr(io.StringIO()), np.errstate(all="ignore"):
            pl, _ = dianas._plano(fs, cfg, R, t)
            res = objetos.detectar(fs, cfg, R, t, excluir=excl, plano=pl) if pl is not None else None
        tot["fotos"] += 1
        if res is None:
            tot["sin mesa"] += 1
            fallos.append((d, verdad, []))
            continue
        vistos = [o.nombre for o in res.objetos]
        nombrados = [v for v in vistos if v in nombres]
        bien = set(nombrados) == verdad and len(nombrados) == len(verdad)
        tot["BIEN" if bien else "mal"] += 1
        for n in verdad:
            tot[f"{n} visto"] += n in nombrados
            tot[f"{n} total"] += 1
        tot["sobran"] += sum(1 for v in nombrados if v not in verdad) + max(0, len(nombrados) - len(set(nombrados)))
        tot["?"] += vistos.count("?")
        if not bien:
            fallos.append((d, verdad, res.objetos))
    salida(f"\nFOTOS BIEN: {tot['BIEN']}/{tot['fotos']}   (sin mesa {tot['sin mesa']}, nombres que sobran {tot['sobran']}, "
           f"trozos '?' {tot['?']})")
    for n in sorted(nombres):
        if tot[f"{n} total"]:
            salida(f"  {n:9s} reconocido {tot[f'{n} visto']}/{tot[f'{n} total']}")
    if detalle:
        for d, verdad, objs in fallos:
            salida(f"- {os.path.relpath(d, RAIZ)}  (hay: {' '.join(sorted(verdad))})")
            for o in objs:
                c = getattr(o, "coste", {}) or {}
                salida(f"    {o.nombre:8s} conf {o.confianza:.2f}  x {o.p[0]:.2f} y {o.p[1]:+.2f}  alto {o.alto * 100:4.1f} "
                       f"ancho {o.ancho * 100:4.1f} largo {o.largo * 100:4.1f}  tono {o.tono:3.0f} sat {o.saturacion:3.0f}  "
                       f"n {o.n_puntos}  {' '.join(f'{k}={v}' for k, v in c.items() if k != 'coste')}")
    return tot


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("carpetas", nargs="*", help="series (por defecto todas las datos/serie_*)")
    ap.add_argument("--camara", choices=mesa.POSES, default="provisional")
    ap.add_argument("--detalle", action="store_true")
    a = ap.parse_args()
    carpetas = a.carpetas or sorted(glob.glob(os.path.join(config.DATOS, "serie_*")))
    evaluar(config.cargar(), carpetas, a.camara, a.detalle)


if __name__ == "__main__":
    main()
