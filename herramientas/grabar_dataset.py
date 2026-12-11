"""Graba fotogramas del servidor de camara en un dataset (solo camara: no mueve nada).

    ./camara.sh                     # (o ./camara.sh sim en la laptop)
    ./ejecutar.sh herramientas/grabar_dataset.py --nombre mesa_vacia --n 20
    ./pc.sh herramientas/grabar_dataset.py --nombre prueba --n 5        # contra la camara virtual

Carpeta datos/dataset_<fecha>_<nombre>/: meta.json (intrinsecos, origen, nota) y f<n>.npz por fotograma
(color BGR, profundidad en mm alineada al color, n y tiempos). Se lee con reto.camara.FuenteDataset, con la
misma interfaz que la camara en vivo. Tambien guarda vista.png (color y profundidad del ultimo) para mirarlo.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.camara import FuenteServidor, guardar  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", required=True)
    ap.add_argument("--n", type=int, default=10, help="fotogramas a guardar")
    ap.add_argument("--cada", type=int, default=1, help="guardar uno de cada estos (para espaciarlos)")
    ap.add_argument("--nota", default="", help="texto libre que se guarda en meta.json")
    args = ap.parse_args()

    fuente = FuenteServidor(config.cargar()["camara"]["puerto"])
    meta = dict(fuente.meta())
    sim = str(meta.get("origen", "")).startswith("gemelo")
    carpeta = os.path.join(config.DATOS, f"dataset_{time.strftime('%Y%m%d_%H%M%S')}_{args.nombre}"
                           + ("_sim" if sim else ""))
    os.makedirs(carpeta)
    meta.update({"nombre": args.nombre, "nota": args.nota, "fecha": time.strftime("%Y-%m-%d %H:%M:%S")})
    with open(os.path.join(carpeta, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=1, ensure_ascii=False)
    guardados, vistos, ultimo = 0, 0, None
    while guardados < args.n:
        f = fuente.siguiente()
        if f is None:
            sys.exit("El servidor de camara no da fotogramas (./camara.sh estado)")
        vistos += 1
        if vistos % args.cada:
            continue
        guardar(carpeta, f)
        guardados, ultimo = guardados + 1, f
        print(f"  {guardados}/{args.n}: fotograma {f.n}, profundidad valida {f.validos() * 100:.0f} %", flush=True)
    fuente.cerrar()
    try:
        import cv2
        p = cv2.applyColorMap(cv2.convertScaleAbs(ultimo.prof, alpha=255 / 2000), cv2.COLORMAP_JET)
        cv2.imwrite(os.path.join(carpeta, "vista.png"), np.hstack([ultimo.color, p]))
    except ImportError:
        pass
    print(f"Dataset en {carpeta}")


if __name__ == "__main__":
    main()
