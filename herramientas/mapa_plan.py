"""Mapa de PLAN de la mano izquierda (modo solo izquierda): en que puntos de la mesa sale el plan COMPLETO de cada
objeto (llegar, bajar, coger con SU agarre, levantar y llevarlo a SU bandeja de la ronda: A o B). No mueve nada.

    ./pc.sh herramientas/mapa_plan.py                       # rejilla de 2 cm, giro 0 y 45 grados
    ./pc.sh herramientas/mapa_plan.py --paso 0.03

Mas exigente que mapa_alcance.py (que solo mira si la mano llega a la altura de agarre): aqui cuentan la altura de
cada objeto, su agarre (alfa, psi, dz), la subida y el camino a la bandeja. Salida: datos/mapa_plan_<fecha>/mapa.png
(un panel por objeto: verde = plan con los dos giros, amarillo = con uno, rojo = ninguno; los cuadrados son las
bandejas A y B; la linea gris, x = 0.36: por debajo la camara real no ve) y resumen.json.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import agarre, config, mesa  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.objetos import Objeto  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--paso", type=float, default=0.02)
    ap.add_argument("--z-mesa", type=float, default=-0.08, help="altura del tablero en el torso (robot 11 dic: -0.08)")
    a = ap.parse_args()
    cfg = config.cargar()
    c2 = cfg["nivel2"]
    si = c2.get("solo_izquierda") or {}
    rondas = si.get("rondas") or [["cubo", "esfera"], ["prisma", "cilindro"]]
    destino = {o: letra for ronda in rondas for letra, o in zip("AB", ronda)}
    cin, ch = Cinematica(cfg), Choques(cfg)
    q0 = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])[:7]
    ban = mesa.bandejas(cfg)
    xs = np.arange(0.34, 0.60 + 1e-9, a.paso)
    ys = np.arange(-0.22, 0.26 + 1e-9, a.paso)
    tabla = c2["objetos"]
    res = {}
    t0 = time.time()
    for nombre, letra in destino.items():
        ref = tabla[nombre]
        ori = 1 if nombre == "prisma" and cfg["escena"].get("prisma_de_pie") and ref.get("orientaciones") else 0
        dims = dict(ref, **ref["orientaciones"][0]) if ori else ref
        c = dict(c2)
        bo = cfg["escena"].get("bandeja_por_objeto", {}).get(nombre)
        if bo:
            c["borde_bandeja"] = bo["alto"]
        m = np.zeros((len(xs), len(ys)), int)
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                for giro in (0.0, 45.0):
                    o = Objeto(nombre, (x, y, a.z_mesa + dims["alto"] / 2), giro, dims["alto"], dims["ancho"],
                               dims["largo"], 0, 0, 1, 1, (0, 0), {}, ori)
                    p, _ = agarre.planificar(cin, ch, "izquierda", o, ref, ban[letra], a.z_mesa, q0, c)
                    m[i, j] += p is not None
        res[nombre] = {"bandeja": letra, "mapa": m.tolist()}
        ok = m > 0
        print(f"{nombre:9s} -> {letra}: plan en {ok.sum()}/{ok.size} puntos; x {xs[ok.any(1)].min() if ok.any() else 0:.2f}-"
              f"{xs[ok.any(1)].max() if ok.any() else 0:.2f}  y {ys[ok.any(0)].min() if ok.any() else 0:+.2f}.."
              f"{ys[ok.any(0)].max() if ok.any() else 0:+.2f}  ({time.time() - t0:.0f} s)", flush=True)
    # Imagen: x hacia arriba (lejos del robot), y hacia la izquierda del robot a la IZQUIERDA de la imagen
    esc = 14
    paneles = []
    for nombre, r in res.items():
        m = np.array(r["mapa"])
        img = np.full((len(xs) * esc, len(ys) * esc, 3), 255, np.uint8)
        for i in range(len(xs)):
            for j in range(len(ys)):
                col = {2: (80, 200, 80), 1: (60, 220, 230), 0: (90, 90, 230)}[int(m[i, j])]
                v, u = (len(xs) - 1 - i) * esc, (len(ys) - 1 - j) * esc
                img[v + 1:v + esc, u + 1:u + esc] = col

        def pix(x, y):
            return (int((ys[-1] - y) / a.paso * esc + esc / 2), int((xs[-1] - x) / a.paso * esc + esc / 2))
        for letra in ("A", "B"):
            bx, by = ban[letra]
            h = cfg["escena"]["bandeja"]["lado"] / 2
            cv2.rectangle(img, pix(bx + h, by + h), pix(bx - h, by - h), (0, 0, 0), 2)
            cv2.putText(img, letra, pix(bx, by), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
        cv2.line(img, pix(0.36, ys[0]), pix(0.36, ys[-1]), (120, 120, 120), 2)
        cv2.line(img, pix(xs[0], 0.0), pix(xs[-1], 0.0), (200, 200, 200), 1)
        cv2.putText(img, f"{nombre} -> {r['bandeja']}", (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
        paneles.append(img)
    salida = os.path.join(config.DATOS, "mapa_plan_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(salida)
    cv2.imwrite(os.path.join(salida, "mapa.png"), np.hstack([np.pad(p, ((4, 4), (4, 4), (0, 0)), constant_values=255)
                                                          for p in paneles]))
    json.dump({"xs": xs.round(3).tolist(), "ys": ys.round(3).tolist(), "z_mesa": a.z_mesa, "objetos": res},
              open(os.path.join(salida, "resumen.json"), "w"), indent=0)
    print(f"Guardado en {salida} (mapa.png: arriba = lejos del robot, izquierda de la imagen = izquierda del robot)")


if __name__ == "__main__":
    main()
