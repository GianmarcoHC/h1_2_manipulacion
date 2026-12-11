"""Foto de los objetos para comprobar la PERCEPCION (solo camara: no mueve nada).

    ./ejecutar.sh herramientas/foto_objetos.py --nombre cubo_suelto           # robot (con ./camara.sh antes)
    ./ejecutar.sh herramientas/foto_objetos.py --nombre en_bandejas --bandejas  # objetos DENTRO de las bandejas
    ./pc.sh herramientas/foto_objetos.py --nombre prueba                       # gemelo (camara virtual)
    ./pc.sh herramientas/foto_objetos.py --dataset datos/fotos_<...>           # repetir la percepcion sin camara
    ./ejecutar.sh herramientas/foto_objetos.py --serie cubo                    # SERIE para entrenar la deteccion: una
        foto por Enter (escribe lo que hay en la mesa, p. ej. "cubo" o "cubo esfera", o Enter = lo mismo que antes;
        q = fin); cada una en datos/serie_<fecha>/NNN_<lo que hay>/

Guarda en datos/fotos_<fecha>_<nombre>/:
  - f*.npz + meta.json: los fotogramas (color y profundidad), para repetir la percepcion en la laptop sin el robot;
  - color.png, profundidad.png y anotada.png (cada objeto con su nombre, confianza y posicion; las bandejas
    dibujadas donde las espera el programa);
  - bandeja_<X>.png: un recorte ampliado de cada bandeja;
  - objetos.json: lo que la percepcion ve de cada objeto (posicion, giro, medidas, color, confianza, costes) frente a la
    tabla nivel2.objetos.
Se supone el robot DE PIE con los brazos en la pose de espera (las manos se excluyen con el modelo). --bandejas: no
excluye las bandejas (sus bordes pueden salir como objetos "?": es para ver si el objeto se distingue dentro).
"""
import argparse
import copy
import json
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, dianas, mesa, objetos  # noqa: E402
from reto.camara import FuenteDataset, FuenteServidor, guardar  # noqa: E402


def proyectar(p_torso, R, t, meta):
    """Punto del torso -> pixel (u, v) con la pose de la camara (R, t: optico -> torso)."""
    pc = R.T @ (np.asarray(p_torso, float) - t)
    if pc[2] <= 0:
        return None
    return (int(round(meta["fx"] * pc[0] / pc[2] + meta["cx"])), int(round(meta["fy"] * pc[1] / pc[2] + meta["cy"])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", default="foto")
    ap.add_argument("--n", type=int, default=5, help="fotogramas (la profundidad se promedia)")
    ap.add_argument("--camara", choices=mesa.POSES, default="provisional", help="pose de la camara en el torso")
    ap.add_argument("--puerto", type=int)
    ap.add_argument("--dataset", help="carpeta grabada (de esta herramienta o de grabar_dataset.py): sin camara")
    ap.add_argument("--bandejas", action="store_true", help="no excluir las bandejas (objetos dentro de ellas)")
    ap.add_argument("--nota", default="")
    ap.add_argument("--serie", metavar="ETIQUETA", help="varias fotos seguidas (Enter entre una y otra) con lo que hay "
                    "en la mesa como etiqueta")
    a = ap.parse_args()
    cfg = config.cargar()
    if not a.serie:
        return una(a, cfg)
    raiz = os.path.join(config.DATOS, f"serie_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(raiz)
    etiqueta, k = a.serie, 0
    print(f"SERIE en {raiz}. Mueve los objetos entre foto y foto (posicion, giro, cerca/lejos).")
    while True:
        t = input(f"\n[{k + 1}] En la mesa: '{etiqueta}'. Enter = foto; escribe otra etiqueta (p. ej. 'cubo esfera') "
                  "para cambiarla; q = terminar: ").strip()
        if t.lower() == "q":
            break
        if t:
            etiqueta = t
        k += 1
        a.nombre = f"{k:03d}_" + "_".join(etiqueta.split())
        a.nota = etiqueta
        try:
            una(a, cfg, os.path.join(raiz, a.nombre))
        except SystemExit as e:
            print(f"  (foto {k} fallida: {e})")
    print(f"\n{k} fotos en {raiz}. Traerlas: ./desplegar.sh --traer")
    return 0


def una(a, cfg, carpeta_fija=None):
    import cv2

    # 1. Fotogramas
    if a.dataset:
        fuente = FuenteDataset(a.dataset)
    else:
        fuente = FuenteServidor(a.puerto or cfg["camara"]["puerto"])
    meta = dict(fuente.meta())
    fs, t_fin = [], time.monotonic() + 20
    while len(fs) < a.n and time.monotonic() < t_fin:
        f = fuente.siguiente()
        if f is None:
            if a.dataset:
                break
            continue
        fs.append(f)
    fuente.cerrar()
    if not fs:
        sys.exit("sin fotogramas (./camara.sh estado)")
    sim = str(meta.get("origen", "")).startswith("gemelo")
    carpeta = a.dataset if a.dataset else carpeta_fija or os.path.join(
        config.DATOS, f"fotos_{time.strftime('%Y%m%d_%H%M%S')}_{a.nombre}" + ("_sim" if sim else ""))
    if not a.dataset:
        os.makedirs(carpeta)
        meta.update({"nombre": a.nombre, "nota": a.nota, "fecha": time.strftime("%Y-%m-%d %H:%M:%S"),
                     "camara": a.camara, "bandejas_incluidas": a.bandejas})
        with open(os.path.join(carpeta, "meta.json"), "w", encoding="utf-8") as fm:
            json.dump(meta, fm, indent=1, ensure_ascii=False)
        for f in fs:
            guardar(carpeta, f)

    # 2. Percepcion (la misma que nivel2.py)
    R, t = mesa.pose_camara(cfg, a.camara)
    cfg_p = copy.deepcopy(cfg)
    if a.bandejas:
        cfg_p["escena"]["bandeja"]["lado"] = -10.0           # sin zona de exclusion alrededor de las bandejas
    pl, motivo = dianas._plano(fs, cfg_p, R, t)
    if pl is None:
        sys.exit(f"no se ve la mesa: {motivo}")
    excl = None
    try:
        from reto.cinematica import Cinematica
        q_espera = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
        excl = objetos.excluir_manos(Cinematica(cfg), q_espera, cfg)
    except Exception as e:                                  # sin pinocchio: sin excluir las manos
        print(f"(sin excluir las manos: {e!r})")
    res = objetos.detectar(fs, cfg_p, R, t, excluir=excl, plano=pl)

    # 3. Imagenes
    color = fs[-1].color
    cv2.imwrite(os.path.join(carpeta, "color.png"), color)
    prof = cv2.applyColorMap(cv2.convertScaleAbs(fs[-1].prof, alpha=255 / 2000), cv2.COLORMAP_JET)
    cv2.imwrite(os.path.join(carpeta, "profundidad.png"), prof)
    img = objetos.dibujar(color, res)
    n = np.asarray(res.normal_torso, float)
    lado = cfg["escena"]["bandeja"]["lado"]
    recortes = {}
    for letra, (bx, by) in mesa.bandejas(cfg).items():
        z = res.z_mesa_torso - (n[0] * bx + n[1] * by) / n[2]
        esq = [proyectar((bx + sx * lado / 2, by + sy * lado / 2, z), R, t, meta)
               for sx, sy in ((-1, -1), (-1, 1), (1, 1), (1, -1))]
        if any(e is None for e in esq):
            continue
        cv2.polylines(img, [np.array(esq, np.int32)], True, (0, 255, 255), 1)
        c = proyectar((bx, by, z), R, t, meta)
        dueno = [k for k, v in cfg["nivel2"].get("bandejas", {}).items() if v == letra]
        cv2.putText(img, f"{letra} {dueno[0] if dueno else ''}", (c[0] - 20, c[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (0, 255, 255), 1)
        us, vs = [e[0] for e in esq], [e[1] for e in esq]
        u0, u1 = max(0, min(us) - 25), min(color.shape[1], max(us) + 25)
        v0, v1 = max(0, min(vs) - 40), min(color.shape[0], max(vs) + 15)
        if u1 > u0 and v1 > v0:
            rec = cv2.resize(img[v0:v1, u0:u1], None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
            cv2.imwrite(os.path.join(carpeta, f"bandeja_{letra}.png"), rec)
            recortes[letra] = [u0, v0, u1, v1]
    cv2.imwrite(os.path.join(carpeta, "anotada.png"), img)

    # 4. Lo que ve frente a la tabla
    tabla = cfg["nivel2"]["objetos"]
    lista = []
    print(f"\nMesa a z {res.z_mesa_torso:.3f} en el torso; {len(res.objetos)} objetos ({a.camara}):")
    print(f"  {'objeto':9s} {'x':>6s} {'y':>7s} {'giro':>5s} {'alto':>5s} {'ancho':>5s} {'largo':>5s}  tono  sat  conf"
          f"   tabla (alto x ancho x largo, tono, sat)")
    for o in res.objetos:
        ref = tabla.get(o.nombre, {})
        print(f"  {o.nombre:9s} {o.p[0]:6.3f} {o.p[1]:+7.3f} {o.giro_deg:+5.0f} {o.alto * 100:5.1f} {o.ancho * 100:5.1f} "
              f"{o.largo * 100:5.1f}  {o.tono:4.0f} {o.saturacion:4.0f}  {o.confianza:.2f}   "
              + (f"{ref['alto'] * 100:.1f} x {ref['ancho'] * 100:.1f} x {ref['largo'] * 100:.1f} cm, {ref.get('tono')}, "
                 f"{ref.get('saturacion')}" if ref else "-"))
        lista.append({"nombre": o.nombre, "p": [round(float(v), 4) for v in o.p], "giro_deg": round(o.giro_deg, 1),
                      "alto_cm": round(o.alto * 100, 1), "ancho_cm": round(o.ancho * 100, 1),
                      "largo_cm": round(o.largo * 100, 1), "tono": round(o.tono, 1), "saturacion": round(o.saturacion, 1),
                      "confianza": round(o.confianza, 2), "n_puntos": o.n_puntos, "uv": list(o.uv),
                      "coste": {k: round(float(v), 2) for k, v in (o.coste or {}).items()}})
    for uv, mot in res.descartados[:10]:
        print(f"  descartado en {uv}: {mot}")
    with open(os.path.join(carpeta, "objetos.json"), "w", encoding="utf-8") as fo:
        json.dump({"camara": a.camara, "z_mesa_torso": res.z_mesa_torso, "normal": list(res.normal_torso),
                   "objetos": lista, "descartados": [[list(map(int, uv)), m] for uv, m in res.descartados],
                   "recortes_bandejas": recortes}, fo, indent=1, ensure_ascii=False)
    print(f"\nGuardado en {carpeta} (anotada.png, bandeja_*.png, objetos.json)")


if __name__ == "__main__":
    main()
