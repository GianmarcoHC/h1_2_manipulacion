"""Ver en vivo lo que ve el robot: la camara de la cabeza (color y profundidad) en el navegador.

    ./pc.sh herramientas/ver_camara.py                       # gemelo: http://localhost:5002
    ./ejecutar.sh herramientas/ver_camara.py                 # ROBOT: http://192.168.0.143:5002 desde la laptop
    ... --dianas --camara provisional                        # con las dianas detectadas encima (nivel 1)
    ... --objetos --camara provisional                       # con los objetos detectados encima (nivel 2), cada ~1.5 s
    ... --nivel4 --camara provisional                        # NIVEL 4: objetos + la cruz del centro elegida + los
                                                             # puntos intermedios (verde libre, naranja ocupado)

Lee del servidor de camara (./camara.sh o ./camara.sh sim), que admite varios clientes: se puede tener abierto a
la vez que medir_mesa.py o nivel1.py. No mueve nada. Ctrl+C para terminar.

Pensado para no molestar al control en el PC4: prioridad baja (nice 10: si falta CPU, arnes va primero) y como
mucho --fps imagenes por segundo (10; la camara da 30). El control no depende de este programa ni lo espera.

A la izquierda el color; a la derecha la profundidad (cerca = calido, lejos = frio, negro = sin dato). Arriba:
numero de fotograma, edad (cuanto hace que lo saco la camara), fotogramas por segundo y validos de profundidad.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reto import config, mesa  # noqa: E402
from reto.camara import FuenteServidor  # noqa: E402
from medir_mesa import Vista  # noqa: E402


def profundidad_en_color(prof, escala, z_min=0.3, z_max=1.5):
    z = prof.astype(np.float32) * escala
    n = np.clip((z - z_min) / (z_max - z_min), 0, 1)
    img = cv2.applyColorMap((255 * (1 - n)).astype(np.uint8), cv2.COLORMAP_JET)
    img[prof == 0] = 0
    return img


def _texto(img, s, pos, color=(255, 255, 255), esc=0.5):
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, esc, color, 1, cv2.LINE_AA)


def dibujar_aruco(img, cfg):
    """Cada ArUco con su ID y el sitio que le da la config: verde los de la mesa (lejana_izq...), celeste los del
    dorso de las manos (calibracion.ids), rojo los que no estan en la config."""
    a = cfg["escena"]["aruco"]
    sitio = {v: k for k, v in a["ids"].items()}
    manos = {v: f"mano {k}" for k, v in cfg["calibracion"]["ids"].items()}   # los del dorso de las manos (Hito 2)
    for ident, (uv, esq) in mesa.detectar_aruco(img, a["diccionario"]).items():
        col = (0, 255, 0) if ident in sitio else (255, 200, 0) if ident in manos else (0, 0, 255)
        sitio_ = sitio.get(ident) or manos.get(ident) or "? (no esta en la config)"
        cv2.polylines(img, [np.asarray(esq, np.int32).reshape(-1, 1, 2)], True, col, 2)
        _texto(img, f"ID {ident} {sitio_}", (int(uv[0]) - 40, int(uv[1]) + 34), col, 0.5)
    return img


def dibujar_nivel4(img, cfg, R, t, res_o, res_d, med):
    """NIVEL 4: las cruces vistas (rojo), la del CENTRO que usaria nivel2.py --nivel4 (magenta, grande), el centro del
    tablero (blanco) y los puntos intermedios donde se gira el objeto (verde = libre, naranja = ocupado)."""
    from reto import dianas, geometria
    c4 = cfg["nivel4"]
    img = dianas.dibujar(img, res_d)
    n = np.asarray(res_o.normal_torso, float)

    def px(xy):
        z = res_o.z_mesa_torso - (n[0] * xy[0] + n[1] * xy[1]) / n[2]
        uv, dentro = geometria.proyectar(np.array([[xy[0], xy[1], z]]), R, t, cfg)
        return (int(uv[0, 0]), int(uv[0, 1])) if dentro[0] else None

    centro = mesa.centro_tablero(cfg, med)
    p = px(centro)
    if p:
        cv2.drawMarker(img, p, (255, 255, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
    d, dist = dianas.cruz_central(res_d.dianas, res_o.objetos, centro, c4.get("cruz_buscar_m", 0.10))
    y_txt = img.shape[0] - 46
    if d is None:
        _texto(img, f"NIVEL 4: {dist} (x = centro del tablero)", (8, y_txt), (0, 0, 255), 0.55)
        cruz = None
    else:
        cruz = d.p[:2]
        u, v = int(round(d.uv[0])), int(round(d.uv[1]))
        cv2.circle(img, (u, v), 22, (255, 0, 255), 3)
        _texto(img, f"NIVEL 4: cruz en ({cruz[0]:.3f}, {cruz[1]:+.3f}), a {dist * 100:.1f} cm del centro del tablero",
               (8, y_txt), (255, 0, 255), 0.55)
    libre_m = c4.get("intermedio_libre_m", 0.10)
    libres, fuera = 0, 0
    for xy in c4.get("intermedios", []):
        P = mesa.a_mesa_medida(cfg, xy, med)
        zP = res_o.z_mesa_torso - (n[0] * P[0] + n[1] * P[1]) / n[2]
        vis, (u, v) = geometria.visible(P, zP, R, t, cfg, c4.get("intermedio_margen_px", 50))
        if not vis:
            fuera += 1                                  # nivel2.py no lo usa: alli no se volveria a ver bien
            if 0 <= u < img.shape[1] and 0 <= v < img.shape[0]:
                cv2.circle(img, (int(u), int(v)), 9, (150, 150, 150), 2)
                _texto(img, "borde", (int(u) + 11, int(v) + 4), (150, 150, 150), 0.4)
            continue
        # (el objeto que se va a girar tambien cuenta aqui; nivel2.py no lo cuenta si es el que esta encima)
        ocupado = any(np.hypot(P[0] - o.p[0], P[1] - o.p[1]) < libre_m for o in res_o.objetos) or (
            cruz is not None and np.hypot(P[0] - cruz[0], P[1] - cruz[1]) < libre_m)
        libres += not ocupado
        q = px(P)
        if q:
            cv2.circle(img, q, 9, (0, 140, 255) if ocupado else (0, 220, 0), 2)
    _texto(img, f"intermedios libres {libres}/{len(c4.get('intermedios', []))} (verde libre, naranja ocupado"
                + (f"; {fuera} gris: en el borde o fuera de la imagen, no se usa" if fuera else "") + ")",
           (8, y_txt + 20), (255, 255, 255), 0.45)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", type=int, help="puerto del servidor de camara (por defecto el de config)")
    ap.add_argument("--vista", type=int, default=5002, help="puerto HTTP del navegador")
    ap.add_argument("--sin-profundidad", action="store_true", help="solo el color (menos CPU y menos red)")
    ap.add_argument("--fps", type=float, default=10.0, help="imagenes por segundo como mucho (menos = menos CPU)")
    ap.add_argument("--dianas", action="store_true", help="detectar y dibujar las dianas (cada ~1 s)")
    ap.add_argument("--objetos", action="store_true", help="detectar y dibujar los objetos del nivel 2 (cada ~1.5 s), "
                    "como nivel2.py: nombre, confianza y (x, y) en el torso; en rojo los que estan demasiado al fondo")
    ap.add_argument("--camara", choices=mesa.POSES, default="provisional", help="--dianas/--objetos: pose de la camara")
    ap.add_argument("--nivel4", action="store_true", help="NIVEL 4: objetos + cruces; marca la cruz del centro del "
                    "tablero que usaria nivel2.py --nivel4 y los puntos intermedios (libres u ocupados)")
    ap.add_argument("--aruco", action="store_true", help="dibujar los ArUco con su ID y su sitio segun la config "
                    "(con --dianas siempre)")
    args = ap.parse_args()

    try:
        os.nice(10)                                   # el control (arnes, nivel1) tiene prioridad sobre el visor
    except OSError:
        pass
    cfg = config.cargar()
    if args.nivel4:                                   # objetos y cruces, cada ~1.5 s, con la misma eleccion que nivel2
        args.objetos, args.dianas = True, False
    fuente = FuenteServidor(args.puerto or cfg["camara"]["puerto"])
    vista = Vista(args.vista, refresco_ms=150)
    print(f"Camara en vivo en http://<esta maquina>:{args.vista} (en el robot: http://192.168.0.143:{args.vista}). "
          "Ctrl+C para terminar.", flush=True)
    R = t = None
    if args.dianas:
        from reto import dianas
        R, t = mesa.pose_camara(cfg, args.camara)
    if args.objetos:
        from reto import dianas as _dianas, objetos
        R, t = mesa.pose_camara(cfg, args.camara)
        try:
            from reto.cinematica import Cinematica
            excl = objetos.excluir_manos(Cinematica(cfg), np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"]), cfg)
        except Exception as e:  # noqa: BLE001
            print(f"(sin excluir las manos: {e!r})")
            excl = None
        x_lejos = cfg["nivel2"].get("x_comodo_max", 0.50)
    res, t_dianas, recientes = None, 0.0, []
    res_o, t_obj = None, 0.0
    res_d, med_n4 = None, None
    if args.nivel4:
        from reto import dianas as dianas_n4
    t_fps, n_fps, fps = time.monotonic(), 0, 0.0
    try:
        while True:
            try:
                f = fuente.siguiente()
            except OSError:
                fuente.reiniciar()
                time.sleep(0.5)
                continue
            if f is None:
                continue
            ahora = time.monotonic()
            if ahora - getattr(main, "_t_ultima", 0.0) < 1.0 / args.fps:
                continue                              # se salta fotogramas: como mucho --fps
            main._t_ultima = ahora
            n_fps += 1
            if ahora - t_fps >= 1.0:
                fps, n_fps, t_fps = n_fps / (ahora - t_fps), 0, ahora
            img = f.color.copy()
            if args.aruco or args.dianas:
                img = dibujar_aruco(img, cfg)
            if args.dianas:
                recientes = (recientes + [f])[-3:]
                if ahora - t_dianas >= 1.0:
                    res = dianas.detectar(recientes, cfg, R, t)
                    t_dianas = ahora
                if res is not None:
                    img = dianas.dibujar(img, res)
                    if not res.ok:
                        _texto(img, f"dianas: {res.motivo}", (8, 44), (0, 0, 255))
            if args.objetos:
                recientes = (recientes + [f])[-3:]
                if ahora - t_obj >= 1.5:
                    pl, motivo = _dianas._plano(recientes, cfg, R, t)
                    res_o = objetos.detectar(recientes, cfg, R, t, excluir=excl, plano=pl) if pl is not None else motivo
                    if args.nivel4 and pl is not None:
                        res_d, med_n4 = dianas_n4.detectar(recientes, cfg, R, t), pl[3]
                    t_obj = time.monotonic()
                if isinstance(res_o, str):
                    _texto(img, f"no se ve la mesa: {res_o}", (8, 44), (0, 0, 255))
                elif res_o is not None:
                    img = objetos.dibujar(img, res_o)
                    if args.nivel4 and res_d is not None:
                        img = dibujar_nivel4(img, cfg, R, t, res_o, res_d, med_n4)
                    for k, o in enumerate(res_o.objetos):
                        lejos = o.p[0] > x_lejos
                        _texto(img, f"{o.nombre:8s} conf {o.confianza:.2f}  x {o.p[0]:.2f} y {o.p[1]:+.2f}  alto "
                                    f"{o.alto * 100:.1f}  sat {o.saturacion:.0f} tono {o.tono:.0f}" + ("  DEMASIADO AL FONDO" if lejos else ""),
                               (8, 44 + 18 * k), (0, 0, 255) if lejos or o.nombre == "?" else (0, 255, 0))
            texto = (f"#{f.n}  edad {f.edad() * 1000:.0f} ms  {fps:.1f} fps  profundidad valida {f.validos() * 100:.0f} %"
                     + (f"  dianas {len(res.dianas)}" if res is not None else ""))
            cv2.putText(img, texto, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, texto, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            if not args.sin_profundidad:
                escala = float(f.meta.get("escala_prof_m", 0.001))
                p = profundidad_en_color(f.prof, escala)
                if p.shape[:2] != img.shape[:2]:
                    p = cv2.resize(p, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
                img = np.hstack([img, p])
            vista.poner(img)
    except KeyboardInterrupt:
        pass
    finally:
        fuente.cerrar()
    return 0


if __name__ == "__main__":
    sys.exit(main())
