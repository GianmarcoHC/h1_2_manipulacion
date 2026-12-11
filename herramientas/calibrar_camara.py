"""Hito 2: calibrar la camara respecto del torso con los ArUco del dorso de las manos (reto/calibracion.py).

Necesita el robot DE PIE con los BRAZOS PRESTADOS (arnes.py: [e], [v] y [p]) y el servidor de camara. Las manos
llevan el ArUco 0 (izquierda) y 1 (derecha) en el dorso (config: calibracion).

    ./pc.sh herramientas/calibrar_camara.py --sim --camara-inicial nominal          # gemelo
    ./ejecutar.sh herramientas/calibrar_camara.py --robot                            # ROBOT (pide MOVER)
    ./pc.sh herramientas/calibrar_camara.py --resolver datos/calibracion_<fecha>    # recalcular sin mover
    ... --solo-poses                                   # generar las poses y comprobarlas, sin mover

Que hace: genera ~15 poses por mano con el dorso hacia la camara (alcanzables, sin choques, con el marcador en la
imagen); lleva cada mano a cada pose (8 s, la otra en la pose de espera), espera quieta, lee las juntas MEDIDAS y
3 fotogramas, y anota el centro del marcador y su profundidad. Al final: brazos a la espera, ajuste por minimos
cuadrados y fichero de calibracion con fecha y error residual:
    datos/calibracion_<fecha>/calibracion.json   (y datos/calibracion.json: la que usa --camara calibracion)
Duracion: ~5 min. Ctrl+C: los brazos se detienen donde estan y se devuelven; se resuelve con lo que haya.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import calibracion as cal, config, mesa  # noqa: E402
from reto.brazos import ClienteBrazos, esperar_movimiento, puerto_de  # noqa: E402
from reto.mano import conectadas  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.supervisor import SalidaSegura, Supervisor  # noqa: E402



class Parar(Exception):
    pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group()
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--camara-inicial", choices=("nominal", "referencia", "provisional"),
                    help="punto de partida del ajuste (por defecto la provisional si existe, si no la nominal)")
    ap.add_argument("--puerto-camara", type=int)
    ap.add_argument("--por-mano", type=int, help="poses por mano (por defecto config: calibracion.poses_por_mano)")
    ap.add_argument("--solo-poses", action="store_true", help="generar y comprobar las poses, sin mover")
    ap.add_argument("--resolver", metavar="CARPETA", help="recalcular con las muestras guardadas, sin mover")
    args = ap.parse_args()

    cfg = config.cargar()
    c = cfg["calibracion"]
    inicial = args.camara_inicial or ("provisional" if os.path.exists(os.path.join(config.DATOS, mesa.CAMARA_PROVISIONAL))
                                      else "nominal")
    R0, t0 = mesa.pose_camara(cfg, inicial)
    cin = Cinematica(cfg)

    if args.resolver:
        with open(os.path.join(args.resolver, "muestras.json")) as f:
            d = json.load(f)
        mus = [cal.Muestra(**m) for m in d["muestras"]]
        res = cal.resolver(mus, cfg, cin, R0, t0, d["meta"])
        comparar_consignas(res, mus, cfg, cin, R0, t0, d["meta"])
        informe(res, cal.guardar(res, args.resolver), d["meta"], inicial)
        return 0
    if not (args.sim or args.robot):
        ap.error("--sim o --robot")

    salida = os.path.join(config.DATOS, "calibracion_" + time.strftime("%Y%m%d_%H%M%S") + ("_sim" if args.sim else ""))
    os.makedirs(salida)
    brazos = ClienteBrazos(puerto_de(cfg, args.dominio if args.sim else None, args.sim))
    from reto.camara import FuenteServidor
    fuente = FuenteServidor(args.puerto_camara or cfg["camara"]["puerto"])
    esp = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    t_lat = [0.0]

    def latido():
        if time.monotonic() - t_lat[0] >= 0.3 and not args.solo_poses:
            t_lat[0] = time.monotonic()
            brazos.latido()

    sup = None

    def estado():
        if sup is not None and sup.ref is not None:
            sup.comprobar("calibrando")
        e = brazos.estado()
        if e.get("congelado") or e.get("amortiguado"):
            raise Parar("el cuerpo esta congelado o amortiguado")
        if not e.get("prestados"):
            raise Parar("los brazos no estan prestados (arnes.py: [p])")
        return e

    def mover(q14, texto):
        r = brazos.mover(q14, c["t_mover_s"])
        if not r.get("ok"):
            raise Parar(f"el cuerpo no acepta el movimiento ({texto}): {r.get('error')}")
        esperar_movimiento(estado, r["duracion"], args.sim)

    def fotos(n):
        fs, t_fin = [], time.monotonic() + 10
        while len(fs) < n and time.monotonic() < t_fin:
            f = fuente.siguiente()
            latido()
            if f is not None:
                fs.append(f)
        return fs

    # Mesa medida con la camara inicial (para los choques): plano y marco
    fs = fotos(5)
    if not fs:
        print("Sin fotogramas de la camara (./camara.sh)")
        return 1
    meta = fs[0].meta
    med = mesa.medir(fs, cfg, R0, t0)
    mesa_med = {}
    if med.ok and med.centro is not None:
        n = np.array([-math.tan(math.radians(med.incl_pitch_deg)), -math.tan(math.radians(med.incl_roll_deg)), 1.0])
        n /= np.linalg.norm(n)
        z = med.z_mesa_torso - (n[0] * med.centro[0] + n[1] * med.centro[1]) / n[2]   # bajo el centro de la mesa
        mesa_med = {"centro": med.centro, "yaw_deg": med.yaw_deg, "normal": n, "z": z}
    ch = Choques(cfg, mesa_med)
    t_g = time.monotonic()
    LADOS = conectadas(cfg)          # solo las manos montadas: sin mano no hay marcador en el dorso
    por_mano = args.por_mano or (cfg["calibracion"]["poses_por_mano"] * (2 if len(LADOS) == 1 else 1))
    if len(LADOS) == 1:
        print(f"Solo la mano {LADOS[0]} (config red.manos.conectadas): {por_mano} poses con ella.", flush=True)
    poses = cal.generar_poses(cfg, cin, ch, R0, t0, por_mano, latido=latido, lados=LADOS)
    print(f"Camara inicial: {inicial}. Poses: {', '.join(f'{k} {len(v)}' for k, v in poses.items())} "
          f"({time.monotonic() - t_g:.1f} s).", flush=True)
    with open(os.path.join(salida, "poses.json"), "w") as f:
        json.dump({k: [q.tolist() for q in v] for k, v in poses.items()}, f)
    if args.solo_poses:
        print(f"Poses en {salida}/poses.json")
        return 0

    mus, error, movido = [], None, False
    brazos.pedir(intentos=10, orden="estado")                 # ~5 s: que arnes conteste antes de empezar
    sup = Supervisor(cfg, "sim" if args.sim else "robot", args.dominio if args.sim else None, brazos, {},
                     args.puerto_camara or cfg["camara"]["puerto"], salida)
    try:
        e = estado()
        if not e["de_pie"]:
            raise Parar("el robot no esta de pie")
        if args.robot:
            palabra = cfg["seguridad"]["palabra_confirmacion"]
            if input(f"Los brazos van a moverse ({sum(len(v) for v in poses.values())} poses, ~5 min). "
                     f"Escribe {palabra} para seguir: ").strip() != palabra:
                raise Parar("no confirmado")
        if med.ok:
            sup.usar_mesa(R0, t0, mesa.plano_torso(med))
        sup.empezar()
        movido = True
        for lado in LADOS:
            sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
            for i, q in enumerate(poses[lado]):
                q14 = esp.copy()
                q14[sl] = q
                mover(q14, f"{lado} {i + 1}")
                t_fin = time.monotonic() + c["t_quieto_s"]
                while time.monotonic() < t_fin:
                    latido()
                    time.sleep(0.05)
                est = estado()
                q_med = np.array(est["q_med"])[sl]
                m = cal.muestra(lado, q_med, fotos(c["fotos_por_pose"]), cfg, np.array(est["q_obj"])[sl])
                if m is None:
                    print(f"  {lado} {i + 1}/{len(poses[lado])}: NO se ve el marcador {c['ids'][lado]}", flush=True)
                else:
                    mus.append(m)
                    print(f"  {lado} {i + 1}/{len(poses[lado])}: marcador en ({m.uv[0]:.0f}, {m.uv[1]:.0f}) px, "
                          f"a {m.z:.3f} m", flush=True)
            mover(esp, "pose de espera")
    except (Parar, SalidaSegura) as ex:
        error = str(ex)
        print(f"PARADA: {error}", flush=True)
    except KeyboardInterrupt:
        error = "Ctrl+C"
    except Exception as ex:  # noqa: BLE001
        error = repr(ex)
    finally:
        if error is not None and movido:
            sup.salida_segura(error, cin, esp, c["t_mover_s"])       # PDF §10: congelar, subir, espera, devolver
        else:
            try:
                brazos.devolver()
                print("Brazos devueltos al operador.", flush=True)
            except IOError:
                pass
        sup.cerrar()
        fuente.cerrar()
        with open(os.path.join(salida, "muestras.json"), "w") as f:
            json.dump({"muestras": [m.__dict__ for m in mus], "meta": meta, "camara_inicial": inicial,
                       "error": error}, f, indent=1)
    if len(mus) < 8:
        print(f"Solo {len(mus)} muestras: no se calibra (hacen falta >= 8; mejor 30)")
        return 1
    res = cal.resolver(mus, cfg, cin, R0, t0, meta)
    comparar_consignas(res, mus, cfg, cin, R0, t0, meta)
    informe(res, cal.guardar(res, salida), meta, inicial)
    return 0 if error is None else 1


def comparar_consignas(res, mus, cfg, cin, R0, t0, meta):
    """PDF §6.1.4: la misma calibracion con las CONSIGNAS en vez de las juntas medidas. La diferencia es lo que el
    brazo cede (gravedad, 5 grados corto...): calibrar con consignas lo esconderia dentro de la camara."""
    if not any(m.q_obj is not None for m in mus):
        return
    import pinocchio as pin
    rc = cal.resolver(mus, cfg, cin, R0, t0, meta, usar="consignas")
    dq = [np.degrees(np.abs(np.array(m.q) - np.array(m.q_obj))).max() for m in mus if m.q_obj is not None]
    res["con_consignas"] = {
        "residuo_px_medio": rc["residuo_px_medio"], "residuo_mm_medio": rc["residuo_mm_medio"],
        "camara_difiere_mm": float(np.linalg.norm(np.array(rc["t"]) - np.array(res["t"])) * 1000),
        "camara_difiere_grados": float(np.degrees(np.linalg.norm(pin.log3(np.array(rc["R"]) @ np.array(res["R"]).T)))),
        "consigna_menos_medida_max_grados": float(max(dq)), "consigna_menos_medida_media_grados": float(np.mean(dq))}
    k = res["con_consignas"]
    print(f"Con las CONSIGNAS (§6.1.4): residuo {k['residuo_px_medio']:.2f} px; la camara saldria "
          f"{k['camara_difiere_mm']:.1f} mm y {k['camara_difiere_grados']:.2f} grados distinta; consigna - medida "
          f"hasta {k['consigna_menos_medida_max_grados']:.1f} grados (media {k['consigna_menos_medida_media_grados']:.1f}).")


def informe(res, ruta, meta, inicial):
    print(f"\nCalibracion con {res['n_poses']} muestras ({res['n_por_mano']}): residuo {res['residuo_px_medio']:.2f} px "
          f"(max {res['residuo_px_max']:.2f}), {res['residuo_mm_medio'] or float('nan'):.1f} mm "
          f"(max {res['residuo_mm_max'] or float('nan'):.1f}).")
    print(f"Camara en el torso: t = {np.round(res['t'], 4).tolist()}; cambio desde la {inicial}: "
          f"{res['cambio_desde_inicial']['mm']:.1f} mm y {res['cambio_desde_inicial']['grados']:.2f} grados.")
    print(f"Centro de los marcadores en la muneca: "
          f"{ {k: np.round(v, 4).tolist() for k, v in res['centro_marcador_muneca'].items()} }")
    v = meta.get("camara_verdadera_torso")
    if v:
        import pinocchio as pin
        Rv, tv = np.array(v["R"]), np.array(v["t"])
        print(f"GEMELO: error frente a la camara verdadera {np.linalg.norm(np.array(res['t']) - tv) * 1000:.1f} mm y "
              f"{math.degrees(np.linalg.norm(pin.log3(np.array(res['R']) @ Rv.T))):.2f} grados.")
    print(f"Guardada en {ruta} (usar con --camara calibracion).")


if __name__ == "__main__":
    sys.exit(main())
