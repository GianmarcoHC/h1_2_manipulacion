"""Medidas con el robot QUIETO (solo lectura: no mueve nada). Responde al PDF §6.1.2 y §6.1.5 y mide la deriva del
yaw de la IMU:

  1. Vibracion de la camara (§6.1.5): los centros de los ArUco de la mesa (fijos) en la imagen, en px y en mm sobre
     el tablero, durante --segundos (60). Con el robot de pie, lo que se mueven es lo que se mueve la cabeza.
  2. Ruido de la profundidad sobre el tablero vacio (§6.1.2): residuo del plano (espacial) y desviacion de cada
     pixel entre fotogramas (temporal), por distancia; profundidad valida.
  3. Deriva del yaw de la IMU: pendiente (grados/min) del yaw medido, comparada con el giro de la mesa visto por la
     camara (si el cuerpo no gira, la mesa no gira: lo que gira la IMU es deriva).

    ./ejecutar.sh herramientas/medir_quieto.py --camara calibracion          # robot: de pie, quieto, mesa vacia
    ./pc.sh herramientas/medir_quieto.py --sim --camara referencia          # gemelo

Salida en datos/quieto_<fecha>/: resumen.json, quieto.csv (por fotograma) y yaw.png (IMU frente a camara).
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, mesa  # noqa: E402
from reto.graficas import grafica  # noqa: E402


def ruido_temporal(fotogramas, plano_ok_px, escala):
    """Desviacion tipica (mm) de cada pixel del tablero entre fotogramas, por franjas de distancia."""
    P = np.stack([f.prof[plano_ok_px[:, 1], plano_ok_px[:, 0]].astype(float) * escala for f in fotogramas])
    P[P <= 0] = np.nan                                     # sin dato
    valido = np.isfinite(P).mean(axis=0) >= 0.8            # el pixel tiene dato en >= 80 % de los fotogramas
    if valido.sum() < 50:
        return {}
    z = np.nanmean(P[:, valido], axis=0)
    s = np.nanstd(P[:, valido], axis=0) * 1000
    out = {}
    for a, b in ((0.6, 0.8), (0.8, 1.0), (1.0, 1.2), (1.2, 1.5)):
        k = (z >= a) & (z < b)
        if k.sum() > 30:
            out[f"{a:.1f}-{b:.1f} m"] = round(float(np.median(s[k])), 2)
    out["todo"] = round(float(np.median(s)), 2)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group()
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--segundos", type=float, default=60.0)
    ap.add_argument("--camara", choices=mesa.POSES, default="calibracion")
    ap.add_argument("--puerto-camara", type=int)
    ap.add_argument("--sin-imu", action="store_true", help="no leer rt/lowstate (solo camara)")
    args = ap.parse_args()

    cfg = config.cargar()
    R, t = mesa.pose_camara(cfg, args.camara)
    from reto.camara import FuenteServidor
    fuente = FuenteServidor(args.puerto_camara or cfg["camara"]["puerto"])
    lector = None
    if not args.sin_imu:
        from reto.robot import LectorRobot
        lector = LectorRobot("sim" if args.sim else "robot", args.dominio if args.sim else None)
    salida = os.path.join(config.DATOS, "quieto_" + time.strftime("%Y%m%d_%H%M%S") + ("_sim" if args.sim else ""))
    os.makedirs(salida)

    # Mesa y plano con los primeros fotogramas
    fs0 = []
    while len(fs0) < 10:
        f = fuente.siguiente()
        if f is not None:
            fs0.append(f)
    meta = fs0[0].meta
    escala = float(meta.get("escala_prof_m", 0.001))
    med = mesa.medir(fs0, cfg, R, t)
    if not med.ok:
        print(f"No se encuentra la mesa: {med.motivo}")
        return 1
    plano = mesa.plano_torso(med)
    print(f"Mesa: d {med.d * 100:.1f} cm, plano a {med.z_mesa_torso:.3f} m en el torso, residuo "
          f"{med.plano_residuo_mm:.1f} mm. Midiendo {args.segundos:.0f} s: el robot QUIETO, nadie delante...",
          flush=True)
    # pixeles del tablero para el ruido temporal (rejilla, los que caen cerca del plano)
    P, UV = mesa.nube(fs0[0].prof, meta, 6, escala, con_pixeles=True)
    Pt = P @ R.T + t
    cerca = np.abs(Pt @ plano[0] - plano[0][2] * plano[1]) < 0.01
    px_tablero = UV[cerca].astype(int)

    ids = cfg["escena"]["aruco"]["ids"]
    filas, fotos = [], []
    t0 = time.monotonic()
    yaw0_imu = None
    while time.monotonic() - t0 < args.segundos:
        f = fuente.siguiente()
        if f is None:
            continue
        ahora = time.monotonic() - t0
        det = mesa.detectar_aruco(f.color, cfg["escena"]["aruco"]["diccionario"])
        fila = {"t": round(ahora, 3), "validos": round(f.validos(), 4)}
        for nombre, ident in ids.items():
            if ident in det:
                uv = det[ident][0]
                p = mesa.rayo_plano_torso(uv, meta, R, t, plano)
                fila.update({f"u{ident}": uv[0], f"v{ident}": uv[1]})
                if p is not None:
                    fila.update({f"x{ident}": p[0], f"y{ident}": p[1]})
        g = mesa.giro_mesa(f.color, meta, R, t, plano, cfg, det)
        fila["giro_mesa_deg"] = math.degrees(g) if g is not None else float("nan")
        if lector is not None:
            e = lector.estado()
            if e is not None:
                if yaw0_imu is None:
                    yaw0_imu = e.imu.yaw
                dy = (e.imu.yaw - yaw0_imu + math.pi) % (2 * math.pi) - math.pi
                fila.update(yaw_imu_deg=math.degrees(dy), roll_deg=math.degrees(e.imu.roll),
                            pitch_deg=math.degrees(e.imu.pitch))
        filas.append(fila)
        if len(fotos) < 30:
            fotos.append(f)
        print(f"\r{ahora:5.1f} s  {len(filas)} fotogramas  ArUco {sorted(det)}\033[K", end="", flush=True)
    print()
    fuente.cerrar()
    claves = sorted({k for fl in filas for k in fl}, key=lambda k: (k != "t", k))
    with open(os.path.join(salida, "quieto.csv"), "w", newline="") as fcsv:
        w = csv.DictWriter(fcsv, fieldnames=claves)
        w.writeheader()
        w.writerows(filas)

    def col(k):
        return np.array([fl.get(k, np.nan) for fl in filas], float)
    tt = col("t")
    res = {"fecha": time.strftime("%Y-%m-%d %H:%M:%S"), "segundos": args.segundos, "fotogramas": len(filas),
           "camara": args.camara, "mesa_d_cm": round(med.d * 100, 1),
           "profundidad_valida_media": round(float(np.nanmean(col("validos"))), 3),
           "ruido_profundidad": {"residuo_plano_mm": round(med.plano_residuo_mm, 2),
                                 "rango_m": med.prof_rango_m,
                                 "temporal_mm_por_distancia": ruido_temporal(fotos, px_tablero, escala)},
           "vibracion_camara": {}}
    for ident in sorted(ids.values()):
        u, v, x, y = col(f"u{ident}"), col(f"v{ident}"), col(f"x{ident}"), col(f"y{ident}")
        if np.isfinite(u).sum() < 5:
            continue
        r_px = np.hypot(u - np.nanmean(u), v - np.nanmean(v))
        r_mm = np.hypot(x - np.nanmean(x), y - np.nanmean(y)) * 1000
        res["vibracion_camara"][f"aruco_{ident}"] = {
            "visto_%": round(100 * np.isfinite(u).mean(), 1), "std_px": round(float(np.nanstd(r_px)), 3),
            "max_px": round(float(np.nanmax(r_px)), 3), "std_mm": round(float(np.nanstd(r_mm)), 2),
            "max_mm": round(float(np.nanmax(r_mm)), 2)}

    def pendiente(y):
        k = np.isfinite(y) & np.isfinite(tt)
        return float(np.polyfit(tt[k], y[k], 1)[0] * 60) if k.sum() > 10 else float("nan")
    gm, yi = col("giro_mesa_deg"), col("yaw_imu_deg")
    res["yaw"] = {"imu_deg_min": round(pendiente(yi), 3),
                  "cuerpo_por_camara_deg_min": round(-pendiente(gm), 3),
                  "deriva_imu_deg_min": round(pendiente(yi) + pendiente(gm), 3),
                  "giro_mesa_std_deg": round(float(np.nanstd(gm)), 3)}
    if np.isfinite(yi).any():
        res["inclinacion"] = {"roll_std_deg": round(float(np.nanstd(col("roll_deg"))), 3),
                              "pitch_std_deg": round(float(np.nanstd(col("pitch_deg"))), 3)}
    gm0 = gm - np.nanmean(gm[:10]) if np.isfinite(gm[:10]).any() else gm
    grafica(os.path.join(salida, "yaw.png"),
            [("yaw IMU", tt, yi), ("giro del cuerpo (camara)", tt, -gm0)],
            "Robot quieto: yaw de la IMU frente al giro visto por la camara", "tiempo (s)", "grados")
    with open(os.path.join(salida, "resumen.json"), "w") as fj:
        json.dump(res, fj, indent=1, default=str)
    print(json.dumps(res, indent=1, default=str))
    print(f"En {salida}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
