"""Metricas del PDF §9 para el nivel 1, desde los registros de cada tirada (datos/nivel1_<fecha>/).

    ./pc.sh herramientas/metricas.py datos/nivel1_20261207_*            # varias tiradas: una fila por tirada + total
    ./pc.sh herramientas/metricas.py datos/nivel1_X --regla 0.8 1.1 0.6 0.9 --pasos 0 --intervenciones 0

En el robot, el error de la yema se MIDE CON REGLA (PDF §9): --regla con un valor (cm) por diana, en el orden en
que las toco. Los pasos se cuentan con las huellas (--pasos); si no se da, se usa el supervisor (una junta de la
pierna que se movio mas de supervisor.paso_deg). En el gemelo, el error y los pasos salen de su verdad (arbitro).

Escribe <tirada>/metricas.json y, con varias tiradas, imprime la tabla en Markdown (para el informe).
"""
import argparse
import csv
import json
import os
import re
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402


def tiempos_por_diana(eventos):
    """Segundos por diana: desde "diana i: mano ... sobre la diana" hasta la siguiente diana o el final."""
    marcas = [(t, int(m.group(1))) for t, txt in eventos
              for m in [re.match(r"diana (\d+): (mano|por arriba)", txt)] if m]
    fin = [t for t, txt in eventos if "pose de espera" in txt or "salida segura" in txt.lower()]
    out = {}
    for k, (t, i) in enumerate(marcas):
        if i in out:
            continue
        t1 = next((tt for tt, ii in marcas[k + 1:] if ii != i), None)
        if t1 is None:
            t1 = next((tt for tt in fin if tt > t), t)
        out[i] = round(t1 - t, 1)
    return out


def una(carpeta, args, cfg):
    with open(os.path.join(carpeta, "resumen.json")) as f:
        r = json.load(f)
    res = r.get("resultados") or []
    sup = r.get("supervisor") or {}
    mx = sup.get("maximos") or {}
    v = r.get("verdad_gemelo") or {}
    arb = v.get("arbitro") or {}
    m = {"tirada": os.path.basename(carpeta.rstrip("/")), "camara": r.get("camara"),
         "dianas_vistas": r.get("dianas"), "con_plan": r.get("con_plan"), "intentadas": len(res),
         "contacto_detectado": sum(1 for x in res if x.get("contacto")),
         "fuerza_contacto_max_gf": max([x.get("fuerza_max_gf") or 0 for x in res], default=None)}
    # Error de la yema
    if args.regla:
        e = np.array(args.regla, float)
        m.update(error_cm_medio=float(e.mean()), error_cm_max=float(e.max()), error_fuente="regla")
    elif v.get("toques"):
        e = np.array([t["error_cm"] for t in v["toques"] if t["f_max_gf"] >= 20 and "error_cm" in t])
        if len(e):
            m.update(error_cm_medio=float(e.mean()), error_cm_max=float(e.max()), error_fuente="gemelo (verdad)")
    # Pasos, giro, fuerza por dedo
    if args.pasos is not None:
        m.update(pasos=args.pasos, pasos_fuente="huellas")
    elif arb:
        m.update(pasos=int(arb["paso_max_cm"] >= 5.0), pie_movido_cm=round(arb["paso_max_cm"], 1),
                 pasos_fuente="gemelo (verdad)")
    elif mx:
        m.update(pasos=int(mx.get("pierna_deg", 0) > cfg["supervisor"]["paso_deg"]),
                 pierna_max_deg=round(mx.get("pierna_deg", 0), 2), pasos_fuente="supervisor (juntas de la pierna)")
    if mx:
        m.update(yaw_max_deg=round(mx.get("dyaw_deg", 0), 2), roll_max_deg=round(mx.get("roll_deg", 0), 2),
                 pitch_max_deg=round(mx.get("pitch_deg", 0), 2), seguimiento_max_deg=round(mx.get("seguimiento_deg", 0), 2),
                 fuerza_max_por_dedo_gf={k: [round(x) for x in vv] for k, vv in mx.get("fuerza_gf", {}).items()})
    if arb:
        m["contactos_no_previstos"] = arb.get("contactos_no_previstos")
    elif args.contactos is not None:
        m["contactos_no_previstos"] = args.contactos
    m["salida_segura"] = sup.get("motivo_salida_segura")
    m["intervenciones"] = args.intervenciones if args.intervenciones is not None else int(bool(r.get("error")))
    ev = [(float(t), txt) for t, txt in r.get("eventos") or []]
    m["tiempo_por_diana_s"] = tiempos_por_diana(ev)
    m["tiempo_total_s"] = round(ev[-1][0], 1) if ev else None
    with open(os.path.join(carpeta, "metricas.json"), "w") as f:
        json.dump(m, f, indent=1)
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tiradas", nargs="+", help="carpetas datos/nivel1_<fecha>")
    ap.add_argument("--regla", type=float, nargs="+", help="error de la yema medido con regla (cm), una por diana")
    ap.add_argument("--pasos", type=int, help="pasos contados con las huellas")
    ap.add_argument("--contactos", type=int, help="contactos no previstos con la mesa (observados)")
    ap.add_argument("--intervenciones", type=int, help="intervenciones del instructor")
    args = ap.parse_args()
    if len(args.tiradas) > 1 and (args.regla or args.pasos is not None):
        ap.error("--regla / --pasos son de UNA tirada")
    cfg = config.cargar()
    filas = [una(c, args, cfg) for c in args.tiradas if os.path.exists(os.path.join(c, "resumen.json"))]
    cab = ["tirada", "vistas", "tocadas", "error medio / max (cm)", "fuerza max (gf)", "pasos", "yaw max (°)",
           "no previstos", "salida segura", "tiempo (s)"]
    print("| " + " | ".join(cab) + " |")
    print("|" + "---|" * len(cab))
    for m in filas:
        err = (f"{m['error_cm_medio']:.2f} / {m['error_cm_max']:.2f}" if "error_cm_medio" in m else "—")
        print(f"| {m['tirada']} | {m['dianas_vistas']} | {m['contacto_detectado']}/{m['intentadas']} | {err} | "
              f"{m['fuerza_contacto_max_gf'] or 0:.0f} | {m.get('pasos', '—')} | {m.get('yaw_max_deg', '—')} | "
              f"{m.get('contactos_no_previstos', '—')} | {m['salida_segura'] or 'no'} | {m['tiempo_total_s']} |")
    if len(filas) > 1:
        e = [m["error_cm_max"] for m in filas if "error_cm_max" in m]
        print(f"\nTotal: {len(filas)} tiradas; dianas tocadas {sum(m['contacto_detectado'] for m in filas)} de "
              f"{sum(m['intentadas'] for m in filas)}; error max {max(e) if e else float('nan'):.2f} cm; "
              f"pasos {sum(m.get('pasos', 0) or 0 for m in filas)}; salidas seguras "
              f"{sum(1 for m in filas if m['salida_segura'])}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
