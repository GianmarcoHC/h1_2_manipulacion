"""Mapa de los datos que hay que recoger en el robot para los hitos, el nivel 1 y el informe: cuales estan ya en
datos/ y cuales faltan, con el comando que los produce. Solo lee.

    ./pc.sh herramientas/datos_pendientes.py              # despues de ./desplegar.sh --traer
    ./pc.sh herramientas/datos_pendientes.py --sim        # contando tambien las pruebas del gemelo (_sim)
"""
import argparse
import glob
import json
import os
import sys

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402

D = config.DATOS
EJ = "./ejecutar.sh herramientas/"


def carpetas(patron, sim):
    out = sorted(glob.glob(os.path.join(D, patron)), key=os.path.getmtime)
    return [c for c in out if sim or not c.rstrip("/").endswith("_sim")]


def leer_json(ruta):
    try:
        with open(ruta) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def nivel1(sim):
    """Tiradas del nivel 1 con su resumen."""
    out = []
    for c in carpetas("nivel1_*", sim):
        r = leer_json(os.path.join(c, "resumen.json"))
        if r is not None:
            out.append((c, r))
    return out


def comprobar(sim):
    cfg = config.cargar()
    items = []

    def item(hito, que, pdf, ok, detalle, comando):
        items.append((hito, que, pdf, ok, detalle, comando))

    est = carpetas("estado_*", sim)
    item("H0", "Altura de la pelvis de pie", "mapa §6.1.1", bool(est),
         f"{os.path.basename(est[-1])}; config: {cfg['cinematica']['altura_pelvis']} m" if est else
         f"config: {cfg['cinematica']['altura_pelvis']} m (del modelo)",
         EJ + "grabar_estado.py --robot --nombre de_pie  →  ./pc.sh herramientas/altura_pelvis.py <csv>")
    arn = [c for c in carpetas("arnes_*", sim) if os.path.exists(os.path.join(c, "registro.csv"))]
    item("H0", "Registro de pie en el arnés (inclinación, Hz)", "Hito 0", bool(arn),
         os.path.basename(arn[-1]) if arn else "", EJ + "arnes.py --robot")
    me = carpetas("mesa_*", sim)
    item("H1", "Mesa medida y colocada (d, lateral, giro)", "Hito 1", bool(me),
         os.path.basename(me[-1]) if me else "", EJ + "medir_mesa.py --camara provisional")
    prov = os.path.exists(os.path.join(D, "camara_provisional.json"))
    item("H1", "Cámara provisional (plano + regla)", "Hito 1", prov, "datos/camara_provisional.json" if prov else "",
         EJ + "medir_mesa.py --imu robot --ajustar-plano --regla D LAT GIRO")
    al = carpetas("alcance_*_calibracion", sim) + carpetas("alcance_*_provisional", sim)
    item("H1", "Mapa de alcance con la pelvis y la cámara medidas", "§6.1.1", bool(al),
         os.path.basename(al[-1]) if al else "",
         "./pc.sh herramientas/mapa_alcance.py --camara calibracion --d <d> --altura-pelvis <medida>")
    ds = carpetas("dataset_*mesa_vacia*", sim)
    item("H1", "Dataset de la mesa vacía (20 fotogramas)", "§6.1.2, pruebas", bool(ds),
         os.path.basename(ds[-1]) if ds else "", EJ + "grabar_dataset.py --nombre mesa_vacia --n 20")
    cal = [c for c in carpetas("calibracion_*", sim) if os.path.exists(os.path.join(c, "calibracion.json"))]
    det = ""
    if cal:
        r = leer_json(os.path.join(cal[-1], "calibracion.json")) or {}
        det = (f"{os.path.basename(cal[-1])}: {r.get('n_poses')} poses, {r.get('residuo_px_medio', 0):.2f} px, "
               f"{r.get('residuo_mm_medio') or 0:.1f} mm")
        if r.get("con_consignas"):
            det += f"; con consignas difiere {r['con_consignas']['camara_difiere_mm']:.1f} mm"
    item("H2", "Calibración cámara–torso (+ consignas vs medidas)", "§5, §6.1.3, §6.1.4", bool(cal), det,
         EJ + "calibrar_camara.py --robot")
    qu = carpetas("quieto_*", sim)
    det = ""
    if qu:
        r = leer_json(os.path.join(qu[-1], "resumen.json")) or {}
        v = r.get("vibracion_camara") or {}
        det = (f"{os.path.basename(qu[-1])}: vibración {max([x['std_mm'] for x in v.values()] or [0]):.1f} mm, "
               f"ruido plano {r.get('ruido_profundidad', {}).get('residuo_plano_mm')} mm, deriva yaw "
               f"{r.get('yaw', {}).get('deriva_imu_deg_min')} °/min")
    item("H2", "Robot quieto 60 s: vibración de la cámara, ruido de profundidad, deriva del yaw", "§6.1.2, §6.1.5",
         bool(qu), det, EJ + "medir_quieto.py --camara calibracion")
    cu = carpetas("curva_*", sim)
    item("H2", "Curva de pasos y giro frente a la duración", "§6.3.1, §6.3.2", bool(cu),
         os.path.basename(cu[-1]) if cu else "", EJ + "curva_pasos.py --robot --lado izquierda")
    for lado in ("izquierda", "derecha"):
        fz = carpetas(f"fuerza_{lado}_*", sim)
        item("H2", f"Fuerza real frente a FORCE_SET, mano {lado} (báscula)", "§6.4.2", bool(fz),
             os.path.basename(fz[-1]) if fz else "", EJ + f"fuerza_mano.py --robot --lado {lado}")
    item("H2", "Estado del pulgar derecho (ángulo donde quedó, error)", "nota", False,
         "anotarlo a mano (comprobar.py)", EJ + "comprobar.py")
    n1 = nivel1(sim)
    tap = [c for c, r in n1 if "tapada" in str((r.get("supervisor") or {}).get("motivo_salida_segura"))]
    gir = [c for c, r in n1 if "giro" in str((r.get("supervisor") or {}).get("motivo_salida_segura"))]
    item("H3", "Salida segura al TAPAR la cámara (registro)", "Hito 3", bool(tap),
         os.path.basename(tap[-1]) if tap else "", EJ + "nivel1.py --robot --camara calibracion  (y tapar)")
    item("H3", "Salida segura al GIRAR (registro)", "Hito 3", bool(gir),
         os.path.basename(gir[-1]) if gir else "", EJ + "nivel1.py --robot --camara calibracion --simular-giro 40")
    buenas = [(c, r) for c, r in n1 if not r.get("error")]
    met = [c for c, _ in buenas if (leer_json(os.path.join(c, "metricas.json")) or {}).get("error_fuente") == "regla"
           or sim]
    item("N1", "Tiradas del nivel 1 completas", "§4, §9", bool(buenas), f"{len(buenas)} tiradas" if buenas else "",
         EJ + "nivel1.py --robot --camara calibracion")
    item("N1", "Métricas con el error MEDIDO CON REGLA y los pasos por las huellas", "§9", bool(met),
         f"{len(met)} con métricas" if met else "",
         "./pc.sh herramientas/metricas.py datos/nivel1_<fecha> --regla E1 E2 E3 E4 --pasos 0")
    con = [c for c, _ in buenas if os.path.exists(os.path.join(c, "contacto.json"))]
    item("N1", "Qué señal detecta antes el contacto (táctil, fuerza, seguimiento)", "§6.4.4", bool(con),
         f"{len(con)} tiradas" if con else "", "./pc.sh herramientas/analizar_contacto.py datos/nivel1_*")
    return items


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="contar tambien las pruebas del gemelo")
    args = ap.parse_args()
    items = comprobar(args.sim)
    print(f"Datos en {D} ({'robot y gemelo' if args.sim else 'solo robot'}):\n")
    for hito, que, pdf, ok, detalle, comando in items:
        print(f"{'✔' if ok else '✘'} [{hito}] {que} ({pdf})")
        if detalle:
            print(f"      {detalle}")
        if not ok:
            print(f"      → {comando}")
    falta = sum(1 for x in items if not x[3])
    print(f"\n{len(items) - falta} de {len(items)} recogidos.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
