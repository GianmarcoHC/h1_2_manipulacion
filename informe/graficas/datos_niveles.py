"""Datos y fotos de las tiradas de los niveles 2 y 3 para el informe y la presentación.

    python3 informe/graficas/datos_niveles.py

Lee las tiradas guardadas en datos/informe/ y escribe:
  informe/figuras/datos/*.csv  tablas pequeñas que dibuja pgfplots (cuerpo, fases, fuerzas, posiciones)
  informe/figuras/n2_*.png, n3_*.png  fotos de la cámara recortadas a la mesa
Solo usa la biblioteca estándar y OpenCV (sin matplotlib).
"""
import csv
import json
import math
import os

import cv2

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(os.path.dirname(AQUI))
INF = os.path.join(RAIZ, "datos", "informe")
N2 = os.path.join(INF, "nivel2_final_robot_20261217_090432")
N3 = os.path.join(INF, "nivel3_parcial_robot_20261217_093536")
FIG = os.path.join(os.path.dirname(AQUI), "figuras")
DAT = os.path.join(FIG, "datos")
OBJETOS = ["esfera", "cubo", "prisma", "cilindro"]
DEDOS = ["menique", "anular", "medio", "indice", "pulgar", "rotacion"]


def leer(carpeta, nombre):
    with open(os.path.join(carpeta, nombre)) as f:
        return list(csv.DictReader(f))


def num(v, defecto=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return defecto


def escribir(nombre, cab, filas):
    with open(os.path.join(DAT, nombre), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cab)
        for fila in filas:
            w.writerow([("%.3f" % v) if isinstance(v, float) else v for v in fila])


def cuerpo(carpeta, nombre, cada=0.5):
    """Giro, inclinación, pierna, seguimiento y fuerza máxima, una muestra cada `cada` s (máximo de la ventana)."""
    filas, ventana, t0 = [], [], None
    for r in leer(carpeta, "supervisor.csv"):
        t = num(r["t"])
        v = [abs(num(r["dyaw_deg"], 0)), abs(num(r["roll_deg"], 0)), abs(num(r["pitch_deg"], 0)),
             num(r["pierna_max_deg"], 0), num(r["seguimiento_max_deg"], 0), num(r["fuerza_max_gf"], 0)]
        if t0 is None:
            t0 = t
        ventana.append(v)
        if t - t0 >= cada:
            filas.append([t] + [max(c) for c in zip(*ventana)])
            ventana, t0 = [], None
    # roll y pitch respecto del inicio (el robot está de pie, nivelado a mano: lo que importa es cuánto cambia)
    escribir(nombre, ["t", "yaw", "roll", "pitch", "pierna", "seguimiento", "fuerza"], filas)
    return filas


def fases(carpeta, nombre):
    """Duración de cada fase de cada objeto (de resumen.json: estados)."""
    r = json.load(open(os.path.join(carpeta, "resumen.json")))
    est = r["estados"]
    grupos = [("Aproximar", {"PREFORMA", "APROXIMAR"}), ("Bajar", {"BAJAR"}),
              ("Cerrar", {"CERRAR", "COMPROBAR"}), ("Levantar", {"LEVANTAR", "COMPROBAR_ARRIBA"}),
              ("Transportar", {"TRANSPORTAR"}), ("Bajar a la bandeja", {"BAJAR_SUELTA"}), ("Abrir", {"ABRIR"}),
              ("Retirar", {"RETIRAR"}), ("Volver", {"ESPERA"}), ("Mirar", {"MIRAR", "PLANIFICAR"})]
    dur = {o: {g: 0.0 for g, _ in grupos} for o in OBJETOS}
    for k, (t, e, o) in enumerate(est):
        if not o or o not in dur:
            continue
        t1 = est[k + 1][0] if k + 1 < len(est) else t
        for g, conj in grupos:
            if e in conj:
                dur[o][g] += t1 - t
    escribir(nombre, ["objeto"] + [g for g, _ in grupos], [[o] + [dur[o][g] for g, _ in grupos] for o in OBJETOS])
    return dur


def fuerzas(carpeta, prefijo):
    """Fuerza de cada dedo de la mano izquierda desde que cierra hasta que abre, por objeto (t desde el cierre)."""
    filas = leer(carpeta, "registro.csv")
    for o in OBJETOS:
        sel = [r for r in filas if r["objeto"] == o and r["lado"] == "izquierda"
               and r["estado"] in ("CERRAR", "COMPROBAR", "LEVANTAR", "COMPROBAR_ARRIBA", "TRANSPORTAR",
                                   "BAJAR_SUELTA", "ABRIR")]
        if not sel:
            continue
        t0 = next((num(r["t"]) for r in sel if r["estado"] == "CERRAR"), num(sel[0]["t"]))
        out, ult = [], -1.0
        for r in sel:
            t = num(r["t"]) - t0
            if t - ult < 0.25:
                continue
            ult = t
            out.append([t] + [num(r["fuerza_%d_gf" % i], 0) for i in range(6)])
        escribir("%s_fuerza_%s.csv" % (prefijo, o), ["t"] + DEDOS, out)


def recorte(origen, destino, y0=190):
    img = cv2.imread(origen)
    cv2.imwrite(os.path.join(FIG, destino), img[y0:, :])


def posiciones_n3():
    m = json.load(open(os.path.join(N3, "metricas.json")))
    for o, lista in m["posiciones_vistas"].items():
        escribir("n3_pos_%s.csv" % o, ["mirada", "x", "y"], [[n, x, y] for n, x, y in lista])
    return m


def main():
    os.makedirs(DAT, exist_ok=True)
    c2 = cuerpo(N2, "n2_cuerpo.csv")
    c3 = cuerpo(N3, "n3_cuerpo.csv")
    f2 = fases(N2, "n2_fases.csv")
    fases(N3, "n3_fases.csv")
    fuerzas(N2, "n2")
    fuerzas(N3, "n3")
    posiciones_n3()
    recorte(os.path.join(N2, "mesa_inicio.png"), "n2_inicio.png")
    recorte(os.path.join(N2, "antes_prisma_1.png"), "n2_ronda2.png")
    recorte(os.path.join(N2, "mesa_final.png"), "n2_final.png")
    for n in ("mesa_inicio", "vuelta_2", "vuelta_3", "vuelta_5", "vuelta_6"):
        recorte(os.path.join(N3, n + ".png"), "n3_%s.png" % n.replace("mesa_", ""))
    for nombre, c in (("nivel 2", c2), ("nivel 3", c3)):
        print(nombre, "máximos: yaw %.2f roll %.2f pitch %.2f pierna %.2f seguimiento %.2f fuerza %.0f" %
              tuple(max(f[i] for f in c) for i in range(1, 7)))
    for o in OBJETOS:
        print(o, " ".join("%s %.1f" % (g, v) for g, v in f2[o].items()), "total %.1f" % sum(f2[o].values()))


if __name__ == "__main__":
    main()
