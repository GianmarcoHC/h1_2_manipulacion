"""Gráficas del informe (PDF vectorial, con reportlab) a partir de los registros de la tirada del nivel 1 del informe.

    ./pc.sh informe/graficas/generar_graficas.py

Lee ../../datos/informe/nivel1_final_robot_20261211_035709/ (registro.csv, supervisor.csv, resumen.json) y escribe
en ../figuras/: fig_yaw.pdf, fig_contacto.pdf y fig_fuerzas.pdf. Sin matplotlib (en la laptop choca con NumPy 2).
"""
import csv
import json
import os

from reportlab.graphics import renderPDF
from reportlab.graphics.charts.barcharts import VerticalBarChart
from reportlab.graphics.charts.lineplots import LinePlot
from reportlab.graphics.shapes import Drawing, Line, String
from reportlab.lib import colors

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(os.path.dirname(AQUI))
TIRADA = os.path.join(RAIZ, "datos", "informe", "nivel1_final_robot_20261211_035709")
SALIDA = os.path.join(os.path.dirname(AQUI), "figuras")
CIAN, GRIS, ROJO, NARANJA = (colors.HexColor("#0096b4"), colors.HexColor("#4E4B4C"), colors.HexColor("#c0392b"),
                             colors.HexColor("#e67e22"))


def leer(nombre):
    with open(os.path.join(TIRADA, nombre)) as f:
        return list(csv.DictReader(f))


def num(v, defecto=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return defecto


def eje(lp, xt, yt, d, x0, y0, w, h):
    lp.xValueAxis.labels.fontName = lp.yValueAxis.labels.fontName = "Helvetica"
    lp.xValueAxis.labels.fontSize = lp.yValueAxis.labels.fontSize = 7
    d.add(String(x0 + w / 2, y0 - 24, xt, fontName="Helvetica", fontSize=8, textAnchor="middle"))
    s = String(x0 - 30, y0 + h / 2, yt, fontName="Helvetica", fontSize=8, textAnchor="middle")
    from reportlab.graphics.shapes import Group
    g = Group(s)
    g.rotate(90)
    g.translate(0, 0)
    d.add(String(x0 - 4, y0 + h + 6, yt, fontName="Helvetica", fontSize=7.5, textAnchor="start"))


def leyenda(d, x, y, items):
    for k, (txt, col, guion) in enumerate(items):
        yy = y - 11 * k
        ln = Line(x, yy + 2.5, x + 16, yy + 2.5, strokeColor=col, strokeWidth=1.4)
        if guion:
            ln.strokeDashArray = [3, 2]
        d.add(ln)
        d.add(String(x + 20, yy, txt, fontName="Helvetica", fontSize=7))


def fig_yaw():
    """Giro del cuerpo: el yaw de la IMU deriva (1.35 grados/min) mientras las piernas no se mueven."""
    filas = leer("supervisor.csv")
    t = [num(f["t"]) for f in filas]
    imu = [num(f["dyaw_imu_deg"]) for f in filas]
    pierna = [num(f["pierna_max_deg"]) for f in filas]
    d = Drawing(430, 210)
    x0, y0, w, h = 50, 38, 360, 150
    lp = LinePlot()
    lp.x, lp.y, lp.width, lp.height = x0, y0, w, h
    lp.data = [list(zip(t, imu)), list(zip(t, pierna)), [(0, -5), (t[-1], -5)], [(0, 5), (t[-1], 5)]]
    for k, (col, ancho) in enumerate([(CIAN, 1.4), (GRIS, 1.4), (ROJO, 0.8), (ROJO, 0.8)]):
        lp.lines[k].strokeColor = col
        lp.lines[k].strokeWidth = ancho
    lp.lines[2].strokeDashArray = lp.lines[3].strokeDashArray = [3, 2]
    lp.yValueAxis.valueMin, lp.yValueAxis.valueMax, lp.yValueAxis.valueStep = -6, 6, 2
    lp.xValueAxis.valueMin, lp.xValueAxis.valueMax, lp.xValueAxis.valueStep = 0, 250, 50
    d.add(lp)
    eje(lp, "tiempo desde el inicio de la tirada (s)", "giro (grados)", d, x0, y0, w, h)
    leyenda(d, x0 + 10, y0 + 40, [("yaw de la IMU respecto al inicio", CIAN, False),
                                  ("desplazamiento máx. de una junta de la pierna", GRIS, False),
                                  ("límite de la salida segura (5 grados)", ROJO, True)])
    renderPDF.drawToFile(d, os.path.join(SALIDA, "fig_yaw.pdf"))


def fig_contacto():
    """Fuerza del índice al bajar a cada diana (relativa al reposo) y el umbral de contacto de 10 gf."""
    filas = [f for f in leer("registro.csv") if f["fase"] == "bajando"]
    series, cols = [], [CIAN, GRIS, NARANJA, colors.HexColor("#27ae60")]
    for diana in ("0", "1", "3", "2"):
        ff = [f for f in filas if f["diana"] == diana]
        if not ff:
            continue
        t0 = num(ff[0]["t"])
        series.append((diana, ff[0]["lado"], [(num(f["t"]) - t0, num(f["fuerza_indice_gf"], 0.0)) for f in ff]))
    d = Drawing(430, 210)
    x0, y0, w, h = 50, 38, 360, 150
    lp = LinePlot()
    lp.x, lp.y, lp.width, lp.height = x0, y0, w, h
    tmax = max(p[0] for _, _, s in series for p in s)
    lp.data = [s for _, _, s in series] + [[(0, 10), (tmax, 10)], [(0, -10), (tmax, -10)]]
    for k in range(len(series)):
        lp.lines[k].strokeColor = cols[k]
        lp.lines[k].strokeWidth = 1.3
    for k in (len(series), len(series) + 1):
        lp.lines[k].strokeColor = ROJO
        lp.lines[k].strokeWidth = 0.8
        lp.lines[k].strokeDashArray = [3, 2]
    lp.xValueAxis.valueMin, lp.xValueAxis.valueStep = 0, 2
    lp.yValueAxis.valueStep = 20
    d.add(lp)
    eje(lp, "tiempo desde el inicio de la bajada (s)", "fuerza del índice − reposo (gf)", d, x0, y0, w, h)
    leyenda(d, x0 + 10, y0 + h - 8, [(f"diana {n} (mano {l})", cols[k], False) for k, (n, l, _) in enumerate(series)]
            + [("umbral de contacto ±10 gf (3 lecturas)", ROJO, True)])
    renderPDF.drawToFile(d, os.path.join(SALIDA, "fig_contacto.pdf"))


def fig_fuerzas():
    """Fuerza máxima del índice en cada toque frente al límite del PDF (300 gf)."""
    r = json.load(open(os.path.join(TIRADA, "resumen.json")))
    res = r["resultados"]
    d = Drawing(430, 180)
    bc = VerticalBarChart()
    bc.x, bc.y, bc.width, bc.height = 50, 38, 360, 120
    bc.data = [[x["fuerza_max_gf"] for x in res]]
    bc.categoryAxis.categoryNames = [f"diana {x['diana']} ({x['lado']})" for x in res]
    bc.categoryAxis.labels.fontName = bc.valueAxis.labels.fontName = "Helvetica"
    bc.categoryAxis.labels.fontSize = bc.valueAxis.labels.fontSize = 7
    bc.valueAxis.valueMin, bc.valueAxis.valueMax, bc.valueAxis.valueStep = 0, 320, 50
    bc.bars[0].fillColor = CIAN
    bc.barLabelFormat = "%.0f gf"
    bc.barLabels.fontName, bc.barLabels.fontSize, bc.barLabels.nudge = "Helvetica", 7, 6
    d.add(bc)
    yl = bc.y + bc.height * 300 / 320
    ln = Line(bc.x, yl, bc.x + bc.width, yl, strokeColor=ROJO, strokeWidth=0.9)
    ln.strokeDashArray = [3, 2]
    d.add(ln)
    d.add(String(bc.x + bc.width - 2, yl + 3, "límite 300 gf (PDF §4)", fontName="Helvetica", fontSize=7,
                 textAnchor="end", fillColor=ROJO))
    d.add(String(bc.x - 4, bc.y + bc.height + 6, "fuerza máxima del índice (gf)", fontName="Helvetica", fontSize=7.5))
    renderPDF.drawToFile(d, os.path.join(SALIDA, "fig_fuerzas.pdf"))


if __name__ == "__main__":
    os.makedirs(SALIDA, exist_ok=True)
    fig_yaw()
    fig_contacto()
    fig_fuerzas()
    print("figuras en", SALIDA)
