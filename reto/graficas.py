"""Graficas sencillas en PNG con OpenCV (en el entorno no hay matplotlib): curvas x-y con ejes, rejilla y leyenda.

    from reto.graficas import grafica
    grafica("datos/x/curva.png", [("pasos", xs, ys), ("giro", xs, ys2)], "titulo", "duracion (s)", "grados")
"""
import cv2
import numpy as np

COLORES = [(200, 80, 30), (40, 140, 40), (30, 30, 200), (160, 60, 160), (0, 150, 200)]


def grafica(ruta, series, titulo, eje_x, eje_y, ancho=900, alto=520, puntos=True):
    """series: lista de (nombre, xs, ys). Guarda el PNG en ruta."""
    img = np.full((alto, ancho, 3), 255, np.uint8)
    m_izq, m_der, m_arr, m_aba = 80, 30, 50, 60
    xs = np.concatenate([np.asarray(s[1], float) for s in series if len(s[1])])
    ys = np.concatenate([np.asarray(s[2], float) for s in series if len(s[2])])
    ok = np.isfinite(xs) & np.isfinite(ys)
    if not ok.any():
        cv2.imwrite(ruta, img)
        return
    x0, x1 = float(xs[ok].min()), float(xs[ok].max())
    y0, y1 = min(0.0, float(ys[ok].min())), float(ys[ok].max())
    if x1 - x0 < 1e-9:
        x0, x1 = x0 - 1, x1 + 1
    if y1 - y0 < 1e-9:
        y1 = y0 + 1
    y1 += 0.08 * (y1 - y0)

    def px(x, y):
        return (int(m_izq + (x - x0) / (x1 - x0) * (ancho - m_izq - m_der)),
                int(alto - m_aba - (y - y0) / (y1 - y0) * (alto - m_arr - m_aba)))
    f = cv2.FONT_HERSHEY_SIMPLEX
    for k in range(6):                                      # rejilla y marcas
        y = y0 + k * (y1 - y0) / 5
        p = px(x0, y)
        cv2.line(img, (m_izq, p[1]), (ancho - m_der, p[1]), (225, 225, 225), 1)
        cv2.putText(img, f"{y:.3g}", (5, p[1] + 4), f, 0.42, (60, 60, 60), 1, cv2.LINE_AA)
        x = x0 + k * (x1 - x0) / 5
        p = px(x, y0)
        cv2.line(img, (p[0], m_arr), (p[0], alto - m_aba), (225, 225, 225), 1)
        cv2.putText(img, f"{x:.3g}", (p[0] - 12, alto - m_aba + 18), f, 0.42, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.rectangle(img, (m_izq, m_arr), (ancho - m_der, alto - m_aba), (90, 90, 90), 1)
    cv2.putText(img, titulo, (m_izq, 30), f, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, eje_x, (ancho // 2 - 40, alto - 15), f, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, eje_y, (5, m_arr - 10), f, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    for i, (nombre, sx, sy) in enumerate(series):
        col = COLORES[i % len(COLORES)]
        pts = [px(x, y) for x, y in zip(sx, sy) if np.isfinite(x) and np.isfinite(y)]
        for a, b in zip(pts[:-1], pts[1:]):
            cv2.line(img, a, b, col, 2, cv2.LINE_AA)
        if puntos and len(pts) < 60:
            for p in pts:
                cv2.circle(img, p, 4, col, -1, cv2.LINE_AA)
        cv2.putText(img, nombre, (ancho - m_der - 220, m_arr + 20 + 18 * i), f, 0.5, col, 1, cv2.LINE_AA)
    cv2.imwrite(ruta, img)
