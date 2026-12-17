"""Percepcion del nivel 1: las dianas (cruces de cinta masking) sobre el tablero, en el marco del torso.

    from reto import dianas
    res = dianas.detectar(fotogramas, cfg, R, t)      # R, t: pose de la camara (optico -> torso)
    for d in res.dianas: d.p (x, y, z en el torso), d.uv, d.giro_deg, d.confianza

Metodo (funciona igual con la camara en vivo que con un dataset grabado):
  1. Plano del tablero con la profundidad (reto/mesa.py: RANSAC en la banda de la altura esperada). La normal y la
     altura salen de ahi, no del modelo: si el torso esta inclinado, el plano lo dice.
  2. La cinta es clara y poco saturada sobre la mesa negra: umbral en el gris (Otsu, con un minimo) y apertura.
  3. Cada mancha se acepta como cruz si su tamano es el de una tira (largo_tira, en pixeles a la distancia de su
     centro), si no es un cuadrado lleno (los papeles de los ArUco: la cruz llena ~45 % de su caja; un papel, ~100 %),
     si su forma es la de una cruz (llena 25-70 % de su caja minima; un papel lleno, ~100 %; caja no muy alargada)
     y si su centro cae en la zona de recogida (con 4 cm de margen; ahi las pone el instructor, PDF §4).
  4. Centro: el de la mancha (la cruz es simetrica), refinado como el cruce de las dos tiras (dos rectas por PCA de
     los pixeles de cada tira). Su rayo se corta con el plano del tablero (no se usa la profundidad de la cinta).
Una diana tapada en parte (por el brazo) se descarta si no tiene el tamano: mejor no verla que verla mal.
"""
from dataclasses import dataclass, field

import math

import cv2
import numpy as np

from reto import mesa


@dataclass
class Diana:
    p: tuple                      # centro en el torso (m)
    uv: tuple                     # centro en la imagen (px)
    giro_deg: float               # giro de la cruz en el plano (0..90)
    area_px: int
    llenado: float                # area / caja minima girada
    confianza: float


@dataclass
class ResultadoDianas:
    ok: bool
    motivo: str = ""
    dianas: list = field(default_factory=list)
    normal_torso: tuple = (0.0, 0.0, 1.0)
    z_mesa_torso: float = float("nan")
    descartadas: list = field(default_factory=list)     # (uv, motivo)


def _plano(fotogramas, cfg, R, t):
    """(n, d) del tablero en el marco optico, y (n_torso, z0) en el torso."""
    m = mesa.medir(fotogramas, cfg, R, t)
    if not m.ok:
        return None, m.motivo
    meta = fotogramas[0].meta
    escala = float(meta.get("escala_prof_m", 0.001))
    P = np.concatenate([mesa.nube(f.prof, meta, 4, escala) for f in fotogramas])
    # Plano que dio medir() en el torso (con el torso inclinado la mesa no esta a z constante): los puntos a < 2 cm
    nt0 = np.array([-math.tan(math.radians(m.incl_pitch_deg)), -math.tan(math.radians(m.incl_roll_deg)), 1.0])
    nt0 /= np.linalg.norm(nt0)
    Pt = P @ R.T + t
    banda = np.abs(Pt @ nt0 - nt0[2] * m.z_mesa_torso) < 0.02
    pl = mesa.ajustar_plano(P[banda])
    if pl is None:
        return None, "sin plano"
    n, d, _ = pl
    nt = R @ n
    if nt[2] < 0:
        n, d, nt = -n, -d, -nt
    return (n, d, nt, m), ""


def detectar(fotogramas, cfg, R, t, gris_min=110, margen_zona=0.04):
    """ResultadoDianas con las dianas vistas en la media de los fotogramas de color."""
    if not fotogramas:
        return ResultadoDianas(False, "sin fotogramas")
    meta = fotogramas[0].meta
    pl, motivo = _plano(fotogramas, cfg, R, t)
    if pl is None:
        return ResultadoDianas(False, motivo)
    n, dpl, nt, med = pl
    z0 = med.z_mesa_torso
    res = ResultadoDianas(True, normal_torso=tuple(float(v) for v in nt), z_mesa_torso=float(z0))

    color = np.mean([f.color.astype(np.float32) for f in fotogramas], axis=0).astype(np.uint8)
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    gris = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    otsu, _ = cv2.threshold(gris, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    umbral = max(float(otsu), gris_min)
    mascara = ((gris > umbral) & (hsv[..., 1] < 110)).astype(np.uint8) * 255
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    dc = cfg["escena"]["diana"]
    fx = float(meta["fx"])
    # Llenado de la caja de una cruz ideal (dos tiras de ancho a y largo L): (2aL - a^2) / L^2. Tiras de 10 x 2.4 cm:
    # 0.42; de 5 x 2 cm: 0.64 (cruz "gorda"). Se acepta de ideal - 0.17 a ideal + 0.2 (escorzo y borde difuso).
    a_c, l_c = dc["ancho_cinta"], dc["largo_tira"]
    llen_ideal = (2 * a_c * l_c - a_c ** 2) / l_c ** 2
    llen_min, llen_max = max(0.2, llen_ideal - 0.17), min(0.9, llen_ideal + 0.2)
    zx, zy = cfg["escena"]["zona_recogida"]["x"] / 2, cfg["escena"]["zona_recogida"]["y"] / 2
    n_et, etiquetas, stats, cents = cv2.connectedComponentsWithStats(mascara, 8)
    for k in range(1, n_et):
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area < 40:
            continue
        uv = cents[k]
        po = mesa.rayo_plano(uv, meta, n, dpl)
        if po is None:
            continue
        # Tamano esperado en pixeles a esa distancia (la cinta se ve en escorzo: el largo aparente va de ~0.5 a 1)
        largo_px = dc["largo_tira"] * fx / po[2]
        ys, xs = np.nonzero(etiquetas == k)
        pts = np.stack([xs, ys], axis=1).astype(np.float32)
        (cx_, cy_), (w, h), ang = cv2.minAreaRect(pts)
        llenado = area / max(w * h, 1.0)
        diag = float(np.hypot(w, h))
        if not 0.4 * largo_px <= max(w, h) <= 1.5 * largo_px:
            res.descartadas.append((tuple(map(float, uv)), f"tamano {max(w, h):.0f} px (cruz ~{largo_px:.0f})"))
            continue
        if not llen_min <= llenado <= llen_max:
            res.descartadas.append((tuple(map(float, uv)), f"llenado {llenado:.2f}: no es una cruz"))
            continue
        if not 0.4 <= w / max(h, 1.0) <= 2.5:
            res.descartadas.append((tuple(map(float, uv)), f"alargada {w:.0f}x{h:.0f}: no es una cruz"))
            continue
        uv_c = _cruce(pts, uv) if diag > 10 else uv
        po = mesa.rayo_plano(uv_c, meta, n, dpl)
        p = R @ po + t
        # Dentro de la zona de recogida (PDF §4: ahi las pone el instructor), con margen: fuera quedan los ArUco
        # (un papel blanco con el marcador dentro se ve como un marco: pasaria por cruz) y las bandejas
        if med.centro is not None:
            dx, dy = p[0] - med.centro[0], p[1] - med.centro[1]
            a = np.radians(med.yaw_deg or 0.0)
            lx, ly = np.cos(a) * dx + np.sin(a) * dy, -np.sin(a) * dx + np.cos(a) * dy
            if abs(lx) > zx + margen_zona or abs(ly) > zy + margen_zona:
                res.descartadas.append((tuple(map(float, uv)), "fuera de la zona de recogida"))
                continue
        conf = float(np.clip(1.0 - abs(llenado - llen_ideal) / 0.4, 0.0, 1.0))
        res.dianas.append(Diana(p=tuple(float(v) for v in p), uv=tuple(float(v) for v in uv_c),
                                giro_deg=float(ang % 90.0), area_px=area, llenado=float(llenado), confianza=conf))
    res.dianas.sort(key=lambda d: (-d.p[1], d.p[0]))      # de izquierda a derecha del robot
    if not res.dianas:
        res.ok, res.motivo = False, "ninguna diana"
    return res


def _cruce(pts, uv0):
    """Cruce de las dos tiras: separa los pixeles por el eje principal mas cercano (dos direcciones a ~90 grados
    por PCA de los momentos de segundo orden en coordenadas giradas 45) y corta las dos rectas."""
    c = pts.mean(axis=0)
    Q = pts - c
    # Direcciones de las tiras: maximos del histograma de angulos de los pixeles lejos del centro
    r = np.hypot(Q[:, 0], Q[:, 1])
    lejos = r > 0.35 * r.max()
    if lejos.sum() < 20:
        return tuple(c)
    ang = np.arctan2(Q[lejos, 1], Q[lejos, 0]) % np.pi
    h, bordes = np.histogram(ang, bins=36, range=(0, np.pi))
    a1 = (bordes[np.argmax(h)] + np.pi / 72)
    lineas = []
    for a in (a1, a1 + np.pi / 2):
        u = np.array([np.cos(a), np.sin(a)])
        # pixeles cerca de la recta por c con direccion u (dentro de un angulo de 20 grados)
        da = np.abs(((np.arctan2(Q[:, 1], Q[:, 0]) - a + np.pi / 2) % np.pi) - np.pi / 2)
        sel = lejos & (da < np.radians(20))
        if sel.sum() < 10:
            return tuple(c)
        P = pts[sel]
        m = P.mean(axis=0)
        v = np.linalg.svd(P - m, full_matrices=False)[2][0]
        lineas.append((m, v))
    (p1, v1), (p2, v2) = lineas
    A = np.stack([v1, -v2], axis=1)
    if abs(np.linalg.det(A)) < 1e-6:
        return tuple(c)
    s = np.linalg.solve(A, p2 - p1)
    x = p1 + s[0] * v1
    return tuple(x) if np.linalg.norm(x - c) < 8 else tuple(c)


def cruz_central(lista_dianas, lista_objetos, centro, buscar_m=0.10):
    """NIVEL 4: la cruz del centro del tablero = la diana vista mas cerca de `centro` (a menos de buscar_m) que no cae
    encima de un objeto. Devuelve (diana, distancia_m) o (None, motivo)."""
    cands = []
    for d in lista_dianas:
        if any(math.hypot(d.p[0] - o.p[0], d.p[1] - o.p[1]) < max(o.ancho, o.largo) / 2 + 0.01 for o in lista_objetos):
            continue
        dist = math.hypot(d.p[0] - centro[0], d.p[1] - centro[1])
        if dist <= buscar_m:
            cands.append((dist, d))
    if not cands:
        return None, f"ninguna cruz a menos de {buscar_m * 100:.0f} cm del centro del tablero"
    dist, d = min(cands, key=lambda x: x[0])
    return d, dist


def dibujar(color, res, meta=None):
    img = color.copy()
    for i, d in enumerate(res.dianas):
        u, v = int(round(d.uv[0])), int(round(d.uv[1]))
        cv2.drawMarker(img, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(img, f"{i} ({d.p[0]:.3f},{d.p[1]:+.3f})", (u + 8, v - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 255), 1, cv2.LINE_AA)
    for uv, mot in res.descartadas:
        cv2.circle(img, (int(uv[0]), int(uv[1])), 6, (0, 200, 255), 1)
    return img
