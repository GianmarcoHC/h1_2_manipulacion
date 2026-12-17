"""Medir la mesa con la camara (Hito 1, PDF §6.1.2): plano del tablero, marco de la mesa y lo que ve la camara.

Metodo (codigo propio; la idea de usar el plano de la profundidad y los ArUco de las esquinas es la del PDF y la
de referencia):
  1. Profundidad -> nube de puntos en el marco optico (intrinsecos del fotograma).
  2. Plano del tablero: RANSAC + minimos cuadrados, solo con los puntos que, con la pose de la camara, caen a
     +-`banda_m` de la altura esperada de la mesa (asi el suelo, los brazos o la pared no compiten).
  3. ArUco (diccionario de config escena.aruco) en el color; el rayo de su centro se corta con el plano.
     No se usa la profundidad del papel (sobre el negro brillante da reflejos): el plano es mas estable.
  4. Marco de la mesa: ajuste rigido 2D (giro + traslacion, minimos cuadrados) entre los centros de los ArUco
     que se ven y sus posiciones en la mesa (esquinas_aruco). Con 2 basta; con mas, el residuo
     dice si la mesa o la camara estan mal (escala).
  5. Resultado en el marco del TORSO (x adelante, y izquierda, z arriba; origen en la pelvis): borde cercano,
     d desde el pecho, desplazamiento lateral, giro, altura de la mesa, inclinacion del plano y la huella de la
     imagen sobre la mesa (que parte ve la camara).

La pose de la camara en el torso (R, t: marco optico -> torso) es la entrada critica: con la NOMINAL (reto/
geometria.py) un error de 1 grado en la inclinacion mueve la mesa ~1.5 cm a 0.8 m. La de verdad sale de la
calibracion del Hito 2; hasta entonces, `pose_camara(cfg, "nominal" | "referencia")`.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from reto import geometria

# Frente del pecho en x (marco del torso), medido en la malla del torso del modelo oficial (6 dic 2026):
# 0.073-0.074 m entre 0.35 y 0.45 m sobre la pelvis. La distancia d del PDF se mide desde aqui.
X_PECHO = 0.074


def esquinas_aruco(cfg):
    """{nombre: (id, x, y)}: centro de cada ArUco en el marco de la MESA (origen en el centro del tablero, x hacia
    el fondo, y a la izquierda del robot)."""
    esc = cfg["escena"]
    m, a = esc["mesa"], esc["aruco"]
    hx, hy = m["largo_x"] / 2 - a["desde_borde"], m["ancho_y"] / 2 - a["desde_borde"]
    pos = {"lejana_izq": (hx, hy), "lejana_der": (hx, -hy), "cercana_izq": (-hx, hy), "cercana_der": (-hx, -hy)}
    # Solo los que hay en la config: la mesa real tiene los dos del fondo (8 dic)
    return {k: (int(a["ids"][k]), *pos[k]) for k in pos if a["ids"].get(k) is not None}


def bandejas(cfg):
    """Centros de las bandejas en el torso (PDF §4: dos a cada lado, centro a y_centro de la linea media). La x:
    escena.bandeja.x_cerca / x_lejos (elegidas por alcance en el Hito 1); si no estan, a +-(lado/2 + 2 cm) del centro
    de la mesa. A, B a la izquierda (cerca, lejos); C, D a la derecha."""
    esc = cfg["escena"]
    b = esc["bandeja"]
    if "x_cerca" in b and "x_lejos" in b:
        xc, xl = b["x_cerca"], b["x_lejos"]
    else:
        cx = X_PECHO + esc["d_borde_mesa"] + esc["mesa"]["largo_x"] / 2
        xc, xl = cx - b["lado"] / 2 - 0.02, cx + b["lado"] / 2 + 0.02
    return {"A": (xc, b["y_centro"]), "B": (xl, b["y_centro"]), "C": (xc, -b["y_centro"]), "D": (xl, -b["y_centro"])}


# --- pose de la camara --------------------------------------------------------------------------------------
CAMARA_PROVISIONAL = "camara_provisional.json"     # en datos/ (el robot solo escribe ahi): medir_mesa.py --regla
POSES = ("nominal", "referencia", "provisional", "calibracion")


def a_mesa_medida(cfg, xy, med):
    """Un punto de la mesa (config, marco nominal del torso) llevado a donde la camara ve la mesa (med: Medida)."""
    if med is None or getattr(med, "centro", None) is None:
        return tuple(xy)
    esc = cfg["escena"]
    c0 = np.array([X_PECHO + esc["d_borde_mesa"] + esc["mesa"]["largo_x"] / 2, 0.0])
    g = np.radians(med.yaw_deg or 0.0)
    Rg = np.array([[np.cos(g), -np.sin(g)], [np.sin(g), np.cos(g)]])
    return tuple(np.asarray(med.centro) + Rg @ (np.asarray(xy) - c0))


def centro_tablero(cfg, med=None):
    """Centro del tablero en el torso (el medido si hay medida; si no, el de la config)."""
    esc = cfg["escena"]
    return a_mesa_medida(cfg, (X_PECHO + esc["d_borde_mesa"] + esc["mesa"]["largo_x"] / 2, 0.0), med)


def pose_camara(cfg, cual="nominal", x_puntera=None):
    """Con la correccion mano-ojo (camara.correccion_torso_m: traslacion en el torso, medida tocando la mesa en el
    robot) sumada a t, SOLO en la provisional (la que usa el robot hasta el Hito 2)."""
    R, t = _pose_camara(cfg, cual, x_puntera)
    corr = cfg.get("camara", {}).get("correccion_torso_m")
    if corr is not None and cual == "provisional":          # la del robot (el gemelo usa "calibracion")
        t = np.asarray(t, float) + np.asarray(corr, float)
    return R, t


def _pose_camara(cfg, cual="nominal", x_puntera=None):
    """(R, t) marco optico -> torso. "nominal": la del PDF §3 (config camara); "referencia": la calibrada por el
    referencia (config camara.referencia_aruco), solo para comparar; "provisional": la del Hito 1
    (plano + regla, datos/camara_provisional.json, la escribe herramientas/medir_mesa.py --regla)."""
    if cual == "nominal":
        return geometria.pose_camara_nominal(cfg, x_puntera)
    if cual == "referencia":
        r = cfg["camara"]["referencia_aruco"]
        return np.array(r["R"], float), np.array(r["t"], float)
    if cual == "provisional":
        import json
        import os
        from reto import config
        ruta = os.path.join(config.DATOS, CAMARA_PROVISIONAL)
        if not os.path.exists(ruta):
            raise FileNotFoundError(f"no hay {ruta}: medir la mesa con --regla primero")
        with open(ruta, encoding="utf-8") as f:
            r = json.load(f)
        return np.array(r["R"], float), np.array(r["t"], float)
    if cual == "calibracion":
        from reto import calibracion
        R, t, _ = calibracion.cargar()
        return R, t
    raise ValueError(f"pose de camara {cual!r}: una de {POSES}")


def corregir_con_plano(R, t, m, cfg, roll_torso=0.0, pitch_torso=0.0):
    """Pose de la camara corregida para que el tablero medido quede HORIZONTAL (en el mundo) y a su altura
    (escena.mesa.alto, con cinematica.altura_pelvis). roll/pitch_torso (rad): inclinacion del torso (IMU); con 0 se
    supone derecho. Lo que el plano tenga de inclinado de mas, o de alto/bajo, se atribuye a la camara.
    No corrige x, y ni el giro (eso, la regla)."""
    a, b = math.radians(m.incl_pitch_deg), math.radians(m.incl_roll_deg)
    nt = np.array([-math.tan(a), -math.tan(b), 1.0])
    nt /= np.linalg.norm(nt)
    # la vertical del mundo vista desde el torso inclinado (R_torso^T ez, con R_torso = Ry(pitch) Rx(roll))
    ez = np.array([-math.sin(pitch_torso), math.sin(roll_torso) * math.cos(pitch_torso),
                   math.cos(roll_torso) * math.cos(pitch_torso)])
    eje = np.cross(nt, ez)
    s_, c_ = np.linalg.norm(eje), nt @ ez
    if s_ < 1e-12:
        Rc = np.eye(3)
    else:
        k = eje / s_
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        Rc = np.eye(3) + s_ * K + (1 - c_) * K @ K          # lleva nt a ez (giro alrededor de la camara)
    R2 = Rc @ R
    # Altura: la camara esta a la distancia medida (perpendicular) del plano; la mesa, a escena.mesa.alto del suelo y
    # la pelvis a altura_pelvis: se mueve la camara a lo largo de la vertical del mundo hasta que cuadre
    dist = (t[2] - m.z_mesa_torso) * nt[2] + (t[0] * nt[0] + t[1] * nt[1])  # distancia camara-plano medida
    z_esp = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]
    # plano verdadero en el torso: ez . p = ez . (0, 0, z_esp) (pasa por el punto de la vertical de la pelvis)
    k = (ez @ np.array([0.0, 0.0, z_esp]) + abs(dist)) - ez @ t
    t2 = t + k * ez
    return R2, t2


def corregir_con_regla(R, t, m, d_regla, lateral_regla=None, giro_regla=None):
    """Pose de la camara corregida con la mesa medida a mano: d (pecho -> borde cercano, m), lateral (y del
    centro de la mesa, m; + = a la izquierda) y giro (grados). Lo que no se de, no se corrige. Es un giro en planta
    + traslacion del torso que lleva la mesa medida a la verdadera; aplicado a la camara."""
    dyaw = math.radians(giro_regla - m.yaw_deg) if giro_regla is not None else 0.0
    Rz2 = np.array([[math.cos(dyaw), -math.sin(dyaw)], [math.sin(dyaw), math.cos(dyaw)]])
    c = Rz2 @ np.array(m.centro)                          # centro medido tras girar
    dx = (X_PECHO + d_regla) - (m.x_borde + (c[0] - m.centro[0]))
    dy = (lateral_regla - c[1]) if lateral_regla is not None else 0.0
    Rz = np.eye(3)
    Rz[:2, :2] = Rz2
    return Rz @ R, Rz @ t + np.array([dx, dy, 0.0])


# --- nube y plano -------------------------------------------------------------------------------------------
def intrinsecos(meta):
    return float(meta["fx"]), float(meta["fy"]), float(meta["cx"]), float(meta["cy"])


def nube(prof, meta, paso=4, escala=0.001, con_pixeles=False):
    """Puntos (N x 3, m, marco optico) de la profundidad cada `paso` pixeles; 0 = sin dato.
    con_pixeles: devuelve tambien (N x 2) los pixeles (u, v) de cada punto."""
    fx, fy, cx, cy = intrinsecos(meta)
    v, u = np.mgrid[0:prof.shape[0]:paso, 0:prof.shape[1]:paso]
    z = prof[::paso, ::paso].astype(np.float64) * escala
    ok = z > 0
    u, v, z = u[ok], v[ok], z[ok]
    P = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
    return (P, np.stack([u, v], axis=1)) if con_pixeles else P


def ajustar_plano(P, umbral=0.006, iteraciones=300, semilla=0):
    """Plano n.p + d = 0 (|n| = 1) por RANSAC y refinado por minimos cuadrados con los inliers.
    Devuelve (n, d, inliers) o None si no hay puntos suficientes."""
    if len(P) < 50:
        return None
    rng = np.random.default_rng(semilla)
    mejor, mejor_n = None, 0
    for _ in range(iteraciones):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        dentro = np.abs(P @ n - n @ a) < umbral
        k = int(dentro.sum())
        if k > mejor_n:
            mejor, mejor_n = dentro, k
    if mejor is None:
        return None
    for _ in range(2):                                   # refinar: SVD de los inliers y recalcular inliers
        Q = P[mejor]
        c = Q.mean(axis=0)
        n = np.linalg.svd(Q - c, full_matrices=False)[2][-1]
        d = -n @ c
        mejor = np.abs(P @ n + d) < umbral
    return n, float(d), mejor


# --- ArUco --------------------------------------------------------------------------------------------------
def detectar_aruco(color, diccionario="DICT_4X4_50"):
    """{id: (centro (u, v), esquinas 4 x 2)} de los marcadores del diccionario en la imagen BGR."""
    import cv2
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, diccionario))
    par = cv2.aruco.DetectorParameters()
    par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(dic, par)
    gris = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY) if color.ndim == 3 else color
    esquinas, ids, _ = det.detectMarkers(gris)
    out = {}
    if ids is not None:
        for c, i in zip(esquinas, ids.ravel()):
            c = c.reshape(4, 2).astype(np.float64)
            out[int(i)] = (c.mean(axis=0), c)
    return out


def rayo_plano(uv, meta, n, d):
    """Punto (marco optico) donde el rayo del pixel uv corta el plano n.p + d = 0 (None si es paralelo/detras)."""
    fx, fy, cx, cy = intrinsecos(meta)
    r = np.array([(uv[0] - cx) / fx, (uv[1] - cy) / fy, 1.0])
    den = n @ r
    if abs(den) < 1e-9:
        return None
    s = -d / den
    return r * s if s > 0 else None


def _recta_ransac(y, x, tol=0.01, iteraciones=200, semilla=0):
    """x = a + b y robusta (RANSAC + minimos cuadrados). (a, b, inliers) o None."""
    if len(y) < 5:
        return None
    rng = np.random.default_rng(semilla)
    mejor = None
    for _ in range(iteraciones):
        i, j = rng.choice(len(y), 2, replace=False)
        if abs(y[j] - y[i]) < 1e-6:
            continue
        b = (x[j] - x[i]) / (y[j] - y[i])
        dentro = np.abs(x - (x[i] + b * (y - y[i]))) < tol
        if mejor is None or dentro.sum() > mejor.sum():
            mejor = dentro
    if mejor is None or mejor.sum() < 5:
        return None
    b, a = np.polyfit(y[mejor], x[mejor], 1)
    return float(a), float(b), mejor


def bordes(xy, uv, W, H, margen_px=6, bin_m=0.015):
    """Bordes del tablero a partir de los puntos del plano (torso xy) y sus pixeles. Un borde solo cuenta donde no
    lo corta la imagen (los puntos extremos lejos del margen de la imagen).
    Devuelve {"yaw": rad del borde del fondo, "x_fondo", "y_izq", "y_der" (en el marco girado por yaw, o None),
    "n_fondo": tramos usados}, o None si no se ve el borde del fondo."""
    if len(xy) < 200:
        return None
    x, y = xy[:, 0], xy[:, 1]
    u, v = uv[:, 0], uv[:, 1]
    # 1. Borde del fondo: en cada franja de y, el punto mas lejano (si no esta en el borde de arriba de la imagen)
    ys, xs = [], []
    for y0 in np.arange(y.min(), y.max(), bin_m):
        sel = np.nonzero((y >= y0) & (y < y0 + bin_m))[0]
        if len(sel) < 5:
            continue
        k = sel[np.argsort(x[sel])[-3:]]
        if (v[k] <= margen_px).any() or (u[k] <= margen_px).any() or (u[k] >= W - 1 - margen_px).any():
            continue
        ys.append(y0 + bin_m / 2)
        xs.append(float(np.median(x[k])))
    rec = _recta_ransac(np.array(ys), np.array(xs))
    if rec is None:
        return None
    a, b, inl = rec
    yaw = -math.atan(b)
    # 2. En el marco de la mesa (girado por yaw): fondo y laterales
    c, s_ = math.cos(-yaw), math.sin(-yaw)
    xr, yr = c * x - s_ * y, s_ * x + c * y
    out = {"yaw": yaw, "n_fondo": int(inl.sum())}
    k = np.argsort(xr)[-max(10, len(xr) // 200):]
    out["x_fondo"] = float(np.median(xr[k]))
    for lado, signo in (("y_izq", 1), ("y_der", -1)):
        vals = []
        for x0 in np.arange(xr.min(), xr.max(), bin_m):
            sel = np.nonzero((xr >= x0) & (xr < x0 + bin_m))[0]
            if len(sel) < 5:
                continue
            k = sel[np.argsort(signo * yr[sel])[-3:]]
            if (u[k] <= margen_px).any() or (u[k] >= W - 1 - margen_px).any() or (v[k] >= H - 1 - margen_px).any():
                continue
            vals.append(float(np.median(yr[k])))
        # el borde es el extremo que se repite (las franjas tapadas por un brazo dan valores mas cortos)
        out[lado] = float(signo * np.percentile(signo * np.array(vals), 80)) if len(vals) >= 4 else None
    return out


def ajuste_rigido_2d(A, B):
    """Giro + traslacion (yaw, t) que lleva los puntos A (N x 2) a B (N x 2) por minimos cuadrados."""
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    H = (A - ca).T @ (B - cb)
    yaw = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    return yaw, cb - R @ ca


# --- medida completa ----------------------------------------------------------------------------------------
@dataclass
class MedidaMesa:
    ok: bool
    motivo: str = ""
    n_fotogramas: int = 0
    # plano (torso)
    z_mesa_torso: float = float("nan")         # altura del tablero en x = y = 0 del torso (m, negativa)
    altura_suelo: float = float("nan")          # con cinematica.altura_pelvis
    incl_pitch_deg: float = float("nan")        # inclinacion del plano en el torso (+ = sube hacia delante)
    incl_roll_deg: float = float("nan")         # (+ = sube hacia la izquierda)
    plano_residuo_mm: float = float("nan")      # desviacion tipica de los inliers
    plano_inliers: float = float("nan")         # fraccion de los puntos de la banda
    validos: float = float("nan")               # fraccion de pixeles con profundidad
    prof_rango_m: tuple = (float("nan"), float("nan"))   # profundidad del tablero visto (percentiles 2 y 98)
    # marco de la mesa (torso)
    centro: tuple = (float("nan"), float("nan"))
    yaw_deg: float = float("nan")
    x_borde: float = float("nan")               # borde cercano, en el eje del robot (y = 0)
    d: float = float("nan")                     # x_borde - frente del pecho
    lateral: float = float("nan")               # y del centro de la mesa (+ = a la izquierda)
    marcadores: dict = field(default_factory=dict)   # id -> {"torso": (x, y), "residuo_mm", "veces"}
    residuo_marcadores_mm: float = float("nan")
    metodo: str = ""                            # "aruco", "aruco+borde" (1 ArUco y el giro del borde) o "bordes"
    yaw_borde_deg: float = float("nan")         # giro del borde del fondo (comprobacion cruzada)
    centro_bordes: tuple = (float("nan"), float("nan"))   # centro solo con los bordes (si se ven)
    huella_imagen: list = field(default_factory=list)  # esquinas de la imagen sobre el plano (torso xy)

    def texto(self):
        if not self.ok:
            return f"MESA NO MEDIDA: {self.motivo}"
        ids = ",".join(str(i) for i in sorted(self.marcadores))
        return (f"d = {self.d * 100:5.1f} cm (borde x {self.x_borde:.3f}), lateral {self.lateral * 100:+5.1f} cm, "
                f"giro {self.yaw_deg:+5.2f} grados, mesa a {self.altura_suelo:.3f} m del suelo "
                f"(plano {self.incl_pitch_deg:+.1f}/{self.incl_roll_deg:+.1f} grados, ruido "
                f"{self.plano_residuo_mm:.1f} mm), {self.metodo}: ArUco [{ids}] (residuo "
                f"{self.residuo_marcadores_mm:.1f} mm), giro del borde {self.yaw_borde_deg:+.2f}")


def medir(fotogramas, cfg, R, t, banda_m=0.08, paso=4):
    """MedidaMesa a partir de una lista de fotogramas (reto.camara.Fotograma) con la camara quieta.
    R, t: pose de la camara (marco optico -> torso)."""
    esc = cfg["escena"]
    h_pelvis = cfg["cinematica"]["altura_pelvis"]
    z_esperada = esc["mesa"]["alto"] - h_pelvis
    if not fotogramas:
        return MedidaMesa(False, "sin fotogramas")
    meta = fotogramas[0].meta
    escala = float(meta.get("escala_prof_m", 0.001))

    # 1-2. Plano con los puntos de todos los fotogramas en la banda de la mesa
    nubes = [nube(f.prof, meta, paso, escala, con_pixeles=True) for f in fotogramas]
    P = np.concatenate([a for a, _ in nubes])
    UV = np.concatenate([b for _, b in nubes])
    validos = float(np.mean([f.validos() for f in fotogramas]))
    Pt = P @ R.T + t
    banda = np.abs(Pt[:, 2] - z_esperada) < banda_m
    pl = ajustar_plano(P[banda])
    if pl is None:
        return MedidaMesa(False, f"sin plano: {int(banda.sum())} puntos cerca de la altura esperada", len(fotogramas),
                          validos=validos)
    n, dpl, inl = pl
    Q = P[banda][inl]
    Qt_xy = (Q @ R.T + t)[:, :2]
    Q_uv = UV[banda][inl]
    res = Q @ n + dpl
    # Plano en el torso
    nt = R @ n
    dt = dpl - nt @ t
    if nt[2] < 0:
        nt, dt = -nt, -dt
    z0 = -dt / nt[2]
    m = MedidaMesa(True, n_fotogramas=len(fotogramas), z_mesa_torso=float(z0), altura_suelo=float(z0 + h_pelvis),
                   incl_pitch_deg=float(math.degrees(math.atan2(-nt[0], nt[2]))),
                   incl_roll_deg=float(math.degrees(math.atan2(-nt[1], nt[2]))),
                   plano_residuo_mm=float(res.std() * 1000), plano_inliers=float(inl.mean()), validos=validos,
                   prof_rango_m=tuple(float(v) for v in np.percentile(Q[:, 2], [2, 98])))

    # Huella de la imagen sobre el plano (esquinas de la imagen)
    W, H = int(meta["ancho"]), int(meta["alto"])
    for uv in ((0, H - 1), (W - 1, H - 1), (W - 1, 0), (0, 0)):
        p = rayo_plano(uv, meta, n, dpl)
        if p is not None:
            m.huella_imagen.append(tuple(float(v) for v in (R @ p + t)[:2]))

    # 3. ArUco: centro medio de cada id en los fotogramas
    ar = esc["aruco"]
    obs = {}
    for f in fotogramas:
        for i, (c, _) in detectar_aruco(f.color, ar["diccionario"]).items():
            obs.setdefault(i, []).append(c)
    esperado = {ident: (x, y) for ident, x, y in esquinas_aruco(cfg).values()}
    A, B, ids = [], [], []
    for i, cs in obs.items():
        if i not in esperado:
            continue
        p = rayo_plano(np.median(cs, axis=0), meta, n, dpl)
        if p is None:
            continue
        pt = R @ p + t
        A.append(esperado[i])
        B.append(pt[:2])
        ids.append(i)
        m.marcadores[i] = {"torso": (float(pt[0]), float(pt[1])), "veces": len(cs)}
    hx, hy = esc["mesa"]["largo_x"] / 2, esc["mesa"]["ancho_y"] / 2
    bd = bordes(Qt_xy, Q_uv, W, H)
    if bd is not None:
        m.yaw_borde_deg = math.degrees(bd["yaw"])
        Rb = _rot2(bd["yaw"])
        yl, yr_ = bd["y_izq"], bd["y_der"]
        yc = (yl + yr_) / 2 if yl is not None and yr_ is not None else \
            (yl - hy if yl is not None else (yr_ + hy if yr_ is not None else None))
        if yc is not None:
            m.centro_bordes = tuple(float(v) for v in Rb @ np.array([bd["x_fondo"] - hx, yc]))

    A, B = np.array(A, float).reshape(-1, 2), np.array(B, float).reshape(-1, 2)
    if len(ids) >= 2:
        yaw, tr = ajuste_rigido_2d(A, B)
        m.metodo = "aruco"
    elif len(ids) == 1 and bd is not None:
        yaw = bd["yaw"]
        tr = B[0] - _rot2(yaw) @ A[0]
        m.metodo = "aruco+borde"
    elif bd is not None and not math.isnan(m.centro_bordes[0]):
        yaw, tr = bd["yaw"], np.array(m.centro_bordes)
        m.metodo = "bordes"
    else:
        m.ok = False
        m.motivo = (f"se ven {len(ids)} ArUco de la mesa {sorted(obs)} y "
                    f"{'no se ve el borde del fondo' if bd is None else 'no se ven los laterales'}")
        return m

    # 4. Marco de la mesa
    Rz = _rot2(yaw)
    if len(ids):
        err = B - (A @ Rz.T + tr)
        for i, e in zip(ids, err):
            m.marcadores[i]["residuo_mm"] = float(np.linalg.norm(e) * 1000)
        m.residuo_marcadores_mm = float(np.sqrt((err ** 2).sum(axis=1).mean()) * 1000)
    m.centro = (float(tr[0]), float(tr[1]))
    m.yaw_deg = float(math.degrees(yaw))
    # Borde cercano: recta x_mesa = -largo/2 en la mesa; su corte con y = 0 del torso
    p0 = tr + Rz @ np.array([-hx, 0.0])                 # centro del borde cercano
    dirb = Rz @ np.array([0.0, 1.0])                    # direccion del borde
    s = -p0[1] / dirb[1] if abs(dirb[1]) > 1e-9 else 0.0
    m.x_borde = float(p0[0] + s * dirb[0])
    m.d = m.x_borde - X_PECHO
    m.lateral = float(tr[1])
    return m


def _rot2(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def esperada(cfg):
    """Donde deberia estar la mesa (config): centro (x, y), yaw 0, x del borde cercano y d."""
    d = cfg["escena"]["d_borde_mesa"]
    x_borde = X_PECHO + d
    return {"x_borde": x_borde, "d": d, "centro": (x_borde + cfg["escena"]["mesa"]["largo_x"] / 2, 0.0),
            "yaw_deg": 0.0}


def instrucciones(m, cfg, tol_cm=1.0, tol_deg=1.0):
    """Lo que hay que mover para llevar la mesa a su sitio (texto para el operador) y si ya esta."""
    if not m.ok:
        return [m.motivo], False
    e = esperada(cfg)
    out, bien = [], True
    dx = (m.x_borde - e["x_borde"]) * 100
    dy = m.lateral * 100
    dyaw = m.yaw_deg
    if abs(dx) > tol_cm:
        out.append(f"{'ALEJA' if dx < 0 else 'ACERCA'} la mesa {abs(dx):.1f} cm")
        bien = False
    if abs(dy) > tol_cm:
        out.append(f"mueve la mesa {abs(dy):.1f} cm a la {'DERECHA' if dy > 0 else 'IZQUIERDA'} del robot")
        bien = False
    if abs(dyaw) > tol_deg:
        # yaw > 0: el fondo de la mesa va hacia la izquierda del robot -> girar en sentido horario visto desde arriba
        out.append(f"gira la mesa {abs(dyaw):.1f} grados: el lado IZQUIERDO del robot hacia "
                   f"{'ATRAS (hacia el robot)' if dyaw < 0 else 'DELANTE (lejos del robot)'}")
        bien = False
    if m.metodo != "aruco":
        # Con un solo ArUco (o ninguno) el giro sale del borde del fondo: en el gemelo en marcha, hasta ~1.5 grados
        # de error. No se da por buena la colocacion hasta ver los dos ArUco lejanos.
        out.append(f"OJO: solo {len(m.marcadores)} ArUco ({m.metodo}): el giro es aproximado; mueve la mesa hasta "
                   f"ver los dos del fondo")
        bien = False
    elif bien:
        out.append(f"MESA EN SU SITIO (d = {m.d * 100:.1f} cm, +-{tol_cm:.0f} cm y +-{tol_deg:.0f} grados)")
    return out, bien


# --- giro de la mesa visto por la camara (deriva del yaw de la IMU; supervisor) ----------------------------------
def plano_torso(m):
    """(n, z0) del tablero en el torso a partir de una MedidaMesa: n.p = n[2] * z0."""
    n = np.array([-math.tan(math.radians(m.incl_pitch_deg)), -math.tan(math.radians(m.incl_roll_deg)), 1.0])
    return n / np.linalg.norm(n), float(m.z_mesa_torso)


def rayo_plano_torso(uv, meta, R, t, plano):
    """Punto del torso donde el rayo del pixel uv corta el plano (n, z0) del torso. None si no lo corta."""
    fx, fy, cx, cy = intrinsecos(meta)
    d = R @ np.array([(uv[0] - cx) / fx, (uv[1] - cy) / fy, 1.0])
    n, z0 = plano
    den = n @ d
    if abs(den) < 1e-9:
        return None
    s = (n[2] * z0 - n @ t) / den
    return t + s * d if s > 0 else None


def giro_mesa(color, meta, R, t, plano, cfg, det=None):
    """Giro (rad) de la mesa en el torso con los dos ArUco del fondo (config: lejana_izq y lejana_der): 0 = recta; positivo = girada a la
    izquierda (antihorario visto desde arriba). Si el cuerpo gira +a, la mesa se ve girar -a. None si no se ven los
    dos. det: detecciones ya hechas (detectar_aruco) para no repetirlas."""
    ids = cfg["escena"]["aruco"]["ids"]
    det = det if det is not None else detectar_aruco(color, cfg["escena"]["aruco"]["diccionario"])
    a, b = ids["lejana_izq"], ids["lejana_der"]
    if a not in det or b not in det:
        return None
    pa = rayo_plano_torso(det[a][0], meta, R, t, plano)
    pb = rayo_plano_torso(det[b][0], meta, R, t, plano)
    if pa is None or pb is None:
        return None
    v = pa - pb                                       # de la derecha a la izquierda: (0, +ancho) si esta recta
    return math.atan2(-v[0], v[1])


def rumbos_aruco(color, meta, R, t, plano, cfg, det=None):
    """{id: rumbo (rad)} de cada ArUco de la mesa visible, visto desde el torso: atan2(y, x) de su centro sobre el
    tablero. La mesa no se mueve: si el cuerpo gira +a, todos los rumbos cambian -a (basta con UN marcador; un
    balanceo lateral de 5 mm cambia el rumbo ~0.4 grados a 0.75 m)."""
    det = det if det is not None else detectar_aruco(color, cfg["escena"]["aruco"]["diccionario"])
    out = {}
    for ident in cfg["escena"]["aruco"]["ids"].values():
        if ident in det:
            p = rayo_plano_torso(det[ident][0], meta, R, t, plano)
            if p is not None:
                out[ident] = math.atan2(p[1], p[0])
    return out
