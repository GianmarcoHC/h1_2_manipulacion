"""Percepcion de los objetos (nivel 2): color + profundidad -> lista de objetos en el marco del TORSO.

Bloque "Percepcion" del PDF §5: entra el fotograma (color y profundidad) y la pose de la camara (calibracion), sale
cada objeto con identidad, posicion, orientacion en planta, confianza y marca de tiempo. Funciona igual con la
camara en vivo (FuenteServidor) que con datos grabados (FuenteDataset): solo recibe Fotogramas.

Metodo (PDF §6.2.1, la pista del plano):
  1. El plano del tablero (RANSAC sobre la nube, el mismo que el nivel 1: dianas._plano).
  2. Lo que SOBRESALE del plano entre `alto_min` y `alto_max`, dentro de la zona de recogida (+ margen): candidatos.
     Asi se separan los objetos de la mesa sin depender de la luz. Las bandejas quedan fuera de la zona; los brazos,
     en la pose de espera, por encima de alto_max (y si se da `excluir`, los puntos cerca de las manos se quitan:
     PDF §6.2.4, el modelo sabe donde estan sus eslabones).
  3. Grupos: componentes conexas de la mascara de candidatos en la imagen (cada 2 px).
  4. De cada grupo, en el torso: la ALTURA (percentil 95 sobre el plano), los puntos de ARRIBA (por encima del 70 %
     de la altura) dan el CENTRO en planta y el rectangulo minimo (ancho, largo, giro): la camara ve la cara de
     arriba entera y solo una o dos de los lados (PDF §6.2.3: el centroide de toda la nube se iria hacia la camara).
  5. Identidad (PDF §6.2.2): el color (tono HSV de los pixeles del grupo) y el tamano (alto, ancho) contra la tabla
     `nivel2.objetos` de la config; asignacion uno a uno (el mejor reparto). La confianza baja si dos se parecen.
"""
import itertools
import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from reto import dianas, mesa


@dataclass
class Objeto:
    nombre: str                   # de la tabla nivel2.objetos ("?" si no se reconoce)
    p: tuple                      # centro del objeto en el torso (m): x, y del centro de la cara de arriba; z a media altura
    giro_deg: float               # orientacion en planta del lado largo (-90..90), 0 = a lo largo de x
    alto: float                   # m sobre el tablero
    ancho: float                  # m, lado corto del rectangulo minimo de la cara de arriba
    largo: float                  # m, lado largo
    tono: float                   # tono HSV medio (OpenCV, 0..180)
    saturacion: float
    confianza: float              # 0..1
    n_puntos: int
    uv: tuple                     # centro en la imagen (px)
    coste: dict = field(default_factory=dict)    # coste de cada nombre de la tabla (diagnostico)
    orientacion: int = 0          # 0 = la de la tabla; k = nivel2.objetos[nombre].orientaciones[k-1] (p. ej. prisma de pie)


@dataclass
class ResultadoObjetos:
    ok: bool
    motivo: str = ""
    objetos: list = field(default_factory=list)
    normal_torso: tuple = (0.0, 0.0, 1.0)
    z_mesa_torso: float = float("nan")
    t: float = 0.0                # marca de tiempo (time.time() del ultimo fotograma)
    descartados: list = field(default_factory=list)     # (uv, motivo)


def _dif_tono(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def coste_y_orientacion(obs, ref, c):
    """(coste, orientacion): el menor coste entre la orientacion de la tabla (0) y las de ref["orientaciones"] (k: una
    lista de cambios de medidas, p. ej. el prisma DE PIE {alto: 0.10, ancho: 0.04, largo: 0.04})."""
    mejor = (coste(obs, ref, c), 0)
    for k, cambio in enumerate(ref.get("orientaciones") or [], start=1):
        v = coste(obs, dict(ref, **cambio), c)
        if v < mejor[0]:
            mejor = (v, k)
    return mejor


def coste(obs, ref, c):
    """Lo distinto que es una observacion (dict con tono, sat, alto, ancho, largo) de un objeto de la tabla. Si la
    observacion esta CORTADA por el borde de la imagen (obs["cortado"]), su planta no es fiable: solo cuentan el color y
    la altura."""
    k = c["pesos"]
    # alto_visto: el alto que MIDE la camara (robot 11 y 17 dic: el cubo de 6 cm sale 4-5 cm, la esfera de 7 sale ~6): con
    # el alto real, la esfera (6.1 visto) se parecia mas al cubo (6.0) que a si misma (7.0) y solo la saturacion las separaba
    alto_ref = ref.get("alto_visto", ref["alto"])
    if ref.get("tono") is None:                       # objeto sin color (blanco, gris): penaliza lo saturado
        cst = k["tono"] * max(0.0, obs["saturacion"] - ref.get("saturacion", 30) - 40.0) / 30.0
    elif obs["saturacion"] < c.get("saturacion_min", 60) / 2:
        # Un objeto SIN color (blanco, gris) no puede ser uno de color: su tono no significa nada (sale 0 = rojo, cerca del
        # naranja del prisma: robot 11 dic, el cubo blanco salia "prisma")
        # ref["penal_sin_color"]: la esfera GRIS azulada (sat 55-84) con poca luz baja de 30 y con 3.0 salia "cubo" (robot 17 dic)
        cst = k["tono"] * ref.get("penal_sin_color", 3.0)
    else:
        cst = k["tono"] * _dif_tono(obs["tono"], ref["tono"]) / 30.0
    if ref.get("saturacion") is not None:
        cst += k["saturacion"] * abs(obs["saturacion"] - ref["saturacion"]) / 100.0
    if obs.get("cortado"):
        return float(cst + k["alto"] * abs(obs["alto"] - alto_ref) / 0.03)
    if "relleno" in obs:          # lo que llena la cara de arriba su rectangulo: caja ~1.0, esfera/cilindro (circulo) ~0.79
        r_ref = ref.get("relleno", 1.0 if ref.get("forma") == "caja" else math.pi / 4)
        cst += k.get("relleno", 1.0) * abs(obs["relleno"] - r_ref) / 0.1
    cst += k["alto"] * abs(obs["alto"] - alto_ref) / 0.03
    cst += k["ancho"] * abs(obs["ancho"] - ref["ancho"]) / 0.03
    if ref.get("largo") is not None:
        cst += k["largo"] * abs(obs["largo"] - ref["largo"]) / 0.03
    return float(cst)


def asignar(obs, tabla, c):
    """Reparto uno a uno de observaciones a nombres que minimiza el coste total. Devuelve [(nombre|None, coste,
    confianza)] en el orden de obs. Confianza: lo que se aleja el mejor nombre del segundo, y que el coste sea bajo."""
    nombres = list(tabla)
    C = np.array([[coste_y_orientacion(o, tabla[n], c)[0] for n in nombres] for o in obs]) if obs \
        else np.zeros((0, len(nombres)))
    k = min(len(obs), len(nombres))
    # Busqueda completa (pocos objetos: 4! repartos x combinaciones de observaciones)
    mejor, mejor_tot = None, np.inf
    for cols in itertools.permutations(range(len(nombres)), k):
        for filas in itertools.combinations(range(len(obs)), k):
            tot = sum(C[f, cc] for f, cc in zip(filas, cols))
            if tot < mejor_tot:
                mejor, mejor_tot = list(zip(filas, cols)), tot
    out = [(None, float("nan"), 0.0)] * len(obs)
    for f, cc in mejor or []:
        fila = np.sort(C[f])
        segundo = fila[1] if len(fila) > 1 else fila[0] + 10
        margen = (segundo - C[f, cc]) / max(segundo, 1e-6)
        conf = float(np.clip(margen, 0, 1) * math.exp(-C[f, cc] / c["coste_max"]))
        nombre = nombres[cc] if C[f, cc] <= c["coste_max"] else None
        out[f] = (nombre, float(C[f, cc]), conf if nombre is not None else 0.0)
    return out


def _fusionar(sels, Pt, h, c):
    """Une los TROZOS de un mismo objeto (robot 11 dic: la esfera gris salia en dos por sus sombras, y un trozo se
    llevaba el nombre "cubo"): dos componentes cuyos puntos de arriba quedan a menos de `fusion_hueco_m` y que JUNTOS
    no pasan de `fusion_largo_m` (el objeto mas grande de planta casi redonda: la esfera, 7 cm), o de
    `fusion_largo_mismo_color_m` si son del mismo color (el prisma tumbado, 10 cm). Dos objetos distintos que se tocan
    pasan de eso (cubo + esfera: 13 cm)."""
    hueco, l_max, l_color = c.get("fusion_hueco_m", 0.012), c.get("fusion_largo_m", 0.085), c.get(
        "fusion_largo_mismo_color_m", 0.115)
    if hueco <= 0 or len(sels) < 2:
        return sels
    grupos = [(np.asarray(s), cl) for s, cl in sels]

    def arriba(s):
        hk = h[s]
        xy = Pt[s[hk > 0.5 * np.percentile(hk, 95)], :2] if len(s) else np.zeros((0, 2))
        return xy[:: max(1, len(xy) // 150)]
    cambio = True
    while cambio:
        cambio = False
        xys = [arriba(s) for s, _ in grupos]
        for i in range(len(grupos)):
            for j in range(i + 1, len(grupos)):
                a, b = xys[i], xys[j]
                if len(a) == 0 or len(b) == 0:
                    continue
                if np.min(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)) > hueco:
                    continue
                (_, _), (w, l), _ = cv2.minAreaRect((np.vstack([a, b]) * 1000).astype(np.float32))
                lim = l_color if grupos[i][1] == grupos[j][1] else l_max
                if max(w, l) / 1000 > lim:
                    continue
                grupos[i] = (np.concatenate([grupos[i][0], grupos[j][0]]), grupos[i][1])
                del grupos[j]
                cambio = True
                break
            if cambio:
                break
    return grupos


def detectar(fotogramas, cfg, R, t, excluir=None, plano=None):
    """ResultadoObjetos de los fotogramas (la profundidad de todos, el color medio). R, t: pose de la camara en el
    torso (mesa.pose_camara). excluir: lista de (centro_torso, radio) a ignorar (las manos). plano: el de
    dianas._plano si ya se tiene."""
    c = cfg["nivel2"]["percepcion"]
    if not fotogramas:
        return ResultadoObjetos(False, "sin fotogramas")
    meta = fotogramas[0].meta
    pl, motivo = (plano, "") if plano is not None else dianas._plano(fotogramas, cfg, R, t)
    if pl is None:
        return ResultadoObjetos(False, motivo)
    n, dpl, nt, med = pl
    z0 = med.z_mesa_torso
    res = ResultadoObjetos(True, normal_torso=tuple(float(v) for v in nt), z_mesa_torso=float(z0),
                           t=float(getattr(fotogramas[-1], "t", time.time())))
    escala = float(meta.get("escala_prof_m", 0.001))
    paso = int(c["paso_px"])
    # Profundidad: mediana de los fotogramas (quita el ruido y los huecos sueltos)
    pila = np.stack([f.prof.astype(np.float32) for f in fotogramas])
    pila[pila == 0] = np.nan
    with np.errstate(all="ignore"):
        prof = np.nan_to_num(np.nanmedian(pila, axis=0), nan=0.0)
    P, UV = mesa.nube(prof, meta, paso, escala, con_pixeles=True)
    Pt = P @ R.T + t
    h = Pt @ np.asarray(nt) - nt[2] * z0                 # altura sobre el plano del tablero
    # Zona de recogida (centrada en el tablero) + margen, en el marco del torso
    esc = cfg["escena"]
    xc = mesa.X_PECHO + esc["d_borde_mesa"] + esc["mesa"]["largo_x"] / 2
    if med.centro is not None:
        xc = med.centro[0]
    zx, zy = esc["zona_recogida"]["x"] / 2 + c["margen_zona"], esc["zona_recogida"]["y"] / 2 + c["margen_zona"]
    yc = med.centro[1] if med.centro is not None else 0.0
    cand = (h > c["alto_min"]) & (h < c["alto_max"]) & (np.abs(Pt[:, 0] - xc) < zx) & (np.abs(Pt[:, 1] - yc) < zy)
    # Las bandejas (su borde sobresale 2 cm) no son objetos
    lb = esc["bandeja"]["lado"] / 2 + c["margen_bandeja"]
    for bx, by in mesa.bandejas(cfg).values():
        cand &= ~((np.abs(Pt[:, 0] - bx) < lb) & (np.abs(Pt[:, 1] - by) < lb))
    for centro, radio in excluir or []:
        cand &= np.linalg.norm(Pt - np.asarray(centro), axis=1) > radio
    if not cand.any():
        return res
    # Mascara en la rejilla (cada `paso` px) y componentes conexas
    # Mascara en la rejilla (cada `paso` px) y componentes conexas, POR TONO: dos objetos que se tocan o se tapan
    # forman una sola mancha, pero tienen colores distintos (PDF §4). Clases: los picos del histograma de tono de los
    # pixeles saturados; cada punto va al pico mas cercano; los grises (poco saturados) son otra clase.
    color = np.mean([f.color.astype(np.float32) for f in fotogramas], axis=0).astype(np.uint8)
    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    H, W = prof.shape[0] // paso + 1, prof.shape[1] // paso + 1
    idx_cand = np.nonzero(cand)[0]
    uvc = UV[idx_cand]
    pxc = hsv[np.clip(uvc[:, 1], 0, hsv.shape[0] - 1), np.clip(uvc[:, 0], 0, hsv.shape[1] - 1)].astype(float)
    sat = pxc[:, 1] > c["saturacion_min"]
    clase = np.full(len(idx_cand), -1)
    if sat.any():
        hist = np.bincount((pxc[sat, 0] // 6).astype(int) % 30, minlength=30).astype(float)
        hs = hist + 0.5 * (np.roll(hist, 1) + np.roll(hist, -1))
        picos = [i for i in range(30) if hs[i] >= hs[i - 1] and hs[i] > hs[(i + 1) % 30]
                 and hist[i] >= c["puntos_min"] / 4]
        centros = np.array([(i + 0.5) * 6 for i in picos]) if picos else np.array([float(np.median(pxc[sat, 0]))])
        dif = np.abs(pxc[sat, 0][:, None] - centros[None, :]) % 180
        clase[sat] = np.argmin(np.minimum(dif, 180 - dif), axis=1)
    et_cand = np.zeros(len(idx_cand), int)
    n_tot = 0
    ij = (uvc // paso).astype(int)
    clase_de = {}
    for cl in np.unique(clase):
        q = clase == cl
        rej = np.zeros((H, W), np.uint8)
        rej[ij[q, 1], ij[q, 0]] = 255
        rej = cv2.morphologyEx(rej, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        n_et, et = cv2.connectedComponents(rej, connectivity=8)
        et_cand[q] = np.where(et[ij[q, 1], ij[q, 0]] > 0, et[ij[q, 1], ij[q, 0]] + n_tot, 0)
        for k in range(1, n_et):
            clase_de[k + n_tot] = int(cl)
        n_tot += n_et - 1
    sels = [(idx_cand[et_cand == k], clase_de.get(k, -1)) for k in range(1, n_tot + 1)]
    sels = _fusionar(sels, Pt, h, c)
    alto_img, ancho_img = prof.shape[:2]
    borde = c.get("borde_px", 4)
    obs, grupos = [], []
    for sel, _ in sels:
        if len(sel) < c["puntos_min"]:
            if len(sel):
                res.descartados.append((tuple(UV[sel].mean(axis=0).round(1)), f"{len(sel)} puntos"))
            continue
        hk = h[sel]
        alto = float(np.percentile(hk, 95))
        arriba = sel[hk > 0.7 * alto]
        xy = Pt[arriba, :2]
        if len(xy) < 5:
            continue
        rect = cv2.minAreaRect((xy * 1000).astype(np.float32))
        (cx_, cy_), (a_, b_), ang = rect
        largo, ancho = max(a_, b_) / 1000, min(a_, b_) / 1000
        giro = ang if a_ >= b_ else ang + 90.0             # direccion del lado largo
        giro = (giro + 90.0) % 180.0 - 90.0
        uv = UV[sel]
        px = hsv[np.clip(uv[:, 1], 0, hsv.shape[0] - 1), np.clip(uv[:, 0], 0, hsv.shape[1] - 1)].astype(float)
        sat_ok = px[:, 1] > c["saturacion_min"]
        tono = 0.0
        if sat_ok.any():
            ang_t = px[sat_ok, 0] * math.pi / 90.0         # media circular del tono (0..180 -> 0..2pi)
            tono = (math.degrees(math.atan2(np.sin(ang_t).mean(), np.cos(ang_t).mean())) / 2.0) % 180.0
        # Relleno (forma de la cara de arriba) con los puntos MAS altos: con 0.7 x alto entraban los bordes de las caras
        # laterales y el ruido de profundidad de los bordes (robot 11 dic: cubo al fondo, relleno 0.76 -> "esfera")
        xy_r = Pt[sel[hk > c.get("relleno_alto_frac", 0.7) * alto], :2]
        if len(xy_r) < 5:
            xy_r = xy
        r_r = cv2.minAreaRect((xy_r * 1000).astype(np.float32))
        casco = cv2.convexHull((xy_r * 1000).astype(np.float32))
        relleno = float(cv2.contourArea(casco) / max(r_r[1][0] * r_r[1][1], 1e-6))
        cortado = bool(np.any(uv[:, 1] >= alto_img - borde) or np.any(uv[:, 0] <= borde)
                       or np.any(uv[:, 0] >= ancho_img - borde))
        o = {"tono": tono, "saturacion": float(np.median(px[:, 1])), "alto": alto, "ancho": ancho, "largo": largo,
             "relleno": relleno, "cortado": cortado}
        obs.append(o)
        grupos.append((sel, cx_ / 1000, cy_ / 1000, giro, uv))
    tabla = cfg["nivel2"]["objetos"]
    for o, (sel, x, y, giro, uv), (nombre, cst, conf) in zip(obs, grupos, asignar(obs, tabla, c)):
        z = float(nt[2] * z0 - nt[0] * x - nt[1] * y) / nt[2] + o["alto"] / 2      # en el plano bajo (x, y), + medio alto
        ori = coste_y_orientacion(o, tabla[nombre], c)[1] if nombre else 0
        res.objetos.append(Objeto(nombre or "?", (float(x), float(y), z), float(giro), o["alto"], o["ancho"],
                                  o["largo"], o["tono"], o["saturacion"], conf, int(len(sel)),
                                  tuple(float(v) for v in uv.mean(axis=0)),
                                  {"coste": cst, "relleno": round(o["relleno"], 2), "cortado": o["cortado"]}, ori))
    return res


def excluir_manos(cin, q14, cfg, lados=("izquierda", "derecha")):
    """Esferas (centro en el torso, radio) que cubren cada mano con los brazos en q14 (PDF §6.2.4: el modelo del
    robot sabe donde estan sus eslabones): la palma (TCP) y la muneca."""
    r = cfg["nivel2"]["percepcion"]["radio_mano"]
    out = []
    for lado, sl in (("izquierda", slice(0, 7)), ("derecha", slice(7, 14))):
        if lado not in lados:
            continue
        T = cin.fk(lado, np.asarray(q14)[sl])
        out.append((T.translation, r))
        out.append((T.translation - 0.12 * T.rotation[:, 0], r))      # hacia la muneca
    return out


def dibujar(color, res, cfg=None):
    """Imagen con cada objeto: su contorno aproximado (centro), nombre, confianza y posicion."""
    img = color.copy()
    for o in res.objetos:
        u, v = int(o.uv[0]), int(o.uv[1])
        col = (0, 255, 0) if o.nombre != "?" else (0, 0, 255)
        cv2.circle(img, (u, v), 6, col, 2)
        txt = f"{o.nombre} {o.confianza:.2f} ({o.p[0]:.3f},{o.p[1]:+.3f}) {o.giro_deg:+.0f}"
        cv2.putText(img, txt, (u - 60, v - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (u - 60, v - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
    for uv, mot in res.descartados:
        cv2.drawMarker(img, (int(uv[0]), int(uv[1])), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 8, 1)
    return img
