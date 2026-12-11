"""Hito 2: calibracion camara-torso con los ArUco del dorso de las manos (PDF §5 y §6.1.3).

Idea (la "pista" del PDF: dos nubes de puntos / mano-ojo): el robot lleva la mano a varias poses. En cada una:
  - las juntas MEDIDAS (rt/lowstate) y la cinematica directa dicen donde esta la muneca en el torso;
  - la camara ve el centro del marcador del dorso (pixel) y su profundidad.
El marcador esta pegado en el dorso en un sitio que no se conoce con precision. Incognitas: la pose de la camara en
el torso (6) y el centro del marcador en el marco de cada muneca (3 + 3). Se ajustan por minimos cuadrados:
  residuo de pixel   = (u, v) medido - proyeccion del centro predicho
  residuo de prof.   = (z medida - z predicha) * peso_prof   (px por m: la profundidad pesa menos que el pixel)
Con ~15 poses por mano distintas en posicion y orientacion, hay 3 x 30 = 90 ecuaciones para 12 incognitas.

Juntas medidas, no consignas (PDF §6.1.4): con el brazo cediendo por la gravedad, la consigna no es donde esta.

    from reto import calibracion as cal
    poses = cal.generar_poses(cfg, cin, ch, R0, t0)          # {lado: [q7, ...]}
    m = cal.muestra(lado, q7_medida, fotogramas, cfg)        # None si no se ve el marcador
    res = cal.resolver(muestras, cfg, cin, R0, t0)
    cal.guardar(res, carpeta)                                # datos/calibracion.json (+ copia con fecha)
"""
import json
import math
import os
import time
from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from reto import config, mesa
from reto.cinematica import rotacion

MUNECA = {"izquierda": "left_wrist_yaw_link", "derecha": "right_wrist_yaw_link"}
SIGNO = {"izquierda": 1.0, "derecha": -1.0}
ARCHIVO = "calibracion.json"                    # en datos/: la ultima (la usa mesa.pose_camara("calibracion"))


def muneca(cin, lado, q7):
    """pin.SE3 de wrist_yaw_link en el torso."""
    cin._poner(lado, q7)
    return cin.d.oMf[cin.m.getFrameId(MUNECA[lado])].copy()


def centro_nominal(cfg, lado):
    """Donde se cree que esta el centro del marcador en el marco de la muneca (punto de partida del ajuste)."""
    c = cfg["calibracion"]["marcador_centro_nominal"]
    return np.array([c[0], SIGNO[lado] * c[1], c[2]], float)


# --- poses -----------------------------------------------------------------------------------------------------
def generar_poses(cfg, cin, ch, R_cam, t_cam, n_por_mano=None, semilla=0, latido=None,
                  lados=("izquierda", "derecha")):
    """Poses (q7) por mano con el dorso hacia la camara, alcanzables, sin choques (con la otra mano en la pose de
    espera) y con el marcador entero en la imagen. Ordenadas para que los saltos entre seguidas sean cortos."""
    c = cfg["calibracion"]
    n_por_mano = n_por_mano or c["poses_por_mano"]
    rng = np.random.default_rng(semilla)
    esp = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    q_esp = {"izquierda": esp[:7], "derecha": esp[7:]}
    z_mesa = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]
    cam = cfg["camara"]
    W, H = cam["ancho"], cam["alto"]
    meta = {"fx": cam["fy"], "fy": cam["fy"], "cx": W / 2 - 0.5, "cy": H / 2 - 0.5}
    abierta = [1000] * 6
    out = {}
    for lado in lados:
        s = SIGNO[lado]
        otro = "derecha" if lado == "izquierda" else "izquierda"
        buenas, intentos = [], 0
        semillas = [q_esp[lado], np.array([-0.5, 0.2 * s, 0.0, 1.0, 0.0, 0.0, 0.0]),
                    np.array([-0.8, 0.3 * s, -0.3 * s, 1.2, 0.8 * s, 0.1, 0.5 * s])]
        while len(buenas) < n_por_mano and intentos < 4000:
            intentos += 1
            if latido is not None and intentos % 20 == 0:
                latido()
            p = np.array([rng.uniform(*c["caja_x"]), s * rng.uniform(*c["caja_y"]),
                          z_mesa + rng.uniform(*c["altura_sobre_mesa"])])
            hacia_cam = (t_cam - p) / np.linalg.norm(t_cam - p)
            # el dorso mira hacia la camara, inclinado al azar hasta `inclinacion_max_deg`
            eje = np.cross(hacia_cam, rng.normal(size=3))
            eje /= np.linalg.norm(eje)
            ang = math.radians(rng.uniform(0, c["inclinacion_max_deg"]))
            dorso = pin.exp3(eje * ang) @ hacia_cam
            yaw = math.radians(rng.uniform(-40, 40))
            dedos = np.array([math.cos(yaw), math.sin(yaw), -0.3])
            Rt = rotacion(dedos, -dorso)                     # z del TCP = palma = contrario del dorso
            mejor = None
            for q0 in semillas:
                q, ok, _, _ = cin.ik(lado, pin.SE3(Rt, p), q0)
                if ok and (mejor is None or np.abs(q - q_esp[lado]).sum() < np.abs(mejor - q_esp[lado]).sum()):
                    mejor = q
            if mejor is None:
                continue
            q = mejor
            if np.max(np.abs(q - q_esp[lado])) > math.radians(150):
                continue
            # marcador entero en la imagen (esquinas del papel) y de cara a la camara
            Mw = muneca(cin, lado, q)
            centro = Mw.act(centro_nominal(cfg, lado))
            normal = Mw.rotation @ np.array([0.0, s, 0.0])
            if normal @ hacia_cam < math.cos(math.radians(c["angulo_vista_max_deg"])):
                continue
            h = c["marcador_lado"] * 0.7 + 0.01
            u_ax = Mw.rotation @ np.array([1.0, 0.0, 0.0])
            v_ax = Mw.rotation @ np.array([0.0, 0.0, 1.0])
            dentro = True
            for du, dv in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                po = R_cam.T @ (centro + h * (du * u_ax + dv * v_ax) - t_cam)
                if po[2] <= 0.1:
                    dentro = False
                    break
                u, v = meta["fx"] * po[0] / po[2] + meta["cx"], meta["fy"] * po[1] / po[2] + meta["cy"]
                if not (20 <= u <= W - 20 and 20 <= v <= H - 20):
                    dentro = False
                    break
            if not dentro:
                continue
            ch.poner({lado: q, otro: q_esp[otro]}, dedos={lado: abierta})
            if ch.holgura_mesa(lado) < c["holgura_mesa"] or ch.choca_consigo(lado):
                continue
            if any(np.max(np.abs(q - b)) < math.radians(8) for b in buenas):
                continue                                     # demasiado parecida a otra
            buenas.append(q)
        out[lado] = _ordenar(buenas, q_esp[lado])
    return out


def _ordenar(qs, q0):
    """Vecino mas cercano desde q0 (saltos cortos entre poses seguidas)."""
    quedan, orden, actual = list(qs), [], q0
    while quedan:
        k = int(np.argmin([np.max(np.abs(q - actual)) for q in quedan]))
        actual = quedan.pop(k)
        orden.append(actual)
    return orden


# --- muestras --------------------------------------------------------------------------------------------------
@dataclass
class Muestra:
    lado: str
    q: list                     # 7 juntas MEDIDAS
    uv: list                    # centro del marcador (px)
    z: float                    # profundidad en el centro (m; nan si no hay)
    n_fotos: int
    q_obj: list = None          # 7 consignas en ese momento (para comparar, PDF §6.1.4)


def muestra(lado, q_medida, fotogramas, cfg, q_consigna=None):
    """Centro del marcador de esa mano (media de los fotogramas en que se ve) y su profundidad. None si no se ve."""
    c = cfg["calibracion"]
    ident = c["ids"][lado]
    uvs, zs = [], []
    for f in fotogramas:
        det = mesa.detectar_aruco(f.color, c["diccionario"])
        if ident not in det:
            continue
        uv, esq = det[ident]
        uvs.append(uv)
        escala = float(f.meta.get("escala_prof_m", 0.001))
        u, v = int(round(uv[0])), int(round(uv[1]))
        # mediana de la profundidad dentro del marcador (mitad central del cuadrado)
        r = max(2, int(0.25 * np.linalg.norm(esq[0] - esq[2])))
        ven = f.prof[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1].astype(float) * escala
        ven = ven[ven > 0]
        if len(ven) > 5:
            zs.append(float(np.median(ven)))
    if not uvs:
        return None
    return Muestra(lado, [float(x) for x in q_medida], np.mean(uvs, axis=0).tolist(),
                   float(np.median(zs)) if zs else float("nan"), len(uvs),
                   None if q_consigna is None else [float(x) for x in q_consigna])


# --- ajuste ----------------------------------------------------------------------------------------------------
def resolver(muestras, cfg, cin, R0, t0, meta, usar="medidas"):
    """Ajuste de la camara (R, t: optico -> torso) y del centro de cada marcador. Devuelve un dict con todo, los
    residuos y la pose inicial (para ver cuanto cambio). usar="consignas": con las consignas en vez de las juntas
    medidas (solo para comparar, PDF §6.1.4)."""
    if usar == "consignas":
        muestras = [Muestra(**{**m.__dict__, "q": m.q_obj}) for m in muestras if m.q_obj is not None]
    from scipy.optimize import least_squares
    c = cfg["calibracion"]
    fx, fy, cx, cy = mesa.intrinsecos(meta)
    peso = c["peso_profundidad_px_por_m"]
    lados = sorted({m.lado for m in muestras})
    Ms = {id(m): muneca(cin, m.lado, np.array(m.q)) for m in muestras}

    def desempaquetar(x):
        R = pin.exp3(x[:3]) @ R0
        t = t0 + x[3:6]
        pm = {lado: x[6 + 3 * i:9 + 3 * i] for i, lado in enumerate(lados)}
        return R, t, pm

    def residuos(x, detalle=False):
        R, t, pm = desempaquetar(x)
        out, det = [], []
        for m in muestras:
            p = Ms[id(m)].act(pm[m.lado])
            po = R.T @ (p - t)
            u, v = fx * po[0] / po[2] + cx, fy * po[1] / po[2] + cy
            r = [u - m.uv[0], v - m.uv[1]]
            if not math.isnan(m.z):
                r.append((po[2] - m.z) * peso)
            out += r
            if detalle:
                # distancia 3D entre el punto predicho y el medido (rayo por la profundidad)
                if not math.isnan(m.z):
                    pm_ = np.array([(m.uv[0] - cx) / fx, (m.uv[1] - cy) / fy, 1.0]) * m.z
                    e3 = float(np.linalg.norm(po - pm_))
                else:
                    e3 = float("nan")
                det.append({"lado": m.lado, "px": float(np.hypot(*r[:2])), "mm": e3 * 1000})
        return (np.array(out), det) if detalle else np.array(out)

    x0 = np.zeros(6 + 3 * len(lados))
    for i, lado in enumerate(lados):
        x0[6 + 3 * i:9 + 3 * i] = centro_nominal(cfg, lado)
    sol = least_squares(residuos, x0, loss="soft_l1", f_scale=2.0)
    R, t, pm = desempaquetar(sol.x)
    _, det = residuos(sol.x, detalle=True)
    px = np.array([d["px"] for d in det])
    mm = np.array([d["mm"] for d in det])
    ang0 = math.degrees(np.linalg.norm(pin.log3(R @ R0.T)))
    return {"fecha": time.strftime("%Y-%m-%d %H:%M:%S"), "origen": "Hito 2: ArUco del dorso de las manos",
            "R": R.tolist(), "t": t.tolist(),
            "centro_marcador_muneca": {k: v.tolist() for k, v in pm.items()},
            "n_poses": len(muestras), "n_por_mano": {lado: sum(m.lado == lado for m in muestras) for lado in lados},
            "residuo_px_medio": float(px.mean()), "residuo_px_max": float(px.max()),
            "residuo_mm_medio": float(np.nanmean(mm)) if np.isfinite(mm).any() else None,
            "residuo_mm_max": float(np.nanmax(mm)) if np.isfinite(mm).any() else None,
            "cambio_desde_inicial": {"mm": float(np.linalg.norm(t - t0) * 1000), "grados": ang0},
            "muestras": [m.__dict__ for m in muestras], "detalle": det}


def guardar(res, carpeta):
    os.makedirs(carpeta, exist_ok=True)
    with open(os.path.join(carpeta, "calibracion.json"), "w") as f:
        json.dump(res, f, indent=1)
    with open(os.path.join(config.DATOS, ARCHIVO), "w") as f:
        json.dump(res, f, indent=1)
    return os.path.join(config.DATOS, ARCHIVO)


def cargar():
    ruta = os.path.join(config.DATOS, ARCHIVO)
    if not os.path.exists(ruta):
        raise FileNotFoundError(f"no hay {ruta}: calibrar primero (herramientas/calibrar_camara.py)")
    with open(ruta, encoding="utf-8") as f:
        r = json.load(f)
    return np.array(r["R"], float), np.array(r["t"], float), r
