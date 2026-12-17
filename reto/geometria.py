"""Geometria de la camara D435i: pose nominal en el torso y proyeccion de puntos a pixeles.

Pose NOMINAL (punto de partida del PDF §3, no calibracion): la medida en el reto del seguidor de linea
(config/reto.yaml, seccion `camara`): altura sobre el suelo, inclinacion respecto del torso y roll; la x, de la
malla de la cabeza (camara.x_torso). La calibracion de verdad (Hito 2) la sustituye.

Marco optico de la camara (convencion de librealsense/OpenCV): z hacia delante (eje optico), x a la derecha
de la imagen, y hacia abajo de la imagen. T_torso_camara lleva puntos del marco optico al torso.
"""
import numpy as np


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def pose_camara_nominal(cfg, x_puntera=None):
    """(R, t): rotacion y posicion del marco optico en el torso: altura e inclinacion medidas (PDF §3) y la x de
    config camara.x_torso (de la malla de la cabeza). x_puntera ya no se usa (se deja por compatibilidad)."""
    c = cfg["camara"]
    t = np.array([c["x_torso"], 0.0, c["altura_suelo"] - cfg["cinematica"]["altura_pelvis"]])
    # Camara mirando al frente: z_opt = +x torso, x_opt = -y torso, y_opt = -z torso
    R0 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    # Inclinacion hacia abajo: giro alrededor del eje y del torso; luego el roll alrededor del eje optico
    R = rot_y(np.radians(c["inclinacion_torso_deg"])) @ R0 @ rot_z_optico(np.radians(c["roll_deg"]))
    return R, t


def rot_z_optico(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def proyectar(p_torso, R, t, cfg):
    """Pixeles (u, v) de puntos del torso (N x 3) y una mascara de los que caen dentro de la imagen."""
    c = cfg["camara"]
    p_cam = (np.asarray(p_torso, float) - t) @ R          # R^T (p - t), por filas
    z = p_cam[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = c["fx"] * p_cam[:, 0] / z + c["cx"]
        v = c["fy"] * p_cam[:, 1] / z + c["cy"]
    dentro = (z > 0.05) & (u >= 0) & (u < c["ancho"]) & (v >= 0) & (v < c["alto"])
    return np.stack([u, v], axis=1), dentro


def visible(xy, z, R, t, cfg, margen_px=50):
    """Si el punto (x, y) de la mesa (altura z, torso) cae en la imagen con al menos margen_px de los bordes (un objeto
    alli se ve entero: robot 17 dic, la esfera pegada al borde de abajo no se detectaba). Devuelve (bool, (u, v))."""
    uv, dentro = proyectar(np.array([[xy[0], xy[1], z]]), R, t, cfg)
    u, v = float(uv[0, 0]), float(uv[0, 1])
    c = cfg["camara"]
    ok = bool(dentro[0]) and margen_px <= u <= c["ancho"] - margen_px and margen_px <= v <= c["alto"] - margen_px
    return ok, (u, v)

