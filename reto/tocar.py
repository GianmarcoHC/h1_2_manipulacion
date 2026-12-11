"""Planificacion del nivel 1: tocar una diana con la yema del indice (mano en "senalar").

    plan = planificar(cin, ch, lado, p_diana, normal, q_desde)
    plan.q_alto     postura con la yema a `alto` sobre la diana (de aqui baja y aqui vuelve)
    plan.q_fondo    postura con la yema `hundir` por debajo del tablero: el descenso va hacia ella y se para al tocar
    plan.q_contacto postura con la yema justo en el tablero (para comprobar holguras)

Orientacion: el indice apunta hacia delante y hacia abajo, `alfa` grados bajo el tablero, girado `psi` en el plano
de la mesa; la yema mira hacia el tablero (ejes de cinematica.rotacion). Se prueban varias y se queda la que:
  - tiene IK en las tres posturas (alto, contacto, fondo), seguidas (la de antes es la semilla de la siguiente);
  - toca con el indice: el resto de la mano y el brazo quedan a mas de `holgura` del tablero en el contacto;
  - baja recto: la bajada son puntos de paso por IK sobre la recta (cada ~1.3 cm; el cuerpo los recorre con una
    sola minima sacudida, reto/cuerpo.py Camino) y la yema se aparta < `desvio_max` de la vertical de la diana;
  - no choca con el propio robot;
  - y, entre las buenas, la que menos mueve las juntas desde q_desde.
El punto de contacto no es el TCP: se toma el vertice de la malla del indice mas bajo segun la normal, y la IK se
corrige para que ESE punto quede sobre la diana (dos vueltas).
"""
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

from reto.cinematica import rotacion
from reto.mano import SENALAR

FALANGE = {"izquierda": "L_index_intermediate", "derecha": "R_index_intermediate"}


@dataclass
class PlanToque:
    lado: str
    p_diana: tuple
    q_alto: np.ndarray
    q_fondo: np.ndarray
    q_contacto: np.ndarray
    alfa_deg: float
    psi_deg: float
    giro_deg: float
    holgura_m: float
    desvio_mm: float
    err_contacto_mm: float
    notas: list = field(default_factory=list)
    bajada: list = field(default_factory=list)          # puntos de paso de alto a fondo (sin alto), en recta


def _ejes_mesa(n):
    n = np.asarray(n, float) / np.linalg.norm(n)
    e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
    e1 /= np.linalg.norm(e1)
    return n, e1, np.cross(n, e1)


def _rot(alfa, psi, n, e1, e2, giro=0.0):
    """Indice alfa bajo el tablero, girado psi en su plano; la yema hacia el tablero, girada `giro` sobre el dedo."""
    dedos = np.cos(alfa) * (np.cos(psi) * e1 + np.sin(psi) * e2) - np.sin(alfa) * n
    R = rotacion(dedos, -n)
    c, s_ = np.cos(giro), np.sin(giro)
    return R @ np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def planificar(cin, ch, lado, p_diana, normal, q_desde, cfg_n1=None, latido=None):
    c = {"alto": 0.06, "hundir": 0.02, "holgura": 0.015, "desvio_max": 0.002,
         "alfas": [35, 45, 55, 65, 75], "psis": [-15, 0, 15, 30], "giros": [0, 20, 40], **(cfg_n1 or {})}
    n, e1, e2 = _ejes_mesa(normal)
    p_d = np.asarray(p_diana, float)
    # Desfase MEDIDO de cada brazo real (11 dic: la yema real = la del modelo + d): se apunta a p - d. La mano derecha
    # tocaba ~4 cm a la izquierda de donde el modelo decia; la izquierda, < 1 cm
    d = (c.get("correccion_mano_m") or {}).get(lado)
    if d is not None:
        p_d = p_d - np.asarray(d, float)
    sgn = 1.0 if lado == "izquierda" else -1.0
    mejor = None
    for giro_d in c["giros"]:
        for alfa_d in c["alfas"]:
            for psi_d in c["psis"]:
                if latido is not None:
                    latido()                          # el cuerpo espera un latido cada < 2 s
                psi = np.radians(-sgn * psi_d)        # psi > 0: el indice apunta hacia la linea media
                R = _rot(np.radians(alfa_d), psi, n, e1, e2, np.radians(sgn * giro_d))
                plan = _probar(cin, ch, lado, p_d, n, R, q_desde, c)
                if plan is None:
                    continue
                plan.alfa_deg, plan.psi_deg, plan.giro_deg = alfa_d, psi_d, giro_d
                coste = float(np.abs(plan.q_alto - q_desde).sum()) - 5.0 * min(plan.holgura_m, 0.05)
                if mejor is None or coste < mejor[0]:
                    mejor = (coste, plan)
        if mejor is not None:
            break                                     # sin girar la yema, si se puede
    return None if mejor is None else mejor[1]


def elegir(cin, ch, p_diana, normal, q_desde, cfg_n1=None, latido=None, dedos=None,
           lados=("izquierda", "derecha")):
    """Plan con la mano del lado de la diana; si no llega, con la otra. q_desde: {lado: q7}. dedos: {lado: angulos
    0..1000} medidos (ANGLE_ACT); sin ellos, "senalar". Asi un dedo averiado que se quedo abierto entra en el
    modelo de choques y el plan lo tiene en cuenta. lados: las manos montadas (con una sola, solo esa)."""
    prefer = "izquierda" if p_diana[1] >= 0 else "derecha"
    for lado in (prefer, "derecha" if prefer == "izquierda" else "izquierda"):
        if lado not in lados:
            continue
        c = dict(cfg_n1 or {})
        if dedos and dedos.get(lado) is not None:
            c["dedos"] = list(dedos[lado])
        plan = planificar(cin, ch, lado, p_diana, normal, q_desde[lado], c, latido)
        if plan is not None:
            return plan
    return None


def _ik_punto(cin, ch, lado, p_obj, n, R, semilla, dedos=SENALAR):
    """IK del TCP del indice para que el vertice mas bajo de la falange quede en p_obj (dos correcciones)."""
    T = pin.SE3(R, p_obj.copy())
    q = semilla
    for _ in range(3):
        q, ok, ep, ea = cin.ik(lado, T, q, punto="indice")
        if not ok:
            return None, None
        ch.poner({lado: q}, dedos={lado: dedos})
        p_bajo = ch.punto_mas_bajo(lado, FALANGE[lado], n)
        err = p_obj - p_bajo
        if np.linalg.norm(err) < 0.0005:
            break
        T = pin.SE3(R, T.translation + err)
    return q, float(np.linalg.norm(err))


def _probar(cin, ch, lado, p_d, n, R, q_desde, c):
    D = c.get("dedos") or SENALAR                         # angulos de los dedos de esta mano (medidos si se sabe)
    q_alto, _ = _ik_punto(cin, ch, lado, p_d + n * c["alto"], n, R, q_desde, D)
    if q_alto is None:
        return None
    # Bajada en recta: puntos de paso por IK cada ~1.5 cm, de alto a fondo (cada uno sembrado con el anterior)
    alturas = np.linspace(c["alto"], -c["hundir"], c.get("pasos_bajada", 6) + 1)[1:]
    camino, q, err = [], q_alto, 0.0
    for h in alturas:
        qn, e = _ik_punto(cin, ch, lado, p_d + n * h, n, R, q, D)
        if qn is None and h < 0:
            # Al limite del alcance: hundir menos (el contacto se detecta antes de llegar al fondo)
            qn, e = _ik_punto(cin, ch, lado, p_d - n * c.get("hundir_min", 0.006), n, R, q, D)
            if qn is None:
                return None
            camino.append(qn)
            break
        if qn is None:
            return None
        q = qn
        camino.append(q)
    q_cont, err = _ik_punto(cin, ch, lado, p_d, n, R, q_alto, D)
    if q_cont is None:
        return None
    # Contacto: el resto de la mano y el brazo lejos del tablero; nada contra el propio robot
    ch.poner({lado: q_cont}, dedos={lado: D})
    holg = ch.holgura_mesa(lado, excluir={FALANGE[lado]})
    if holg < c["holgura"] or ch.choca_consigo(lado):
        return None
    ch.poner({lado: q_alto}, dedos={lado: D})
    if ch.holgura_mesa(lado) < c["holgura"] or ch.choca_consigo(lado):
        return None
    # Desvio de la yema respecto de la vertical de la diana, tambien entre puntos de paso (el cuerpo interpola
    # las juntas en linea recta entre ellos)
    desvio = 0.0
    pts = [q_alto] + camino
    for a, b in zip(pts[:-1], pts[1:]):
        for s_ in (0.0, 0.5):
            ch.poner({lado: a + (b - a) * s_}, dedos={lado: D})
            v = ch.punto_mas_bajo(lado, FALANGE[lado], n) - p_d
            desvio = max(desvio, float(np.linalg.norm(v - (v @ n) * n)))
    if desvio > c["desvio_max"]:
        return None
    plan = PlanToque(lado, tuple(p_d), q_alto, camino[-1], q_cont, 0.0, 0.0, 0.0, holg, desvio * 1000, err * 1000)
    plan.bajada = camino
    return plan


def camino_libre(ch, lado, q0, q1, holgura=0.03, otros=None, n=12, dedos=SENALAR):
    """True si, interpolando las juntas de q0 a q1, el brazo no baja a menos de `holgura` del tablero."""
    for s in np.linspace(0, 1, n):
        ch.poner({lado: q0 + (q1 - q0) * s, **(otros or {})}, dedos={lado: dedos})
        if ch.holgura_mesa(lado) < holgura or ch.choca_consigo(lado):
            return False
    return True
