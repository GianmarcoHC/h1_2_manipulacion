"""Mapa de alcance (Hito 1, PDF §6.1.1 y §6.1.2): que parte de la mesa alcanza cada mano y ve la camara,
y como cambia con la distancia d de la mesa. Se ejecuta en la laptop (no mueve nada):

    ./pc.sh herramientas/mapa_alcance.py                     # d = 0.10 ... 0.35
    ./pc.sh herramientas/mapa_alcance.py --d 0.15 0.20 --paso 0.02 --altura 0.05

Metodo:
  1. Rejilla de puntos en el marco del torso, a la altura de agarre (TCP a --altura sobre el tablero).
  2. Para cada punto y cada mano, IK (reto/cinematica.py) con dos familias de orientacion:
       - palma abajo: normal de la palma hacia -z o inclinada 20/35 grados hacia los dedos, con los dedos en
         cualquier direccion (cada 30 grados);
       - de lado:     normal de la palma horizontal, dedos 15 o 45 grados hacia abajo.
  3. Para cada d, cada solucion se comprueba en MuJoCo (modelo oficial con manos + mesa y bandejas de
     sim/mundo.py): ningun eslabon del brazo o la mano a menos de --holgura de la mesa o las bandejas, ni
     chocando con el propio robot. Ademas se comprueba si los muslos tocan el tablero.
  4. Lo que ve la camara: pose NOMINAL (reto/geometria.py, punto de partida del PDF §3).

Salida en datos/alcance_<fecha>/: un mapa PNG por d, curva.png (cobertura frente a d) y resumen.json.
"""
import argparse
import copy
import json
import os
import sys
import time

import cv2
import mujoco
import numpy as np
import pinocchio as pin

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, "sim"))
from reto import config, geometria  # noqa: E402
from reto.cinematica import Cinematica, rotacion  # noqa: E402
import mundo  # noqa: E402

LADOS = ("izquierda", "derecha")
# "Palma abajo": normal de la palma a 0, 20 o 35 grados de la vertical, inclinada hacia donde apuntan los
# dedos (los dedos bajan). Con la palma exactamente horizontal se pierden ~10 cm de alcance; el equipo
# anterior acepto hasta 35 grados.
INCLINACIONES = (0, 20, 35)
SIGNO = {"izquierda": 1.0, "derecha": -1.0}


# ---------------------------------------------------------------------------------------------------------
# Orientaciones candidatas
# ---------------------------------------------------------------------------------------------------------
def orientaciones(lado):
    """Lista de (familia, etiqueta, R) a probar para una mano."""
    out = []
    for incl in INCLINACIONES:                             # palma abajo, inclinada hacia los dedos
        for yaw in range(-180, 180, 30):
            a, t = np.radians(yaw), np.radians(incl)
            dedos = [np.cos(a) * np.cos(t), np.sin(a) * np.cos(t), -np.sin(t)]
            normal = [np.cos(a) * np.sin(t), np.sin(a) * np.sin(t), -np.cos(t)]
            out.append(("abajo", (incl, yaw), rotacion(dedos, normal)))
    for beta in (15, 45):                                  # de lado, dedos hacia abajo
        for yaw in (-45, 0, 45):
            a, b = np.radians(yaw), np.radians(beta)
            dedos = [np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), -np.sin(b)]
            for s in (1, -1):                              # palma hacia un lado o hacia el otro
                normal = [-np.sin(a) * s, np.cos(a) * s, 0]
                out.append(("lado", f"{beta}/{yaw}/{s}", rotacion(dedos, normal)))
    return out


def semillas(lado):
    s = SIGNO[lado]
    # brazo adelante y abajo, sobre la mesa (encontrada a mano con la IK)
    base = np.array([-0.46, -0.04 * s, -0.14 * s, 1.5, 1.32 * s, 0.09, 1.04 * s])
    return [base, np.zeros(7), np.array([-0.8, 0.2 * s, 0, 0.8, 0, 0, 0])]


# ---------------------------------------------------------------------------------------------------------
# Choques en MuJoCo
# ---------------------------------------------------------------------------------------------------------
class Choques:
    """Modelo oficial con manos + mesa y bandejas en la distancia d; comprueba posturas de los brazos."""

    def __init__(self, cfg, holgura):
        self.cfg = cfg
        xml = f"""<mujoco>
  <include file="{config.MJCF_MANOS}"/>
  <compiler meshdir="{os.path.join(config.MODELO_MANOS, 'meshes')}"/>
  <asset>{mundo.assets(cfg)}</asset>
  <worldbody>{_solo_mesa(cfg)}</worldbody>
</mujoco>"""
        m = mujoco.MjModel.from_xml_string(xml)
        self.m, self.d = m, mujoco.MjData(m)
        nombres_g = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
        self.entorno = np.array([n.startswith(("tablero", "bandeja", "pata", "labio", "asa")) for n in nombres_g])
        m.geom_margin[self.entorno] = holgura               # contacto en cuanto se acerca a menos de holgura
        pelvis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        cuerpo_de = m.geom_bodyid
        self.es_robot = np.array([self._cuelga_de(m, cuerpo_de[g], pelvis) for g in range(m.ngeom)])
        nb = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        self.es_pierna = np.array([any(k in nb[cuerpo_de[g]] for k in ("hip", "knee", "ankle"))
                                   for g in range(m.ngeom)])
        self.brazo_de = {}
        for lado, pre in (("izquierda", ("left_shoulder", "left_elbow", "left_wrist", "L_")),
                          ("derecha", ("right_shoulder", "right_elbow", "right_wrist", "R_"))):
            self.brazo_de[lado] = np.array([nb[cuerpo_de[g]].startswith(pre) for g in range(m.ngeom)])
        jq = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]  # noqa: E731
        from reto.cinematica import JUNTAS
        self.qadr = {lado: np.array([jq(n) for n in JUNTAS[lado]]) for lado in LADOS}
        self.altura = cfg["cinematica"]["altura_pelvis"]
        self._base = self._pares_robot_en_reposo()

    @staticmethod
    def _cuelga_de(m, b, raiz):
        while b > 0 and b != raiz:
            b = m.body_parentid[b]
        return b == raiz

    def poner(self, q_brazos):
        d = self.d
        d.qpos[:] = self.m.qpos0
        d.qpos[2] = self.altura
        for lado, q in q_brazos.items():
            d.qpos[self.qadr[lado]] = q
        mujoco.mj_forward(self.m, d)

    def _pares(self):
        out = set()
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            out.add((min(c.geom1, c.geom2), max(c.geom1, c.geom2), c.dist))
        return out

    def _pares_robot_en_reposo(self):
        """Pares robot-robot que ya se tocan con los brazos a 0: no cuentan (dedos entre si, etc.)."""
        self.poner({})
        return {(a, b) for a, b, _ in self._pares() if self.es_robot[a] and self.es_robot[b]}

    def libre(self, lado, q):
        """True si el brazo `lado` en q no se acerca al entorno ni choca con el robot."""
        self.poner({lado: q})
        for a, b, dist in self._pares():
            brazo = self.brazo_de[lado][a] or self.brazo_de[lado][b]
            if not brazo:
                continue
            if self.entorno[a] or self.entorno[b]:
                return False                                   # a menos de la holgura de mesa o bandeja
            if self.es_robot[a] and self.es_robot[b] and (a, b) not in self._base and dist < 0:
                return False                                   # choca consigo mismo
        return True

    def muslos_libres(self):
        """True si, con los brazos a 0, las piernas no tocan el tablero (sin holgura)."""
        self.poner({})
        for a, b, dist in self._pares():
            if ((self.es_pierna[a] and self.entorno[b]) or (self.es_pierna[b] and self.entorno[a])) and dist < 0:
                return False
        return True


def _solo_mesa(cfg):
    """La estacion sin los objetos (son lo que se coge)."""
    texto = mundo.worldbody(cfg)
    return texto[:texto.index("    <body name=\"obj_")] if "<body name=\"obj_" in texto else texto


# ---------------------------------------------------------------------------------------------------------
# Programa
# ---------------------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--d", type=float, nargs="+", default=[0.10, 0.15, 0.20, 0.25, 0.30, 0.35],
                    help="distancias del pecho al borde de la mesa (m)")
    ap.add_argument("--paso", type=float, default=0.025, help="paso de la rejilla (m)")
    ap.add_argument("--altura", type=float, default=0.05, help="TCP sobre el tablero (m)")
    ap.add_argument("--holgura", type=float, default=0.01, help="distancia minima brazo-mesa (m)")
    ap.add_argument("--altura-pelvis", type=float, help="cambia cinematica.altura_pelvis de config/reto.yaml")
    ap.add_argument("--camara", choices=("nominal", "referencia", "provisional", "calibracion"), default="nominal",
                    help="pose de la camara para lo que se ve (reto/mesa.py: pose_camara)")
    args = ap.parse_args()

    cfg = config.cargar()
    if args.altura_pelvis:
        cfg["cinematica"]["altura_pelvis"] = args.altura_pelvis
    cin = Cinematica(cfg)
    z_mesa = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]   # en el torso
    z_tcp = z_mesa + args.altura
    xs = np.arange(0.15, 0.90 + 1e-9, args.paso)
    ys = np.arange(-0.60, 0.60 + 1e-9, args.paso)
    print(f"Mesa a z = {z_mesa:+.3f} m del torso; TCP a {args.altura * 100:.0f} cm sobre ella. "
          f"Rejilla {len(xs)} x {len(ys)}.")

    # --- 1-2. IK en la rejilla (no depende de d) -------------------------------------------------------
    t0 = time.monotonic()
    sol = {lado: {} for lado in LADOS}        # sol[lado][(i, j)] = {"abajo": [q...], "lado": [q...], "yaw_abajo": [...]}
    for lado in LADOS:
        oris = orientaciones(lado)
        previa = None
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                if SIGNO[lado] * y < -0.40:                  # mas de 40 cm al otro lado: ni se intenta
                    continue
                p = np.array([x, y, z_tcp])
                hallado = {"abajo": [], "lado": [], "yaw_abajo": []}
                # Filtro rapido: si ni siquiera la posicion se alcanza (sin orientacion), no hay nada que probar
                qp, okp, err_p, _ = cin.ik(lado, pin.SE3(np.eye(3), p), previa if previa is not None
                                           else semillas(lado)[0], iter_max=60, peso_rot=0.0)
                if err_p > cin.err_p_max:
                    continue
                for fam, etiq, R in oris:
                    if len(hallado[fam]) >= (4 if fam == "abajo" else 2):
                        continue
                    for s in [qp] + ([previa] if previa is not None else []) + semillas(lado)[:1]:
                        q, ok, _, _ = cin.ik(lado, pin.SE3(R, p), s, iter_max=60)
                        if ok:
                            hallado[fam].append(q)
                            if fam == "abajo":
                                hallado["yaw_abajo"].append(etiq)
                            previa = q
                            break
                if hallado["abajo"] or hallado["lado"]:
                    sol[lado][(i, j)] = hallado
        print(f"  IK {lado}: {len(sol[lado])} puntos con alguna solucion ({time.monotonic() - t0:.0f} s)",
              flush=True)

    # --- camara: lo que ve del tablero ---------------------------------------------------------------
    choq0 = Choques(cfg, args.holgura)
    choq0.poner({})
    x_puntera = max(choq0.d.geom_xpos[g][0] + choq0.m.geom_rbound[g]
                    for g in range(choq0.m.ngeom)
                    if "ankle_roll" in (mujoco.mj_id2name(choq0.m, mujoco.mjtObj.mjOBJ_BODY,
                                                          choq0.m.geom_bodyid[g]) or ""))
    from reto import mesa as rmesa
    R_cam, t_cam = rmesa.pose_camara(cfg, args.camara)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    pts = np.stack([X.ravel(), Y.ravel(), np.full(X.size, z_mesa)], axis=1)
    _, vis = geometria.proyectar(pts, R_cam, t_cam, cfg)
    visible = vis.reshape(X.shape)
    print(f"Camara ({args.camara}) en el torso: {np.round(t_cam, 3)}")

    # --- 3-4. Para cada d: choques, cobertura y mapa ---------------------------------------------------
    salida = os.path.join(config.DATOS, "alcance_" + time.strftime("%Y%m%d_%H%M%S")
                          + f"_pelvis{int(round(cfg['cinematica']['altura_pelvis'] * 100))}_{args.camara}")
    os.makedirs(salida, exist_ok=True)
    resumen = {"altura_tcp_sobre_mesa": args.altura, "inclinaciones_palma_deg": list(INCLINACIONES), "holgura": args.holgura, "paso": args.paso,
               "camara": args.camara, "camara_torso": t_cam.tolist(),
               "carrito": cfg["escena"].get("carrito"), "altura_pelvis": cfg["cinematica"]["altura_pelvis"],
               "por_d": []}
    for dval in args.d:
        c2 = copy.deepcopy(cfg)
        c2["escena"]["d_borde_mesa"] = float(dval)
        geo = mundo.geometria(c2)
        choq = Choques(c2, args.holgura)
        alc = {lado: {fam: np.zeros(X.shape, bool) for fam in ("abajo", "lado")} for lado in LADOS}
        for lado in LADOS:
            for (i, j), h in sol[lado].items():
                for fam in ("abajo", "lado"):
                    alc[lado][fam][i, j] = any(choq.libre(lado, q) for q in h[fam])
        x0, cx = geo["x_borde"], geo["x_centro"]
        en_mesa = (X >= x0) & (X <= x0 + c2["escena"]["mesa"]["largo_x"]) & \
                  (np.abs(Y) <= c2["escena"]["mesa"]["ancho_y"] / 2)
        zr = c2["escena"]["zona_recogida"]
        en_zona = (np.abs(X - cx) <= zr["x"] / 2) & (np.abs(Y) <= zr["y"] / 2)
        abajo_alguna = alc["izquierda"]["abajo"] | alc["derecha"]["abajo"]
        util = abajo_alguna & visible
        bandejas = {}
        for letra, (bx, by) in geo["bandejas"].items():
            i, j = int(np.argmin(np.abs(xs - bx))), int(np.argmin(np.abs(ys - by)))
            mismo = "izquierda" if by > 0 else "derecha"
            otro = "derecha" if mismo == "izquierda" else "izquierda"
            bandejas[letra] = {"mano_de_su_lado": bool(alc[mismo]["abajo"][i, j]),
                               "mano_contraria": bool(alc[otro]["abajo"][i, j])}
        # Linea de las bandejas (y = +-y_centro): hasta que x llega la mano de su lado con la palma abajo
        linea = {}
        for lado, sy in (("izquierda", 1), ("derecha", -1)):
            j = int(np.argmin(np.abs(ys - sy * c2["escena"]["bandeja"]["y_centro"])))
            xs_ok = xs[alc[lado]["abajo"][:, j] & (xs >= x0)]
            linea[lado] = [float(xs_ok.min()), float(xs_ok.max())] if len(xs_ok) else None
        fila = {
            "d": dval, "x_borde_mesa": x0, "muslos_libres": choq.muslos_libres(),
            "linea_bandejas_x": linea,
            "zona_util_pct": float(100 * (util & en_zona).sum() / max(en_zona.sum(), 1)),
            "mesa_util_pct": float(100 * (util & en_mesa).sum() / max(en_mesa.sum(), 1)),
            "x_max_abajo": float(X[abajo_alguna & en_mesa].max()) if (abajo_alguna & en_mesa).any() else None,
            "x_min_visible": float(X[visible & en_mesa].min()) if (visible & en_mesa).any() else None,
            "bandejas": bandejas,
        }
        resumen["por_d"].append(fila)
        print(f"d = {dval:.2f} (borde en x = {x0:.3f}): muslos {'libres' if fila['muslos_libres'] else 'TOCAN'}, "
              f"zona util {fila['zona_util_pct']:.0f} %, mesa util {fila['mesa_util_pct']:.0f} %, "
              f"linea de bandejas x izq {linea['izquierda']} der {linea['derecha']}, "
              f"bandejas (su lado / contraria): "
              + " ".join(f"{k}:{'si' if v['mano_de_su_lado'] else 'no'}/{'si' if v['mano_contraria'] else 'no'}"
                         for k, v in bandejas.items()), flush=True)
        dibujar(os.path.join(salida, f"mapa_d{int(round(dval * 100)):02d}.png"), xs, ys, alc, visible,
                c2, geo, fila, args)
    curva(os.path.join(salida, "curva.png"), resumen["por_d"])
    with open(os.path.join(salida, "resumen.json"), "w", encoding="utf-8") as f:
        json.dump(resumen, f, indent=2, ensure_ascii=False)
    print(f"Resultados en {salida}")


# ---------------------------------------------------------------------------------------------------------
# Dibujo (vista desde arriba: el robot abajo, su izquierda a la izquierda de la imagen)
# ---------------------------------------------------------------------------------------------------------
ESC = 600  # px por metro


def _px(x, y, x_min, y_max):
    return int(round((y_max - y) * ESC)), int(round((x_max_img - (x - x_min)) * ESC))


def dibujar(ruta, xs, ys, alc, visible, cfg, geo, fila, args):
    global x_max_img
    x_min, x_max, y_min, y_max = xs[0], xs[-1], ys[0], ys[-1]
    x_max_img = x_max - x_min
    W, H = int((y_max - y_min) * ESC) + 1, int((x_max - x_min) * ESC) + 1
    img = np.full((H + 60, W, 3), 255, np.uint8)
    p = args.paso
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            izq, der = alc["izquierda"]["abajo"][i, j], alc["derecha"]["abajo"][i, j]
            lado = alc["izquierda"]["lado"][i, j] or alc["derecha"]["lado"][i, j]
            if (izq or der) and visible[i, j]:
                col = (60, 170, 60) if izq and der else ((120, 210, 90) if izq else (90, 210, 160))
            elif izq or der:
                col = (70, 200, 235)                             # se alcanza sin verse (amarillo)
            elif lado and visible[i, j]:
                col = (60, 110, 170)                             # solo de lado (marron)
            elif visible[i, j]:
                col = (170, 215, 235)                            # se ve, no se alcanza (beige)
            else:
                continue
            u0, v0 = _px(x + p / 2, y + p / 2, x_min, y_max)
            u1, v1 = _px(x - p / 2, y - p / 2, x_min, y_max)
            cv2.rectangle(img, (u0, v0), (u1, v1), col, -1)
    m = cfg["escena"]["mesa"]
    x0, cx = geo["x_borde"], geo["x_centro"]
    a, b = _px(x0 + m["largo_x"], m["ancho_y"] / 2, x_min, y_max), _px(x0, -m["ancho_y"] / 2, x_min, y_max)
    cv2.rectangle(img, a, b, (0, 0, 0), 2)
    zr = cfg["escena"]["zona_recogida"]
    a, b = _px(cx + zr["x"] / 2, zr["y"] / 2, x_min, y_max), _px(cx - zr["x"] / 2, -zr["y"] / 2, x_min, y_max)
    _rect_trazos(img, a, b, (0, 0, 0))
    lb = cfg["escena"]["bandeja"]["lado"] / 2
    for letra, (bx, by) in geo["bandejas"].items():
        a, b = _px(bx + lb, by + lb, x_min, y_max), _px(bx - lb, by - lb, x_min, y_max)
        cv2.rectangle(img, a, b, (80, 80, 80), 2)
        cv2.putText(img, letra, (a[0] + 4, a[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1)
    # robot: pelvis en el origen
    o = _px(0, 0, x_min, y_max)
    cv2.circle(img, (o[0], min(o[1], H - 5)), 6, (0, 0, 0), -1)
    t1 = (f"d = {fila['d']:.2f} m (borde en x = {fila['x_borde_mesa']:.2f})  zona util {fila['zona_util_pct']:.0f} %  "
          f"muslos {'libres' if fila['muslos_libres'] else 'TOCAN'}")
    t2 = "verde: se ve y se coge palma abajo (oscuro: las dos manos)  amarillo: sin verse  marron: solo de lado  beige: solo se ve"
    cv2.putText(img, t1, (8, H + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.putText(img, t2, (8, H + 46), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1)
    cv2.imwrite(ruta, img)


def _rect_trazos(img, a, b, col, paso=10):
    (u0, v0), (u1, v1) = a, b
    for u in range(min(u0, u1), max(u0, u1), 2 * paso):
        cv2.line(img, (u, v0), (min(u + paso, max(u0, u1)), v0), col, 1)
        cv2.line(img, (u, v1), (min(u + paso, max(u0, u1)), v1), col, 1)
    for v in range(min(v0, v1), max(v0, v1), 2 * paso):
        cv2.line(img, (u0, v), (u0, min(v + paso, max(v0, v1))), col, 1)
        cv2.line(img, (u1, v), (u1, min(v + paso, max(v0, v1))), col, 1)


def curva(ruta, filas):
    W, H, m = 640, 360, 50
    img = np.full((H, W, 3), 255, np.uint8)
    ds = [f["d"] for f in filas]
    if len(ds) < 2:
        return
    sx = lambda d: int(m + (d - min(ds)) / (max(ds) - min(ds)) * (W - 2 * m))  # noqa: E731
    sy = lambda v: int(H - m - v / 100 * (H - 2 * m))  # noqa: E731
    cv2.line(img, (m, H - m), (W - m, H - m), (0, 0, 0), 1)
    cv2.line(img, (m, H - m), (m, m), (0, 0, 0), 1)
    for clave, col in (("zona_util_pct", (60, 150, 60)), ("mesa_util_pct", (40, 110, 180))):
        pts = [(sx(f["d"]), sy(f[clave])) for f in filas]
        for a, b in zip(pts, pts[1:]):
            cv2.line(img, a, b, col, 2)
        for f, pt in zip(filas, pts):
            cv2.circle(img, pt, 4, col if f["muslos_libres"] else (0, 0, 255), -1)
    for d in ds:
        cv2.putText(img, f"{d:.2f}", (sx(d) - 14, H - m + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    for v in (0, 50, 100):
        cv2.putText(img, f"{v}%", (8, sy(v) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    cv2.putText(img, "verde: zona de recogida util  marron: mesa util  (rojo: muslos tocan)", (m, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    cv2.putText(img, "d (m)", (W - m - 10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    cv2.imwrite(ruta, img)


x_max_img = 0.0

if __name__ == "__main__":
    main()
