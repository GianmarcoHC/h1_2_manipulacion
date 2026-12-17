"""Servidor de la camara D435i (o de la camara virtual del gemelo): entrega fotogramas por un socket local.

En el robot va como root (pyrealsense2 solo ve la camara como root) y el resto del reto, como usuario unitree,
le pide los fotogramas con reto/camara.py (FuenteServidor). Se lanza con ./camara.sh, no a mano.

    sudo python3 camara_servidor.py --realsense          # en el robot (lo hace ./camara.sh)
    ./pc.sh camara_servidor.py --sim                     # en la laptop: camara virtual de la estacion

Solo usa la biblioteca estandar, numpy y pyrealsense2 (--realsense) o MuJoCo (--sim): vale con el python del
curso (teleop_venv) en el robot.

--realsense: color BGR 640x480 y profundidad alineada al color (en mm), con el emisor encendido. Alinear al
color hace que cada pixel de color tenga su profundidad, a cambio de perder la parte de la profundidad que el
color no ve (la profundidad ve mas cerca y mas ancho).

--sim: la estacion del reto (sim/mundo.py) vista desde la camara de la cabeza (pose nominal, reto/geometria.py, o
la que digan las --imperfecciones). Sin --gemelo, el robot quieto de pie en la postura de FSM 201 con los brazos a 0;
con --gemelo sigue al robot del gemelo abierto (la camara se mueve con el torso, los brazos aparecen en la imagen).
    ./pc.sh camara_servidor.py --sim --gemelo --escena vacia --imperfecciones robot_real
"""
import argparse
import json
import os
import socketserver
import struct
import sys
import threading
import time

import numpy as np

RAIZ = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, RAIZ)
from reto.camara import Fotograma, empaquetar, enviar_json, PUERTO_POR_DEFECTO  # noqa: E402


class Ultimo:
    """El fotograma mas reciente, compartido entre el hilo de captura y los clientes."""

    def __init__(self):
        self.cond = threading.Condition()
        self.f = None
        self.meta = {}
        self.tapada = False             # solo --sim: "tapar la camara" (pruebas del Hito 3): imagen negra, sin profundidad

    def poner(self, f):
        with self.cond:
            self.f = f
            self.cond.notify_all()

    def esperar_mas_nuevo(self, n, timeout=1.0):
        with self.cond:
            self.cond.wait_for(lambda: self.f is not None and self.f.n > n, timeout)
            return self.f if self.f is not None and self.f.n > n else None


# --- fuentes ---------------------------------------------------------------------------------------------------
def capturar_realsense(ultimo, args, parar):
    import pyrealsense2 as rs
    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, args.ancho, args.alto, rs.format.bgr8, args.fps)
    cfg.enable_stream(rs.stream.depth, args.ancho, args.alto, rs.format.z16, args.fps)
    perfil = pipe.start(cfg)
    disp = perfil.get_device()
    sensor = disp.first_depth_sensor()
    if sensor.supports(rs.option.emitter_enabled):
        sensor.set_option(rs.option.emitter_enabled, 1)
    escala = sensor.get_depth_scale()                      # m por unidad (0.001 en la D435i)
    alinear = rs.align(rs.stream.color)
    intr = perfil.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    ultimo.meta = {"origen": "realsense", "serie": disp.get_info(rs.camera_info.serial_number),
                   "fx": intr.fx, "fy": intr.fy, "cx": intr.ppx, "cy": intr.ppy, "ancho": intr.width,
                   "alto": intr.height, "distorsion": list(intr.coeffs), "escala_prof_m": escala,
                   "prof": "alineada al color, uint16 en mm", "fps": args.fps}
    print(f"[camara] D435i {ultimo.meta['serie']}: {intr.width}x{intr.height} a {args.fps} fps, "
          f"fx {intr.fx:.1f}, escala {escala}", flush=True)
    n = 0
    try:
        while not parar.is_set():
            try:
                fr = alinear.process(pipe.wait_for_frames(2000))
            except RuntimeError as e:                       # sin fotogramas en 2 s
                print(f"[camara] {e}", flush=True)
                continue
            c, d = fr.get_color_frame(), fr.get_depth_frame()
            if not c or not d:
                continue
            prof = np.asanyarray(d.get_data()).astype(np.float32) * (escala * 1000.0)
            n += 1
            ultimo.poner(Fotograma(n, c.get_timestamp() / 1000.0, time.time(),
                                   np.asanyarray(c.get_data()).copy(),
                                   np.clip(prof, 0, 65535).astype(np.uint16), ultimo.meta))
    finally:
        pipe.stop()


def pose_camara_verdadera(cfg, imp, x_puntera=None):
    """(R, t) marco optico -> torso de la camara VIRTUAL: la nominal, o la que digan las imperfecciones
    (camara.pose: referencia = la calibrada con los ArUco de las manos (referencia); mas desplazamiento y giros opcionales)."""
    from reto import geometria, mesa
    c = (imp or {}).get("camara") or {}
    R, t = mesa.pose_camara(cfg, c.get("pose", "nominal"))
    if c:
        import math
        a = [math.radians(c.get(k, 0.0)) for k in ("roll_deg", "pitch_deg", "yaw_deg")]
        # Giros pequenos en el TORSO (pitch + = mira mas abajo) y desplazamiento en el torso
        Rx, Ry = geometria.rot_x(a[0]), geometria.rot_y(a[1])
        cz, sz = math.cos(a[2]), math.sin(a[2])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        R = Rz @ Ry @ Rx @ R
        t = t + np.array([c.get("dx", 0.0), c.get("dy", 0.0), c.get("dz", 0.0)])
    return R, t


def cargar_imperfecciones(nombre):
    if not nombre:
        return {}
    import yaml
    ruta = nombre
    if not os.path.exists(ruta):
        ruta = os.path.join(RAIZ, "sim", "gemelo", "imperfecciones", nombre if nombre.endswith(".yaml") else nombre + ".yaml")
    with open(ruta, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


class CamaraVirtual:
    """La camara de la cabeza en la estacion del gemelo: render de color y profundidad (planar, como la D435i).
    La camara va pegada al torso: poner_qpos() con el estado del robot la mueve con el."""

    def __init__(self, cfg, imp=None, con_mesa=True, escena="vacia", semilla=0, fps=5.0):
        import math
        import mujoco
        sys.path.insert(0, os.path.join(RAIZ, "sim", "gemelo"))
        import modelo as mod
        self.mj = mujoco
        imp = imp or {}
        c = cfg["camara"]
        xml = mod.xml(cfg, con_mesa=con_mesa, escena=escena, semilla=semilla)
        fovy = math.degrees(2 * math.atan(c["alto"] / 2 / c["fy"]))
        xml = xml.replace("<worldbody>", f'<worldbody>\n    <camera name="d435" pos="0 0 1" fovy="{fovy:.4f}"/>', 1)
        self.m = m = mod.compilar(xml, cfg_reto=cfg)
        self.d = d = mujoco.MjData(m)
        # Robot de pie: pelvis a su altura, piernas en la postura de FSM 201, brazos a 0
        d.qpos[2] = cfg["cinematica"]["altura_pelvis"]
        juntas = m.actuator_trnid[:13, 0]
        d.qpos[m.jnt_qposadr[juntas]] = np.radians(cfg["cinematica"]["postura_pie_deg"])
        self.torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
        # La camara va DENTRO de la cabeza (detras del cristal): sin esto se ve la carcasa por dentro. El pecho queda
        # detras de la camara: ocultar el torso (y el logo) no quita nada que la camara real vea.
        logo = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "logo_link")
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in (self.torso, logo):
                m.geom_rgba[g, 3] = 0.0
        self.R_tc, self.t_tc = pose_camara_verdadera(cfg, imp)
        p = imp.get("profundidad") or {}
        self.k_ruido = p.get("ruido_mm_a_1m", 0.0) / 1000.0          # sigma = k z^2 (m)
        self.p_inval = p.get("invalidos", 0.0)
        self.rng = np.random.default_rng(semilla)
        self.camid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "d435")
        self.r = mujoco.Renderer(m, c["alto"], c["ancho"])
        self.n = 0
        self.meta = {"fx": c["fy"], "fy": c["fy"], "cx": c["ancho"] / 2 - 0.5, "cy": c["alto"] / 2 - 0.5,
                     "ancho": c["ancho"], "alto": c["alto"], "distorsion": [0, 0, 0, 0, 0], "escala_prof_m": 0.001,
                     "prof": "alineada al color, uint16 en mm", "fps": fps,
                     "nota": "MuJoCo: pixeles cuadrados y centro optico en el centro de la imagen",
                     "camara_verdadera_torso": {"R": self.R_tc.tolist(), "t": self.t_tc.tolist()}}
        self.colocar()

    def cerrar(self):
        self.r.close()

    def poner_mesa(self, puesta):
        """El gemelo con --mesa-despues: la mesa (cuerpo fijo) bajo el suelo hasta que se pone."""
        import mujoco
        b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "mesa")
        if b < 0:
            return
        if not hasattr(self, "_mesa_pos0"):
            self._mesa_pos0 = self.m.body_pos[b].copy()
        self.m.body_pos[b] = self._mesa_pos0 + (0 if puesta else np.array([0.0, 0.0, -5.0]))

    def poner_qpos(self, q):
        q = np.asarray(q, float)
        if len(q) != self.m.nq:
            raise ValueError(f"el gemelo tiene {len(q)} qpos y la camara {self.m.nq}: ¿misma --escena/--sin-mesa?")
        self.d.qpos[:] = q
        self.colocar()

    def colocar(self):
        """Pose de la camara en el mundo = torso del robot (como este) por la pose camara-torso."""
        mj, m, d = self.mj, self.m, self.d
        mj.mj_kinematics(m, d)
        Rw, pw = d.xmat[self.torso].reshape(3, 3), d.xpos[self.torso]
        Rc, pc = Rw @ self.R_tc, pw + Rw @ self.t_tc
        # MuJoCo: la camara mira hacia -z, y hacia arriba de la imagen; optico: z adelante, y abajo
        Rmj = np.stack([Rc[:, 0], -Rc[:, 1], -Rc[:, 2]], axis=1)
        q = np.zeros(4)
        mj.mju_mat2Quat(q, Rmj.ravel())
        m.cam_pos[self.camid], m.cam_quat[self.camid] = pc, q
        mj.mj_forward(m, d)

    def fotograma(self):
        r = self.r
        t0 = time.time()
        r.disable_depth_rendering()
        r.update_scene(self.d, self.camid)
        color = r.render()[:, :, ::-1].copy()                  # RGB -> BGR, como la D435i
        r.enable_depth_rendering()
        r.update_scene(self.d, self.camid)
        prof_m = r.render().astype(np.float64)
        if self.k_ruido:
            prof_m = prof_m + self.rng.normal(0.0, 1.0, prof_m.shape) * self.k_ruido * prof_m ** 2
        prof = np.where((prof_m > 0.1) & (prof_m < 10), prof_m * 1000.0, 0)
        if self.p_inval:
            prof[self.rng.random(prof.shape) < self.p_inval] = 0
        self.n += 1
        return Fotograma(self.n, t0, time.time(), color, np.round(prof).astype(np.uint16), self.meta)


def capturar_sim(ultimo, args, parar):
    """Camara virtual: la estacion del reto desde la camara de la cabeza. Con --gemelo sigue al robot del gemelo
    (le pide su qpos por el puerto de la manivela): la camara se mueve con el torso, como en el robot. Sin
    --gemelo, el robot de pie en la postura de FSM 201 con los brazos a 0, quieto."""
    import math
    import socket
    import yaml
    from reto import config

    cfg = config.cargar()
    if args.mesa:
        cfg["escena"]["mesa_colocacion"] = {"dx": args.mesa[0] / 100, "dy": args.mesa[1] / 100, "yaw_deg": args.mesa[2]}
    imp = cargar_imperfecciones(args.imperfecciones)
    cam = CamaraVirtual(cfg, imp, not args.sin_mesa, args.escena, args.semilla, args.fps_sim)
    cam.meta["origen"] = "gemelo" + (" (sigue al robot)" if args.gemelo else " (robot quieto)")
    ultimo.meta = cam.meta
    sock = None
    if args.gemelo:
        gcfg = yaml.safe_load(open(os.path.join(RAIZ, "sim", "gemelo", "gemelo.yaml"), encoding="utf-8"))
        puerto = gcfg["control_puerto"] + (args.dominio - gcfg["dds"]["dominio"])
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.2)
        dir_gemelo = ("127.0.0.1", puerto)
    print(f"[camara] camara virtual: en el torso {np.round(cam.t_tc, 3)}, eje optico "
          f"{math.degrees(math.asin(-cam.R_tc[2, 2])):.1f} grados bajo la horizontal del torso"
          f"{' (imperfecciones: ' + str(imp.get('camara')) + ')' if imp.get('camara') else ''}; "
          f"{'sigue al gemelo' if args.gemelo else 'robot quieto'}; {args.fps_sim} fps", flush=True)
    periodo, avisado = 1.0 / args.fps_sim, False
    while not parar.is_set():
        t0 = time.time()
        if sock is not None:
            try:
                sock.sendto(b'{"qpos": 1}', dir_gemelo)
                r_ = json.loads(sock.recv(65536))
                cam.poner_mesa(r_.get("mesa_puesta", True))
                cam.poner_qpos(r_["qpos"])
                avisado = False
            except (socket.timeout, OSError, KeyError, ValueError) as e:
                if not avisado:
                    print(f"[camara] sin el gemelo ({e}): imagen con la ultima pose", flush=True)
                    avisado = True
        f = cam.fotograma()
        if ultimo.tapada:
            f.color[:] = 0
            f.prof[:] = 0
        ultimo.poner(f)
        parar.wait(max(0.0, periodo - (time.time() - t0)))


# --- servidor ----------------------------------------------------------------------------------------------------
def servir(ultimo, puerto, parar):
    class Manejador(socketserver.BaseRequestHandler):
        def handle(self):
            s = self.request
            s.setsockopt(__import__("socket").IPPROTO_TCP, __import__("socket").TCP_NODELAY, 1)
            while not parar.is_set():
                orden = s.recv(1)
                if not orden:
                    return
                if orden == b"M":
                    enviar_json(s, ultimo.meta)
                elif orden in (b"T", b"D"):          # solo --sim: tapar / destapar (pruebas del Hito 3)
                    ultimo.tapada = orden == b"T"
                    print(f"[camara] {'TAPADA' if ultimo.tapada else 'destapada'} (prueba)", flush=True)
                    enviar_json(s, {"tapada": ultimo.tapada})
                elif orden == b"F":
                    buf = b""
                    while len(buf) < 8:
                        trozo = s.recv(8 - len(buf))
                        if not trozo:
                            return
                        buf += trozo
                    (n,) = struct.unpack("!q", buf)
                    f = ultimo.esperar_mas_nuevo(n)
                    if f is None:
                        enviar_json(s, {"n": -1})
                    else:
                        cab, datos = empaquetar(f)
                        enviar_json(s, cab, datos)
                else:
                    return

    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer(("127.0.0.1", puerto), Manejador)
    srv.daemon_threads = True
    hilo = threading.Thread(target=srv.serve_forever, daemon=True)
    hilo.start()
    print(f"[camara] sirviendo en 127.0.0.1:{puerto}", flush=True)
    return srv


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    fuente = ap.add_mutually_exclusive_group(required=True)
    fuente.add_argument("--realsense", action="store_true")
    fuente.add_argument("--sim", action="store_true")
    ap.add_argument("--puerto", type=int, default=PUERTO_POR_DEFECTO)
    ap.add_argument("--ancho", type=int, default=640)
    ap.add_argument("--alto", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--fps-sim", type=float, default=5.0, help="fotogramas por segundo de la camara virtual")
    ap.add_argument("--escena", default="objetos", help="--sim: objetos, dianas o vacia (la misma que el gemelo)")
    ap.add_argument("--semilla", type=int, default=0, help="--sim con dianas: la misma semilla que el gemelo")
    ap.add_argument("--gemelo", action="store_true", help="--sim: sigue al robot del gemelo abierto (misma --escena)")
    ap.add_argument("--dominio", type=int, default=1, help="--sim --gemelo: dominio del gemelo (para su puerto)")
    ap.add_argument("--imperfecciones", help="--sim: sim/gemelo/imperfecciones/<nombre> (camara y profundidad)")
    ap.add_argument("--mesa", type=float, nargs=3, metavar=("DX_CM", "DY_CM", "GIRO"),
                    help="--sim: mesa mal colocada (igual que el gemelo)")
    ap.add_argument("--sin-mesa", action="store_true", help="--sim: sin la estacion (igual que el gemelo)")
    args = ap.parse_args()

    ultimo, parar = Ultimo(), threading.Event()
    srv = servir(ultimo, args.puerto, parar)
    try:
        (capturar_realsense if args.realsense else capturar_sim)(ultimo, args, parar)
    except KeyboardInterrupt:
        pass
    finally:
        parar.set()
        srv.shutdown()
        print("[camara] parado", flush=True)


if __name__ == "__main__":
    main()
