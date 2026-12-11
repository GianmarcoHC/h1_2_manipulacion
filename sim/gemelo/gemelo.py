"""Gemelo propio del H1-2 para el reto (etapa G1): cuerpo con fisica, arnes y DDS.

Se comporta como el robot para tu codigo: publica rt/lowstate y obedece rt/lowcmd (unitree_hg), asi que el
mismo programa sirve para el gemelo y para el robot (solo cambia dominio e interfaz).

    ./sim/gemelo.sh                         # con ventana, dominio 1 (cierra antes unitree_mujoco)
    ./sim/gemelo.sh --dominio 7             # otro dominio, para no chocar con otro simulador
    ./sim/gemelo.sh --sin-visor --segundos 20
    ./sim/gemelo.sh --escena dianas --semilla 3     # nivel 1: cuatro dianas al azar (otra semilla, otro sorteo)
    ./sim/gemelo.sh --escena vacia                  # mesa sin nada (mapa de alcance, distancia d)
    ./sim/gemelo.sh --sincrono 100                  # la fisica al paso del control (arnes --hz 100): sin atrasos

Que simula:
  - Fisica de MuJoCo del H1-2 oficial con manos Inspire, la mesa, las bandejas y los objetos.
  - Motores como los del robot: tau = kp (q* - q) + kd (dq* - dq) + tau_ff, recortado al par maximo, con el
    ultimo LowCmd recibido (el motor real tambien sigue con la ultima orden). mode = 0: motor sin par.
    Sin ningun LowCmd todavia: motores sin par (robot flojo).
  - Arnes: una cuerda que solo tira, desde el polipasto hasta la placa del torso. Empieza colgado.
  - Manos (G2): un servidor Modbus TCP por mano como las Inspire reales (sim/gemelo/manos.py; puertos en
    gemelo.yaml, manos). Mueven los dedos, miden la fuerza de cada dedo y el tactil del indice. Cada toque de la
    yema del indice se imprime con su fuerza y su distancia a la diana mas cercana.

Teclas en la ventana:
  7 o flecha arriba    subir el polipasto (el robot sube)
  8 o flecha abajo     bajar el polipasto (el robot baja y apoya los pies)
  9                    quitar / poner la cuerda
  Retroceso            reiniciar (colgado). Con arnes en marcha, arnes lo detecta y AMORTIGUA: hay que relanzarlo

Imperfecciones del robot real (etapa G4): sin parametro el gemelo es "perfecto". Con
    ./sim/gemelo.sh --imperfecciones robot_real        (sim/gemelo/imperfecciones/robot_real.yaml, o una ruta)
aplica desfases de la IMU y de los encoders, deriva del yaw, ruido, sesgo del par del tobillo y la escala del par
medido. Ver ese archivo.

Cada segundo imprime: tiempo, factor de tiempo real, Hz de lowstate y de lowcmd, tension de la cuerda,
carga de los pies (% del peso), roll y pitch del torso.
"""
import argparse
import json
import math
import signal
import socket
import multiprocessing as mp
import os
import sys
import time

import mujoco
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import modelo as mod  # noqa: E402
import puente_dds as pd  # noqa: E402

N = mod.N_CUERPO
G = 9.81
# Teclas GLFW
K_ARRIBA, K_ABAJO, K_7, K_8, K_9, K_RETROCESO, K_M = 265, 264, 55, 56, 57, 259, 77


class Arnes:
    """Cuerda de un polipasto al torso: solo tira (como una cuerda), con rigidez y amortiguamiento."""

    def __init__(self, cfg):
        self.enganche = np.array(cfg["enganche_torso"], float)
        self.k, self.c, self.L = cfg["rigidez"], cfg["amortiguamiento"], cfg["longitud"]
        self.paso = cfg["paso_polipasto"]
        self.ancla = np.zeros(3)
        self.puesta = True
        self.tension = 0.0
        self._p_prev = None

    def punto(self, m, d, torso):
        return d.xpos[torso] + d.xmat[torso].reshape(3, 3) @ self.enganche

    def colgar(self, m, d, torso, peso):
        """Ancla encima del enganche, a la altura en que la cuerda sostiene todo el peso."""
        p = self.punto(m, d, torso)
        self.ancla = p + np.array([0.0, 0.0, self.L + peso / self.k])
        self.puesta, self._p_prev = True, None

    def aplicar(self, m, d, torso, dt):
        self.tension = 0.0
        p = self.punto(m, d, torso)
        v = np.zeros(3) if self._p_prev is None else (p - self._p_prev) / dt
        self._p_prev = p
        if not self.puesta:
            return
        r = self.ancla - p
        dist = float(np.linalg.norm(r))
        if dist <= self.L or dist < 1e-9:
            return                                     # cuerda floja
        u = r / dist
        f = self.k * (dist - self.L) - self.c * float(v @ u)
        if f <= 0:
            return
        self.tension = f
        mujoco.mj_applyFT(m, d, f * u, np.zeros(3), p, torso, d.qfrc_applied)


class Imperfecciones:
    """Lo que el robot real hace distinto del modelo (sim/gemelo/imperfecciones/*.yaml). Vacio = gemelo perfecto."""

    def __init__(self, ruta=None, n_motores=N):
        cfg = {}
        if ruta:
            import yaml
            if not os.path.exists(ruta):
                ruta = os.path.join(AQUI, "imperfecciones", ruta if ruta.endswith(".yaml") else ruta + ".yaml")
            with open(ruta, encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
        self.ruta = ruta
        imu, jun = cfg.get("imu", {}) or {}, cfg.get("juntas", {}) or {}
        self.pitch = math.radians(imu.get("pitch_desfase_deg", 0.0))
        self.roll = math.radians(imu.get("roll_desfase_deg", 0.0))
        self.deriva_yaw = math.radians(imu.get("deriva_yaw_deg_min", 0.0)) / 60.0      # rad/s
        self.ruido = math.radians(imu.get("ruido_deg", 0.0))
        self.desfase_q = np.zeros(n_motores)
        for i, v in (jun.get("desfase_deg") or {}).items():
            self.desfase_q[int(i)] = math.radians(v)
        self.sesgo_tobillo = float((cfg.get("tobillo") or {}).get("sesgo_par_pitch_Nm", 0.0))
        self.escala_piernas = float((cfg.get("par_medido") or {}).get("escala_piernas", 1.0))
        # Par APLICADO: lo que el motor entrega de verdad = escala x lo pedido (+ sesgo). Es lo que de verdad afecta
        # al sosten y al estabilizador (el par MEDIDO solo entra en la estimacion de la carga)
        pa = cfg.get("par_aplicado") or {}
        self.escala_aplicado = np.ones(n_motores)
        self.escala_aplicado[:12] = float(pa.get("escala_piernas", 1.0))
        self.escala_aplicado[13:27] = float(pa.get("escala_brazos", 1.0))      # < 1: el par real no llega (peso)
        self.friccion_brazos = float((cfg.get("brazos") or {}).get("frictionloss_Nm", 0.0))
        self.sesgo_aplicado = np.zeros(n_motores)
        for i, v in (pa.get("sesgo_Nm") or {}).items():
            self.sesgo_aplicado[int(i)] = float(v)
        self.sesgo_par = np.zeros(n_motores)          # N m que el par MEDIDO tiene de mas, por junta (orden DDS)
        for i, v in ((cfg.get("par_medido") or {}).get("sesgo_Nm") or {}).items():
            self.sesgo_par[int(i)] = float(v)
        # Dedos averiados: {lado: {dof: angulo 0..1000}}: no obedecen ANGLE_SET y se quedan en ese angulo
        self.dedos_averiados = {}
        for lado, v in ((cfg.get("manos") or {}).get("averiados") or {}).items():
            self.dedos_averiados[lado] = {int(d): float(a) for d, a in (v or {}).items()}
        self.rng = np.random.default_rng(0)
        self.yaw_extra = 0.0            # "simular un giro" (pruebas del Hito 3): la IMU marca esto de mas en el yaw

    def activas(self):
        return bool(self.ruta)

    def imu(self, quat, t):
        """Cuaternio que publica la IMU: real + desfases + deriva + ruido."""
        if not self.activas() and not self.yaw_extra:
            return quat
        r, p, y = pd.rpy_de_quat(*quat)
        ru = self.rng.normal(0.0, self.ruido, 3) if self.ruido else np.zeros(3)
        return pd.quat_de_rpy(r + self.roll + ru[0], p + self.pitch + ru[1],
                              y + self.deriva_yaw * t + ru[2] + self.yaw_extra)


def mod_puertos_manos(cfg, dominio):
    """Puertos Modbus de las manos simuladas: los de gemelo.yaml (manos) mas el desplazamiento del dominio."""
    mc = cfg["manos"]
    off = 2 * (dominio - cfg["dds"]["dominio"])   # de 2 en 2: con +1 la izquierda de un dominio era la derecha del
    #                                               siguiente y dos gemelos en paralelo se mezclaban las manos (9 dic)
    return {"izquierda": mc["puerto_izquierda"] + off, "derecha": mc["puerto_derecha"] + off}


def cfg_reto(args):
    """config/reto.yaml con la mesa mal colocada si se pide (--mesa DX_CM DY_CM GIRO_GRADOS)."""
    from reto import config
    cfg = config.cargar()
    mesa = getattr(args, "mesa", None)
    if mesa:
        cfg["escena"]["mesa_colocacion"] = {"dx": mesa[0] / 100, "dy": mesa[1] / 100, "yaw_deg": mesa[2]}
    return cfg


class Gemelo:
    def __init__(self, args):
        self.M = mod.Modelo(cfg_reto(args), con_mesa=not getattr(args, "sin_mesa", False),
                            escena=getattr(args, "escena", "objetos"), semilla=getattr(args, "semilla", 0))
        self.cfg = self.M.cfg
        self.m = self.M.m
        self.d = mujoco.MjData(self.m)
        self.dt = self.m.opt.timestep
        self.arnes = Arnes(self.cfg["arnes"])
        de = self.cfg["dedos"]
        self.kp_dedos, self.kd_dedos = de["kp"], de["kd"]
        self.args = args
        self.imp = Imperfecciones(getattr(args, "imperfecciones", None))
        if self.imp.friccion_brazos:                   # robot real 11 dic: el brazo se queda atras y avanza a tirones
            self.m.dof_frictionloss[self.M.dadr[13:27]] = self.imp.friccion_brazos
        self.teclas = []                                # las pone el hilo del visor
        self.manos = None                               # G2: abrir_manos()
        self.toque_abierto, self.toques = {}, []
        self.reiniciar()

    # --- estado inicial: colgado, pies a `holgura_pies` del suelo --------------------------------------
    def reiniciar(self):
        m, d, M = self.m, self.d, self.M
        mujoco.mj_resetData(m, d)
        mujoco.mj_forward(m, d)
        # --mesa-despues: como en el robot, la mesa (con bandejas y objetos) llega cuando el robot ya esta de pie con los
        # brazos en la pose de espera (al ponerse de pie, los brazos barren la zona cercana de la mesa)
        self.mesa_b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "mesa")
        if not hasattr(self, "mesa_pos0") and self.mesa_b >= 0:
            self.mesa_pos0 = m.body_pos[self.mesa_b].copy()
        self.mesa_puesta = True
        if getattr(self.args, "mesa_despues", False) and self.mesa_b >= 0:
            self.quitar_mesa()
        z_min = self._z_minimo_robot()
        d.qpos[2] += self.cfg["arnes"]["holgura_pies"] - z_min
        mujoco.mj_forward(m, d)
        self.arnes.colgar(m, d, M.torso, M.masa_robot * G)

    def _z_minimo_robot(self):
        """Punto mas bajo de las geometrias de colision del robot (caja envolvente de cada una)."""
        m, d = self.m, self.d
        z = np.inf
        for g in range(m.ngeom):
            if not self.M.es_robot[m.geom_bodyid[g]] or (m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0):
                continue
            c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
            R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
            esquinas = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
            z = min(z, float((esquinas @ R.T + p)[:, 2].min()))
        return z

    # --- motores ------------------------------------------------------------------------------------------
    def par_motores(self, c):
        """Par de los 27 motores del cuerpo con el ultimo LowCmd (c) y el de los dedos (abiertos)."""
        d, M = self.d, self.M
        q, dq = d.qpos[M.qadr].copy(), d.qvel[M.dadr]
        q[:N] += self.imp.desfase_q                   # lo que mide el encoder (= real si no hay imperfecciones)
        tau = np.zeros(self.m.nu)
        if c[pd.C_SEQ] > 0:
            s = slice(0, N)
            mode = c[pd.C_MODE:pd.C_MODE + N]
            t = (c[pd.C_KP:pd.C_KP + N] * (c[pd.C_Q:pd.C_Q + N] - q[s])
                 + c[pd.C_KD:pd.C_KD + N] * (c[pd.C_DQ:pd.C_DQ + N] - dq[s])
                 + c[pd.C_TAU:pd.C_TAU + N])
            tau[s] = np.where(mode > 0, np.clip(t * self.imp.escala_aplicado + self.imp.sesgo_aplicado,
                                                -M.par_max, M.par_max), 0.0)
            if self.imp.sesgo_tobillo:
                tau[[4, 10]] += np.where(mode[[4, 10]] > 0, self.imp.sesgo_tobillo, 0.0)
        q_dedos = self.manos.q_objetivo() if self.manos is not None else 0.0   # sin manos: abiertos (q = 0)
        tau[N:] = self.kp_dedos * (q_dedos - q[N:]) - self.kd_dedos * dq[N:]
        return tau

    # --- manos (G2) y toques de la yema del indice ---------------------------------------------------------
    def abrir_manos(self, puertos):
        import manos as mod_manos
        self.manos = mod_manos.Manos(self.m, N, self.cfg.get("manos", {}), puertos, self.imp.dedos_averiados)
        for lado, av in self.imp.dedos_averiados.items():
            print(f"[gemelo] IMPERFECCION: mano {lado}, DOF {sorted(av)} averiados (no obedecen; quietos en "
                  f"{[av[k] for k in sorted(av)]})", flush=True)
        self.dianas = [i for i in range(self.m.nsite)
                       if (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SITE, i) or "").startswith("diana_")]

    def atender_manos(self, dt):
        if self.manos is None:
            return
        self.manos.atender()
        self.manos.actualizar(self.d, dt)
        umbral = self.cfg.get("manos", {}).get("toque_umbral_gf", 20.0)
        for lado, mano in self.manos.mano.items():
            f, p = self.manos.yema[lado], mano.punto_yema
            t = self.toque_abierto.get(lado)
            # Histeresis: empieza con >= umbral y termina con < umbral / 2 (el dedo apoyado ronda el umbral)
            if p is not None and (f >= umbral or (t is not None and f >= umbral / 2)):
                if t is None:
                    tb = self.M.torso
                    Rt, pt = self.d.xmat[tb].reshape(3, 3), self.d.xpos[tb]
                    # el punto en el marco del torso (lo que usa el programa), al empezar el toque
                    p_torso = Rt.T @ (p - pt)
                    t = self.toque_abierto[lado] = {"lado": lado, "t0": float(self.d.time), "f_max_gf": 0.0,
                                                    "puntos": [], "p_torso": p_torso.round(4).tolist()}
                t["f_max_gf"] = max(t["f_max_gf"], float(f))
                t["puntos"].append(p.copy())
            elif t is not None:
                self._cerrar_toque(lado)

    # --- arbitro: lo que mide el PDF (§9, §10), con la verdad del gemelo ------------------------------------------
    def empezar_arbitro(self):
        m, d = self.m, self.d
        ident = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)  # noqa: E731
        self._pies = [ident("left_ankle_roll_link"), ident("right_ankle_roll_link")]
        mesa = ident("mesa")
        self._geom_mesa = set(np.where(m.geom_bodyid == mesa)[0].tolist()) if mesa >= 0 else set()
        nb = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        self._yemas = {b for b, n in enumerate(nb) if n in ("L_index_intermediate", "R_index_intermediate")}
        R = d.xmat[self.M.torso].reshape(3, 3)
        self.arb = {"t0": float(d.time), "pies0": [d.xpos[b][:2].tolist() for b in self._pies],
                    "yaw0": math.atan2(R[1, 0], R[0, 0]), "roll0": math.atan2(R[2, 1], R[2, 2]),
                    "pitch0": math.asin(-np.clip(R[2, 0], -1, 1)), "paso_max_cm": 0.0, "yaw_max_deg": 0.0,
                    "droll_max_deg": 0.0, "dpitch_max_deg": 0.0,
                    "roll_max_deg": 0.0, "pitch_max_deg": 0.0, "vel_brazo_max": 0.0,
                    "fuerza_dedo_max_gf": {"izquierda": [0.0] * 6, "derecha": [0.0] * 6},
                    "contactos_no_previstos": 0, "f_no_previsto_max_N": 0.0}
        self._en_no_previsto = False

    def atender_arbitro(self):
        a = getattr(self, "arb", None)
        if a is None:
            return
        m, d = self.m, self.d
        for b, p0 in zip(self._pies, a["pies0"]):
            a["paso_max_cm"] = max(a["paso_max_cm"], 100 * float(np.hypot(*(d.xpos[b][:2] - np.array(p0)))))
        R = d.xmat[self.M.torso].reshape(3, 3)
        yaw = math.atan2(R[1, 0], R[0, 0])
        dy = (yaw - a["yaw0"] + math.pi) % (2 * math.pi) - math.pi
        a["yaw_max_deg"] = max(a["yaw_max_deg"], abs(math.degrees(dy)))
        roll, pitch = math.atan2(R[2, 1], R[2, 2]), math.asin(-np.clip(R[2, 0], -1, 1))
        a["roll_max_deg"] = max(a["roll_max_deg"], abs(math.degrees(roll)))
        a["pitch_max_deg"] = max(a["pitch_max_deg"], abs(math.degrees(pitch)))
        a["droll_max_deg"] = max(a["droll_max_deg"], abs(math.degrees(roll - a["roll0"])))
        a["dpitch_max_deg"] = max(a["dpitch_max_deg"], abs(math.degrees(pitch - a["pitch0"])))
        a["vel_brazo_max"] = max(a["vel_brazo_max"], float(np.abs(d.qvel[self.M.dadr[13:N]]).max()))
        if self.manos is not None:
            for lado, mano in self.manos.mano.items():
                a["fuerza_dedo_max_gf"][lado] = np.maximum(a["fuerza_dedo_max_gf"][lado], mano.force_act).round(0).tolist()
        # Contacto con la mesa de algo del robot que no es la yema de un indice
        f6, hay = np.zeros(6), False
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if (g1 in self._geom_mesa) == (g2 in self._geom_mesa):
                continue
            otro = g2 if g1 in self._geom_mesa else g1
            b = m.geom_bodyid[otro]
            if not self.M.es_robot[b] or b in self._yemas:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            hay = True
            a["f_no_previsto_max_N"] = max(a["f_no_previsto_max_N"], float(abs(f6[0])))
        if hay and not self._en_no_previsto:
            a["contactos_no_previstos"] += 1
        self._en_no_previsto = hay

    def _cerrar_toque(self, lado):
        t = self.toque_abierto.pop(lado)
        p = np.mean(t["puntos"][: max(1, len(t["puntos"]) // 3)], axis=0)   # donde toco al principio
        t.pop("puntos")
        t.update(t1=float(self.d.time), x=float(p[0]), y=float(p[1]), z=float(p[2]))
        if self.dianas:
            c = self.d.site_xpos[self.dianas]
            dist = np.hypot(c[:, 0] - p[0], c[:, 1] - p[1])
            k = int(np.argmin(dist))
            t.update(diana=mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SITE, self.dianas[k]),
                     error_cm=float(dist[k] * 100))
        self.toques.append(t)
        print(f"\n[gemelo] TOQUE {lado}: fuerza max {t['f_max_gf']:.0f} gf"
              + (f", {t['diana']} a {t['error_cm']:.1f} cm" if "diana" in t else ""), flush=True)

    # --- medidas para la linea de estado -------------------------------------------------------------------
    def carga_pies(self):
        """Fuerza del suelo sobre el robot, en % de su peso."""
        m, d, M = self.m, self.d, self.M
        f6 = np.zeros(6)
        total = 0.0
        for i in range(d.ncon):
            con = d.contact[i]
            g1, g2 = con.geom1, con.geom2
            if M.suelo in (g1, g2):
                otro = g2 if g1 == M.suelo else g1
                if M.es_robot[m.geom_bodyid[otro]]:
                    mujoco.mj_contactForce(m, d, i, f6)
                    total += f6[0]
        return 100.0 * total / (M.masa_robot * G)

    def teclado(self, tecla):
        self.teclas.append(tecla)

    def abrir_manivela(self, puerto):
        """Puerto UDP de la manivela simulada (solo para pruebas automaticas). Se atiende desde el bucle de fisica
        (un hilo aparte casi no recibe turno: el bucle de fisica acapara el interprete)."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("127.0.0.1", puerto))
        except OSError as e:
            print(f"[gemelo] AVISO: sin manivela simulada (puerto {puerto}: {e}). ¿Otro gemelo abierto?", flush=True)
            return
        s.setblocking(False)
        self.sock_manivela = s

    def atender_manivela(self):
        s = getattr(self, "sock_manivela", None)
        while s is not None:
            try:
                datos, dir_ = s.recvfrom(1024)
            except (BlockingIOError, socket.error):
                return
            try:
                msg = json.loads(datos)
            except ValueError:
                continue
            if "polipasto" in msg:
                self.arnes.ancla[2] += float(msg["polipasto"])
            if "cuerda" in msg:
                self.arnes.puesta = bool(msg["cuerda"])
            if "giro_imu_deg" in msg:                # simular un giro del cuerpo en la IMU (pruebas del Hito 3)
                self.imp.yaw_extra = math.radians(float(msg["giro_imu_deg"]))
                print(f"\n[gemelo] PRUEBA: la IMU marca {msg['giro_imu_deg']} grados de giro", flush=True)
            if msg.get("reiniciar"):                  # como la tecla Retroceso (pruebas automaticas)
                self.reiniciar()
                print("\n[gemelo] reiniciado (orden por UDP): colgado", flush=True)
            resp = {"carga_pies": self.carga_pies(), "cuerda_N": self.arnes.tension,
                    "ancla_z": float(self.arnes.ancla[2])}
            if msg.get("arbitro") == "empezar":      # el programa empieza la tirada: medir desde aqui
                self.empezar_arbitro()
            if msg.get("arbitro"):
                resp["arbitro"] = getattr(self, "arb", None)
            if msg.get("toques"):                     # verdad de los toques de la yema (nivel 1)
                resp["toques"] = self.toques
                resp["dianas"] = {mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SITE, i): self.d.site_xpos[i].round(4).tolist()
                                  for i in getattr(self, "dianas", [])}
                tb = self.M.torso
                Rt, pt = self.d.xmat[tb].reshape(3, 3), self.d.xpos[tb]
                resp["dianas_torso"] = {k: (Rt.T @ (np.array(v) - pt)).round(4).tolist()
                                        for k, v in resp["dianas"].items()}
                resp["pelvis"] = self.d.qpos[:7].round(5).tolist()
            if msg.get("mover_objeto"):               # nivel 3: el "instructor" desplaza o gira un objeto
                mo = msg["mover_objeto"]
                b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "obj_" + mo["nombre"])
                if b >= 0:
                    qa = self.m.jnt_qposadr[self.m.body_jntadr[b]]
                    da = self.m.jnt_dofadr[self.m.body_jntadr[b]]
                    self.d.qpos[qa] += float(mo.get("dx", 0.0))
                    self.d.qpos[qa + 1] += float(mo.get("dy", 0.0))
                    g = math.radians(float(mo.get("giro_deg", 0.0))) / 2
                    q = np.zeros(4)
                    mujoco.mju_mulQuat(q, np.array([math.cos(g), 0, 0, math.sin(g)]), self.d.qpos[qa + 3:qa + 7].copy())
                    self.d.qpos[qa + 3:qa + 7] = q
                    self.d.qvel[da:da + 6] = 0
                    print(f"\n[gemelo] PRUEBA: {mo['nombre']} movido ({mo.get('dx', 0):+.3f}, {mo.get('dy', 0):+.3f}) m, "
                          f"girado {mo.get('giro_deg', 0)} grados", flush=True)
            if msg.get("poner_mesa"):
                self.poner_mesa()
                resp["mesa_puesta"] = True
            if msg.get("cambiar_bandejas"):           # modo solo izquierda: el "operador" cambia las bandejas
                resp["ronda1"] = self._cambiar_bandejas()
            if msg.get("objetos"):                    # verdad de los objetos y las bandejas (nivel 2), en el torso
                m_, d_ = self.m, self.d
                tb = self.M.torso
                Rt, pt = d_.xmat[tb].reshape(3, 3), d_.xpos[tb]
                obs = {}
                for b in range(m_.nbody):
                    n = mujoco.mj_id2name(m_, mujoco.mjtObj.mjOBJ_BODY, b) or ""
                    if n.startswith("obj_"):
                        da = m_.jnt_dofadr[m_.body_jntadr[b]]
                        Rb = Rt.T @ d_.xmat[b].reshape(3, 3)
                        obs[n[4:]] = {"torso": (Rt.T @ (d_.xpos[b] - pt)).round(4).tolist(),
                                      "giro_deg": round(math.degrees(math.atan2(Rb[1, 0], Rb[0, 0])), 1),
                                      "inclinado_deg": round(math.degrees(math.acos(min(1.0, abs(d_.xmat[b][8])))), 1),   # respecto de la vertical
                                      "vel": round(float(np.linalg.norm(d_.qvel[da:da + 3])), 4)}
                ban = {}
                for g in range(m_.ngeom):
                    n = mujoco.mj_id2name(m_, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
                    if n.startswith("bandeja_") and n.endswith("_base"):
                        ban[n.split("_")[1]] = (Rt.T @ (d_.geom_xpos[g] - pt)).round(4).tolist()
                resp["objetos"], resp["bandejas"] = obs, ban
            if msg.get("qpos"):                       # la camara virtual (camara_servidor.py --gemelo) pinta esto
                resp["qpos"] = [round(float(v), 6) for v in self.d.qpos]
                resp["mesa_puesta"] = bool(getattr(self, "mesa_puesta", True))
                resp["t"] = float(self.d.time)
            s.sendto(json.dumps(resp).encode(), dir_)

    def _cambiar_bandejas(self):
        """Modo solo izquierda (sim/mundo.py: bandejas libres): anota que objeto quedo dentro de las bandejas A y B, saca
        esas bandejas y sus objetos de la mesa (al suelo, lejos) y pone en su sitio las de la ronda 2 (A2, B2)."""
        m, d = self.m, self.d

        def libre(nombre):
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nombre)
            if b < 0 or m.body_jntnum[b] == 0:
                return None, None
            j = m.body_jntadr[b]
            return m.jnt_qposadr[j], m.jnt_dofadr[j]
        lado = 0.12
        out = {}
        sitios = {}
        for letra in ("A", "B"):
            qa, _ = libre("bandeja_" + letra)
            if qa is not None:
                sitios[letra] = d.qpos[qa:qa + 7].copy()
        aparcado = 0
        for b in range(m.nbody):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
            if not n.startswith("obj_"):
                continue
            for letra, q in sitios.items():
                if abs(d.xpos[b][0] - q[0]) < lado / 2 and abs(d.xpos[b][1] - q[1]) < lado / 2:
                    incl = math.degrees(math.acos(min(1.0, abs(d.xmat[b][8]))))
                    da_ = m.jnt_dofadr[m.body_jntadr[b]]
                    out[n[4:]] = {"bandeja": letra, "inclinado_deg": round(incl, 1),
                                  "dx": round(float(d.xpos[b][0] - q[0]), 4), "dy": round(float(d.xpos[b][1] - q[1]), 4),
                                  "vel": round(float(np.linalg.norm(d.qvel[da_:da_ + 3])), 4),
                                  "dentro_alto": bool(d.xpos[b][2] < q[2] + 0.12)}
                    qa, da = libre(n)
                    d.qpos[qa:qa + 3] = (q[0], 2.0 + 0.2 * aparcado, 0.05)
                    d.qvel[da:da + 6] = 0
                    aparcado += 1
        for k, letra in enumerate(("A", "B")):
            qa, da = libre("bandeja_" + letra)
            q2, d2 = libre("bandeja_" + letra + "2")
            if qa is None or q2 is None:
                continue
            d.qpos[q2:q2 + 7] = sitios[letra]
            d.qvel[d2:d2 + 6] = 0
            d.qpos[qa:qa + 3] = (sitios[letra][0], 1.3 + 0.25 * k, 0.0005)
            d.qvel[da:da + 6] = 0
        mujoco.mj_forward(m, d)
        print(f"\n[gemelo] OPERADOR: bandejas cambiadas (ronda 1: {out})", flush=True)
        return out

    def _libres_mesa(self):
        """(qpos_adr, dof_adr) de los cuerpos libres que van con la mesa: objetos y bandejas libres."""
        m, out = self.m, []
        for b in range(m.nbody):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
            if (n.startswith("obj_") or n.startswith("bandeja_")) and m.body_jntnum[b] > 0:
                j = m.body_jntadr[b]
                out.append((m.jnt_qposadr[j], m.jnt_dofadr[j]))
        return out

    def quitar_mesa(self):
        m, d = self.m, self.d
        self.libres_q0 = {qa: d.qpos[qa:qa + 7].copy() for qa, _ in self._libres_mesa()}
        m.body_pos[self.mesa_b] = self.mesa_pos0 + np.array([0.0, 0.0, -5.0])
        for k, (qa, da) in enumerate(self._libres_mesa()):
            d.qpos[qa:qa + 3] = (6.0 + 0.4 * k, 6.0, 0.1)          # en el suelo, lejos
            d.qvel[da:da + 6] = 0
        self.mesa_puesta = False
        mujoco.mj_forward(m, d)

    def poner_mesa(self):
        m, d = self.m, self.d
        if self.mesa_puesta or self.mesa_b < 0:
            return
        m.body_pos[self.mesa_b] = self.mesa_pos0
        for qa, da in self._libres_mesa():
            d.qpos[qa:qa + 7] = self.libres_q0[qa]
            d.qvel[da:da + 6] = 0
        self.mesa_puesta = True
        mujoco.mj_forward(m, d)
        print("\n[gemelo] MESA PUESTA (con bandejas y objetos)", flush=True)

    def _atender_teclas(self):
        while self.teclas:
            k = self.teclas.pop(0)
            a = self.arnes
            if k in (K_ARRIBA, K_7):
                a.ancla[2] += a.paso
            elif k in (K_ABAJO, K_8):
                a.ancla[2] -= a.paso
            elif k == K_9:
                a.puesta = not a.puesta
                print(f"\n[arnes] cuerda {'puesta' if a.puesta else 'QUITADA'}")
            elif k == K_RETROCESO:
                self.reiniciar()
                print("\n[gemelo] reiniciado: colgado")
            elif k == K_M:
                self.poner_mesa()

    # --- bucle principal -------------------------------------------------------------------------------------
    def correr(self, comp):
        m, d, M, args = self.m, self.d, self.M, self.args
        vel = self.cfg["fisica"]["velocidad"]
        visor = None
        if not args.sin_visor:
            from mujoco import viewer as mj_viewer
            visor = mj_viewer.launch_passive(m, d, key_callback=self.teclado)
            visor.cam.lookat[:] = [0.3, 0.0, 1.0]
            visor.cam.distance, visor.cam.azimuth, visor.cam.elevation = 2.8, -150, -20
        t0 = t_inicio = time.monotonic()
        t_sim0 = d.time
        prox_visor = prox_info = t0
        ultimos = (0.0, 0.0, d.time, t0)
        atraso_total = 0.0
        sinc = float(getattr(args, "sincrono", 0.0) or 0.0)
        seq_prev, t_cmd = 0.0, -1e9
        ancla = None                                    # sincrono: (tiempo de simulacion, reloj) de referencia
        try:
            while not comp.parar.is_set():
                ahora = time.monotonic()
                if args.segundos and ahora - t_inicio > args.segundos:
                    break
                if visor is not None and not visor.is_running():
                    break
                self._atender_teclas()
                self.atender_manivela()
                if ahora - getattr(self, "_t_arb", 0.0) >= 0.02:         # arbitro a 50 Hz
                    self.atender_arbitro()
                    self._t_arb = ahora
                if ahora - getattr(self, "_t_manos", 0.0) >= 0.01:      # manos a 100 Hz (su fisica es en Python)
                    self.atender_manos(min(ahora - getattr(self, "_t_manos", ahora), 0.05))
                    self._t_manos = ahora
                c = comp.leer_cmd()
                seq = c[pd.C_SEQ]
                if seq != seq_prev:
                    t_cmd = ahora
                if sinc and seq > 0 and ahora - t_cmd < 0.5:
                    # SINCRONO (paso a paso): la fisica avanza 1/sinc s solo cuando llega una orden calculada con el
                    # ULTIMO estado publicado (el control devuelve su instante en reserve[0]). Si la laptop se atasca,
                    # la simulacion espera: el control nunca va atrasado. Sin ordenes 0.5 s: tiempo real.
                    # Nunca por delante del tiempo real (si la laptop va sobrada, iria a x2-x3); si se queda atras,
                    # no intenta recuperar (se reancla).
                    if ancla is None or d.time < ancla[0] + (ahora - ancla[1]) - 0.1:
                        ancla = (d.time, ahora)
                    if (int(c[pd.C_ECO]) == int(round(d.time * 1000)) & 0xFFFFFFFF
                            and d.time + 1.0 / sinc <= ancla[0] + (ahora - ancla[1]) + 1e-9):
                        objetivo = d.time + 1.0 / sinc
                    else:
                        objetivo = d.time
                    t_sim0, t0 = objetivo, ahora
                else:
                    ancla = None
                    objetivo = t_sim0 + (ahora - t0) * vel
                seq_prev = seq
                pasos = 0
                while d.time < objetivo and pasos < 50:
                    d.qfrc_applied[:] = 0.0
                    self.arnes.aplicar(m, d, M.torso, self.dt)
                    d.ctrl[:] = self.par_motores(c)
                    mujoco.mj_step(m, d)
                    pasos += 1
                if not sinc and objetivo - d.time > 0.1:   # la laptop no llega: no se acumula el atraso
                    atraso_total += objetivo - d.time
                    t_sim0 += objetivo - d.time
                tau_med = d.actuator_force[:N].copy()
                tau_med[:12] *= self.imp.escala_piernas
                tau_med += self.imp.sesgo_par
                comp.escribir_estado(d.time, d.qpos[M.qadr[:N]] + self.imp.desfase_q, d.qvel[M.dadr[:N]], tau_med,
                                     self.imp.imu(d.sensordata[M.s_quat:M.s_quat + 4], d.time),
                                     d.sensordata[M.s_gyro:M.s_gyro + 3], d.sensordata[M.s_acc:M.s_acc + 3])
                if visor is not None and ahora >= prox_visor:
                    visor.sync()
                    prox_visor = ahora + 1 / 30
                if ahora >= prox_info:
                    n_pub, n_rx, t_s, t_w = ultimos
                    dw = max(ahora - t_w, 1e-6)
                    w, x, y, z = d.sensordata[M.s_quat:M.s_quat + 4]
                    roll, pitch, _ = pd.rpy_de_quat(w, x, y, z)
                    print(f"t={d.time:6.1f}s  x{(d.time - t_s) / dw:4.2f} tiempo real  "
                          f"lowstate {(comp.stats[pd.S_PUB] - n_pub) / dw:4.0f} Hz  "
                          f"lowcmd {(comp.stats[pd.S_RX] - n_rx) / dw:4.0f} Hz  "
                          f"cuerda {self.arnes.tension:5.0f} N  pies {self.carga_pies():4.0f} %  "
                          f"roll {math.degrees(roll):5.1f}  pitch {math.degrees(pitch):5.1f}"
                          + (f"  CRC malos {comp.stats[pd.S_CRC]:.0f}" if comp.stats[pd.S_CRC] else ""),
                          flush=True)
                    ultimos = (comp.stats[pd.S_PUB], comp.stats[pd.S_RX], d.time, ahora)
                    prox_info = ahora + 1.0
                if d.time >= objetivo:
                    time.sleep(0.0005)
        finally:
            if visor is not None:
                visor.close()
        if atraso_total > 0.5:
            print(f"[gemelo] la laptop no llego al tiempo real: {atraso_total:.1f} s de simulacion perdidos")


def main():
    cfg = mod.cargar_config()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dominio", type=int, default=cfg["dds"]["dominio"])
    ap.add_argument("--interfaz", default=cfg["dds"]["interfaz"])
    ap.add_argument("--hz-lowstate", type=float, default=cfg["dds"]["hz_lowstate"])
    ap.add_argument("--sin-visor", action="store_true", help="sin ventana")
    ap.add_argument("--segundos", type=float, default=0.0, help="terminar tras estos segundos (0 = no)")
    ap.add_argument("--sin-mesa", action="store_true", help="sin la mesa ni los objetos (para practicar el Hito 0)")
    ap.add_argument("--mesa-despues", action="store_true", help="la mesa (con bandejas y objetos) aparece cuando se pide: "
                    "tecla M en la ventana o mensaje poner_mesa (tirada.sh: con los brazos ya prestados), como en el robot")
    ap.add_argument("--escena", choices=mod.mundo.ESCENAS, default="objetos",
                    help="lo que hay en la mesa: objetos (niveles 2-3), dianas (nivel 1) o vacia")
    ap.add_argument("--semilla", type=int, default=0, help="con --escena dianas: cual de los sorteos (misma = mismas)")
    ap.add_argument("--sincrono", type=float, default=0.0, metavar="HZ",
                    help="paso a paso: la fisica avanza 1/HZ s por cada rt/lowcmd calculado con el ultimo estado (HZ = el "
                         "--hz de arnes). Si la laptop se atasca, la simulacion va mas lenta en vez de atrasar al control")
    ap.add_argument("--imperfecciones", help="archivo de sim/gemelo/imperfecciones/ (p. ej. robot_real) o ruta")
    ap.add_argument("--mesa", type=float, nargs=3, metavar=("DX_CM", "DY_CM", "GIRO"),
                    help="mesa mal colocada: cm hacia el fondo, cm a la izquierda, grados (para probar colocar_mesa)")
    args = ap.parse_args()
    # SIGTERM (kill, timeout) como Ctrl+C: asi se cierran tambien los procesos del DDS
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))

    print("[gemelo] construyendo el modelo...", flush=True)
    gem = Gemelo(args)
    ctx = mp.get_context("spawn")
    comp = pd.Compartido.__new__(pd.Compartido)
    comp.lock, comp.parar = ctx.Lock(), ctx.Event()
    comp.estado = ctx.Array("d", pd.TAM_ESTADO, lock=False)
    comp.cmd = ctx.Array("d", pd.TAM_CMD, lock=False)
    comp.stats = ctx.Array("d", 3, lock=False)
    # Estado inicial antes de publicar nada
    d, M = gem.d, gem.M
    comp.escribir_estado(d.time, d.qpos[M.qadr[:N]], d.qvel[M.dadr[:N]], np.zeros(N),
                         d.sensordata[M.s_quat:M.s_quat + 4], np.zeros(3), np.zeros(3))
    procesos = [
        ctx.Process(target=pd.publicar_lowstate, name="lowstate", daemon=True,
                    args=(comp, args.dominio, args.interfaz, args.hz_lowstate, cfg["dds"]["mode_machine"],
                          bool(args.sincrono))),
        ctx.Process(target=pd.recibir_lowcmd, name="lowcmd", daemon=True,
                    args=(comp, args.dominio, args.interfaz)),
    ]
    for p in procesos:
        p.start()
    gem.abrir_manivela(cfg["control_puerto"] + (args.dominio - cfg["dds"]["dominio"]))
    gem.abrir_manos(mod_puertos_manos(cfg, args.dominio))
    if gem.imp.activas():
        print(f"[gemelo] IMPERFECCIONES de {gem.imp.ruta}: IMU pitch {math.degrees(gem.imp.pitch):+.1f}°, deriva yaw "
              f"{math.degrees(gem.imp.deriva_yaw) * 60:.1f}°/min, sesgo tobillo {gem.imp.sesgo_tobillo:+.0f} N m, "
              f"par medido x{gem.imp.escala_piernas:.2f}", flush=True)
    print(f"[gemelo] DDS: dominio {args.dominio}, interfaz {args.interfaz}, rt/lowstate a {args.hz_lowstate:.0f} Hz. "
          f"Robot {M.masa_robot:.1f} kg, colgado. Ctrl+C para salir.", flush=True)
    try:
        gem.correr(comp)
    except KeyboardInterrupt:
        pass
    finally:
        comp.parar.set()
        for p in procesos:
            p.join(timeout=2)
            if p.is_alive():
                p.terminate()
        print("[gemelo] terminado")


if __name__ == "__main__":
    main()
