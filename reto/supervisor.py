"""Hito 3: supervisor (vigilante + salida segura) de los programas que mueven los brazos (nivel1, calibrar_camara).

PDF §10: "Salida segura ante: un paso detectado, giro del yaw por encima de 5°, roll o pitch por encima de 10°,
error de seguimiento del brazo por encima del fijado (choque), fuerza por encima del corte, camara sin fotogramas,
mano sin respuesta, excepcion no controlada o Ctrl+C. Salida segura es: congelar el brazo, abrir la mano, subirlo a
la altura de seguridad y solo entonces bajar el peso a 0."

El cuerpo (arnes.py) ya vigila lo suyo (inclinacion, lazo lento, rt/lowstate, motores) y congela. Este supervisor
corre en el programa que tiene los brazos prestados y vigila lo de la tarea:

    sup = Supervisor(cfg, "sim", dominio, brazos, manos, puerto_camara, carpeta)
    sup.empezar()                         # referencias: yaw y piernas de este momento
    sup.comprobar("bajando", lado)        # en cada vuelta de espera (>= 20 Hz): lanza SalidaSegura(motivo)
    sup.salida_segura(motivo, cin)        # congelar, subir, abrir manos, pose de espera, devolver los brazos
    sup.cerrar()

Registro: <carpeta>/supervisor.csv a ~50 Hz (yaw, roll, pitch, piernas, seguimiento, fuerzas, camara, motivo) y
<carpeta>/supervisor_eventos.csv. Las metricas (§9) salen de aqui (herramientas/metricas.py).

"Paso": con rt/lowcmd las piernas estan sostenidas en una postura fija; un paso o un pie que resbala aparece como una
junta de la pierna que se aparta de donde estaba al empezar (la referencia lo detectaba igual: rodilla 6-9°).
"Bajar el peso a 0" (arm_sdk) aqui es devolver los brazos al operador (arnes.py los sostiene en la pose de espera).
"""
import csv
import math
import os
import threading
import time

import numpy as np

from reto.brazos import esperar_movimiento
from reto.mano import ABIERTA, FORCE_ACT, con_signo

PIERNAS = list(range(12))


class GiroPiernas:
    """Giro del TORSO respecto de los PIES por cinematica (juntas de las piernas y la cintura medidas). Con los pies
    quietos en sus huellas es el giro del cuerpo respecto del suelo, sin la deriva de la IMU (robot 11 dic: el yaw de la
    IMU crecia 1.35 grados/min en linea recta con las piernas quietas, 0.03 grados, y paraba el nivel 1 a los ~4 min)."""

    def __init__(self):
        import pinocchio as pin
        from reto import config
        from reto.juntas import NOMBRES
        self.pin = pin
        self.m = pin.buildModelFromUrdf(config.URDF_MANOS)
        self.d = self.m.createData()
        self.q = pin.neutral(self.m)
        self.idx = []
        for i in range(13):                                  # piernas y cintura
            jid = self.m.getJointId(NOMBRES[i] + "_joint")
            if jid >= self.m.njoints:
                raise KeyError(NOMBRES[i])
            self.idx.append((i, self.m.joints[jid].idx_q))
        self.f_torso = self.m.getFrameId("torso_link")
        self.f_pies = [self.m.getFrameId("left_ankle_roll_link"), self.m.getFrameId("right_ankle_roll_link")]

    def yaw_pies(self, q27):
        """Yaw (rad) de cada pie visto desde el torso."""
        for i, iq in self.idx:
            self.q[iq] = q27[i]
        self.pin.framesForwardKinematics(self.m, self.d, self.q)
        Rt = self.d.oMf[self.f_torso].rotation
        out = []
        for f in self.f_pies:
            R = Rt.T @ self.d.oMf[f].rotation
            out.append(math.atan2(R[1, 0], R[0, 0]))
        return np.array(out)
BRAZOS = list(range(13, 27))


class SalidaSegura(Exception):
    pass


class _VigiaCamara(threading.Thread):
    """Lee la camara en su propio hilo: edad del ultimo fotograma, brillo medio y profundidad valida."""

    def __init__(self, puerto):
        super().__init__(daemon=True)
        from reto.camara import FuenteServidor
        self.fuente = FuenteServidor(puerto)
        self.t_ultimo = time.monotonic()
        self.brillo, self.validos, self.n = float("nan"), float("nan"), 0
        self.vivo = True
        self.mesa = None                 # (cfg, R, t, plano): para medir el giro de la mesa (deriva del yaw)
        self.giro_mesa, self.t_giro = None, 0.0
        self.error_giro = None

    def run(self):
        while self.vivo:
            try:
                f = self.fuente.siguiente()
            except OSError:
                self.fuente.reiniciar()
                time.sleep(0.3)
                continue
            if f is None:
                continue
            self.t_ultimo = time.monotonic()
            if self.mesa is not None and self.t_ultimo - self.t_giro >= 0.1:         # giro de la mesa a <= 10 Hz
                cfg, R, t, plano = self.mesa
                from reto import mesa
                try:
                    g = mesa.rumbos_aruco(f.color, f.meta, R, t, plano, cfg)
                except Exception as ex:  # noqa: BLE001  (que el hilo no muera: se anota)
                    self.error_giro, g = repr(ex), None
                if g:
                    self.giro_mesa, self.t_giro = g, self.t_ultimo           # {id: rumbo}
            self.brillo = float(f.color[::8, ::8].mean())
            self.validos = float(f.validos())
            self.n += 1

    def edad(self):
        return time.monotonic() - self.t_ultimo


class Supervisor:
    def __init__(self, cfg, modo, dominio, brazos, manos, puerto_camara, carpeta):
        from reto.robot import LectorRobot
        self.cfg, self.c, self.seg = cfg, cfg["supervisor"], cfg["seguridad"]
        self.brazos, self.manos = brazos, manos or {}
        self.modo = modo
        # La camara virtual del gemelo renderiza a pocos fotogramas por segundo de tiempo SIMULADO: si el gemelo va
        # lento (sincrono, laptop cargada) los huecos reales superan 1 s sin que pase nada (lote del 8 dic: 2 falsas
        # salidas seguras de 10). En el robot la D435i da 30 fps: ahi vale el limite de config tal cual.
        self.cam_sin_fotos_s = self.c["camara_sin_fotos_s"] * (self.c.get("camara_sin_fotos_factor_sim", 3.0)
                                                                 if modo == "sim" else 1.0)
        self.lector = LectorRobot(modo, dominio)
        self.cam = _VigiaCamara(puerto_camara)
        self.cam.start()
        self.ref = None
        self.t0 = time.monotonic()
        self.f = open(os.path.join(carpeta, "supervisor.csv"), "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t", "fase", "lado", "yaw_deg", "dyaw_deg", "dyaw_imu_deg", "dyaw_cam_deg", "deriva_deg",
                         "dyaw_piernas_deg", "yaw_fuente", "roll_deg", "pitch_deg", "pierna_max_deg",
                         "seguimiento_max_deg", "fuerza_max_gf", "dedo", "cam_edad_s", "cam_brillo", "cam_validos",
                         "motivo"])
        self.fe = open(os.path.join(carpeta, "supervisor_eventos.csv"), "w", newline="")
        self.we = csv.writer(self.fe)
        self.we.writerow(["t", "evento"])
        self.t_reg = 0.0
        self.max = {"dyaw_deg": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "pierna_deg": 0.0, "seguimiento_deg": 0.0,
                    "fuerza_gf": {"izquierda": [0.0] * 6, "derecha": [0.0] * 6}}
        self.motivo = None
        self.deriva = 0.0
        self.ultimo = {}
        self.c_sup = self.c
        self.giro_piernas = None
        if self.c.get("yaw_por_piernas", True):
            try:
                self.giro_piernas = GiroPiernas()
            except Exception as ex:
                print(f"[supervisor] giro por las piernas no disponible: {ex!r}", flush=True)
        self.giro_simulado = None       # (t, grados): prueba del Hito 3 en el robot, el yaw medido + esto desde t

    def evento(self, texto):
        t = time.monotonic() - self.t0
        self.we.writerow([f"{t:.3f}", texto])
        self.fe.flush()
        print(f"[supervisor {t:6.1f}s] {texto}", flush=True)

    # --- referencias y vigilancia -------------------------------------------------------------------------------
    def empezar(self, timeout_s=3.0):
        t_fin = time.monotonic() + timeout_s
        e = None
        while e is None and time.monotonic() < t_fin:
            e = self.lector.estado()
            self._latido()
            time.sleep(0.05)
        if e is None:
            raise SalidaSegura("sin rt/lowstate (el supervisor no ve el robot)")
        self.ref = {"yaw": e.imu.yaw, "piernas": e.q[PIERNAS].copy(), "giro_mesa": None}
        self.deriva = 0.0                                  # yaw IMU - giro por camara (grados), estimada
        self.ref["yaw_pies"] = None
        if self.giro_piernas is not None:
            try:
                self.ref["yaw_pies"] = self.giro_piernas.yaw_pies(np.asarray(e.q, float))
            except Exception as ex:                        # sin modelo: solo IMU
                self.evento(f"giro por las piernas no disponible ({ex!r})")
                self.giro_piernas = None
        if self.cam.mesa is not None:
            t_fin = time.monotonic() + 3.0
            while self.cam.giro_mesa is None and time.monotonic() < t_fin:
                self._latido()
                time.sleep(0.05)
            self.ref["giro_mesa"] = dict(self.cam.giro_mesa) if self.cam.giro_mesa else None
        self.evento(f"vigilando desde aqui: yaw {math.degrees(e.imu.yaw):+.2f} grados, camara "
                    f"{self.cam.n} fotogramas, giro por la mesa "
                    f"{'SI (ArUco ' + str(sorted(self.ref['giro_mesa'])) + ')' if self.ref['giro_mesa'] else ('no (piernas + IMU)' if self.ref.get('yaw_pies') is not None else 'no (solo IMU)')}"
                    f"{' [' + self.cam.error_giro + ']' if self.cam.error_giro else ''}")

    def _latido(self):
        """Latido al cuerpo mientras el supervisor espera (si el programa calla 2 s, recupera los brazos)."""
        if time.monotonic() - getattr(self, "_t_lat", 0.0) >= 0.3:
            self._t_lat = time.monotonic()
            try:
                self.brazos.latido()
            except IOError:
                pass

    def usar_mesa(self, R, t, plano):
        """Medir el giro del cuerpo con la mesa (fija): la camara no deriva; la IMU si (hasta 3.5 grados/min en el
        robot). Con los dos ArUco del fondo a la vista manda la camara; si no, la IMU menos la deriva estimada."""
        self.cam.mesa = (self.cfg, np.asarray(R, float), np.asarray(t, float), plano)

    def simular_giro(self, dentro_de_s, grados=6.0):
        """PRUEBA del Hito 3 (PDF §8: "simular un giro del cuerpo"): dentro de dentro_de_s segundos el supervisor suma
        `grados` al giro medido. No toca el robot: solo comprueba que la salida segura salta."""
        self.giro_simulado = (time.monotonic() + dentro_de_s, grados)
        self.evento(f"PRUEBA: giro simulado de {grados} grados dentro de {dentro_de_s:.0f} s")

    def medir(self, lado=None):
        """Las magnitudes vigiladas en este instante (dict)."""
        e = self.lector.estado()
        m = {"lowstate_edad": self.lector.edad()}
        if e is not None and self.ref is not None:
            dy_imu = math.degrees((e.imu.yaw - self.ref["yaw"] + math.pi) % (2 * math.pi) - math.pi)
            dy, fuente = dy_imu - self.deriva, "imu"
            g0, g = self.ref.get("giro_mesa"), self.cam.giro_mesa
            comunes = [k for k in (g or {}) if k in (g0 or {})]
            if self.giro_piernas is not None and self.ref.get("yaw_pies") is not None:
                # Sin la mesa: el giro del torso sobre los pies (no deriva). La IMU queda de respaldo con su deriva
                # estimada despacio (~20 s): si se separa de las piernas mas de discrepancia_imu_deg (un pie que patina
                # gira el cuerpo sin mover las juntas), manda la IMU
                yp = self.giro_piernas.yaw_pies(np.asarray(e.q, float)) - self.ref["yaw_pies"]
                dy_p = -math.degrees(float(np.mean([(v + math.pi) % (2 * math.pi) - math.pi for v in yp])))
                self.deriva += self.c_sup.get("deriva_alfa", 0.001) * ((dy_imu - dy_p) - self.deriva)
                m["dyaw_piernas_deg"] = dy_p
                if abs((dy_imu - self.deriva) - dy_p) > self.c_sup.get("discrepancia_imu_deg", 3.0):
                    dy, fuente = dy_imu - self.deriva, "imu (discrepa de las piernas)"
                else:
                    dy, fuente = dy_p, "piernas"
            if comunes and time.monotonic() - self.cam.t_giro < 1.0:
                # la mesa (fija) gira al reves que el cuerpo; media de los marcadores vistos al empezar y ahora
                dy_cam = -math.degrees(float(np.mean([(g[k] - g0[k] + math.pi) % (2 * math.pi) - math.pi
                                                      for k in comunes])))
                self.deriva += 0.05 * ((dy_imu - dy_cam) - self.deriva)                 # filtro lento
                dy, fuente = dy_cam, "camara"
                m["dyaw_cam_deg"] = dy_cam
            if self.giro_simulado and time.monotonic() >= self.giro_simulado[0]:
                dy += self.giro_simulado[1]
            m.update(dyaw_imu_deg=dy_imu, yaw_fuente=fuente, deriva_deg=self.deriva)
            dy = math.radians(dy)
            m.update(yaw_deg=math.degrees(e.imu.yaw), dyaw_deg=math.degrees(dy), roll_deg=math.degrees(e.imu.roll),
                     pitch_deg=math.degrees(e.imu.pitch),
                     pierna_deg=float(np.degrees(np.max(np.abs(e.q[PIERNAS] - self.ref["piernas"])))))
            q_med = e.q
        else:
            q_med = None
        try:
            est = self.brazos.estado()
        except IOError:
            est = None
        m["cuerpo"] = est
        if est is not None and q_med is not None:
            q_obj = np.array(est["q_obj"])
            m["seguimiento_deg"] = float(np.degrees(np.max(np.abs(q_obj - q_med[BRAZOS]))))
        fmax, dedo = 0.0, ""
        for ld, mano in self.manos.items():
            try:
                f = con_signo(mano._leer(FORCE_ACT, 6)).astype(float)
            except (IOError, OSError, AttributeError) as ex:
                m["mano_falla"] = f"mano {ld} sin respuesta ({ex})"
                continue
            self.max["fuerza_gf"][ld] = np.maximum(self.max["fuerza_gf"][ld], f).tolist()
            k = int(np.argmax(f))
            if f[k] > fmax:
                fmax, dedo = float(f[k]), f"{ld} {k}"
        m.update(fuerza_gf=fmax, dedo=dedo, cam_edad=self.cam.edad(), cam_brillo=self.cam.brillo,
                 cam_validos=self.cam.validos)
        return m

    def comprobar(self, fase="", lado=None):
        """Mide, registra y lanza SalidaSegura(motivo) si algo pasa de su limite."""
        m = self.medir(lado)
        c, seg = self.c, self.seg
        motivo = None
        est = m["cuerpo"]
        if m["lowstate_edad"] > c["lowstate_s"]:
            motivo = f"rt/lowstate callado {m['lowstate_edad']:.1f} s"
        elif est is None:
            motivo = "el cuerpo (arnes.py) no responde"
        elif est.get("congelado") or est.get("amortiguado"):
            motivo = "el cuerpo se congelo o amortiguo"
        elif not est.get("prestados"):
            motivo = "los brazos ya no estan prestados"
        elif abs(m.get("dyaw_deg", 0.0)) > seg["yaw_max_deg"]:
            motivo = f"giro del cuerpo {m['dyaw_deg']:+.1f} grados (max {seg['yaw_max_deg']})"
        elif max(abs(m.get("roll_deg", 0.0)), abs(m.get("pitch_deg", 0.0))) > seg["roll_pitch_max_deg"]:
            motivo = f"inclinacion roll {m['roll_deg']:+.1f} / pitch {m['pitch_deg']:+.1f} grados"
        elif m.get("pierna_deg", 0.0) > c["paso_deg"]:
            motivo = f"posible PASO: una junta de la pierna se movio {m['pierna_deg']:.1f} grados"
        elif m.get("seguimiento_deg", 0.0) > c["seguimiento_deg"]:
            motivo = f"error de seguimiento del brazo {m['seguimiento_deg']:.1f} grados (choque?)"
        elif self._fuerza_seguida(m["fuerza_gf"] > seg["corte_fuerza_gf"]):
            motivo = (f"fuerza {m['fuerza_gf']:.0f} gf en {m['dedo']} (corte {seg['corte_fuerza_gf']}, "
                      f"{c.get('persistencia_corte', 3)} lecturas seguidas)")
        elif "mano_falla" in m:
            motivo = m["mano_falla"]
        elif m["cam_edad"] > self.cam_sin_fotos_s:
            motivo = f"camara sin fotogramas {m['cam_edad']:.1f} s"
        elif m["cam_brillo"] < c["camara_brillo_min"] or m["cam_validos"] < c["camara_validos_min"]:
            motivo = (f"camara tapada o a oscuras (brillo {m['cam_brillo']:.0f}, profundidad valida "
                      f"{m['cam_validos'] * 100:.0f} %)")
        for k in ("dyaw_deg", "roll_deg", "pitch_deg"):
            self.max[k] = max(self.max[k], abs(m.get(k, 0.0)))
        self.max["pierna_deg"] = max(self.max["pierna_deg"], m.get("pierna_deg", 0.0))
        self.max["seguimiento_deg"] = max(self.max["seguimiento_deg"], m.get("seguimiento_deg", 0.0))
        ahora = time.monotonic()
        if motivo or ahora - self.t_reg >= 1.0 / c["hz_registro"]:
            self.t_reg = ahora
            g = lambda k, f="{:.2f}": f.format(m[k]) if k in m and m[k] is not None else ""  # noqa: E731
            self.w.writerow([f"{ahora - self.t0:.3f}", fase, lado or "", g("yaw_deg"), g("dyaw_deg"), g("dyaw_imu_deg"),
                             g("dyaw_cam_deg"), g("deriva_deg"), g("dyaw_piernas_deg"), m.get("yaw_fuente", ""), g("roll_deg"),
                             g("pitch_deg"), g("pierna_deg"), g("seguimiento_deg"), g("fuerza_gf", "{:.0f}"),
                             m.get("dedo", ""), g("cam_edad"), g("cam_brillo", "{:.0f}"), g("cam_validos"),
                             motivo or ""])
        self.ultimo = m
        if motivo:
            self.motivo = motivo
            raise SalidaSegura(motivo)
        return m

    # --- salida segura -----------------------------------------------------------------------------------------
    def salida_segura(self, motivo, cin=None, espera14=None, t_mov=8.0):
        """Congelar el brazo, SUBIR a la altura de seguridad, abrir las manos, pose de espera y devolver los brazos.
        Subir ANTES de abrir: con la yema a ~1 cm de la mesa, al abrir la mano los dedos cerrados (menique, anular,
        medio) barren hacia abajo y golpean el tablero (gemelo 8 dic: 653 y 1152 gf, 3 contactos no previstos). Si no
        se puede subir, una mano a menos de 5 cm sobre la mesa se deja como esta. Cada paso que no se puede se salta y
        se anota. Nunca lanza."""
        self.evento(f"SALIDA SEGURA: {motivo}")
        try:
            self.brazos.detener()
            self.evento("1. brazos congelados donde estan")
        except IOError as ex:
            self.evento(f"1. no se pudieron congelar los brazos: {ex}")
        try:
            est = self.brazos.estado()
        except IOError:
            est = None
        puede = est is not None and est.get("prestados") and not est.get("congelado") and not est.get("amortiguado")
        subido = False
        if puede and cin is not None:
            q = np.array(est["q_obj"])
            q_alto = self._subir(cin, q)
            try:
                if q_alto is not None:
                    self._mover(q_alto, t_mov, "2. brazos subidos a la altura de seguridad")
                subido = True
            except (IOError, SalidaSegura) as ex:
                self.evento(f"2. no se pudo subir: {ex}")
        elif not puede:
            self.evento("2. el cuerpo no acepta movimientos (congelado, amortiguado o sin los brazos): se quedan "
                        "donde estan; el operador decide en arnes.py")
        alturas = self._alturas(cin)
        for ld, mano in self.manos.items():
            h = alturas.get(ld)
            if not subido and h is not None and h < 0.05:
                self.evento(f"3. mano {ld} NO se abre: esta a {h * 100:.1f} cm de la mesa y no se pudo subir (los "
                            f"dedos golpearian el tablero)")
                continue
            # Robot 17 dic (nivel 4): el Ctrl+C corto una lectura Modbus a medias y la respuesta pendiente hizo fallar la
            # orden de abrir ("No Response / Unable to decode"): la mano se quedo cerrada. Reconectar y reintentar
            for k in range(3):
                try:
                    if k:
                        try:
                            mano.c.close()
                        except Exception:  # noqa: BLE001
                            pass
                        time.sleep(0.5)
                        mano.c.connect()
                    mano.preforma(ABIERTA, self.cfg["nivel1"]["force_set_gf"], 500)
                    self.evento(f"3. mano {ld} abierta" + (f" (al {k + 1}.o intento, reconectando)" if k else ""))
                    break
                except Exception as ex:  # noqa: BLE001
                    self.evento(f"3. mano {ld} no responde (intento {k + 1}/3): {ex}")
        if subido and espera14 is not None:
            try:
                time.sleep(1.0)                                    # que la mano termine de abrirse arriba
                self._mover(np.asarray(espera14, float), t_mov, "4. brazos en la pose de espera")
            except (IOError, SalidaSegura) as ex:
                self.evento(f"4. no se pudo ir a la pose de espera: {ex}")
        try:
            self.brazos.devolver()
            self.evento("5. brazos devueltos al operador (arnes.py los sostiene)")
        except IOError:
            pass

    def _alturas(self, cin):
        """{lado: altura (m) del TCP sobre el tablero} con las juntas MEDIDAS; {} si no se sabe."""
        if cin is None:
            return {}
        try:
            q = np.array(self.brazos.estado()["q_med"])
        except Exception:  # noqa: BLE001
            return {}
        z_mesa = self.cfg["escena"]["mesa"]["alto"] - self.cfg["cinematica"]["altura_pelvis"]
        out = {}
        for lado, sl in (("izquierda", slice(0, 7)), ("derecha", slice(7, 14))):
            try:
                out[lado] = float(cin.fk(lado, q[sl]).translation[2] - z_mesa)
            except Exception:  # noqa: BLE001
                pass
        return out

    def _subir(self, cin, q14):
        """Postura con cada mano `alto_seguridad` mas arriba (z del torso), por IK desde donde esta."""
        import pinocchio as pin
        q = q14.copy()
        dz = self.c["alto_seguridad"]
        for lado, sl in (("izquierda", slice(0, 7)), ("derecha", slice(7, 14))):
            T = cin.fk(lado, q[sl])
            z_mesa = self.cfg["escena"]["mesa"]["alto"] - self.cfg["cinematica"]["altura_pelvis"]
            if T.translation[2] > z_mesa + dz + 0.05:
                continue                                    # ya esta alta
            obj = pin.SE3(T.rotation, T.translation + np.array([0.0, 0.0, dz]))
            qn, ok, _, _ = cin.ik(lado, obj, q[sl])
            if ok:
                q[sl] = qn
        return None if np.allclose(q, q14) else q

    def _mover(self, q14, T, texto):
        r = self.brazos.mover(q14, T)
        if not r.get("ok"):
            raise IOError(r.get("error"))
        self.evento(f"{texto} ({r['duracion']:.1f} s)")
        esperar_movimiento(self.brazos.estado, r["duracion"], self.modo == "sim")

    def _fuerza_seguida(self, encima):
        """El corte de fuerza pide `persistencia_corte` lecturas seguidas por encima: en el robot hay lecturas sueltas
        corruptas (3187, 1873 gf: referencia, nov 2026) y una sola dispararia la salida segura sin motivo."""
        self._n_fuerza = getattr(self, "_n_fuerza", 0) + 1 if encima else 0
        return self._n_fuerza >= self.cfg["supervisor"].get("persistencia_corte", 3)

    def resumen(self):
        return {"motivo_salida_segura": self.motivo, "maximos": self.max,
                "camara_fotogramas": self.cam.n}

    def cerrar(self):
        self.cam.vivo = False
        try:
            self.cam.fuente.cerrar()
        except Exception:  # noqa: BLE001
            pass
        self.f.close()
        self.fe.close()
