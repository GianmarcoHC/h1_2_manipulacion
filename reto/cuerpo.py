"""Bloque Cuerpo (fase 1, Hito 0): sostiene al H1-2 en el arnes publicando rt/lowcmd para las 27 juntas.

Es el UNICO que publica en rt/lowcmd. Un hilo con "reloj real" calcula en cada vuelta:

    consigna q*   : la postura objetivo (piernas, cintura, brazos), con trayectorias de minima sacudida
    par tau       : sosten (reto/dinamica.py: gravedad + peso en los pies segun `carga`) + estabilizador
    motor_cmd[i]  : mode 1, q*, dq* = 0, kp, kd, tau        (el motor hace kp (q* - q) + kd (0 - dq) + tau)

Estabilizador de tobillos (solo de pie): corrige la inclinacion del torso medida por la IMU,
    tau_tobillo_pitch += kp (pitch - ref) + kd * giro_y + ki * integral,   y lo mismo en roll con factor_roll
con ref = inclinacion con los pies planos en la postura de pie + el desfase de la IMU que mide NIVELAR
(muestra_nivel / evaluar_nivel / fijar_desfase).

SEGURIDAD (todo esta en este archivo; los numeros en config/reto.yaml):
  Antes de empezar  - nadie mas publica en rt/lowcmd (1 s escuchando); si no, no arranca.
                    - kp de los brazos <= seguridad.kp_brazo_max (PDF §10).
  Consignas         - recortadas a los limites del URDF menos un margen.
                    - duracion de cada movimiento alargada si hace falta para no pasar de
                      seguridad.velocidad_articular_max; los de los brazos, nunca menos de duracion_min_movimiento_s.
                    - kp de 0 a 1 al tomar el control (sin saltos).
  Par               - recortado al par maximo de cada motor (juntas.PAR_MAX); el estabilizador, a su tope.
  Vigilante (cada vuelta):
    AMORTIGUA (kp 0, kd bajo: el robot cae despacio en la cuerda) si:
      - rt/lowstate llega de dos fuentes (el tick retrocede);
                                                             - L2+B en el mando (en Debug el robot no lo atiende:
      - un motor informa fallo;                                lo hace este programa);
      - temperatura de un motor >= comprobar.temperatura_motor_falla;
      - una excepcion dentro del lazo (se sigue publicando amortiguacion).
    CONGELA (sostiene la postura medida) si:
      - rt/lowstate se calla mas de timeout_lowstate_s (el estabilizador sigue, sin integral; amortigua solo si
        lowstate_callado_amortiguar_s > 0 y dura mas que eso);
      - de pie, el lazo va lento (vigilante.lazo_lento_*): ademas APAGA EL ESTABILIZADOR;
      - L1 en el mando;
      - una junta a mas de vigilante.error_max_rad de su consigna durante error_tiempo_s (choque, motor que no sigue);
      - de pie, roll o pitch a mas de seguridad.roll_pitch_max_deg de la referencia: ademas APAGA EL ESTABILIZADOR
        (las piernas siguen firmes y la cuerda recoge al robot; amortiguar aflojaria las piernas).
    APAGA EL ESTABILIZADOR si la carga estimada de los pies baja de estabilizador.carga_apagar (esta colgando).
  Amortiguar no es instantaneo: kp y par bajan a 0 en t_soltar_s y queda el kd de cada junta (los motores frenan).
  parar() solo deja de publicar cuando la amortiguacion ha terminado.
  Si el programa muere, los motores del robot se quedan sin par a los ~0.2 s: el robot cae en la cuerda. Por eso la
  cuerda va SIEMPRE puesta.

    from reto.cuerpo import Cuerpo
    c = Cuerpo("sim")            # "robot" en el robot
    c.arrancar()                 # empieza a publicar: toma el control con kp de 0 a 1, sin moverse
    c.ir_a_postura_de_pie()      # minima sacudida a la postura de pie y brazos a 0
    c.estabilizador(True); c.rampa_carga(1.0)     # de pie (con los pies ya apoyados)
    ...
    c.parar()
"""
import math
import threading
import time

import numpy as np

from reto import config
from reto.dinamica import Dinamica
from reto.juntas import NOMBRES, PAR_MAX
from reto.robot import LectorRobot, iniciar_dds

N = 27
TOB_PITCH, TOB_ROLL = (4, 10), (5, 11)
# Botones del mando en wireless_remote[2] y [3] (mascara de bits)
R1, L1, START, SELECT, R2, L2 = 0, 1, 2, 3, 4, 5      # byte 2
A, B, X, Y = 0, 1, 2, 3                               # byte 3


def minima_sacudida(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


class Tramo:
    """Trayectoria de minima sacudida entre dos posturas, evaluada con el reloj real."""

    def __init__(self, q0, q1, duracion, t0=None):
        self.q0, self.q1 = np.array(q0, float), np.array(q1, float)
        self.t0, self.T = (time.monotonic() if t0 is None else t0), max(duracion, 1e-3)

    def en(self, t):
        return self.q0 + (self.q1 - self.q0) * minima_sacudida((t - self.t0) / self.T)

    def terminado(self, t):
        return t - self.t0 >= self.T


class Camino:
    """Trayectoria por varios puntos de paso (posturas) con UNA minima sacudida sobre todo el recorrido: s(t) va de
    0 a 1 con el perfil de minima sacudida y la postura se interpola linealmente entre puntos de paso, repartidos
    segun la distancia articular. Sirve para que una punta vaya casi en linea recta (descenso del nivel 1): los
    puntos de paso salen de la IK sobre la recta."""

    def __init__(self, qs, duracion, t0=None):
        self.qs = np.array(qs, float)
        seg = np.max(np.abs(np.diff(self.qs, axis=0)), axis=1)
        L = np.concatenate([[0.0], np.cumsum(seg)])
        self.u = L / L[-1] if L[-1] > 0 else np.linspace(0, 1, len(self.qs))
        self.q0, self.q1 = self.qs[0], self.qs[-1]
        self.t0, self.T = (time.monotonic() if t0 is None else t0), max(duracion, 1e-3)

    def en(self, t):
        s = minima_sacudida((t - self.t0) / self.T)
        k = int(np.clip(np.searchsorted(self.u, s, side="right") - 1, 0, len(self.u) - 2))
        du = self.u[k + 1] - self.u[k]
        a = 0.0 if du <= 0 else (s - self.u[k]) / du
        return self.qs[k] + (self.qs[k + 1] - self.qs[k]) * a

    def terminado(self, t):
        return t - self.t0 >= self.T


class Cuerpo:
    def __init__(self, modo, dominio=None, cfg=None, sincrono=False):
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        self._preparar(cfg)
        self.modo = modo
        # Gemelo --sincrono: el reloj del cuerpo es el de la SIMULACION (LowState.reserve[0], ms) y el lazo da una
        # vuelta por cada estado nuevo. Asi a 500 Hz en la laptop la simulacion va mas lenta, pero el control es el
        # mismo que en el robot (mismo dt, trayectorias, integrador, vigilantes). En el robot: reloj de pared.
        self.sincrono = bool(sincrono) and modo == "sim"
        self._eco = 0                       # gemelo --sincrono: instante del lowstate usado (reserve[0])
        iniciar_dds(modo, dominio)
        self.robot = LectorRobot(modo, dominio)
        self.pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.pub.Init()
        self.crc = CRC()
        self.msg = unitree_hg_msg_dds__LowCmd_()

    def _preparar(self, cfg=None):
        """Todo lo que no es DDS (se puede probar sin robot ni gemelo)."""
        self.cfg = cfg or config.cargar()
        c = self.cfg["cuerpo"]
        self.c = c
        self.din = Dinamica()

        self.kp = np.array(c["kp_pierna"] * 2 + [c["kp_cintura"]] + c["kp_brazo"] * 2, float)
        self.kd = np.array(c["kd_pierna"] * 2 + [c["kd_cintura"]] + c["kd_brazo"] * 2, float)
        seg = self.cfg["seguridad"]
        self.seg = seg
        if self.kp[13:].max() > seg["kp_brazo_max"]:
            raise ValueError(f"kp de los brazos {self.kp[13:].max()} > {seg['kp_brazo_max']} (PDF §10)")
        self.v = c["vigilante"]
        self.par_max = np.array(PAR_MAX, float)
        m = self.din.m
        lo = m.lowerPositionLimit[self.din.iq] + self.v["margen_limites_rad"]
        hi = m.upperPositionLimit[self.din.iq] - self.v["margen_limites_rad"]
        self.limites = (lo, hi)
        self.temp_falla = self.cfg["comprobar"]["temperatura_motor_falla"]
        self.incl_max = math.radians(seg["roll_pitch_max_deg"])
        self.t_error = None            # desde cuando hay una junta con error grande
        self.n_dt_largos = 0
        self.vueltas_total = 0
        self.excepciones = 0
        self.postura_pie = np.zeros(N)
        self.postura_pie[:13] = np.radians(self.cfg["cinematica"]["postura_pie_deg"])
        # Inclinacion del torso con los pies planos en la postura de pie (media de los dos pies): pitch 5.8 grados,
        # roll 0. Es lo que marcaria una IMU perfecta. La del robot real no marca eso (desfase): NIVELAR lo mide.
        self.roll_plano, self.pitch_plano = self.din.inclinacion_pies_planos(self.postura_pie).mean(axis=0)
        e = c["estabilizador"]
        self.e = e
        self.n = c["nivelar"]
        self.desfase = np.zeros(2)     # roll, pitch (rad): lo que la IMU marca de mas. Lo fija nivelar
        self.nivelado = False
        self.ref_roll, self.ref_pitch = self.roll_plano, self.pitch_plano

        self.lock = threading.Lock()
        self.tramo = None              # Tramo de la consigna (27)
        self.q_obj = None
        self.rampa_kp = None           # (f0, f1, t0, T): factor de kp y par, 0..1 (tomar) o ->0 (amortiguar)
        self.factor = 0.0
        self.tara = 0.0                # carga estimada colgado (se resta)
        self.carga_est = float("nan")    # carga estimada FILTRADA (la usan el vigilante y el integral)
        self.t_carga = None
        self.eventos = []              # (t monotonic, texto)
        self.carga = 0.0               # carga mandada (0 colgado .. 1 de pie)
        self.rampa = None              # (c0, c1, t0, T)
        self.estab = False
        self.integral = 0.0
        self.rp_sosten = None          # roll, pitch filtrados para el sosten
        self.amortiguado = False
        self.congelado = False
        self.motivo_parada = ""
        self.hilo = None
        self.vivo = threading.Event()
        # medidas para la linea de estado y el registro
        self.hz = 0.0
        self.dt_max = 0.0
        self.periodo_filtrado = None   # periodo real del lazo, filtrado (s)
        self.t_lento = None            # desde cuando el lazo va lento
        self.sin_lowstate = False      # rt/lowstate callado (congelado por eso)
        self.lazo_lento = False        # el lazo lleva lazo_lento_s por debajo de lazo_lento_factor * hz
        self.ultimo = {}

    def reloj(self):
        """Segundos: el reloj de pared (time.monotonic) o, con el gemelo --sincrono, el de la simulacion."""
        if not getattr(self, "sincrono", False):
            return time.monotonic()
        msg = self.robot.mensaje()
        return 0.0 if msg is None else int(msg.reserve[0]) / 1000.0

    # --- ordenes (desde otro hilo) --------------------------------------------------------------------------
    def arrancar(self):
        """Espera rt/lowstate, toma la postura medida como consigna y empieza a publicar (kp de 0 a 1)."""
        e = self.robot.esperar(3.0)
        if e is None:
            raise RuntimeError("No llega rt/lowstate")
        otros = self.otros_publicando()
        if otros:
            raise RuntimeError(f"Otro programa publica en rt/lowcmd ({otros} mensajes/s): dos a la vez se pisan. "
                               "¿El control de Unitree activo? ¿Otro programa abierto?")
        self.msg.mode_pr = 0
        self.msg.mode_machine = e.mode_machine
        self.q_obj = e.q.copy()
        self.rampa_kp = (0.0, 1.0, self.reloj(), self.c["t_toma_s"])
        self.evento("toma del control: kp de 0 a 1")
        self.vivo.set()
        self.hilo = threading.Thread(target=self._bucle, name="cuerpo", daemon=True)
        self.hilo.start()

    def otros_publicando(self, segundos=1.0):
        """Mensajes por segundo en rt/lowcmd antes de que publiquemos nosotros."""
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        n = [0]
        sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        sub.Init(lambda m: n.__setitem__(0, n[0] + 1), 10)
        time.sleep(segundos)
        sub.Close()
        return n[0] / segundos

    def recortar(self, q27):
        lo, hi = self.limites
        return np.clip(np.asarray(q27, float), lo, hi)

    def duracion_segura(self, q0, q1, pedida, minima=0.0):
        """La pedida, alargada para no pasar de la velocidad maxima (pico de la minima sacudida: 1.875 dq / T)."""
        dq = float(np.max(np.abs(np.asarray(q1) - np.asarray(q0))))
        return max(pedida, minima, 1.875 * dq / self.seg["velocidad_articular_max"])

    def ir_a(self, q27, duracion, minima=0.0):
        """Va a q27 (recortada a los limites) con minima sacudida. Devuelve la duracion usada."""
        q27 = self.recortar(q27)
        with self.lock:
            T = self.duracion_segura(self.q_obj, q27, duracion, minima)
            self.tramo = Tramo(self.q_obj, q27, T, self.reloj())
            self.congelado = False
        return T

    def ir_a_postura_de_pie(self, brazos=None, duracion=None):
        q = self.postura_pie.copy()
        if brazos is not None:
            q[13:] = brazos
        self.ir_a(q, duracion or self.c["t_postura_s"])

    def mover_brazos(self, q14, duracion):
        """Los brazos: nunca en menos de seguridad.duracion_min_movimiento_s (PDF §10)."""
        with self.lock:
            q = self.q_obj.copy()
        q[13:] = q14
        return self.ir_a(q, duracion, minima=self.seg["duracion_min_movimiento_s"])

    def camino_brazos(self, qs14, duracion):
        """Los brazos por varios puntos de paso (Camino), desde la consigna actual. Duracion: nunca menos de
        duracion_min_movimiento_s, y alargada para no pasar de la velocidad maxima en el tramo mas largo
        (pico de la minima sacudida 1.875 x recorrido medio / T, con el tramo mas pendiente)."""
        with self.lock:
            q = self.q_obj.copy()
        qs = [q.copy()]
        for q14 in qs14:
            qn = q.copy()
            qn[13:] = q14
            qs.append(self.recortar(qn))
        qs = np.array(qs)
        seg = np.max(np.abs(np.diff(qs, axis=0)), axis=1)
        total = float(seg.sum())
        # velocidad pico: 1.875 * total / T en s, y el tramo mas pendiente la multiplica por (seg/du)/total = 1
        T = max(float(duracion), self.seg["duracion_min_movimiento_s"],
                1.875 * total / self.seg["velocidad_articular_max"])
        with self.lock:
            self.tramo = Camino(qs, T, self.reloj())
            self.congelado = False
        return T

    def detener_brazos(self, motivo=""):
        """Corta el movimiento en curso: la consigna se queda donde esta en este instante (no es congelar: no hay
        que descongelar y se puede mandar otro movimiento enseguida)."""
        t = self.reloj()
        with self.lock:
            if self.tramo is not None:
                self.q_obj = self.tramo.en(t)
                self.tramo = None
        self.evento(f"brazos detenidos{': ' + motivo if motivo else ''}")

    def rampa_carga(self, objetivo, duracion=None):
        with self.lock:
            self.rampa = (self.carga, float(objetivo), self.reloj(), duracion or self.c["t_carga_s"])

    def estabilizador(self, encendido, motivo=""):
        with self.lock:
            cambio = self.estab != bool(encendido)
            self.estab = bool(encendido)
            self.integral = 0.0
        if cambio:
            self.evento(f"estabilizador {'encendido' if encendido else 'apagado'} {motivo}".strip())

    def evento(self, texto):
        self.eventos.append((self.reloj(), texto))

    def congelar(self, motivo="congelar"):
        """Sostiene la postura medida en este instante (consigna = q medida)."""
        e = self.robot.estado()
        with self.lock:
            self.tramo = None
            if e is not None:
                self.q_obj = e.q.copy()
            ya = self.congelado
            self.congelado = True
        if not ya:
            self.evento(f"congelado: {motivo}")

    def amortiguar(self, motivo, duracion=None):
        """kp y par a 0 (queda kd): el robot cae despacio en la cuerda. Por defecto en t_soltar_s (0.5 s: parada de
        emergencia o fallo, que no siga empujando con la orden que fallo); al terminar normal, t_soltar_fin_s."""
        with self.lock:
            if self.amortiguado:
                return
            self.amortiguado = True
            self.motivo_parada = motivo
            self._t_soltar = duracion or self.c["t_soltar_s"]
            self.rampa_kp = (self.factor, 0.0, self.reloj(), self._t_soltar)
        self.evento(f"AMORTIGUAR: {motivo}")

    def tarar(self):
        """Colgado: la carga estimada en ese momento pasa a ser el cero."""
        self.tara = 0.0
        self.tara = self.carga_estimada()
        self.evento(f"tara de la carga: {self.tara:+.2f}")

    # --- nivelar ------------------------------------------------------------------------------------------------
    # La IMU del robot real no marca la inclinacion que dice la geometria (montaje, calibracion: ~ -5.4 grados en
    # pitch segun el equipo anterior). Si el estabilizador usara la referencia del modelo, llevaria el torso a una
    # inclinacion equivocada. NIVELAR, de pie con los pies apoyados y quieto (antes de encender el estabilizador):
    #   inclinacion geometrica = la que dan los angulos MEDIDOS de las juntas si los pies estan planos
    #   desfase = IMU - inclinacion geometrica          (media de unos segundos)
    #   referencia = inclinacion de la postura de pie + desfase      (lo que la IMU marca con el robot bien puesto)
    def muestra_nivel(self):
        """Una muestra para nivelar: (desfase roll, desfase pitch, diferencia de pitch entre los dos pies, giro), rad
        y rad/s. None si no hay estado."""
        e = self.robot.estado()
        if e is None:
            return None
        geo = self.din.inclinacion_pies_planos(e.q)
        roll_geo, pitch_geo = geo.mean(axis=0)
        return (e.imu.roll - roll_geo, e.imu.pitch - pitch_geo, abs(geo[0, 1] - geo[1, 1]),
                float(np.max(np.abs(e.imu.gyro[:2]))))

    def evaluar_nivel(self, muestras):
        """Con las muestras de unos segundos: (desfase [roll, pitch] o None, texto). Rechaza si el robot se movia, si
        los dos pies no dan lo mismo (uno no esta plano) o si el desfase es demasiado grande."""
        n = self.n
        if len(muestras) < 10:
            return None, "pocas muestras"
        a = np.array(muestras)
        media, desv = a[:, :2].mean(axis=0), a[:, :2].std(axis=0)
        r, p = np.degrees(media)
        txt = f"desfase IMU roll {r:+.1f}°, pitch {p:+.1f}° (oscila {np.degrees(desv.max()):.2f}°)"
        if np.degrees(a[:, 3].max()) > n["giro_max_dps"] or np.degrees(desv.max()) > n["oscilacion_max_deg"]:
            return None, txt + ": el robot se movia, repetir quieto"
        if np.degrees(a[:, 2].mean()) > n["dif_pies_max_deg"]:
            return None, txt + f": los pies dan {np.degrees(a[:, 2].mean()):.1f}° distinto (¿uno no esta plano?)"
        if max(abs(r), abs(p)) > n["desfase_max_deg"]:
            return None, txt + f": mas de {n['desfase_max_deg']}°, ¿pies planos? ¿IMU bien?"
        return media, txt

    def fijar_desfase(self, desfase):
        self.desfase = np.array(desfase, float)
        self.ref_roll = self.roll_plano + self.desfase[0]
        self.ref_pitch = self.pitch_plano + self.desfase[1]
        self.nivelado = True
        self.evento(f"nivelado: desfase roll {math.degrees(self.desfase[0]):+.2f}, pitch "
                    f"{math.degrees(self.desfase[1]):+.2f} grados; referencia pitch {math.degrees(self.ref_pitch):.2f}")

    def en_movimiento(self):
        with self.lock:
            return self.tramo is not None and not self.tramo.terminado(self.reloj())

    def parar(self):
        """Deja de publicar, pero solo despues de amortiguar del todo (si no, los motores seguirian con la ultima
        orden con kp)."""
        if self.hilo is not None and not self.amortiguado:
            # Fin normal (robot colgado, brazos ya en la pose de soltar): rampa larga, como la salida de 5 s del PDF
            # §10 (y la de 3 s del equipo anterior con rt/lowcmd)
            self.amortiguar("fin del programa", self.c.get("t_soltar_fin_s", self.c["t_soltar_s"]))
        if self.hilo is not None:
            t0 = time.monotonic()
            T = getattr(self, "_t_soltar", self.c["t_soltar_s"])
            limite = (T + 1.0) * (10.0 if getattr(self, "sincrono", False) else 1.0)   # sincrono: mas lento
            while self.factor > 0.0 and time.monotonic() - t0 < limite:
                time.sleep(0.02)
        self.vivo.clear()
        if self.hilo is not None:
            self.hilo.join(timeout=1.0)

    # --- bucle de control -------------------------------------------------------------------------------------
    def _bucle(self):
        if self.sincrono:
            return self._bucle_sincrono()
        periodo = 1.0 / self.c["hz"]
        proximo = t_prev = time.monotonic()
        vueltas, t_hz = 0, t_prev
        while self.vivo.is_set():
            ahora = time.monotonic()
            dt = min(ahora - t_prev, 0.05)
            self.dt_max = max(self.dt_max, ahora - t_prev)
            self._medir_lazo(ahora, ahora - t_prev, periodo)
            t_prev = ahora
            if dt >= self.v["dt_aviso_s"]:
                self.n_dt_largos += 1
            try:
                self._vuelta(ahora, dt)
            except Exception as ex:  # noqa: BLE001  (cualquier fallo: amortiguar y seguir publicando eso)
                self.excepciones += 1
                self.amortiguar(f"excepcion en el lazo: {ex!r}")
                try:
                    self._publicar_amortiguacion()
                except Exception:  # noqa: BLE001
                    pass
            vueltas += 1
            self.vueltas_total += 1
            if ahora - t_hz >= 1.0:
                self.hz, vueltas, t_hz = vueltas / (ahora - t_hz), 0, ahora
            proximo += periodo
            espera = proximo - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                proximo = time.monotonic()

    def _bucle_sincrono(self):
        """Una vuelta por cada estado nuevo del gemelo (--sincrono), con el tiempo de la simulacion. Si no llega un
        estado nuevo en 50 ms de reloj de pared, da la vuelta igual (vigilantes; reenvia la ultima orden)."""
        periodo = 1.0 / self.c["hz"]
        visto, t_prev = None, None
        vueltas, t_hz = 0, None
        while self.vivo.is_set():
            msg = self.robot.esperar_otro(-1 if visto is None else visto, 0.05)
            nuevo = msg is not None and int(msg.reserve[0]) != visto
            if msg is not None:
                visto = int(msg.reserve[0])
            t = self.reloj()
            if t_prev is None:
                t_prev, t_hz = t - periodo, t
            dt_real = t - t_prev
            dt = min(max(dt_real, 0.0), 0.05)
            if nuevo and dt_real > 0:
                self.dt_max = max(self.dt_max, dt_real)
                self._medir_lazo(t, dt_real, periodo)
                if dt >= self.v["dt_aviso_s"]:
                    self.n_dt_largos += 1
                vueltas += 1
            t_prev = t
            try:
                self._vuelta(t, dt)
            except Exception as ex:  # noqa: BLE001
                self.excepciones += 1
                self.amortiguar(f"excepcion en el lazo: {ex!r}")
                try:
                    self._publicar_amortiguacion()
                except Exception:  # noqa: BLE001
                    pass
            self.vueltas_total += 1
            if t - t_hz >= 1.0:
                self.hz, vueltas, t_hz = vueltas / (t - t_hz), 0, t

    def _medir_lazo(self, t, dt_real, periodo):
        """Lazo LENTO: el periodo real filtrado pasa de periodo / lazo_lento_factor durante lazo_lento_s.
        Con el lazo lento (y saltos de 25-40 ms) el estabilizador empuja a destiempo y el balanceo crece
        (gemelo, 7 dic: 100 -> 64 Hz y a los 2 s oscilacion de 3 grados)."""
        T = self.v.get("lazo_filtro_s", 0.3)
        if self.periodo_filtrado is None:
            self.periodo_filtrado = periodo
        self.periodo_filtrado += (1.0 - math.exp(-dt_real / T)) * (dt_real - self.periodo_filtrado)
        if self.periodo_filtrado > periodo / self.v.get("lazo_lento_factor", 0.8):
            if self.t_lento is None:
                self.t_lento = t
            self.lazo_lento = t - self.t_lento >= self.v.get("lazo_lento_s", 0.5)
        else:
            self.t_lento = None
            self.lazo_lento = False

    def hz_filtrado(self):
        return 1.0 / self.periodo_filtrado if self.periodo_filtrado else 0.0

    def _vuelta(self, t, dt):
        rob = self.robot
        e = rob.estado()
        msg_ls = rob.mensaje()
        if msg_ls is not None and getattr(self, "modo", "") == "sim":
            t_ms = int(msg_ls.reserve[0])
            # Gemelo reiniciado (tecla Retroceso): su reloj vuelve a 0 y el robot aparece colgado con las juntas a 0,
            # mientras aqui se sigue mandando la postura de pie con todo el kp y el estabilizador: se descontrola.
            # Es como teletransportar al robot: se amortigua y hay que volver a lanzar el programa.
            if self._eco and t_ms + 500 < self._eco and not self.amortiguado:
                self.amortiguar("el gemelo se reinicio (su reloj volvio atras): vuelve a lanzar arnes")
            self._eco = t_ms
        # rt/lowstate callado: CONGELA (no amortigua; usuario, 7 dic): se sigue mandando la ultima consigna para que
        # los brazos no caigan por un corte breve, y el operador decide ([c] o [a]). El estabilizador SIGUE: con el
        # estado viejo da un par constante (el integral se para) y al volver los datos corrige de nuevo. Apagarlo
        # dejaba al robot de pie sin tobillos: caia en la cuerda y se balanceaba 8 grados (gemelo, 7 dic).
        # Si el silencio dura mas de lowstate_callado_amortiguar_s (3 s): AMORTIGUA (parada de emergencia).
        edad = rob.edad()
        # Gemelo --sincrono: si el gemelo se atasca, su fisica tambien se para (no hay nada que sostener a destiempo):
        # se tolera 10 veces mas silencio antes de congelar / amortiguar. En el robot, los valores de config.
        tol = 10.0 if getattr(self, "sincrono", False) else 1.0
        if edad > self.c["timeout_lowstate_s"] * tol:
            if not self.sin_lowstate:
                self.sin_lowstate = True
                motivo = f"rt/lowstate callado {edad * 1000:.0f} ms"
                self.motivo_parada = motivo
                self.congelar(motivo)
            limite = self.c.get("lowstate_callado_amortiguar_s", 0) * tol
            if limite and edad > limite:
                self.amortiguar(f"rt/lowstate callado {edad:.1f} s")
        elif self.sin_lowstate:
            self.sin_lowstate = False
            self.evento("rt/lowstate vuelve (sigue congelado: [c] para seguir)")
        if msg_ls is not None:
            b2, b3 = msg_ls.wireless_remote[2], msg_ls.wireless_remote[3]
            if (b2 >> L2) & 1 and (b3 >> B) & 1:
                self.amortiguar("L2+B en el mando")
            elif (b2 >> L1) & 1 and not self.congelado:
                self.congelar()
        with self.lock:
            if self.tramo is not None:
                self.q_obj = self.tramo.en(t)
                if self.tramo.terminado(t):
                    self.tramo = None
            if self.rampa is not None:
                c0, c1, t0, T = self.rampa
                s = min((t - t0) / T, 1.0)
                self.carga = c0 + (c1 - c0) * minima_sacudida(s)
                if s >= 1.0:
                    self.rampa = None
            q_obj, carga, estab, amort = self.q_obj.copy(), self.carga, self.estab, self.amortiguado
        if self.rampa_kp is not None:
            f0, f1, t0, T = self.rampa_kp
            self.factor = f0 + (f1 - f0) * min((t - t0) / T, 1.0)
        factor = self.factor
        self._vigilar(e, msg_ls, q_obj, estab, factor, t)
        with self.lock:
            amort = self.amortiguado
            if self.congelado and self.tramo is None:
                q_obj = self.q_obj.copy()

        roll, pitch, gx, gy = e.imu.roll, e.imu.pitch, e.imu.gyro[0], e.imu.gyro[1]
        # Sosten con la inclinacion FILTRADA (paso bajo de sosten_filtro_s). Con la instantanea, el sosten se
        # recalcula a cada balanceo y le quita al robot la "vuelta" que hace la gravedad: el conjunto queda casi
        # sin amortiguar y el balanceo crece (equipo anterior, 15 oct; aqui, gemelo 6 dic). 0 = instantanea.
        T = self.c.get("sosten_filtro_s", 0.0)
        if self.rp_sosten is None or T <= 0:
            self.rp_sosten = np.array([roll, pitch])
        else:
            self.rp_sosten += (1.0 - math.exp(-dt / T)) * (np.array([roll, pitch]) - self.rp_sosten)
        tau = self.din.par(q_obj, self.rp_sosten[0], self.rp_sosten[1], carga)
        g_brazos = self.c["gravedad_brazos"]
        tau[13:] *= g_brazos
        extra = np.zeros(2)
        if estab and not amort:
            es = self.e
            err = pitch - self.ref_pitch
            # El integral solo suma con la cuerda floja (pies con casi todo el peso): si la cuerda lleva peso, el
            # integral se carga peleando contra ella (gemelo 6 dic: -13 N m con los pies al 60 %; equipo anterior,
            # 16 oct) y al aflojarla empuja de golpe. Mientras tanto se queda donde esta.
            if es["ki"] and self.carga_est >= es["integral_carga_min"] and not self.sin_lowstate:
                # tope del termino integral en N m (anti-windup): ki * integral nunca pasa de tope_integral
                lim = es["tope_integral"] / es["ki"]
                self.integral = float(np.clip(self.integral + err * dt, -lim, lim))
            extra[0] = es["kp"] * err + es["kd"] * gy + es["ki"] * self.integral
            extra[1] = es["factor_roll"] * (es["kp"] * (roll - self.ref_roll) + es["kd"] * gx)
            extra = np.clip(extra, -es["tope_par"], es["tope_par"])
            tau[list(TOB_PITCH)] += extra[0]
            tau[list(TOB_ROLL)] += extra[1]
        tope = self.e["tope_tobillo_total"]
        tau[list(TOB_PITCH)] = np.clip(tau[list(TOB_PITCH)], -tope, tope)
        tau[list(TOB_ROLL)] = np.clip(tau[list(TOB_ROLL)], -0.6 * tope, 0.6 * tope)
        tau = np.clip(tau * factor, -self.par_max, self.par_max)

        m = self.msg
        for i in range(N):
            mc = m.motor_cmd[i]
            mc.mode = 1
            mc.dq = 0.0
            mc.q = float(q_obj[i])
            mc.kp = float(self.kp[i] * factor)       # amortiguando, factor -> 0: queda solo kd (freno)
            mc.kd = float(self.kd[i])
            mc.tau = float(tau[i])
        if getattr(self, "modo", "") == "sim":
            m.reserve = [self._eco, 0, 0, 0]        # gemelo --sincrono: con que estado se calculo esta orden
        m.crc = self.crc.Crc(m)
        self.pub.Write(m)
        self.ultimo = {"t": t, "roll": roll, "pitch": pitch, "carga": carga, "estab": estab,
                       "extra_pitch": extra[0], "extra_roll": extra[1], "amortiguado": amort,
                       "err_max": float(np.max(np.abs(q_obj - e.q))), "err_junta": int(np.argmax(np.abs(q_obj - e.q))),
                       "q": e.q, "tau_est": e.tau}

    def _vigilar(self, e, msg_ls, q_obj, estab, factor, t):
        """Las causas de parada que se miran en cada vuelta."""
        if e.motores_en_fallo:
            self.amortiguar("motor en fallo: " + ", ".join(NOMBRES[i] for i in e.motores_en_fallo))
        if getattr(self.robot, "saltos_tick", 0) > 2:
            self.amortiguar("rt/lowstate llega de dos fuentes (el tick retrocede): ¿otro robot o simulador?")
        if msg_ls is not None and self.vueltas_total % 50 == 0:
            temps = [max(msg_ls.motor_state[i].temperature) for i in range(N)]
            tmax = max(temps)
            self.tmax, self.tmax_junta = tmax, NOMBRES[int(np.argmax(temps))]     # para la linea de estado de arnes
            if tmax >= self.temp_falla:
                self.amortiguar(f"temperatura de un motor {tmax} C")
        if estab:
            if abs(e.imu.pitch - self.ref_pitch) > self.incl_max or abs(e.imu.roll - self.ref_roll) > self.incl_max:
                motivo = f"inclinacion pitch {math.degrees(e.imu.pitch):.1f}, roll {math.degrees(e.imu.roll):.1f}"
                self.motivo_parada = motivo
                self.estabilizador(False, motivo)
                self.congelar(motivo)
            elif self.lazo_lento:
                # Recuperable: no amortigua. El operador cuelga [c], sube el polipasto y, con el lazo de nuevo a su
                # ritmo, repite [n] y [e]
                motivo = f"lazo lento ({self.hz_filtrado():.0f} Hz, pedido {self.c['hz']:.0f})"
                self.motivo_parada = motivo
                self.estabilizador(False, motivo)
                self.congelar(motivo)
            elif self.vueltas_total % 10 == 0:
                # Carga FILTRADA (paso bajo de filtro_carga_s): balanceandose, la instantanea baja un momento en cada
                # vaiven, y el estabilizador se apagaba creyendo que el robot colgaba (gemelo, 7 dic)
                inst = self.carga_estimada()
                T = self.e.get("filtro_carga_s", 0.0)
                if math.isnan(self.carga_est) or T <= 0 or self.t_carga is None:
                    self.carga_est = inst
                else:
                    self.carga_est += (1.0 - math.exp(-(t - self.t_carga) / T)) * (inst - self.carga_est)
                self.t_carga = t
                if self.carga_est < self.e["carga_apagar"]:
                    self.estabilizador(False, f"(carga {self.carga_est:.2f}: colgando)")
        if factor >= 1.0:
            err = np.abs(q_obj - e.q)
            if err.max() > self.v["error_max_rad"]:
                if self.t_error is None:
                    self.t_error = t
                if t - self.t_error >= self.v["error_tiempo_s"] and not self.congelado:
                    i = int(np.argmax(err))
                    self.motivo_parada = f"error de seguimiento {math.degrees(err[i]):.0f} grados en {NOMBRES[i]}"
                    self.congelar(self.motivo_parada)
            else:
                self.t_error = None

    def _publicar_amortiguacion(self):
        m = self.msg
        for i in range(N):
            mc = m.motor_cmd[i]
            mc.mode, mc.q, mc.dq, mc.kp, mc.tau = 1, 0.0, 0.0, 0.0, 0.0
            mc.kd = float(self.c["kd_amortiguar"])
        if getattr(self, "modo", "") == "sim":
            m.reserve = [self._eco, 0, 0, 0]        # gemelo --sincrono: con que estado se calculo esta orden
        m.crc = self.crc.Crc(m)
        self.pub.Write(m)

    # --- medidas ------------------------------------------------------------------------------------------------
    def carga_estimada(self):
        """Fraccion del peso en los pies estimada con el par medido de rodillas y caderas (0..1+)."""
        e = self.robot.estado()
        if e is None:
            return float("nan")
        idx = [1, 3, 7, 9]
        t0 = self.din.par(e.q, e.imu.roll, e.imu.pitch, 0.0)[idx]
        t1 = self.din.par(e.q, e.imu.roll, e.imu.pitch, 1.0)[idx]
        d = t1 - t0
        return float(np.dot(e.tau[idx] - t0, d) / max(np.dot(d, d), 1e-9)) - self.tara
