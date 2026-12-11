"""Manos Inspire RH56DFTP simuladas (etapa G2): un servidor Modbus TCP por mano, como las reales.

El programa del reto habla con ellas igual que con las de verdad (reto/mano.py), solo cambia la direccion
(127.0.0.1 y el puerto de gemelo.yaml, `manos`). Registros que entiende (los mismos que la mano real):

    ANGLE_SET 1486, FORCE_SET 1498, SPEED_SET 1522        (escritura, 6 por mano)
    ANGLE_ACT 1546, FORCE_ACT 1582, CURRENT 1594          (lectura)
    ERROR 1606, STATUS 1612, TEMP 1618                    (lectura, 3 registros = 6 bytes)
    tactil: indice punta 4110 (9), indice yema 4128 (96), y los demas dedos a 0

Fisica (en el bucle del gemelo):
  - cada DOF va hacia ANGLE_SET a la velocidad de SPEED_SET (1000 = ~0.8 s de abierto a cerrado);
  - 0..1000 -> juntas del modelo: q = (1 - a/1000) * q_cerrado (lineal; el meñique, anular, medio e indice mueven
    sus dos falanges juntas, la flexion del pulgar sus tres);
  - al cerrar, un dedo que empuja mas de FORCE_SET se para (como la mano real, aproximado);
  - dedos averiados (imperfecciones, manos.averiados): no obedecen y se quedan en su angulo;
  - FORCE_ACT = fuerza de contacto sobre los eslabones de ese dedo (gf);
  - tactil del indice: la fuerza de contacto sobre su ultima falange, repartida en el centro de la yema y la punta
    (`tactil_por_gf`, sin calibrar contra la mano real).

Un solo hilo: el servidor se atiende desde el bucle de fisica (como la manivela), sin bloquear.
"""
import select
import socket
import struct

import numpy as np

DOF = ("menique", "anular", "medio", "indice", "pulgar", "rot_pulgar")
ANGLE_SET, FORCE_SET, SPEED_SET = 1486, 1498, 1522
ANGLE_ACT, FORCE_ACT, CURRENT = 1546, 1582, 1594
ERROR, STATUS, TEMP = 1606, 1612, 1618
TACTIL_INDICE_PUNTA, TACTIL_INDICE_YEMA = 4110, 4128
TACTIL_INI, TACTIL_FIN = 3000, 5124                     # todo el bloque tactil de la mano (los demas, a 0)

# Actuadores de los dedos de una mano en el modelo (en este orden despues de los 27 del cuerpo):
# indice (prox, inter), medio (2), anular (2), meñique (2), pulgar (yaw, pitch, inter, distal)
JUNTAS_DOF = {0: [6, 7], 1: [4, 5], 2: [2, 3], 3: [0, 1], 4: [9, 10, 11], 5: [8]}
PREFIJO_DEDO = {0: "pinky", 1: "ring", 2: "middle", 3: "index", 4: "thumb", 5: None}


class ServidorModbus:
    """Modbus TCP minimo (funciones 3, 6 y 16) sin bloquear. `leer(dir, n)` y `escribir(dir, valores)`."""

    def __init__(self, puerto, leer, escribir, host="127.0.0.1"):
        self.leer, self.escribir = leer, escribir
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, puerto))
        self.srv.listen(4)
        self.srv.setblocking(False)
        self.clientes = {}                               # socket -> bufer

    def atender(self):
        listos, _, _ = select.select([self.srv, *self.clientes], [], [], 0)
        for s in listos:
            if s is self.srv:
                c, _ = self.srv.accept()
                c.setblocking(False)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.clientes[c] = b""
                continue
            try:
                datos = s.recv(4096)
            except OSError:
                datos = b""
            if not datos:
                self._cerrar(s)
                continue
            buf = self.clientes[s] + datos
            while len(buf) >= 7:
                tid, pid, largo, uid = struct.unpack(">HHHB", buf[:7])
                if len(buf) < 6 + largo:
                    break
                pdu, buf = buf[7:6 + largo], buf[6 + largo:]
                resp = self._pdu(pdu)
                try:
                    s.sendall(struct.pack(">HHHB", tid, pid, len(resp) + 1, uid) + resp)
                except OSError:
                    self._cerrar(s)
                    break
            if s in self.clientes:
                self.clientes[s] = buf

    def _pdu(self, pdu):
        fc = pdu[0]
        try:
            if fc == 3:
                a, n = struct.unpack(">HH", pdu[1:5])
                v = [int(x) & 0xFFFF for x in self.leer(a, n)]
                return struct.pack(">BB", 3, 2 * n) + struct.pack(f">{n}H", *v)
            if fc == 6:
                a, v = struct.unpack(">HH", pdu[1:5])
                self.escribir(a, [v])
                return pdu[:5]
            if fc == 16:
                a, n, _ = struct.unpack(">HHB", pdu[1:6])
                self.escribir(a, list(struct.unpack(f">{n}H", pdu[6:6 + 2 * n])))
                return pdu[:5]
        except (struct.error, KeyError, ValueError):
            return struct.pack(">BB", fc | 0x80, 3)
        return struct.pack(">BB", fc | 0x80, 1)

    def _cerrar(self, s):
        self.clientes.pop(s, None)
        try:
            s.close()
        except OSError:
            pass

    def cerrar(self):
        for s in list(self.clientes):
            self._cerrar(s)
        self.srv.close()


def _s16(v):
    return v - 65536 if v >= 32768 else v


class ManoSim:
    """Una mano: registros, dinamica de los DOF y lo que mide."""

    def __init__(self, lado, m, base_actuador, cfg, rng=None, averiados=None):
        import mujoco
        self.lado = lado
        self.base = base_actuador                       # primer actuador de los dedos de esta mano
        self.cfg = cfg
        self.rng = rng or np.random.default_rng(0)
        self.angle_set = np.full(6, 1000.0)
        self.angle_act = np.full(6, 1000.0)
        self.force_set = np.full(6, 2000.0)             # de fabrica: sin limite (README de manos)
        self.speed_set = np.full(6, 1000.0)
        self.force_act = np.zeros(6)
        self.tactil = {TACTIL_INDICE_PUNTA: np.zeros(9), TACTIL_INDICE_YEMA: np.zeros(96)}
        self.bloqueado = np.zeros(6, bool)              # cerrando, se paro por FORCE_SET
        # Averiados (imperfecciones, manos.averiados): {dof: angulo}. No obedecen; ANGLE_ACT dice donde estan
        self.averiados = dict(averiados or {})
        for dof, a in self.averiados.items():
            self.angle_act[dof] = self.angle_set[dof] = a
        # Cerrado de cada junta: el maximo de su rango
        juntas = m.actuator_trnid[base_actuador:base_actuador + 12, 0]
        self.q_cerrado = m.jnt_range[juntas, 1].copy()
        # Eslabones de cada dedo (para su fuerza) y la ultima falange del indice (tactil)
        p = "L_" if lado == "izquierda" else "R_"
        nombres = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(m.nbody)]
        self.cuerpos_dof = {i: {b for b, n in enumerate(nombres) if pref and n.startswith(p + pref)}
                            for i, pref in PREFIJO_DEDO.items()}
        self.yema_indice = nombres.index(p + "index_intermediate")
        self.punto_yema = None                          # donde toca la yema (mundo), media pesada por la fuerza

    # --- registros -------------------------------------------------------------------------------------------
    def leer(self, a, n):
        if a == ANGLE_ACT and n <= 6:
            return np.round(self.angle_act[:n]).astype(int).tolist()
        if a == FORCE_ACT and n <= 6:
            return np.round(self.force_act[:n]).astype(int).tolist()
        if a == ANGLE_SET and n <= 6:
            return np.round(self.angle_set[:n]).astype(int).tolist()
        if a == FORCE_SET and n <= 6:
            return np.round(self.force_set[:n]).astype(int).tolist()
        if a == SPEED_SET and n <= 6:
            return np.round(self.speed_set[:n]).astype(int).tolist()
        if a == CURRENT and n <= 6:
            return np.round(self.force_act[:n] * 0.5).astype(int).tolist()
        if a in (ERROR, STATUS) and n <= 3:
            return [0] * n
        if a == TEMP and n <= 3:
            return [(35 << 8) | 35] * n
        if TACTIL_INI <= a < TACTIL_FIN:
            out = []
            for k in range(a, a + n):
                v = 0
                for ini, arr in self.tactil.items():
                    if ini <= k < ini + len(arr):
                        v = int(arr[k - ini])
                out.append(v)
            return out
        raise KeyError(a)

    def escribir(self, a, valores):
        v = np.array([_s16(x) for x in valores], float)
        for ini, arr in ((ANGLE_SET, self.angle_set), (FORCE_SET, self.force_set), (SPEED_SET, self.speed_set)):
            if ini <= a < ini + 6:
                k = a - ini
                for j, x in enumerate(v[:6 - k]):
                    if x >= 0:                           # -1 = no cambiar (como la mano real)
                        arr[k + j] = np.clip(x, 0, 2000 if arr is self.force_set else 1000)
                        if arr is self.angle_set:
                            self.bloqueado[k + j] = False
                return
        if a == 1004:                                    # CLEAR_ERROR
            return
        raise KeyError(a)

    # --- fisica ----------------------------------------------------------------------------------------------
    def medir(self, m, d):
        """Fuerza de contacto (gf) sobre cada dedo y sobre la ultima falange del indice."""
        import mujoco
        f6 = np.zeros(6)
        por_dof = np.zeros(6)
        yema = 0.0
        punto = np.zeros(3)
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            for dof, cuerpos in self.cuerpos_dof.items():
                if (b1 in cuerpos) != (b2 in cuerpos):  # contacto del dedo con otra cosa
                    mujoco.mj_contactForce(m, d, i, f6)
                    por_dof[dof] += abs(f6[0])
                    if self.yema_indice in (b1, b2):
                        yema += abs(f6[0])
                        punto += abs(f6[0]) * c.pos
        self.punto_yema = punto / yema if yema > 0 else None
        return por_dof / 9.81e-3, yema / 9.81e-3

    def actualizar(self, m, d, dt):
        fuerza, yema = self.medir(m, d)
        self.force_act = fuerza + self.rng.normal(0, self.cfg.get("ruido_fuerza_gf", 5.0), 6)
        # DOF hacia su consigna; al cerrar (a baja), se para si la fuerza pasa de FORCE_SET
        paso = self.speed_set / 1000.0 * self.cfg.get("unidades_por_s", 1250.0) * dt
        cerrar = self.angle_set < self.angle_act
        # Limite de fuerza como el servo de la Inspire: el dedo se para MIENTRAS empuja mas que FORCE_SET y sigue
        # cerrando si la fuerza baja (el objeto se acomoda o resbala). Antes se quedaba bloqueado hasta otra orden y
        # dejaba de apretar: los agarres del nivel 2 se soltaban al levantar (8 dic)
        self.bloqueado = cerrar & (fuerza > self.force_set)
        # y si se pasa mucho, cede un poco (regula la fuerza cerca de FORCE_SET, como el servo; sin esto el pulgar
        # llegaba a 1100 gf con FORCE_SET 300)
        ceder = cerrar & (fuerza > 1.25 * self.force_set)
        mover = ~self.bloqueado
        for dof, a in self.averiados.items():
            mover[dof] = False
            self.angle_act[dof] = a
        self.angle_act[mover] += np.clip(self.angle_set - self.angle_act, -paso, paso)[mover]
        for dof in self.averiados:
            ceder[dof] = False
        self.angle_act[ceder] = np.minimum(1000.0, self.angle_act[ceder] + 0.25 * paso[ceder])
        # Tactil del indice
        k = self.cfg.get("tactil_por_gf", 1.0)
        ruido = self.cfg.get("ruido_tactil", 3.0)
        yema_arr = np.abs(self.rng.normal(0, ruido, 96))
        yema_arr[40:56] += yema * k / 4                 # centro de la yema (16 taxeles)
        punta = np.abs(self.rng.normal(0, ruido, 9))
        punta[3:6] += yema * k / 6
        self.tactil[TACTIL_INDICE_YEMA] = np.clip(yema_arr, 0, 4095)
        self.tactil[TACTIL_INDICE_PUNTA] = np.clip(punta, 0, 4095)
        return yema

    def q_objetivo(self):
        """Consigna de las 12 juntas de los dedos de esta mano."""
        q = np.zeros(12)
        for dof, js in JUNTAS_DOF.items():
            for j in js:
                q[j] = (1.0 - self.angle_act[dof] / 1000.0) * self.q_cerrado[j]
        return q


class Manos:
    """Las dos manos del gemelo, con su servidor Modbus cada una."""

    def __init__(self, m, n_cuerpo, cfg, puertos, averiados=None):
        self.m = m
        self.n = n_cuerpo
        self.cfg = cfg
        av = averiados or {}
        self.mano = {"izquierda": ManoSim("izquierda", m, n_cuerpo, cfg, averiados=av.get("izquierda")),
                     "derecha": ManoSim("derecha", m, n_cuerpo + 12, cfg, averiados=av.get("derecha"))}
        self.srv = {}
        for lado, puerto in puertos.items():
            try:
                self.srv[lado] = ServidorModbus(puerto, self.mano[lado].leer, self.mano[lado].escribir)
            except OSError as e:
                print(f"[gemelo] AVISO: sin la mano {lado} por Modbus (puerto {puerto}: {e})", flush=True)
        self.yema = {"izquierda": 0.0, "derecha": 0.0}

    def atender(self):
        for s in self.srv.values():
            s.atender()

    def actualizar(self, d, dt):
        for lado, mano in self.mano.items():
            self.yema[lado] = mano.actualizar(self.m, d, dt)

    def q_objetivo(self):
        return np.concatenate([self.mano["izquierda"].q_objetivo(), self.mano["derecha"].q_objetivo()])

    def cerrar(self):
        for s in self.srv.values():
            s.cerrar()
