#!/home/unitree/teleop_venv/bin/python
"""El H1-2 coge una caja con la mano izquierda y camina un cuadrado llevandola.

Secuencia (robot de pie en FSM 201):
  1. rt/arm_sdk: rampa del peso 0 -> 1 en 5 s sosteniendo los brazos donde estan.
  2. Brazo izquierdo a la pose de transporte (antebrazo delante, palma hacia el
     centro del cuerpo, pulgar arriba), despacio. Mano izquierda abierta con el
     pulgar girado enfrente de los dedos.
  3. Pausa: una persona le pone la caja (5.7 cm entre pulgar y dedos, los 12.85
     hacia el centro del cuerpo, los 25.6 en vertical) y pulsa ENTER.
  4. Cierre de los 5 dedos con parada por sensor TACTIL y reparto de fuerza.
     Se comprueba que el agarre sostiene antes de andar.
  5. Rectangulo de cuadrado.py (--largo x --ancho, 1 x 1 m por defecto; giros de 90 grados, rumbo cerrado con el
     IMU) con el brazo sujeto por rt/arm_sdk. Si la fuerza de la mano cae (la
     caja resbala) o la palma deja de tocarla, se para.
  6. Al terminar se queda quieto sujetando la caja. ENTER para soltarla: la mano
     se abre, vuelve a PUNO, y el peso de rt/arm_sdk baja a 0 en 5 s (el brazo
     vuelve al controlador de Unitree).

Modos:
  (sin nada)   robot real: rt/arm_sdk (dominio 0, eth0) + mano por Modbus + marcha
  --sim        MuJoCo (unitree_mujoco -r h1_2, dominio 1, lo): el MISMO recorrido
               del brazo, pero por rt/lowcmd con el robot colgado y las piernas
               sostenidas. Sin mano ni marcha (el simulador no las tiene).
  --sin-marcha robot real sin el cuadrado: solo brazo + mano (para probar el agarre)

Seguridad: como cuadrado.py (FSM 201/204, Move de 1 s, parada por motorstate,
inclinacion > 20 grados, lowstate parado, giro > 20 s, Ctrl-C) y ademas:
  * rt/arm_sdk con rampa de 5 s al entrar y al salir (el ejemplo oficial deja el
    peso en 0.6 al salir: aqui se baja a 0.00 de verdad).
  * Comprueba que arm_sdk tiene efecto (el brazo sigue la consigna) antes de
    seguir: en Damp se ignora EN SILENCIO.
  * Recorte de la pose a los limites (web n URDF) con 0.05 rad de margen.
  * Mano: velocidad 150, -1 en los DOF que no se mueven, aborto por fuerza, nunca SAVE.
L2+B en el mando es la parada de emergencia.
"""

import argparse
import csv
import json
import math
import os
import re
import signal
import struct
import subprocess
import sys
import threading
import time

# Hace falta a la vez el LocoClient del H1 (unitree_sdk2py.h1) y pymodbus (mano).
# En el PC2 solo ~/teleop_venv tiene las dos cosas: el .venv de wasd.py no tiene
# pymodbus y el python3 del sistema trae un SDK sin h1. Si falta algo, se relanza
# con teleop_venv (su python es un enlace al del sistema: guarda por variable).
VENV_PY = "/home/unitree/teleop_venv/bin/python"
if "--sim" not in sys.argv:
    try:
        import unitree_sdk2py.h1.loco.h1_loco_client  # noqa: F401
        import pymodbus  # noqa: F401
    except ModuleNotFoundError as e:
        if os.path.exists(VENV_PY) and not os.environ.get("CAJA_RELANZADO"):
            print(f"(a este python le falta {e.name}: relanzando con {VENV_PY})", flush=True)
            os.environ["CAJA_RELANZADO"] = "1"
            os.execv(VENV_PY, [VENV_PY] + sys.argv)
        raise

import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

# ----------------------------------------------------------------- constantes
N = 27
PESO_ARM_SDK = 27          # slot del LowCmd que lleva el peso de rt/arm_sdk
BRAZOS = list(range(12, 27))   # torso + 14 de brazos: lo que manda arm_sdk
IZQ = list(range(13, 20))

# Pose "cercana" (desde la prueba 053510): la antigua {13: -0.25, 16: 0.25},
# antebrazo horizontal, movia el centro de masas del brazo +12.4 cm y la politica
# daba pasos en la segunda mitad del movimiento, con el cuerpo cabeceando hasta
# +2.2 grados. Esta lo mueve +7.5 cm: antebrazo ~26 grados hacia abajo, caja a
# 38 cm delante del torso (antes 50) y 9 cm mas baja; >10 cm de holgura con la
# marcha real (caja_geometria.py).
# POSE "MESA" (vigente): fondo de la caja a ~93 cm del suelo con la postura real de
# pie (rodillas ~37 grados; calculado en h1_2.xml con las juntas de cuadrado_035856),
# 7 cm por encima de una mesa de 86 cm; la caja sobresale 31-38 cm por delante del
# cuerpo, asi que el robot puede pararse hasta ~25 cm antes del borde de la mesa.
# Centro de masas del brazo +10.8 cm (la antigua +12.5). La "cercana" dejaba la
# caja a 77 cm: no pasaba por encima de la mesa.
POSE_CERCANA = {13: 0.0, 14: 0.10, 15: 0.0, 16: 0.45, 17: 0.0, 18: 0.0, 19: 0.0}
POSE_LLEVAR = {13: -0.15, 14: 0.10, 15: 0.0, 16: 0.20, 17: 0.0, 18: 0.0, 19: 0.0}
# Brazo derecho en ESPEJO (por defecto; --sin-espejo lo quita): mismo pitch de
# hombro/codo/muneca, roll y yaw con el signo cambiado (indices 20-26 = 13-19 + 7).
# Idea de fenix966: el brazo izquierdo solo, al adelantarse, hace girar el cuerpo
# (prueba 045116: +2 grados y pasos); los dos a la vez anulan el par de giro.
# Comprobado en MuJoCo (caja_geometria.py --espejo): nada a menos de 10 cm de la
# caja, de pie ni reproduciendo la marcha real.
SIGNO_ESPEJO = {13: 1, 14: -1, 15: -1, 16: 1, 17: -1, 18: 1, 19: -1}
POSE_LLEVAR_DER = {j + 7: SIGNO_ESPEJO[j] * v for j, v in POSE_LLEVAR.items()}
DER = list(range(20, 27))
# Brazo derecho HACIA ATRAS (por defecto, peticion de fenix966): contrapeso del
# izquierdo. Calculado en h1_2.xml para que el centro de masas del brazo derecho
# (6.4 kg con la mano) vaya -12.5 cm en x cuando el izquierdo va +12.4 cm. Codo
# limitado a 1.32 para quedar lejos del tope (1.60). Comprobado en MuJoCo con la
# marcha real: antebrazo y mano a mas de 10 cm de cadera y piernas.
# Espejo anula el PAR DE GIRO pero suma el desplazamiento del centro de masas
# hacia delante; atras anula ese desplazamiento pero suma algo de giro.
# Contrapeso de la pose cercana (-7.5 cm); el de la antigua era {20: 0.72, 23: 1.32}.
# Contrapeso de la pose mesa (-10.7 cm); el de la cercana era {20: 0.46, 23: 1.36}.
POSE_ATRAS_DER = {20: 0.63, 21: -0.23, 22: 0.11, 23: 1.32, 24: 0.0, 25: 0.0, 26: 0.0}
POSES_DER = {"atras": POSE_ATRAS_DER, "espejo": POSE_LLEVAR_DER, "quieto": {}}
# Con la caja ya cogida, el brazo derecho se echa MAS atras (peticion de fenix966):
# el peso de la caja delante se suma al del brazo izquierdo. Hombro 0.63 -> 0.85
# mueve el centro de masas del brazo derecho otros -4.0 cm, lo que compensa una
# caja de ~0.6 kg a 45 cm (0.95 ~0.8 kg, 1.05 ~1.0 kg). Con la marcha real, la mano
# derecha queda a >10 cm de cadera y piernas en todos los casos hasta 1.05.
HOMBRO_DER_CON_CAJA = 0.85
T_DER_CON_CAJA = 10.0

LIMITES = {12: (-2.35, 1.57), 13: (-3.14, 1.57), 14: (-0.38, 3.40), 15: (-2.66, 2.66),
           16: (-0.95, 1.60), 17: (-2.967, 2.75), 18: (-0.4625, 0.349), 19: (-1.012, 1.012),
           20: (-3.14, 1.57), 21: (-3.40, 0.38), 22: (-2.66, 2.66), 23: (-0.95, 1.60),
           24: (-2.75, 2.967), 25: (-0.4625, 0.349), 26: (-1.012, 1.012)}
MARGEN = 0.05

# Ganancias del brazo por arm_sdk (el ejemplo oficial usa kp 60/kd 1.5 en brazos
# y 200/5 en el torso) y de las piernas solo para el simulador.
# Segunda prueba real (043621): con kp 60 el brazo se quedo ~8 grados corto en
# hombro y codo, mucho mas de lo que explica la gravedad (~2 grados): algo lo
# devuelve hacia su postura natural. Se sube a 100 (configurable) para medirlo.
KP_BRAZO = float(os.environ.get("KP_BRAZO", "100"))
KP = {j: (200.0 if j == 12 else KP_BRAZO) for j in BRAZOS}
KD = {j: (5.0 if j == 12 else 2.0) for j in BRAZOS}
KP_PIERNA = [100, 100, 100, 200, 80, 80] * 2
KD_PIERNA = [3, 3, 3, 5, 2, 2] * 2

HZ_BRAZO = 50.0
# Primera prueba real (prueba_armsdk_20260924_042907): con 5 s de rampa y 5 s de
# movimiento, la politica de marcha (modo ai, FSM 201) DIO PASOS Y GIRO +35 grados
# durante la rampa de entrada (con el peso entre 0.16 y 0.46, sin mover el brazo)
# y -28 grados al llevar el brazo a la pose. Al volver hacia su postura natural
# no reacciono. Por eso: rampa de entrada que sigue la postura medida, tiempos
# mas largos y correccion del rumbo con el IMU al terminar cada movimiento.
T_RAMPA_PESO = 12.0        # entrada (la salida no provoco reaccion: T_RAMPA_SALIDA)
T_RAMPA_SALIDA = 5.0
T_BRAZO = 30.0             # s para ir a la pose de transporte (perfil de minima sacudida); 20 s en 044423-053510
TOPE_SEGUIR = 0.035        # rad (2 grados): cuanto puede seguir la rampa de entrada a la postura medida
# Cuarta prueba real (044423): con 20 s y minima sacudida el brazo va a la pose,
# la sostiene y vuelve SIN UN SOLO PASO (giro -0.08 grados), error 5.6 grados con kp 100.
# Segunda prueba real (043621), con 12 s:
#  * la rampa que copiaba la postura medida dejo caer el brazo (codo 0.70 -> 1.01):
#    se vuelve a la postura FIJA del principio (con 12 s ya no dio pasos);
#  * pasos entre 3.3 y 6.8 s del movimiento (4 grados de giro) y, tras corregir el
#    rumbo con Move, 5 s mas pisando (+6.7 grados): la correccion empeora, se quita
#    de las fases de brazo (el cuadrado toma el rumbo que haya al empezar a andar).
MAX_ERR_BRAZO = 0.20       # rad: si el brazo no sigue, arm_sdk no tiene efecto

# Mano izquierda (Modbus TCP en br0; .211 = izquierda en este robot)
IP_MANO_IZQ = "192.168.124.211"
ANGLE_SET, SPEED_SET, ANGLE_ACT, FORCE_ACT = 1486, 1522, 1546, 1582
FORCE_SET = 1498           # umbral de fuerza del firmware por DOF (gf); de fabrica 2000 = sin limite
# Agarre por FUERZA en el firmware: con FORCE_SET fijado, al mandar cerrar cada
# dedo para solo al llegar a su fuerza y la mantiene. Antes (parada tactil +
# reparto por angulo) los dedos quedaban desiguales: 050933 [295, 473, 178, 265,
# 408] gf, 045116 [164, 205, 360, 127, 483] gf.
# Vuelta 064045: 1745 gf al agarrar, pero al andar cayo a ~800 (menique y anular a
# ~0): el ajuste fino dejaba la consigna de cada dedo en SU ANGULO ACTUAL, y asi el
# dedo mantiene la posicion, no la fuerza; al asentarse la caja pierde el contacto.
# Ahora, tras agarrar, la consigna queda en "cerrado del todo" con FORCE_SET: el
# firmware mantiene cada dedo apretando con su fuerza de forma continua.
F_OBJ = {0: 500, 1: 500, 2: 500, 3: 500, 4: 600}
CIERRE_OBJ = {0: 0, 1: 0, 2: 0, 3: 0, 4: 300}   # hasta donde se manda cerrar si no toca
NOMBRE_DEDO = ["menique", "anular", "medio", "indice", "pulgar"]
# El firmware se pasa del FORCE_SET (052043: anular a 948-1049 gf con 400), asi que
# el corte duro del agarre es mas alto que el de 800 del puno. (El ajuste fino por
# angulo hasta la banda se quito: fijaba la posicion y los dedos soltaban la caja.)
FMAX_AGARRE = 1200
BANDA_AGARRE = (0.6, 1.3)
INTENTOS_AGARRE = 3
T_ESPERA_CAJA = 90.0       # s esperando a que la caja toque la mano
# Mesa: al llegar se para, se coloca con a/r, baja la caja hasta tocar y la suelta.
BAJAR_MAX = 0.40           # rad de codo como maximo al bajar (~12 cm)
VEL_BAJAR = 0.06           # rad/s de codo
ERR_CONTACTO = 0.05        # rad: el codo se queda atras de la consigna -> la caja apoya
PASO_AJUSTE_MESA = 0.5     # s de Move a 0.1 m/s por pulsacion (~5 cm)
ZONAS = {0: [(3000, 9), (3018, 96), (3210, 80)], 1: [(3370, 9), (3388, 96), (3580, 80)],
         2: [(3740, 9), (3758, 96), (3950, 80)], 3: [(4110, 9), (4128, 96), (4320, 80)],
         4: [(4480, 9), (4498, 96), (4690, 9), (4708, 96)]}
PALMA = (4900, 112)
UMBRAL_TACTIL, F_BAJA, F_ALTA, FMAX_MANO = 60, 250, 500, 800
F_TOTAL_MIN = 600          # gf sumando los 5 DOF: por debajo, la caja no esta bien cogida

# Marcha (como cuadrado.py)
LEE_FSM = "/home/unitree/robotics40/lectores_h1_2/build/lee_fsm"
HZ_ORDENES = 20.0
KP_RECTA, VYAW_RECTA_MAX = 1.5, 0.25
KP_GIRO, VYAW_GIRO_MIN, TOL_GIRO, ESTABLE, T_GIRO_MAX = 1.2, 0.15, 3.0, 0.6, 20.0
INCLINACION_MAX = 20.0


def envolver(a):
    return (a + 180.0) % 360.0 - 180.0


def yaw_de(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def recortar(j, q):
    lo, hi = LIMITES[j]
    return min(max(q, lo + MARGEN), hi - MARGEN)


class Parada(Exception):
    pass

def pedir_medidas(a):
    """Si no se dieron --largo/--ancho (ni --lado), los pregunta al arrancar."""
    if a.lado is not None:
        a.largo = a.ancho = a.lado
        return
    for nombre in ("largo", "ancho"):
        if getattr(a, nombre) is not None:
            continue
        valor = 1.0
        if sys.stdin.isatty():
            texto = input(f"  {nombre.capitalize()} del desplazamiento en metros (lados {'1 y 3' if nombre == 'largo' else '2 y 4'}) [1.0]: ").strip()
            if texto:
                try:
                    valor = float(texto.replace(",", "."))
                except ValueError:
                    sys.exit(f"'{texto}' no es un numero")
        setattr(a, nombre, valor)


# ------------------------------------------------------------------- estado
class Estado:
    def __init__(self):
        self.msg, self.t, self.n = None, 0.0, 0
        self.cerrojo = threading.Lock()

    def al_recibir(self, m):
        with self.cerrojo:
            self.msg, self.t = m, time.time()
            self.n += 1

    def ultimo(self):
        with self.cerrojo:
            return self.msg, self.t

    def q(self):
        m, _ = self.ultimo()
        return [m.motor_state[i].q for i in range(N)]


# -------------------------------------------------------------------- brazo
class Brazo:
    """Publica la consigna de torso + brazos a HZ_BRAZO en un hilo.

    Real: rt/arm_sdk con el peso en el slot 27. Sim: rt/lowcmd de cuerpo entero
    (piernas sostenidas en su postura inicial), porque unitree_mujoco no
    implementa arm_sdk."""

    def __init__(self, estado, sim):
        self.estado, self.sim = estado, sim
        self.pub = ChannelPublisher("rt/lowcmd" if sim else "rt/arm_sdk", LowCmd_)
        self.pub.Init()
        self.crc = CRC()
        q0 = estado.q()
        self.q_pierna = q0[:12]
        self.obj = {j: q0[j] for j in BRAZOS}      # consigna actual
        self.peso = 0.0
        self.cerrojo = threading.Lock()
        self.vivo = True
        self.mode_machine = estado.ultimo()[0].mode_machine
        self.hilo = threading.Thread(target=self._bucle, daemon=True)
        self.hilo.start()

    def _bucle(self):
        periodo = 1.0 / HZ_BRAZO
        while self.vivo:
            t = time.time()
            with self.cerrojo:
                obj, peso = dict(self.obj), self.peso
            cmd = unitree_hg_msg_dds__LowCmd_()
            cmd.mode_pr = 0
            cmd.mode_machine = self.mode_machine
            for j, q in obj.items():
                c = cmd.motor_cmd[j]
                c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, q, 0.0, 0.0, KP[j], KD[j]
            if self.sim:
                for i in range(12):
                    c = cmd.motor_cmd[i]
                    c.mode, c.q, c.dq, c.tau, c.kp, c.kd = 1, self.q_pierna[i], 0.0, 0.0, KP_PIERNA[i], KD_PIERNA[i]
            else:
                cmd.motor_cmd[PESO_ARM_SDK].q = peso
            cmd.crc = self.crc.Crc(cmd)
            self.pub.Write(cmd)
            time.sleep(max(0.0, periodo - (time.time() - t)))

    def rampa_peso(self, hasta, segundos=None, comprobar=None, tope_seguir=TOPE_SEGUIR):
        """Rampa del peso de arm_sdk. Al SUBIR, la consigna sigue la postura medida
        pero sin separarse mas de `tope_seguir` rad de la inicial. Probado en el
        robot: con la postura fija (12 s) la politica dio pasos y giro 2.6 grados;
        copiandola sin tope no dio pasos pero dejo caer el codo 18 grados."""
        if self.sim:
            return
        subir = hasta > self.peso and tope_seguir > 0
        q_ini = dict(self.obj)
        if segundos is None:
            segundos = T_RAMPA_PESO if hasta > self.peso else T_RAMPA_SALIDA
        desde = self.peso
        pasos = max(1, int(segundos * HZ_BRAZO))
        for k in range(1, pasos + 1):
            with self.cerrojo:
                if subir:
                    q = self.estado.q()
                    for j in BRAZOS:
                        self.obj[j] = q_ini[j] + max(-tope_seguir, min(tope_seguir, q[j] - q_ini[j]))
                self.peso = desde + (hasta - desde) * k / pasos
            if comprobar:
                comprobar()
            time.sleep(1.0 / HZ_BRAZO)

    def ir_a(self, pose, segundos, comprobar=None):
        """Interpolacion coseno desde la consigna actual hasta `pose` {junta: q}."""
        with self.cerrojo:
            ini = dict(self.obj)
        fin = dict(ini)
        for j, q in pose.items():
            fin[j] = recortar(j, q)
        pasos = max(1, int(segundos * HZ_BRAZO))
        for k in range(1, pasos + 1):
            x = k / pasos
            s = x ** 3 * (10 - 15 * x + 6 * x * x)   # minima sacudida: v = a = 0 en los extremos
            with self.cerrojo:
                for j in BRAZOS:
                    self.obj[j] = ini[j] + (fin[j] - ini[j]) * s
            if comprobar:
                comprobar()
            time.sleep(1.0 / HZ_BRAZO)

    def error_izq(self):
        q = self.estado.q()
        with self.cerrojo:
            return max(abs(q[j] - self.obj[j]) for j in IZQ)

    def error_der(self):
        q = self.estado.q()
        with self.cerrojo:
            return max(abs(q[j] - self.obj[j]) for j in DER)

    def parar(self):
        self.vivo = False
        self.hilo.join(timeout=1.0)


# --------------------------------------------------------------------- mano
class Mano:
    def __init__(self, ip):
        from pymodbus.client import ModbusTcpClient
        self.c = ModbusTcpClient(ip, port=6000, timeout=3)
        if not self.c.connect():
            raise Parada(f"no conecta con la mano {ip}")
        self.cerrojo = threading.Lock()
        self.escribir(SPEED_SET, [150] * 6)
        self.force_set_original = self.regs(FORCE_SET, 6).astype(int).tolist()

    def regs(self, a, n, signo=True):
        with self.cerrojo:
            r = self.c.read_holding_registers(a, n, 1)
        f = "h" if signo else "H"
        return np.array(struct.unpack(f">{n}{f}", struct.pack(f">{n}H", *r.registers)), dtype=float)

    def escribir(self, a, v):
        with self.cerrojo:
            self.c.write_registers(a, [int(x) & 0xFFFF for x in v], 1)

    def mover(self, cmd):
        v = [-1] * 6
        for k, x in cmd.items():
            v[k] = int(x)
        self.escribir(ANGLE_SET, v)

    def angulos(self):
        return self.regs(ANGLE_ACT, 6)

    def fuerzas(self):
        return self.regs(FORCE_ACT, 6)

    def tactil(self, d):
        return np.concatenate([self.regs(a, n, False) for a, n in ZONAS[d]])

    def palma(self):
        return self.regs(*PALMA, signo=False)

    def rampa(self, dofs, objetivo, pasos=12, dt=0.12):
        a0 = self.angulos()
        for i in range(1, pasos + 1):
            self.mover({d: a0[d] + (objetivo - a0[d]) * i / pasos for d in dofs})
            time.sleep(dt)

    def preforma(self):
        self.rampa([0, 1, 2, 3, 4], 1000)
        self.rampa([5], 0)          # pulgar girado enfrente de los dedos

    def esperar_caja(self, log, vigilar=None):
        """Espera a que la caja toque la mano: la palma o al menos 2 dedos con el
        tactil por encima del reposo durante 0.5 s. ENTER tambien vale."""
        import select
        dofs = [0, 1, 2, 3, 4]
        base = {d: np.array([self.tactil(d) for _ in range(3)]).mean(0) for d in dofs}
        palma0 = np.array([self.palma() for _ in range(3)]).mean(0)
        log("  esperando la caja: ACERCALA SIN EMPUJAR hasta que toque la palma o los dedos (o pulsa ENTER)")
        t0 = time.time(); desde = None
        while time.time() - t0 < T_ESPERA_CAJA:
            if vigilar:
                vigilar()
            dedos = [d for d in dofs if (self.tactil(d) - base[d]).max() > UMBRAL_TACTIL]
            palma = float((self.palma() - palma0).max()) > UMBRAL_TACTIL
            if palma or len(dedos) >= 2:
                desde = desde or time.time()
                if time.time() - desde > 0.5:
                    log(f"  caja detectada: palma {'si' if palma else 'no'}, dedos {[NOMBRE_DEDO[d] for d in dedos]}")
                    return True
            else:
                desde = None
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                log("  ENTER: cierro")
                return True
            time.sleep(0.1)
        raise Parada(f"la caja no llego a la mano en {T_ESPERA_CAJA:.0f} s")

    def _cerrar_por_fuerza(self, log):
        dofs = [0, 1, 2, 3, 4]
        fs = list(self.force_set_original)
        for d in dofs:
            fs[d] = F_OBJ[d]
        self.escribir(FORCE_SET, fs)
        a0 = self.angulos()
        for k in range(1, 21):   # rampa de ~2.6 s; el firmware corta cada dedo por fuerza
            self.mover({d: a0[d] + (CIERRE_OBJ[d] - a0[d]) * k / 20 for d in dofs})
            time.sleep(0.13)
            f = self.fuerzas()
            for d in dofs:
                if f[d] > FMAX_AGARRE:
                    self.mover({d: min(1000, self.angulos()[d] + 60)})
                    log(f"  mano {NOMBRE_DEDO[d]}: {f[d]:.0f} gf > {FMAX_AGARRE}, afloja")
        t0 = time.time(); prev = self.fuerzas()
        while time.time() - t0 < 3.0:     # que se asienten
            time.sleep(0.3)
            f = self.fuerzas()
            if max(abs(f[d] - prev[d]) for d in dofs) < 25:
                break
            prev = f

    def agarrar(self, log, vigilar=None):
        """Agarre por fuerza con reintentos: espera a que la caja toque la mano,
        cierra con FORCE_SET, y si algun dedo cierra EN VACIO (llega al final sin
        fuerza ni tactil) abre, pide recolocar la caja y lo repite. Luego deja la
        sujecion por fuerza continua (sujetar). Devuelve las fuerzas."""
        dofs = [0, 1, 2, 3, 4]
        for intento in range(1, INTENTOS_AGARRE + 1):
            base = {d: np.array([self.tactil(d) for _ in range(3)]).mean(0) for d in dofs}
            self.esperar_caja(log, vigilar)
            log(f"  intento {intento}: FORCE_SET {[F_OBJ[d] for d in dofs]} gf, cerrando los 5 dedos")
            self._cerrar_por_fuerza(log)
            f = self.fuerzas(); a = self.angulos()
            vacios = [d for d in dofs if a[d] <= CIERRE_OBJ[d] + 40 and f[d] < BANDA_AGARRE[0] * F_OBJ[d]
                      and (self.tactil(d) - base[d]).max() <= UMBRAL_TACTIL]
            if not vacios:
                break
            log(f"  cerraron en vacio: {[NOMBRE_DEDO[d] for d in vacios]} -> la caja no estaba bien metida")
            if intento == INTENTOS_AGARRE:
                break
            log("  abro la mano: RECOLOCA la caja mas honda, entre el pulgar y los dedos")
            self.rampa([0, 1, 2, 3, 4], 1000)
            time.sleep(1.0)
        self.sujetar()
        time.sleep(1.0)
        f = self.fuerzas(); a = self.angulos()
        flojos = []
        for d in dofs:
            ok = f[d] >= BANDA_AGARRE[0] * F_OBJ[d]
            log(f"  {NOMBRE_DEDO[d]:7s}: {f[d]:4.0f} gf (objetivo {F_OBJ[d]}) angulo {a[d]:4.0f} -> "
                f"{'APRIETA' if ok else 'NO APRIETA'}")
            if not ok:
                flojos.append(NOMBRE_DEDO[d])
        self.flojos = flojos
        return f

    def sujetar(self):
        """Consigna de los 5 DOF en cerrado del todo con FORCE_SET puesto: el firmware
        aprieta cada dedo hasta su fuerza y la mantiene aunque la caja se mueva."""
        fs = list(self.force_set_original)
        for d in F_OBJ:
            fs[d] = F_OBJ[d]
        self.escribir(FORCE_SET, fs)
        self.mover(dict(CIERRE_OBJ))

    def abrir_dedos(self):
        """Suelta la caja sin girar el pulgar: flexion del pulgar y dedos a abierto."""
        self.rampa([0, 1, 2, 3, 4], 1000)
        self.restaurar_fuerza()

    def restaurar_fuerza(self):
        self.escribir(FORCE_SET, self.force_set_original)

    def puno(self):
        """Deja la mano en puno, como al empezar: primero abre la flexion del pulgar
        y devuelve su rotacion a su sitio (si no, choca con los dedos), luego cierra
        los 4 dedos y por ultimo flexiona el pulgar a 500. Aborta un dedo si su
        fuerza pasa de FMAX_MANO (algo dentro de la mano)."""
        self.rampa([4], 1000)
        self.rampa([5], 986)
        time.sleep(0.8)
        a0 = self.angulos()
        for k in range(1, 16):
            self.mover({d: a0[d] * (1 - k / 15) for d in (0, 1, 2, 3)})
            time.sleep(0.12)
            f = self.fuerzas()
            malos = [d for d in (0, 1, 2, 3) if f[d] > FMAX_MANO]
            if malos:
                self.mover({d: 1000 for d in malos})
                raise Parada(f"al cerrar en puno, dedos {malos} con fuerza {[int(f[d]) for d in malos]} gf: "
                             "hay algo en la mano")
        time.sleep(0.8)
        self.rampa([4], 500)

    def soltar(self):
        self.rampa([4], 1000)
        self.rampa([0, 1, 2, 3], 1000)
        self.restaurar_fuerza()

    def cerrar(self):
        with self.cerrojo:
            self.c.close()


# -------------------------------------------------------------------- marcha
def corregir_rumbo(cliente, estado, yaw_obj, log, tol=2.0, t_max=20.0, comprobar=None):
    """Devuelve el robot a yaw_obj girando sobre el sitio (Move solo con vyaw),
    cerrando el lazo con el IMU. No hace nada si ya esta dentro de `tol` grados."""
    err = envolver(yaw_obj - yaw_de(estado.ultimo()[0].imu_state.quaternion))
    if abs(err) <= tol:
        return err
    log(f"  el cuerpo giro {-err:+.1f} grados: corrigiendo el rumbo con el IMU")
    t0 = time.time(); dentro = None
    while time.time() - t0 < t_max:
        if comprobar:
            comprobar()
        err = envolver(yaw_obj - yaw_de(estado.ultimo()[0].imu_state.quaternion))
        if abs(err) < tol * 0.75:
            dentro = dentro or time.time()
            if time.time() - dentro > ESTABLE:
                break
            cliente.Move(0.0, 0.0, 0.0)
        else:
            dentro = None
            cliente.Move(0.0, 0.0, math.copysign(max(0.12, min(0.3, KP_GIRO * abs(math.radians(err)))), err))
        time.sleep(1.0 / HZ_ORDENES)
    cliente.StopMove()
    time.sleep(0.8)
    err = envolver(yaw_obj - yaw_de(estado.ultimo()[0].imu_state.quaternion))
    log(f"  rumbo corregido: error final {err:+.1f} grados")
    return err


def leer_fsm(iface):
    try:
        out = subprocess.run([LEE_FSM, iface], capture_output=True, text=True, timeout=15).stdout
    except Exception as e:
        return None, str(e)
    m = re.search(r"GetFsmId\s*->\s*ret=(-?\d+)\s+valor=(-?\d+)", out)
    return ((int(m.group(2)) if m and int(m.group(1)) == 0 else None), out.strip())


# --------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Coger la caja con la mano izquierda y caminar un cuadrado")
    ap.add_argument("--sim", action="store_true", help="probar el brazo en MuJoCo (unitree_mujoco -r h1_2)")
    ap.add_argument("--sin-marcha", action="store_true", help="solo brazo y mano, sin el cuadrado")
    ap.add_argument("--sin-caja", action="store_true",
                    help="con --sin-marcha: la mano abre y cierra a la forma del agarre SIN caja ni pausas")
    ap.add_argument("--iface", default=None, help="eth0 en el robot, lo en --sim")
    ap.add_argument("--lado", type=float, default=None, help="cuadrado: atajo de --largo X --ancho X")
    ap.add_argument("--largo", type=float, default=None, help="metros de los lados 1 y 3 (si falta, se pregunta)")
    ap.add_argument("--ancho", type=float, default=None, help="metros de los lados 2 y 4 (si falta, se pregunta)")
    ap.add_argument("--lados", type=int, default=4)
    ap.add_argument("--vx", type=float, default=0.25, help="algo mas lento que cuadrado.py: lleva carga")
    ap.add_argument("--factor", type=float, default=1.0)
    ap.add_argument("--vyaw", type=float, default=0.4)
    ap.add_argument("--sentido", choices=["izquierda", "derecha"], default="derecha")
    ap.add_argument("--t-sim", type=float, default=15.0, help="--sim: segundos sosteniendo la pose")
    ap.add_argument("--brazo-derecho", choices=list(POSES_DER), default="atras",
                    help="atras: contrapeso del centro de masas (por defecto); espejo: adelante como "
                         "el izquierdo, anula el giro; quieto: no se mueve")
    ap.add_argument("--hombro-der-caja", type=float, default=HOMBRO_DER_CON_CAJA,
                    help="con la caja cogida y --brazo-derecho atras: pitch del hombro derecho "
                         "(0.85 compensa ~0.6 kg; 1.05 ~1 kg; maximo 1.05)")
    ap.add_argument("--mesa-lado", type=int, default=1,
                    help="al final de que lado esta la mesa donde dejar la caja (0 = no hay mesa, "
                         "la lleva todo el recorrido)")
    ap.add_argument("--corregir-rumbo", action="store_true",
                    help="devolver el cuerpo a su rumbo inicial tras mover el brazo (probado: "
                         "los Move de giro dejan a la politica pisando y gira mas)")
    ap.add_argument("--datos", default=os.path.expanduser("~/robotics40/datos_caja"))
    a = ap.parse_args()

    if a.sin_caja and not a.sin_marcha:
        sys.exit("--sin-caja solo tiene sentido con --sin-marcha")
    if a.sim or a.sin_marcha:
        a.largo = a.largo or 1.0; a.ancho = a.ancho or 1.0   # no se anda: no hace falta preguntar
    else:
        pedir_medidas(a)
    for nombre in ("largo", "ancho"):
        if not 0.2 <= getattr(a, nombre) <= 5.0:
            sys.exit(f"--{nombre} tiene que estar entre 0.2 y 5 m")
    iface = a.iface or ("lo" if a.sim else "eth0")
    os.makedirs(a.datos, exist_ok=True)
    base = os.path.join(a.datos, f"caja_{time.strftime('%Y%m%d_%H%M%S')}{'_sim' if a.sim else ''}")
    resumen = {"args": vars(a), "eventos": [], "lados": [], "motivo_parada": None}

    def log(txt):
        print(txt, flush=True)
        resumen["eventos"].append([round(time.time(), 2), txt])

    ChannelFactoryInitialize(1 if a.sim else 0, iface)
    est = Estado()
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(est.al_recibir, 10)
    t0 = time.time()
    while est.ultimo()[0] is None and time.time() - t0 < 5:
        time.sleep(0.05)
    msg, _ = est.ultimo()
    if msg is None:
        sys.exit("No llega rt/lowstate.")
    fallos = [i for i in range(N) if msg.motor_state[i].motorstate != 0]
    log(f"lowstate OK · mode_machine={msg.mode_machine} · fallos {fallos or 'ninguno'}")
    if fallos:
        sys.exit("Motores en fallo.")

    # CSV a ~100 Hz con todo: fase, consigna del brazo, IMU, juntas, mano
    fcsv = open(base + ".csv", "w", newline="")
    w = csv.writer(fcsv)
    w.writerow(["t", "fase", "vx", "vyaw", "peso", "yaw", "roll", "pitch", "gx", "gy", "gz", "ax", "ay", "az"]
               + [f"q{i}" for i in range(N)] + [f"obj{j}" for j in IZQ + DER] + [f"tau{i}" for i in range(N)]
               + [f"mano_ang{k}" for k in range(6)] + [f"mano_f{k}" for k in range(6)])
    reg = {"fase": "inicio", "vx": 0.0, "vyaw": 0.0, "mano_ang": [0] * 6, "mano_f": [0] * 6}
    brazo = None

    def registrar():
        m, _ = est.ultimo()
        imu = m.imu_state
        obj = [brazo.obj[j] for j in IZQ + DER] if brazo else [0] * 14
        w.writerow([f"{time.time():.3f}", reg["fase"], reg["vx"], reg["vyaw"],
                    f"{brazo.peso:.3f}" if brazo else 0, f"{yaw_de(imu.quaternion):.2f}",
                    *[f"{math.degrees(v):.2f}" for v in imu.rpy[:2]], *[f"{v:.4f}" for v in imu.gyroscope],
                    *[f"{v:.3f}" for v in imu.accelerometer], *[f"{m.motor_state[i].q:.4f}" for i in range(N)],
                    *[f"{v:.4f}" for v in obj], *[f"{m.motor_state[i].tau_est:.2f}" for i in range(N)],
                    *reg["mano_ang"], *reg["mano_f"]])

    hilo_log = {"vivo": True}

    def bucle_log():
        while hilo_log["vivo"]:
            registrar(); time.sleep(0.01)
    threading.Thread(target=bucle_log, daemon=True).start()

    cliente = mano = None
    if not a.sim:
        fsm, txt = leer_fsm(iface)
        log(f"FSM = {fsm}")
        if fsm not in (201, 204):
            sys.exit("La FSM tiene que ser 201 (L2+UP en el mando).")
        from unitree_sdk2py.h1.loco.h1_loco_client import LocoClient
        cliente = LocoClient(); cliente.SetTimeout(10.0); cliente.Init()
        mano = Mano(IP_MANO_IZQ)
        print("\n  Robot en el SUELO y en FSM 201; 1.5 x 1.5 m libres; L2+B a mano.")
        print("  Va a mover el BRAZO IZQUIERDO a la pose de transporte y abrir la mano.")
        print("  Se mueve la MANO IZQUIERDA (abrir y cerrar, sin caja)." if a.sin_caja else "")
        if input("  Escribe CAJA para empezar: ").strip() != "CAJA":
            print("Cancelado."); return
    else:
        print("\n  SIMULACION: rt/lowcmd en el dominio 1; piernas sostenidas; sin mano ni marcha.")

    parar = {"si": False}
    signal.signal(signal.SIGINT, lambda *_: parar.__setitem__("si", True))

    def vigilar():
        if parar["si"]:
            raise Parada("Ctrl-C")
        m, t = est.ultimo()
        if time.time() - t > 0.5:
            raise Parada("rt/lowstate parado")
        f = [i for i in range(N) if m.motor_state[i].motorstate != 0]
        if f:
            raise Parada(f"motor en fallo {f}")
        r, p = (math.degrees(v) for v in m.imu_state.rpy[:2])
        if not a.sim and (abs(r) > INCLINACION_MAX or abs(p) > INCLINACION_MAX):
            raise Parada(f"inclinacion roll {r:+.1f} pitch {p:+.1f}")

    t_ini = time.time()
    cogida = False
    try:
        yaw_quieto = yaw_de(est.ultimo()[0].imu_state.quaternion)
        q_brazo_ini = est.q()
        brazo = Brazo(est, a.sim)
        reg["fase"] = "rampa_peso"
        log(f"arm_sdk: peso 0 -> 1 en {T_RAMPA_PESO:.0f} s (sigue la postura, tope {math.degrees(TOPE_SEGUIR):.0f} grados)" if not a.sim
            else "sosteniendo la postura")
        brazo.rampa_peso(1.0, comprobar=vigilar)
        vigilar()

        reg["fase"] = "brazo_a_pose"
        log(f"brazo izquierdo a la pose de transporte en {T_BRAZO:.0f} s")
        pose = dict(POSE_LLEVAR)
        pose.update(POSES_DER[a.brazo_derecho])
        log(f"brazo izquierdo a la pose + derecho '{a.brazo_derecho}': {T_BRAZO:.0f} s, kp {KP_BRAZO:.0f}")
        brazo.ir_a(pose, T_BRAZO, comprobar=vigilar)
        time.sleep(1.0)
        if cliente is not None and a.corregir_rumbo:
            reg["fase"] = "corregir_rumbo"
            resumen["giro_al_mover_brazo_deg"] = round(envolver(yaw_de(est.ultimo()[0].imu_state.quaternion) - yaw_quieto), 2)
            corregir_rumbo(cliente, est, yaw_quieto, log, comprobar=vigilar)
        err = brazo.error_izq()
        log(f"error del brazo izquierdo tras llegar: {math.degrees(err):.1f} grados"
            + ("" if a.brazo_derecho == "quieto" else f" (derecho {math.degrees(brazo.error_der()):.1f})"))
        resumen["error_brazo_deg"] = round(math.degrees(err), 2)
        if err > MAX_ERR_BRAZO:
            raise Parada(f"el brazo no sigue la consigna ({math.degrees(err):.0f} grados): "
                         "arm_sdk sin efecto (¿FSM en Damp?)" if not a.sim else "el brazo no llega a la pose")

        if a.sim:
            reg["fase"] = "sostener"
            log(f"sosteniendo la pose de transporte {a.t_sim:.0f} s (en el robot aqui iria el cuadrado)")
            t = time.time(); errs = []
            while time.time() - t < a.t_sim:
                vigilar(); errs.append(brazo.error_izq()); time.sleep(0.1)
            resumen["error_brazo_sostenido_deg"] = round(math.degrees(max(errs)), 2)
            log(f"error maximo sosteniendo: {math.degrees(max(errs)):.1f} grados")
            resumen["motivo_parada"] = "completado (sim)"
            return

        def registrar_mano():
            reg["mano_f"] = mano.fuerzas().astype(int).tolist()
            reg["mano_ang"] = mano.angulos().astype(int).tolist()

        reg["fase"] = "preforma"
        log("mano izquierda: abierta, pulgar enfrente de los dedos")
        mano.preforma()
        registrar_mano()

        if a.sin_caja:
            # Brazos + manos sin caja: cerrar a la forma del agarre medido con la caja
            # (menique 668, anular 700, medio 733, indice 758, pulgar-flex 604),
            # vigilando la fuerza, sostener, abrir. Sin pausas ni marcha.
            reg["fase"] = "cierre_sin_caja"
            log("mano: cierre a la forma del agarre (sin caja)")
            forma = {0: 668, 1: 700, 2: 733, 3: 758}
            a0 = mano.angulos()
            for k in range(1, 13):
                mano.mover({d: a0[d] + (forma[d] - a0[d]) * k / 12 for d in forma})
                time.sleep(0.12); vigilar()
                f = mano.fuerzas()
                if max(f[:5]) > FMAX_MANO:
                    raise Parada(f"fuerza de la mano {f[:5].astype(int).tolist()} sin caja: algo estorba")
            mano.rampa([4], 604)
            registrar_mano()
            log(f"mano cerrada: angulos {reg['mano_ang']} fuerzas {reg['mano_f']}")
            reg["fase"] = "sostener_mano"
            t = time.time(); errs = []
            while time.time() - t < 5.0:
                vigilar(); errs.append(brazo.error_izq()); registrar_mano(); time.sleep(0.2)
            resumen["error_brazo_con_mano_deg"] = round(math.degrees(max(errs)), 2)
            log(f"sosteniendo 5 s: error maximo del brazo {math.degrees(max(errs)):.1f} grados")
            reg["fase"] = "abrir_mano"
            mano.soltar(); registrar_mano()
            log("mano abierta")
            resumen["motivo_parada"] = "completado (brazos + manos sin caja)"
            raise StopIteration
        palma0 = mano.palma()
        print("\n  Pon la CAJA en la mano: 5.7 cm entre pulgar y dedos, 12.85 hacia el centro del"
              "\n  robot, 25.6 en vertical. La mano cierra SOLA al notarla (o pulsa ENTER).")
        reg["fase"] = "agarre"
        f = mano.agarrar(log, vigilar)
        total = float(sum(f[:5]))
        contacto_palma = float((mano.palma() - palma0).max())
        log(f"agarre: fuerzas {f[:5].astype(int).tolist()} gf, total {total:.0f}, palma +{contacto_palma:.0f}")
        resumen["agarre_fuerzas"] = f[:5].astype(int).tolist()
        if total < F_TOTAL_MIN:
            raise Parada(f"agarre flojo: {total:.0f} gf < {F_TOTAL_MIN}. No se anda.")
        resumen["dedos_flojos"] = mano.flojos
        if mano.flojos and input(f"  No aprietan: {mano.flojos}. ¿Seguir igualmente? (SI/no): ").strip().upper() != "SI":
            cogida = True
            raise Parada(f"dedos sin apretar {mano.flojos}")
        cogida = True
        if input("  ¿La sostiene sola? Suelta la caja con cuidado y escribe SI para andar: ").strip().upper() != "SI":
            raise Parada("cancelado antes de andar")
        f = mano.fuerzas()
        if float(sum(f[:5])) < F_TOTAL_MIN:
            raise Parada(f"al soltarla la fuerza cae a {float(sum(f[:5])):.0f} gf: no la sostiene")
        if a.brazo_derecho == "atras":
            reg["fase"] = "der_atras_con_caja"
            h = min(1.05, a.hombro_der_caja)
            log(f"con la caja: brazo derecho mas atras (hombro {brazo.obj[20]:.2f} -> {h:.2f}) en {T_DER_CON_CAJA:.0f} s")
            brazo.ir_a({20: h}, T_DER_CON_CAJA, comprobar=vigilar)

        if a.sin_marcha:
            reg["fase"] = "sostener"
            log("sin marcha: sosteniendo la caja 10 s")
            t = time.time()
            while time.time() - t < 10:
                vigilar(); time.sleep(0.1)
            resumen["motivo_parada"] = "completado (sin marcha)"
        else:
            # --------------------------------------------------- el cuadrado
            signo = 1.0 if a.sentido == "izquierda" else -1.0
            medidas = [a.largo if k % 2 == 0 else a.ancho for k in range(a.lados)]
            log(f"rectangulo {a.largo} x {a.ancho} m: lados {medidas} m")
            yaw_ini = yaw_de(est.ultimo()[0].imu_state.quaternion)
            f_ref = float(sum(mano.fuerzas()[:5]))
            n_mano = [0]
            t_flojo = [None]
            estado_caja = {"en_mano": True}

            def paso(vx, vyaw, fase):
                vigilar()
                n_mano[0] += 1
                if n_mano[0] % 4 == 0 and estado_caja["en_mano"]:    # mano a 5 Hz, solo con la caja
                    fm = mano.fuerzas(); am = mano.angulos()
                    reg["mano_f"] = fm.astype(int).tolist(); reg["mano_ang"] = am.astype(int).tolist()
                    if n_mano[0] % 20 == 0:
                        mano.sujetar()          # reafirmar la consigna de fuerza cada ~1 s
                    if float(sum(fm[:5])) < 0.4 * f_ref:
                        t_flojo[0] = t_flojo[0] or time.time()
                        if time.time() - t_flojo[0] > 0.6:
                            raise Parada(f"la caja resbala: fuerza de la mano {float(sum(fm[:5])):.0f} gf "
                                         f"(al empezar {f_ref:.0f})")
                    else:
                        t_flojo[0] = None
                reg.update(fase=fase, vx=vx, vyaw=vyaw)
                cliente.Move(vx, 0.0, vyaw)
                time.sleep(1.0 / HZ_ORDENES)

            def dejar_en_mesa():
                """Parado al final del lado de la mesa: colocar con a/r, bajar la caja
                hasta que apoye (el codo se queda atras de la consigna), abrir los dedos,
                retirar el brazo y devolver los brazos al controlador de Unitree."""
                nonlocal cogida
                reg["fase"] = "mesa_colocar"
                cliente.StopMove(); time.sleep(1.0)
                log("MESA: robot parado delante de la mesa")
                while True:
                    mano.sujetar()
                    fm = mano.fuerzas()
                    reg["mano_f"] = fm.astype(int).tolist(); reg["mano_ang"] = mano.angulos().astype(int).tolist()
                    log(f"  fuerza de la mano ahora: {fm[:5].astype(int).tolist()} gf")
                    op = input("  ENTER = bajar y dejar la caja | a = avanzar ~5 cm | r = retroceder ~5 cm | "
                               "n = no dejarla: ").strip().lower()
                    if op in ("a", "r"):
                        v = 0.1 if op == "a" else -0.1
                        t = time.time()
                        while time.time() - t < PASO_AJUSTE_MESA:
                            vigilar(); cliente.Move(v, 0.0, 0.0); time.sleep(1.0 / HZ_ORDENES)
                        cliente.StopMove(); time.sleep(1.2)
                        continue
                    if op == "n":
                        log("MESA: no se deja la caja; sigue llevandola")
                        return
                    break
                # bajar la caja con el codo hasta que apoye
                reg["fase"] = "mesa_bajar"
                codo0 = brazo.obj[16]; dt = 1.0 / HZ_BRAZO; contacto = False
                # por la gravedad el codo ya va algo caido respecto a la consigna: solo
                # cuenta el CAMBIO de ese retraso, que es lo que produce la mesa
                retraso0 = brazo.obj[16] - est.q()[16]
                while brazo.obj[16] - codo0 < BAJAR_MAX:
                    vigilar()
                    with brazo.cerrojo:
                        brazo.obj[16] += VEL_BAJAR * dt
                    time.sleep(dt)
                    retraso = (brazo.obj[16] - est.q()[16]) - retraso0
                    if brazo.obj[16] - codo0 > 0.05 and retraso > ERR_CONTACTO:
                        contacto = True
                        break
                bajado = brazo.obj[16] - codo0
                log(f"MESA: {'caja apoyada' if contacto else 'SIN detectar contacto'} tras bajar el codo "
                    f"{math.degrees(bajado):.1f} grados")
                resumen["mesa"] = {"contacto": contacto, "codo_bajado_deg": round(math.degrees(bajado), 1)}
                if not contacto and input("  No note la mesa. ¿Soltar igualmente? (SI/no): ").strip().upper() != "SI":
                    brazo.ir_a({16: codo0}, 3.0, comprobar=vigilar)
                    log("MESA: no se suelta; sigue llevandola")
                    return
                # consigna al punto real (sin seguir empujando la mesa), abrir y retirar
                with brazo.cerrojo:
                    brazo.obj[16] = est.q()[16]
                time.sleep(0.5)
                reg["fase"] = "mesa_soltar"
                mano.abrir_dedos()
                log("MESA: caja soltada")
                estado_caja["en_mano"] = False
                cogida = False
                resumen["caja_en_mesa"] = True
                time.sleep(1.0)
                reg["fase"] = "mesa_retirar"
                brazo.ir_a({16: brazo.obj[16] - 0.25}, 3.0, comprobar=vigilar)    # levantar la mano
                log(f"MESA: brazos de vuelta a su postura inicial ({T_BRAZO:.0f} s)")
                brazo.ir_a({j: q_brazo_ini[j] for j in IZQ + DER}, T_BRAZO, comprobar=vigilar)
                mano.puno()
                log("MESA: mano en puno; brazos devueltos al controlador de Unitree")
                brazo.rampa_peso(0.0)
                time.sleep(0.5)

            for lado in range(1, a.lados + 1):
                info = {"lado": lado, "metros": medidas[lado - 1]}
                t_recta = medidas[lado - 1] / (a.vx * a.factor)
                rumbo = envolver(yaw_ini + signo * 90.0 * (lado - 1))
                t = time.time(); errs = []
                while time.time() - t < t_recta:
                    err = envolver(rumbo - yaw_de(est.ultimo()[0].imu_state.quaternion)); errs.append(err)
                    paso(a.vx, max(-VYAW_RECTA_MAX, min(VYAW_RECTA_MAX, KP_RECTA * math.radians(err))), "recta")
                info["recta_error_medio_deg"] = round(sum(errs) / len(errs), 2)
                info["recta_error_max_deg"] = round(max(abs(e) for e in errs), 2)
                resumen["lados"].append(info)
                for _ in range(int(0.8 * HZ_ORDENES)):
                    paso(0.0, 0.0, "pausa")
                if lado == a.mesa_lado and estado_caja["en_mano"]:
                    dejar_en_mesa()
                if lado == a.lados:
                    break
                objetivo = envolver(rumbo + signo * 90.0)
                y0 = yaw_de(est.ultimo()[0].imu_state.quaternion); t = time.time(); dentro = None
                while True:
                    err = envolver(objetivo - yaw_de(est.ultimo()[0].imu_state.quaternion))
                    if abs(err) < TOL_GIRO:
                        dentro = dentro or time.time()
                        if time.time() - dentro >= ESTABLE:
                            break
                        vyaw = 0.0
                    else:
                        dentro = None
                        vyaw = math.copysign(max(VYAW_GIRO_MIN, min(a.vyaw, KP_GIRO * abs(math.radians(err)))), err)
                    if time.time() - t > T_GIRO_MAX:
                        raise Parada(f"giro {lado} sin terminar")
                    paso(0.0, vyaw, "giro")
                info["giro_medido_deg"] = round(envolver(yaw_de(est.ultimo()[0].imu_state.quaternion) - y0), 2)
                log(f"lado {lado}: recta error medio {info['recta_error_medio_deg']:+.1f}, giro {info['giro_medido_deg']:+.1f}")
            resumen["yaw_final_rel_deg"] = round(envolver(yaw_de(est.ultimo()[0].imu_state.quaternion) - yaw_ini), 2)
            resumen["motivo_parada"] = "completado"
            log("recorrido completado" + (" (caja dejada en la mesa)" if not estado_caja["en_mano"] else " con la caja"))
    except StopIteration:
        pass
    except Parada as e:
        resumen["motivo_parada"] = str(e)
        log(f"PARADA: {e}")
    finally:
        if cliente is not None:
            try:
                cliente.StopMove()
            except Exception:
                pass
        if mano is not None and resumen.get("caja_en_mesa"):
            mano.cerrar()          # ya esta en puno desde la mesa
        elif mano is not None:
            if cogida:
                try:
                    input("\n  Robot parado SUJETANDO la caja. Cógela tú y pulsa ENTER para abrir la mano: ")
                except (EOFError, KeyboardInterrupt):
                    pass
            reg["fase"] = "soltar"
            mano.soltar()
            reg["fase"] = "puno"
            # (si la caja se dejo en la mesa la mano ya esta en puno; repetirlo no hace dano)
            try:
                mano.puno()
                log("mano izquierda en puno")
            except Exception as e:
                log(f"no se pudo cerrar la mano en puno: {e}")
            mano.cerrar()
        if brazo is not None:
            reg["fase"] = "salida"
            if not a.sim and not cogida and brazo.peso > 0.01:
                # sin caja en la mano: devolver el brazo a su postura inicial antes de
                # soltar el peso, despacio (en la prueba 044423 volver en 20 s no dio pasos)
                try:
                    log(f"brazos de vuelta a su postura inicial ({T_BRAZO:.0f} s)")
                    brazo.ir_a({j: q_brazo_ini[j] for j in IZQ + DER}, T_BRAZO)
                except Exception as e:
                    log(f"no se pudo devolver el brazo: {e}")
            if a.sim:
                vuelta = {j: v for j, v in zip(IZQ, [0.0, 0.14, 0.05, 1.06, 0.0, 0.0, 0.0])}
                vuelta.update({j + 7: SIGNO_ESPEJO[j] * v for j, v in list(vuelta.items())})
                brazo.ir_a(vuelta, 4.0)
                time.sleep(1.0)
            elif brazo.peso > 0.01:
                log("arm_sdk: peso 1 -> 0 en 5 s (el brazo vuelve al controlador de Unitree)")
                brazo.rampa_peso(0.0)
                time.sleep(0.5)
            brazo.parar()
        hilo_log["vivo"] = False
        time.sleep(0.1)
        fcsv.close()
        resumen["duracion_s"] = round(time.time() - t_ini, 2)
        with open(base + ".json", "w") as f:
            json.dump(resumen, f, indent=2, ensure_ascii=False)
        print(f"\nDatos: {base}.csv / .json")


if __name__ == "__main__":
    main()
