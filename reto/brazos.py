"""Brazos prestados: el proceso del cuerpo (herramientas/arnes.py) presta los brazos a un programa del reto.

El cuerpo sigue siendo el UNICO que publica rt/lowcmd y el que sostiene las piernas. El programa del reto (p. ej.
herramientas/nivel1.py) le pide movimientos de brazos por UDP local; si el programa se cae o se cuelga, el cuerpo
sigue de pie y los brazos se quedan donde estan.

    Servidor (en arnes.py):   srv = ServicioBrazos(cuerpo, puerto); en el bucle: srv.atender(prestados)
    Cliente  (el programa):   b = ClienteBrazos(puerto); b.estado(); b.mover(q14, 8.0); b.detener(); b.devolver()

Ordenes (JSON por UDP, 127.0.0.1; cada una responde un JSON con "ok"):
    {"orden": "estado"}                      -> prestados, de_pie, congelado, amortiguado, moviendo, q_obj[14],
                                                 q_med[14], reloj (el del cuerpo: con el gemelo --sincrono, el simulado)
    {"orden": "mover", "q": [14], "duracion": s}   -> minima sacudida; el cuerpo aplica sus limites (duracion
                                                 minima, velocidad articular maxima). Responde la duracion usada.
    {"orden": "camino", "qs": [[14], ...], "duracion": s}  -> por varios puntos de paso con una sola minima
                                                 sacudida (reto/cuerpo.py, Camino): p. ej. un descenso en recta
    {"orden": "detener"}                     -> los brazos se quedan en la consigna de este instante
    {"orden": "latido"}                      -> solo mantiene el prestamo
    {"orden": "devolver"}                    -> el programa termino: el operador recupera los brazos
Cualquier orden cuenta como latido. Si el programa, YA CONECTADO (su primera orden despues de [p]), calla `latido_s`
(2 s): DETIENE los brazos (se quedan donde estan), lo anota y los da por devueltos (interfaces: "si calla 2 s,
congela los brazos"). Antes de que se conecte, los brazos prestados esperan quietos lo que haga falta.
Con el robot congelado o amortiguado no se acepta "mover".
"""
import json
import socket
import time

import numpy as np

PUERTO_POR_DEFECTO = 5620


def puerto_de(cfg, dominio=None, sim=False):
    """Puerto del servicio. En el gemelo se desplaza con el dominio (como la manivela) para no chocar."""
    base = cfg.get("brazos", {}).get("puerto", PUERTO_POR_DEFECTO)
    return base + ((dominio - 1) if (sim and dominio is not None) else 0)



def esperar_movimiento(estado, duracion, sim, cada=0.1):
    """Espera a que el cuerpo termine un movimiento de `duracion` s, como mucho 4 x duracion + 3 s. True si termino.

    estado(): el dict de ClienteBrazos.estado() (o una funcion que lo devuelva y vigile lo suyo). En el gemelo
    (sim) el limite se cuenta con el reloj del CUERPO, el simulado: la simulacion puede ir muy por debajo del tiempo
    real (ventana, camara virtual y visor a la vez: 17 %, 8 dic) y con el reloj de pared se daba por terminado un
    movimiento a medias. Tope de pared 20 veces mayor por si el reloj se para. En el robot, el reloj de pared."""
    limite = 4.0 * duracion + 3.0
    r0 = estado().get("reloj") if sim else None
    t_fin = time.monotonic() + limite * (20.0 if r0 is not None else 1.0)
    while time.monotonic() < t_fin:
        e = estado()
        if not e["moviendo"]:
            return True
        if r0 is not None and e.get("reloj") is not None and e["reloj"] - r0 > limite:
            return False
        time.sleep(cada)
    return False

class ServicioBrazos:
    def __init__(self, cuerpo, puerto, latido_s=2.0):
        self.cuerpo = cuerpo
        self.latido_s = latido_s
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", puerto))
        self.s.setblocking(False)
        self.prestados = False
        self.t_ultimo = None
        self.devueltos = False                         # el programa dijo "devolver" (lo mira el operador)
        self.mensajes = []                             # avisos para la consola del operador

    def prestar(self, si=True):
        self.prestados = bool(si)
        self.devueltos = False
        self.t_ultimo = None                           # el latido cuenta desde que el programa se conecta
        self.cuerpo.evento("brazos PRESTADOS al programa del reto" if si else "brazos recuperados por el operador")

    def atender(self, de_pie):
        ahora = time.monotonic()
        while True:
            try:
                datos, dir_ = self.s.recvfrom(65536)
            except (BlockingIOError, OSError):
                break
            orden = None
            try:
                msg = json.loads(datos)
                orden = msg.get("orden")
                resp = self._orden(msg, de_pie)
            except (ValueError, KeyError, TypeError, AttributeError) as e:
                resp = {"ok": False, "error": repr(e)}
            # Cuenta como latido; "estado" solo si el programa ya se conecto (asi un --solo-plan, que solo mira, no
            # se queda con los brazos)
            if self.prestados and (orden not in (None, "estado") or self.t_ultimo is not None):
                self.t_ultimo = ahora
            try:
                self.s.sendto(json.dumps(resp).encode(), dir_)
            except OSError:
                pass
        if self.prestados and self.t_ultimo is not None and ahora - self.t_ultimo > self.latido_s:
            self.cuerpo.detener_brazos("programa del reto callado")
            self.prestados = False
            self.mensajes.append(f"El programa del reto callo {self.latido_s:.0f} s: brazos DETENIDOS donde estaban "
                                 "y devueltos al operador")

    def _orden(self, msg, de_pie):
        c = self.cuerpo
        o = msg.get("orden")
        if o == "estado":
            with c.lock:
                q = c.q_obj[13:].copy()
            e = c.robot.estado()
            return {"ok": True, "prestados": self.prestados, "de_pie": bool(de_pie), "congelado": bool(c.congelado),
                    "amortiguado": bool(c.amortiguado), "moviendo": c.en_movimiento(),
                    "q_obj": np.round(q, 5).tolist(), "reloj": round(float(c.reloj()), 3),
                    "q_med": None if e is None else np.round(e.q[13:], 5).tolist()}
        if not self.prestados:
            return {"ok": False, "error": "brazos no prestados (el operador pulsa [p] con el robot de pie)"}
        if o == "latido":
            return {"ok": True}
        if o == "devolver":
            self.prestados = False
            self.devueltos = True
            c.evento("el programa del reto devolvio los brazos")
            self.mensajes.append("El programa del reto termino y devolvio los brazos")
            return {"ok": True}
        if o == "detener":
            c.detener_brazos("lo pide el programa del reto")
            return {"ok": True}
        if o == "mover":
            if c.congelado or c.amortiguado:
                return {"ok": False, "error": "robot congelado o amortiguado"}
            if not de_pie:
                return {"ok": False, "error": "el robot no esta de pie"}
            q = np.asarray(msg["q"], float)
            if q.shape != (14,) or not np.all(np.isfinite(q)):
                return {"ok": False, "error": "q tiene que ser 14 numeros"}
            T = c.mover_brazos(q, float(msg.get("duracion", 0.0)))
            return {"ok": True, "duracion": T}
        if o == "camino":
            if c.congelado or c.amortiguado:
                return {"ok": False, "error": "robot congelado o amortiguado"}
            if not de_pie:
                return {"ok": False, "error": "el robot no esta de pie"}
            qs = np.asarray(msg["qs"], float)
            if qs.ndim != 2 or qs.shape[1] != 14 or not np.all(np.isfinite(qs)) or len(qs) > 50:
                return {"ok": False, "error": "qs tiene que ser una lista (<= 50) de 14 numeros"}
            T = c.camino_brazos(qs, float(msg.get("duracion", 0.0)))
            return {"ok": True, "duracion": T}
        return {"ok": False, "error": f"orden desconocida {o!r}"}

    def cerrar(self):
        self.s.close()


class ClienteBrazos:
    def __init__(self, puerto, timeout_s=0.5):
        self.dir = ("127.0.0.1", puerto)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(timeout_s)

    def _pedir(self, **msg):
        self.s.sendto(json.dumps(msg).encode(), self.dir)
        datos, _ = self.s.recvfrom(65536)
        return json.loads(datos)

    def pedir(self, intentos=3, **msg):
        ultimo = None
        for _ in range(intentos):
            try:
                return self._pedir(**msg)
            except (socket.timeout, OSError) as e:
                ultimo = e
        raise IOError(f"el cuerpo (arnes.py) no responde en {self.dir}: {ultimo}")

    def estado(self):
        return self.pedir(orden="estado")

    def mover(self, q14, duracion):
        return self.pedir(orden="mover", q=[float(v) for v in q14], duracion=float(duracion))

    def camino(self, qs14, duracion):
        return self.pedir(orden="camino", qs=[[float(v) for v in q] for q in qs14], duracion=float(duracion))

    def detener(self):
        return self.pedir(orden="detener")

    def latido(self):
        return self.pedir(orden="latido")

    def devolver(self):
        return self.pedir(orden="devolver")
