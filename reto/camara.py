"""Camara D435i: el fotograma, el protocolo con el servidor y las fuentes (en vivo o grabada).

Por que un servidor: en el robot pyrealsense2 solo ve la camara como root, y el DDS de Unitree no arranca
como root. Asi que la camara la abre un proceso aparte (camara_servidor.py, con sudo) y el resto del reto
(usuario unitree) le pide los fotogramas por un socket local (127.0.0.1).

Las dos fuentes tienen la misma interfaz, para que la percepcion funcione igual sobre la camara en vivo que
sobre datos grabados sin cambiar el codigo (PDF §5):

    from reto.camara import FuenteServidor, FuenteDataset
    fuente = FuenteServidor()                    # o FuenteDataset("datos/dataset_<fecha>_<nombre>")
    f = fuente.siguiente()                       # Fotograma mas nuevo que el anterior (o None)
    f.color  (alto x ancho x 3, uint8, BGR)      f.prof (alto x ancho, uint16, mm, alineada al color)
    f.meta   intrinsecos del color (fx, fy, cx, cy, ancho, alto), escala de profundidad, origen

Protocolo (TCP, solo biblioteca estandar y numpy):
    cliente -> b"M"                       servidor -> [4 bytes longitud][JSON meta]
    cliente -> b"F" + uint64 ultimo_n     servidor -> [4 bytes longitud][JSON cabecera][color][prof]
    El servidor espera hasta 1 s a tener un fotograma con n > ultimo_n; si no, responde con n = -1.
"""
import json
import os
import socket
import struct
import time
from dataclasses import dataclass, field

import numpy as np

PUERTO_POR_DEFECTO = 5556


@dataclass
class Fotograma:
    n: int                       # numero de fotograma (crece)
    t_cam: float                 # s, reloj de la camara (o del simulador)
    t_rx: float                  # s, time.time() cuando lo capturo el servidor
    color: np.ndarray            # uint8 alto x ancho x 3, BGR
    prof: np.ndarray             # uint16 alto x ancho, mm, alineada al color (0 = sin dato)
    meta: dict = field(default_factory=dict)

    def edad(self):
        return time.time() - self.t_rx

    def validos(self):
        """Fraccion de pixeles con profundidad."""
        return float((self.prof > 0).mean())


# --- utilidades del protocolo ------------------------------------------------------------------------------
def _recibir(sock, n):
    datos = bytearray()
    while len(datos) < n:
        trozo = sock.recv(n - len(datos))
        if not trozo:
            raise ConnectionError("el servidor de camara cerro la conexion")
        datos.extend(trozo)
    return bytes(datos)


def enviar_json(sock, obj, extra=b""):
    j = json.dumps(obj).encode()
    sock.sendall(struct.pack("!I", len(j)) + j + extra)


def recibir_json(sock):
    (n,) = struct.unpack("!I", _recibir(sock, 4))
    return json.loads(_recibir(sock, n))


def empaquetar(f: Fotograma):
    """Cabecera JSON y bytes de un fotograma (lo usa el servidor)."""
    cab = {"n": f.n, "t_cam": f.t_cam, "t_rx": f.t_rx,
           "color": list(f.color.shape), "prof": list(f.prof.shape)}
    return cab, f.color.tobytes() + f.prof.astype(np.uint16).tobytes()


# --- fuentes ------------------------------------------------------------------------------------------------
class FuenteServidor:
    """Fotogramas en vivo del servidor de camara (127.0.0.1)."""

    def __init__(self, puerto=PUERTO_POR_DEFECTO, host="127.0.0.1", timeout_s=3.0):
        self.dir = (host, puerto)
        self.timeout = timeout_s
        self.sock = None
        self.ultimo = 0
        self._meta = None

    def _conectar(self):
        if self.sock is None:
            self.sock = socket.create_connection(self.dir, timeout=self.timeout)
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def meta(self):
        if self._meta is None:
            self._conectar()
            self.sock.sendall(b"M")
            meta = recibir_json(self.sock)
            if not meta:                   # servidor recien arrancado, camara aun sin abrir: no guardarla
                return meta
            self._meta = meta
        return self._meta

    def siguiente(self):
        """El fotograma siguiente al ultimo recibido, o None si no llega en ~1 s."""
        self._conectar()
        meta = self.meta()
        if not meta:                       # la camara del servidor aun se esta abriendo
            time.sleep(0.2)
            return None
        self.sock.sendall(b"F" + struct.pack("!q", self.ultimo))
        cab = recibir_json(self.sock)
        if cab["n"] < 0:
            return None
        h, w, c = cab["color"]
        color = np.frombuffer(_recibir(self.sock, h * w * c), np.uint8).reshape(h, w, c)
        hp, wp = cab["prof"]
        prof = np.frombuffer(_recibir(self.sock, hp * wp * 2), np.uint16).reshape(hp, wp)
        self.ultimo = cab["n"]
        return Fotograma(cab["n"], cab["t_cam"], cab["t_rx"], color, prof, meta)

    def cerrar(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def reiniciar(self):
        """Tras perder el servidor (p. ej. se reinicio la camara): reconectar desde cero, con la cuenta de
        fotogramas del servidor nuevo."""
        self.cerrar()
        self.ultimo, self._meta = 0, None


class FuenteDataset:
    """Fotogramas grabados con herramientas/grabar_dataset.py, en orden, con la misma interfaz."""

    def __init__(self, carpeta):
        self.carpeta = carpeta
        with open(os.path.join(carpeta, "meta.json"), encoding="utf-8") as f:
            self._meta = json.load(f)
        self.archivos = sorted(a for a in os.listdir(carpeta) if a.startswith("f") and a.endswith(".npz"))
        self.i = 0

    def meta(self):
        return self._meta

    def __len__(self):
        return len(self.archivos)

    def siguiente(self):
        if self.i >= len(self.archivos):
            return None
        z = np.load(os.path.join(self.carpeta, self.archivos[self.i]))
        self.i += 1
        return Fotograma(int(z["n"]), float(z["t_cam"]), float(z["t_rx"]), z["color"], z["prof"], self._meta)

    def cerrar(self):
        pass


def guardar(carpeta, f: Fotograma):
    """Guarda un fotograma en una carpeta de dataset (meta.json se escribe aparte)."""
    np.savez_compressed(os.path.join(carpeta, f"f{f.n:07d}.npz"), n=f.n, t_cam=f.t_cam, t_rx=f.t_rx,
                        color=f.color, prof=f.prof)
