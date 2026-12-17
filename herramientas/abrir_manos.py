"""Abrir las manos (despues de una salida segura en la que una mano no respondio). No mueve los brazos.

    ./ejecutar.sh herramientas/abrir_manos.py                    # las dos
    ./ejecutar.sh herramientas/abrir_manos.py --lado izquierda

FORCE_SET bajo (300 gf) antes de abrir (PDF §5), velocidad 500. Si la mano no responde por Modbus (robot 17 dic, nivel
4: "error escribiendo 1498: No Response"), reconecta y lo intenta otra vez, hasta --intentos veces.
"""
import argparse
import os
import sys
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.mano import ABIERTA, Mano, conectadas  # noqa: E402


def abrir(lado, intentos):
    for k in range(1, intentos + 1):
        m = Mano(lado)
        try:
            if not m.conectar():
                raise IOError("no conecta")
            m.preforma(ABIERTA, 300, 500)
            time.sleep(2.0)
            e = m.estado()
            print(f"mano {lado}: abierta (angulos {list(e.angulo)}, fuerzas {list(e.fuerza)} gf)", flush=True)
            return True
        except Exception as ex:  # noqa: BLE001
            print(f"mano {lado}: intento {k}/{intentos}: {ex}", flush=True)
            time.sleep(1.0)
        finally:
            m.cerrar()
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--lado", choices=("izquierda", "derecha"), help="por defecto las dos")
    ap.add_argument("--intentos", type=int, default=5)
    a = ap.parse_args()
    lados = [a.lado] if a.lado else list(conectadas(config.cargar()))
    ok = [abrir(lado, a.intentos) for lado in lados]
    if not all(ok):
        print("Alguna mano no responde: revisa su cable/alimentacion o reinicia su controlador.")
    return 0 if all(ok) else 1


if __name__ == "__main__":
    sys.exit(main())
