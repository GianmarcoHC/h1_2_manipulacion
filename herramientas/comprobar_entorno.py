"""Comprueba que el entorno del reto esta completo. No mueve nada ni publica nada.

    ./pc.sh herramientas/comprobar_entorno.py         # en la laptop
    ./ejecutar.sh herramientas/comprobar_entorno.py   # en el robot

Revisa: librerias, config/reto.yaml, mensajes del H1-2 (unitree_hg), el URDF con manos en pinocchio y,
si hay MuJoCo, que la escena del simulador compile.
"""
import importlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

fallos = []


def ok(msg):
    print(f"  [OK]    {msg}")


def mal(msg):
    print(f"  [FALLA] {msg}")
    fallos.append(msg)


print("1. Librerias")
for nombre in ("numpy", "scipy", "yaml", "cv2", "mujoco", "pinocchio", "casadi", "pymodbus", "zmq",
               "unitree_sdk2py"):
    try:
        m = importlib.import_module(nombre)
        ok(f"{nombre:15s} {getattr(m, '__version__', '')}")
    except Exception as e:  # noqa: BLE001
        mal(f"{nombre}: {e}")

try:                                     # reto/mesa.py (Hito 1): detector de ArUco de OpenCV >= 4.7
    import cv2
    cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    ok("cv2.aruco.ArucoDetector (medir la mesa)")
except Exception as e:  # noqa: BLE001
    mal(f"ArUco de OpenCV: {e}")

print("2. Configuracion")
try:
    from reto import config, juntas
    cfg = config.cargar()
    ok(f"config/reto.yaml: sim {config.red('sim', cfg)}, robot {config.red('robot', cfg)}")
    assert juntas.NUM_MOTORES == 27
    ok("27 juntas en reto/juntas.py")
except Exception as e:  # noqa: BLE001
    mal(f"config: {e}")

print("3. Mensajes DDS del H1-2 (unitree_hg)")
try:
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: F401
    from unitree_sdk2py.utils.crc import CRC  # noqa: F401
    ok("LowCmd_, LowState_ y CRC")
except Exception as e:  # noqa: BLE001
    mal(f"unitree_hg: {e}")

print("4. Modelo con manos (pinocchio)")
try:
    import pinocchio as pin
    modelo = pin.buildModelFromUrdf(config.URDF_MANOS)
    ok(f"URDF con manos: {modelo.njoints - 1} juntas")
    for efector in ("L_hand_base_link", "R_hand_base_link", "left_wrist_yaw_link", "right_wrist_yaw_link"):
        if modelo.existFrame(efector):
            ok(f"marco {efector} existe")
except Exception as e:  # noqa: BLE001
    mal(f"pinocchio/URDF: {e}")

print("5. Escena del simulador (MuJoCo)")
try:
    import mujoco
    escena = os.path.join(config.RAIZ, "sim", "escena", "escena_reto.xml")
    if not os.path.exists(escena):
        mal("falta sim/escena/escena_reto.xml: ./pc.sh sim/generar_escena.py")
    else:
        m = mujoco.MjModel.from_xml_path(escena)
        ok(f"escena_reto.xml compila: {m.nu} motores, {m.nbody} cuerpos")
        if m.nu != 27:
            mal(f"se esperaban 27 motores y hay {m.nu}")
except ImportError:
    print("  [--]    sin MuJoCo (normal en el robot)")
except Exception as e:  # noqa: BLE001
    mal(f"escena: {e}")

print()
if fallos:
    print(f"{len(fallos)} fallo(s).")
    sys.exit(1)
print("Entorno completo.")
