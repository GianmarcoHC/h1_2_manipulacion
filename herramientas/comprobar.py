"""Comprobacion antes de cada tirada. SOLO LECTURA: no publica nada, no escribe en las manos, no mueve nada.

    ./ejecutar.sh herramientas/comprobar.py               # en el robot (desde la laptop se reenvia por SSH)
    ./pc.sh herramientas/comprobar.py --sim               # contra el gemelo y la camara virtual
    ... --sin-manos  --sin-camara  --dominio 7

Revisa:
  1. rt/lowstate: llega, a cuantos Hz, mode_machine, motores en fallo, temperatura, inclinacion del torso.
  2. Quien publica en rt/lowcmd (1 s escuchando): nadie, o un controlador (el de Unitree u otro programa).
  3. Modo de Unitree (CheckMode, solo robot): '' = Debug (obedece rt/lowcmd); 'ai' = su control sigue activo e
     IGNORA rt/lowcmd sin dar error.
  4. Bateria (rt/lf/bmsstate, solo robot).
  5. Manos por Modbus (solo robot): conectan, angulos, fuerzas, errores, temperatura.
  6. Camara: el servidor responde, fotograma reciente, profundidad valida.
Los umbrales estan en config/reto.yaml (seccion `comprobar`). Sale con codigo 1 si algo FALLA.
"""
import argparse
import math
import os
import sys
import threading
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, juntas  # noqa: E402

resultados = []


def informe(nivel, que, detalle):
    resultados.append((nivel, que))
    marca = {"OK": "[OK]   ", "AVISO": "[AVISO]", "FALLA": "[FALLA]", "--": "[--]   "}[nivel]
    print(f"  {marca} {que}: {detalle}", flush=True)


def comprobar_robot(modo, dominio, umb):
    from reto.robot import LectorRobot
    print("1. Estado del robot (rt/lowstate)")
    rob = LectorRobot(modo, dominio)
    e = rob.esperar(3.0)
    if e is None:
        informe("FALLA", "rt/lowstate", "no llega: ¿robot o gemelo encendido? ¿dominio e interfaz? (config/reto.yaml)")
        return None
    time.sleep(1.2)
    e = rob.estado()
    hz = rob.hz()
    informe("OK" if hz >= umb["lowstate_hz_min"] else "AVISO", "frecuencia", f"{hz:.0f} Hz, ultimo hace {rob.edad() * 1000:.0f} ms")
    if rob.saltos_tick:
        informe("FALLA", "fuentes", f"rt/lowstate llega de DOS fuentes (el tick retrocedio {rob.saltos_tick} veces): "
                                     f"otro simulador u otro robot en el mismo dominio")
    else:
        informe("OK", "fuentes", "rt/lowstate de una sola fuente")
    informe("OK" if e.mode_machine == umb["mode_machine"] else "AVISO", "mode_machine",
            f"{e.mode_machine} (se espera {umb['mode_machine']})")
    if e.motores_en_fallo:
        nombres = ", ".join(f"{i} {juntas.NOMBRES[i]}" for i in e.motores_en_fallo)
        informe("FALLA", "motores", f"en fallo: {nombres}")
    else:
        informe("OK", "motores", "27/27 sin fallo")
    msg = rob.mensaje()
    temps = [max(msg.motor_state[i].temperature) for i in range(juntas.NUM_MOTORES)]
    tmax = max(temps)
    i_max = int(np.argmax(temps))
    nivel = "FALLA" if tmax >= umb["temperatura_motor_falla"] else ("AVISO" if tmax >= umb["temperatura_motor_aviso"] else "OK")
    informe(nivel, "temperatura", f"maxima {tmax} C ({juntas.NOMBRES[i_max]})")
    r, p, y = (math.degrees(a) for a in (e.imu.roll, e.imu.pitch, e.imu.yaw))
    incl = max(abs(r), abs(p))
    informe("OK" if incl < umb["inclinacion_aviso_deg"] else "AVISO", "IMU", f"roll {r:.1f}°, pitch {p:.1f}°, yaw {y:.1f}°")
    return rob


def comprobar_lowcmd():
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    print("2. ¿Quien publica en rt/lowcmd? (1 s escuchando)")
    n = [0]
    sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
    sub.Init(lambda m: n.__setitem__(0, n[0] + 1), 10)
    time.sleep(1.0)
    if n[0] == 0:
        informe("OK", "rt/lowcmd", "nadie publica (libre para el programa del reto)")
    else:
        informe("AVISO", "rt/lowcmd", f"{n[0]} mensajes/s: hay un controlador publicando (el de Unitree en FSM 201, "
                                      f"u otro programa). Dos que publican se pisan")


def comprobar_modo():
    print("3. Modo de Unitree (CheckMode)")
    try:
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
        c = MotionSwitcherClient()
        c.SetTimeout(3.0)
        c.Init()
        status, res = c.CheckMode()
    except Exception as ex:  # noqa: BLE001
        informe("AVISO", "CheckMode", f"no se pudo preguntar: {ex}")
        return
    if status != 0:
        informe("AVISO", "CheckMode", f"sin respuesta (codigo {status})")
        return
    nombre = (res or {}).get("name")
    if nombre:
        informe("AVISO", "CheckMode", f"servicio '{nombre}' activo: el robot IGNORA rt/lowcmd (no es Debug)")
    else:
        informe("OK", "CheckMode", "Debug: el robot obedece rt/lowcmd")


def comprobar_bateria(umb):
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_
    print("4. Bateria (rt/lf/bmsstate)")
    ult = []
    sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
    sub.Init(lambda m: ult.append(m) if not ult else None, 10)
    t0 = time.monotonic()
    while not ult and time.monotonic() - t0 < 2.0:
        time.sleep(0.05)
    if not ult:
        informe("AVISO", "bateria", "no llega rt/lf/bmsstate (mirar con ~/robotics40/estado.sh)")
        return
    soc = ult[0].soc
    if soc == 0 and ult[0].soh == 0:
        # En este H1-2 rt/lf/bmsstate llega a ~19 Hz pero ENTERO A CERO (y motor_state[].vol tambien): no informa.
        informe("AVISO", "bateria", "el robot no la informa (bmsstate a cero): mirarla en el mando o en la bateria")
        return
    nivel = "FALLA" if soc < umb["bateria_falla"] else ("AVISO" if soc < umb["bateria_aviso"] else "OK")
    informe(nivel, "bateria", f"{soc} % (salud {ult[0].soh} %)")


def comprobar_manos():
    from reto.mano import DOF, LectorMano, conectadas
    print("5. Manos (Modbus TCP, solo lectura)")
    montadas = conectadas(config.cargar())
    for lado in ("izquierda", "derecha"):
        if lado not in montadas:
            informe("--", f"mano {lado}", "no montada (config red.manos.conectadas): no se usa")
            continue
        try:
            m = LectorMano(lado)
            if not m.conectar():
                informe("FALLA", f"mano {lado}", f"no conecta con {m.ip}")
                continue
            e, x = m.estado(), m.extra()
            m.cerrar()
        except Exception as ex:  # noqa: BLE001
            informe("FALLA", f"mano {lado}", str(ex))
            continue
        errores = [f"{DOF[i]}={int(v)}" for i, v in enumerate(e.error) if v]
        ang = " ".join(f"{int(a)}" for a in e.angulo)
        if errores:
            informe("AVISO", f"mano {lado}", f"errores {', '.join(errores)} (borrar: registro 1004); angulos {ang}")
        else:
            informe("OK", f"mano {lado}", f"{m.ip}, angulos {ang}, fuerza max {int(np.max(e.fuerza))} gf, "
                                          f"temp max {int(np.max(x['temperatura']))} C")


def comprobar_camara(umb):
    from reto.camara import FuenteServidor
    print("6. Camara (servidor local)")
    try:
        f = FuenteServidor(config.cargar()["camara"]["puerto"])
        x = f.siguiente()
        origen = f.meta().get("origen", "?")
        f.cerrar()
    except OSError as ex:
        informe("FALLA", "camara", f"el servidor no responde ({ex}): ./camara.sh  (o ./camara.sh sim)")
        return
    if x is None:
        informe("FALLA", "camara", "el servidor no da fotogramas (./camara.sh log)")
        return
    ok = x.edad() <= umb["camara_edad_max_s"] and x.validos() >= umb["profundidad_valida_min"]
    informe("OK" if ok else "AVISO", "camara", f"{origen}: fotograma {x.n}, edad {x.edad() * 1000:.0f} ms, "
                                              f"profundidad valida {x.validos() * 100:.0f} %")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="contra el gemelo y la camara virtual")
    ap.add_argument("--dominio", type=int)
    ap.add_argument("--sin-manos", action="store_true")
    ap.add_argument("--sin-camara", action="store_true")
    args = ap.parse_args()
    modo = "sim" if args.sim else "robot"
    umb = config.cargar()["comprobar"]
    print(f"Comprobacion ({modo}), solo lectura. {time.strftime('%Y-%m-%d %H:%M:%S')}")

    if comprobar_robot(modo, args.dominio, umb) is not None:
        comprobar_lowcmd()
    if args.sim:
        print("3-5. Modo, bateria y manos: no los tiene el gemelo")
        informe("--", "modo/bateria/manos", "omitidos en simulacion")
    else:
        comprobar_modo()
        comprobar_bateria(umb)
        if args.sin_manos:
            informe("--", "manos", "omitidas (--sin-manos)")
        else:
            comprobar_manos()
    if args.sin_camara:
        informe("--", "camara", "omitida (--sin-camara)")
    else:
        comprobar_camara(umb)

    fallas = [q for n, q in resultados if n == "FALLA"]
    avisos = [q for n, q in resultados if n == "AVISO"]
    print()
    if fallas:
        print(f"NO LISTO: {len(fallas)} falla(s): {', '.join(fallas)}")
        sys.exit(1)
    print("LISTO" + (f", con {len(avisos)} aviso(s): {', '.join(avisos)}" if avisos else ""))


if __name__ == "__main__":
    main()
