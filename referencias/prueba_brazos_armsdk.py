#!/home/unitree/teleop_venv/bin/python
"""Prueba de rt/arm_sdk con el control de marcha ACTIVO (FSM 201) y SIN andar.

No manda ordenes de avance: las piernas las lleva el controlador de Unitree,
que sigue equilibrando. Solo el brazo izquierdo se mueve, por rt/arm_sdk, con
la clase Brazo de caja_cuadrado.py. La UNICA orden de marcha es la correccion
de rumbo (Move con vx = vy = 0, solo giro), y solo con --corregir-rumbo.

  1. Puertas: rt/lowstate, sin motores en fallo, FSM 201/204, y el control
     interno publicando rt/lowcmd (sin el, arm_sdk se ignora en silencio).
  2. Peso de arm_sdk 0 -> 1 en 12 s sosteniendo la postura inicial.
  4. Brazo izquierdo a la pose de transporte (20 s, minima sacudida), la sostiene 5 s,
     vuelve (20 s). kp del brazo 100 (variable de entorno KP_BRAZO para cambiarlo).
  5. Peso 1 -> 0 en 5 s.
  Tras la rampa, al llegar a la pose y al volver mide cuanto ha girado el cuerpo.
  --corregir-rumbo ademas lo devuelve a su rumbo girando sobre el sitio (Move
  solo con vyaw); desactivado por defecto: en la prueba 043621 los Move dejaron
  a la politica pisando 5 s y giro +6.7 grados mas.

  Primera version (5 s de rampa y de movimiento): la politica de marcha dio
  pasos y giro +35 grados en la rampa y -28 al llevar el brazo.

Vigila todo el rato: motorstate, inclinacion (aborta a 10 grados, soltando el
brazo en 2 s) y cuanto se mueven las piernas. CSV a ~100 Hz en
~/robotics40/datos_caja/prueba_armsdk_<fecha>.csv y resumen .json.

    python3 prueba_brazos_armsdk.py            # robot de pie, FSM 201, L2+B a mano
"""
import csv
import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import caja_cuadrado as cc   # relanza con teleop_venv si hace falta  # noqa: E402
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: E402

INCLINACION_ABORTO = 10.0
ERR_PASO = 0.10
PIERNAS = list(range(12))


def main():
    ChannelFactoryInitialize(0, "eth0")
    est = cc.Estado()
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(est.al_recibir, 10)
    t0 = time.time()
    while est.ultimo()[0] is None and time.time() - t0 < 5:
        time.sleep(0.05)
    msg, _ = est.ultimo()
    if msg is None:
        sys.exit("No llega rt/lowstate.")
    fallos = [i for i in range(cc.N) if msg.motor_state[i].motorstate != 0]
    print(f"lowstate OK · mode_machine={msg.mode_machine} · fallos {fallos or 'ninguno'}")
    if fallos:
        sys.exit("Motores en fallo.")

    fsm, _ = cc.leer_fsm("eth0")
    print(f"FSM = {fsm}")
    if fsm not in (201, 204):
        sys.exit("La FSM tiene que ser 201 (L2+UP en el mando): arm_sdk necesita el control activo.")

    n_cmd = [0]
    espia = ChannelSubscriber("rt/lowcmd", LowCmd_)
    espia.Init(lambda m: n_cmd.__setitem__(0, n_cmd[0] + 1), 10)
    time.sleep(1.0)
    espia.Close()
    print(f"control interno en rt/lowcmd: {n_cmd[0]} mensajes en 1 s")
    if n_cmd[0] < 100:
        sys.exit("El control interno no publica rt/lowcmd (¿modo Debug?): arm_sdk no tendria efecto.")

    datos = os.path.expanduser("~/robotics40/datos_caja")
    os.makedirs(datos, exist_ok=True)
    base = os.path.join(datos, f"prueba_armsdk_{time.strftime('%Y%m%d_%H%M%S')}")
    q0 = est.q()
    resumen = {"fsm": fsm, "lowcmd_interno_hz": n_cmd[0], "q_inicial_izq": [round(q0[j], 3) for j in cc.IZQ],
               "fases": {}, "motivo": None}

    brazo = None
    fase = {"n": "inicio"}
    vivo = {"si": True}
    peor = {"piernas_rad": 0.0, "inclinacion_deg": 0.0}
    f = open(base + ".csv", "w", newline="")
    w = csv.writer(f)
    w.writerow(["t", "fase", "peso", "roll", "pitch", "yaw"] + [f"q{i}" for i in range(cc.N)]
               + [f"obj{j}" for j in cc.IZQ] + [f"tau{j}" for j in cc.IZQ])

    def registrar():
        while vivo["si"]:
            m, _ = est.ultimo()
            rpy = [math.degrees(v) for v in m.imu_state.rpy]
            q = [m.motor_state[i].q for i in range(cc.N)]
            peor["piernas_rad"] = max(peor["piernas_rad"], max(abs(q[i] - q0[i]) for i in PIERNAS))
            peor["inclinacion_deg"] = max(peor["inclinacion_deg"], abs(rpy[0]), abs(rpy[1]))
            obj = [brazo.obj[j] for j in cc.IZQ] if brazo else [0] * 7
            w.writerow([f"{time.time():.3f}", fase["n"], f"{brazo.peso:.3f}" if brazo else 0,
                        f"{rpy[0]:.2f}", f"{rpy[1]:.2f}", f"{rpy[2]:.2f}", *[f"{v:.4f}" for v in q],
                        *[f"{v:.4f}" for v in obj], *[f"{m.motor_state[j].tau_est:.2f}" for j in cc.IZQ]])
            time.sleep(0.01)
    threading.Thread(target=registrar, daemon=True).start()

    def vigilar():
        m, t = est.ultimo()
        if time.time() - t > 0.5:
            raise cc.Parada("rt/lowstate parado")
        fl = [i for i in range(cc.N) if m.motor_state[i].motorstate != 0]
        if fl:
            raise cc.Parada(f"motor en fallo {fl}")
        r, p = (math.degrees(v) for v in m.imu_state.rpy[:2])
        if abs(r) > INCLINACION_ABORTO or abs(p) > INCLINACION_ABORTO:
            raise cc.Parada(f"inclinacion roll {r:+.1f} pitch {p:+.1f}")

    cliente = None
    if "--corregir-rumbo" in sys.argv:
        from unitree_sdk2py.h1.loco.h1_loco_client import LocoClient
        cliente = LocoClient(); cliente.SetTimeout(10.0); cliente.Init()

    def rumbo(nombre):
        """Cuanto ha girado el cuerpo desde el principio y, si se permite, lo corrige."""
        giro = cc.envolver(cc.yaw_de(est.ultimo()[0].imu_state.quaternion) - resumen["yaw_inicial_deg"])
        resumen["fases"].setdefault(nombre, {})["giro_cuerpo_deg"] = round(giro, 2)
        print(f"  [{nombre}] el cuerpo giro {giro:+.1f} grados respecto al inicio", flush=True)
        if cliente is not None and abs(giro) > 2.0:
            fase["n"] = f"corregir_{nombre}"
            err = cc.corregir_rumbo(cliente, est, resumen["yaw_inicial_deg"], print, comprobar=vigilar)
            resumen["fases"][nombre]["error_tras_corregir_deg"] = round(err, 2)

    def medir(nombre):
        e = brazo.error_izq()
        resumen["fases"][nombre] = {"error_izq_deg": round(math.degrees(e), 2),
                                    "piernas_max_rad": round(peor["piernas_rad"], 3),
                                    "inclinacion_max_deg": round(peor["inclinacion_deg"], 2)}
        print(f"  [{nombre}] error brazo izq {math.degrees(e):.1f} grados | piernas se movieron "
              f"{math.degrees(peor['piernas_rad']):.1f} grados como maximo | inclinacion max "
              f"{peor['inclinacion_deg']:.1f} grados", flush=True)
        return e

    salida_rapida = False
    try:
        yaw0 = cc.yaw_de(est.ultimo()[0].imu_state.quaternion)
        resumen["yaw_inicial_deg"] = round(yaw0, 2)
        brazo = cc.Brazo(est, sim=False)
        fase["n"] = "rampa_entrada"
        print(f"1. arm_sdk: peso 0 -> 1 en {cc.T_RAMPA_PESO:.0f} s sosteniendo la postura inicial (kp brazo {cc.KP_BRAZO:.0f})")
        brazo.rampa_peso(1.0, comprobar=vigilar)
        time.sleep(0.5)
        medir("rampa_entrada")
        rumbo("rampa_entrada")

        # (El paso de codo de 3 s se quito: en la prueba 044423 provoco pasos y 1.6
        # grados de giro, y el movimiento lento a la pose ya comprueba que arm_sdk actua.)
        fase["n"] = "a_transporte"
        print(f"3. brazo izquierdo a la pose de transporte ({cc.T_BRAZO:.0f} s)")
        pose = dict(cc.POSE_LLEVAR)
        modo_der = next((x.split("=")[1] for x in sys.argv if x.startswith("--brazo-derecho=")), "atras")
        pose.update(cc.POSES_DER[modo_der])
        resumen["brazo_derecho"] = modo_der
        print(f"   (brazo derecho: {modo_der}; --brazo-derecho=atras|espejo|quieto)")
        brazo.ir_a(pose, cc.T_BRAZO, comprobar=vigilar)
        time.sleep(0.5)
        e = medir("llega_transporte")
        if e > 0.20:
            raise cc.Parada(f"el brazo no sigue la consigna ({math.degrees(e):.0f} grados): arm_sdk sin efecto")
        rumbo("llega_transporte")
        fase["n"] = "sostener"
        print("   sosteniendo 5 s")
        t = time.time()
        while time.time() - t < 5.0:
            vigilar(); time.sleep(0.05)
        medir("sostiene_transporte")
        fase["n"] = "vuelta"
        print(f"4. vuelta a la postura inicial ({cc.T_BRAZO:.0f} s)")
        brazo.ir_a({j: q0[j] for j in cc.IZQ + cc.DER}, cc.T_BRAZO, comprobar=vigilar)
        time.sleep(0.5)
        medir("vuelta")
        rumbo("vuelta")
        resumen["motivo"] = "completado"
    except cc.Parada as ex:
        resumen["motivo"] = str(ex)
        salida_rapida = True
        print(f"\nPARADA: {ex}")
    except KeyboardInterrupt:
        resumen["motivo"] = "Ctrl-C"
        salida_rapida = True
        print("\nCtrl-C")
    finally:
        if brazo is not None:
            fase["n"] = "rampa_salida"
            t_rampa = 2.0 if salida_rapida else cc.T_RAMPA_SALIDA
            print(f"5. arm_sdk: peso -> 0 en {t_rampa:.0f} s")
            desde = brazo.peso
            pasos = int(t_rampa * cc.HZ_BRAZO)
            for k in range(1, pasos + 1):
                with brazo.cerrojo:
                    brazo.peso = desde * (1 - k / pasos)
                time.sleep(1.0 / cc.HZ_BRAZO)
            time.sleep(0.5)
            brazo.parar()
        vivo["si"] = False
        time.sleep(0.05)
        f.close()
        resumen["piernas_max_rad"] = round(peor["piernas_rad"], 3)
        resumen["inclinacion_max_deg"] = round(peor["inclinacion_deg"], 2)
        with open(base + ".json", "w") as fj:
            json.dump(resumen, fj, indent=2, ensure_ascii=False)
        print(f"\nResultado: {resumen['motivo']}. Datos: {base}.csv / .json")


if __name__ == "__main__":
    main()
