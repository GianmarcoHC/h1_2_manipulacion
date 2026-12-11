"""Probar el agarre de un objeto SOLO CON LA MANO (no mueve el brazo): para elegir el agarre real de cada objeto.

    ./ejecutar.sh herramientas/probar_agarre.py --robot --mano izquierda --objeto cubo
    ./ejecutar.sh herramientas/probar_agarre.py --robot --mano derecha --objeto cilindro --fuerza 150,150,150,150,300,300
    ./pc.sh herramientas/probar_agarre.py --sim --mano izquierda --objeto esfera          # gemelo (sin objeto)

1. La mano toma la PREFORMA del agarre de ese objeto (tabla nivel2.objetos; la derecha, agarre_derecha), con su
   FORCE_SET escrito antes (PDF §5).
2. Tu le pones el objeto en la mano, en la postura en que lo cogeria el robot, y pulsas Enter.
3. La mano CIERRA (como en el nivel 2) y se ve en vivo: angulo y fuerza de cada dedo, y si el programa lo daria por
   AGARRADO (la comprobacion del nivel 2: pulgar y >= 2 dedos parados lejos de cerrado con fuerza; la derecha, >= 1 dedo).
   Tira suavemente del objeto: si resbala, la fuerza o la postura no valen.
4. Enter: abre. Se repite con otro objeto o otra fuerza. 'q' + Enter: sale.
Cada prueba se guarda en datos/agarre_<fecha>/pruebas.csv (objeto, mano, fuerzas pedidas, angulos y fuerzas medidos,
agarrado si/no, nota que escribas). PDF §6.4.2 (FORCE_SET frente a la fuerza real: poner el objeto sobre la bascula y
cerrar) y §6.4.3 (como se sabe que el objeto esta entre los dedos).

No mueve el brazo: se puede usar con el robot colgado (arnes.py sin [t], o amortiguado). Las manos por Modbus.
"""
import argparse
import csv
import os
import select
import sys
import time

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import agarre, config  # noqa: E402
from reto.mano import FORCE_ACT, Mano, con_signo  # noqa: E402


def leer(m):
    ang = np.array(m.estado().angulo, float)
    f = np.array(con_signo(m._leer(FORCE_ACT, 6)), float)
    return ang, f


def comprobar(ang, f, k, vacio=None, fuerza=None):
    """El dedo tiene algo: parado lejos de donde se para en vacio (o de 0 sin calibracion) y con fuerza; o, en su
    tope de vacio, apretando mas de la mitad de su FORCE_SET por encima de su residuo (el pulgar como tope fijo)."""
    if vacio:
        tope, res = vacio["tope"], vacio["residuo_gf"]
        fz = np.broadcast_to(np.asarray(fuerza, float), (6,))
        # Los DEDOS (0-3): basta pararse lejos de su tope de vacio (robot 11 dic: cubo bien cogido, medio e indice a
        # 13-17 gf; el indice real BAJA al tocar). El pulgar, tambien con fuerza
        sin_f = k.get("dedos_sin_fuerza", True)
        con = [((ang[i] > tope[i] + k.get("margen_tope", 40)) and (f[i] > k["fuerza_min_gf"] or (sin_f and i < 4)))
               or (f[i] - res[i] > 0.5 * fz[i]) for i in range(5)]
    else:
        con = [(ang[i] > k["angulo_min"]) and (f[i] > k["fuerza_min_gf"]) for i in range(5)]
    con[4] = con[4] and f[4] > k.get("fuerza_pulgar_min_gf", 0)      # el pulgar, apretando de verdad
    return (con[4] or not k.get("pulgar", True)) and sum(con[:4]) >= k["dedos_min"], sum(con[:4]), con[4]


def linea():
    """Enter (sin bloquear): el texto escrito o None."""
    if select.select([sys.stdin], [], [], 0.0)[0]:
        return sys.stdin.readline().strip()
    return None


def calibrar_vacio(m, a, ag, fuerza, c):
    """Cierra 3 veces en el AIRE (sin objeto) con la preforma, el cierre, la fuerza y la velocidad de ese objeto: el
    angulo donde se para cada dedo (tope) y su fuerza (residuo). Equipo anterior (robot, nov 2026): con el pulgar
    enfrente, el indice choca con su punta y se para a ~450-500 con ~200 gf: sin esto, 'lleno' sin objeto."""
    import json
    input("CALIBRAR EN VACIO: la mano cerrara 3 veces en el aire. Que no haya nada entre los dedos. Enter: ")
    angs, fs = [], []
    for k in range(3):
        m.preforma(ag["preforma"], fuerza, 1000)
        time.sleep(2.5)
        for fase in ag.get("fases_cierre") or []:
            m.preforma([int(v) for v in fase], fuerza, ag.get("velocidad_cerrar", c["velocidad_cerrar"]))
            time.sleep(ag.get("t_fase_s", 1.2))
        m.preforma(ag["cerrar"], fuerza, ag.get("velocidad_cerrar", c["velocidad_cerrar"]))
        prev, t_fin = None, time.time() + c["t_cerrar_max_s"]
        while time.time() < t_fin:
            time.sleep(0.3)
            ang, f = leer(m)
            if prev is not None and np.max(np.abs(ang - prev)) <= 6:
                break
            prev = ang
        angs.append(ang)
        fs.append(f)
        print(f"  cierre {k + 1}: angulos {ang.astype(int).tolist()}  fuerzas {f.astype(int).tolist()} gf")
    m.preforma([1000] * 6, 300, 500)
    ruta = os.path.join(config.DATOS, "manos_vacio.json")
    cal = json.load(open(ruta)) if os.path.exists(ruta) else {}
    clave = ",".join(str(v) for v in ag["cerrar"])
    cal.setdefault(a.mano, {})[clave] = {"tope": np.max(angs, axis=0).round().tolist(),
                                          "residuo_gf": np.max(fs, axis=0).round().tolist(),
                                          "objeto": a.objeto, "fecha": time.strftime("%Y-%m-%d %H:%M")}
    json.dump(cal, open(ruta, "w"), indent=1)
    print(f"Guardado en {ruta} (mano {a.mano}, cierre {clave}): tope {cal[a.mano][clave]['tope']}, residuo "
          f"{cal[a.mano][clave]['residuo_gf']} gf")
    m.cerrar()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--mano", choices=("izquierda", "derecha"), required=True)
    ap.add_argument("--objeto", required=True, help="nombre de la tabla nivel2.objetos")
    ap.add_argument("--fuerza", help="FORCE_SET de los 6 DOF, p. ej. 150,150,150,150,300,300 (por defecto el de la tabla)")
    ap.add_argument("--vacio", action="store_true", help="CALIBRAR el cierre en vacio (sin objeto): donde se para cada dedo "
                    "y su fuerza ahi, con el cierre de ese objeto; se guarda en datos/manos_vacio.json (nivel2 lo usa)")
    a = ap.parse_args()
    cfg = config.cargar()
    c = cfg["nivel2"]
    if a.objeto not in c["objetos"]:
        sys.exit(f"objeto {a.objeto!r} no esta en nivel2.objetos ({', '.join(c['objetos'])})")
    ag = agarre.agarre_de(c["objetos"][a.objeto], a.mano)["agarre"]
    fuerza = [int(v) for v in a.fuerza.split(",")] if a.fuerza else ag["fuerza_gf"]
    k = c.get("comprobacion_derecha") if a.mano == "derecha" and c.get("comprobacion_derecha") else c["comprobacion"]
    m = Mano(a.mano, sim=a.sim, dominio=a.dominio)
    if not m.conectar():
        sys.exit(f"sin la mano {a.mano} ({m.ip}:{m.puerto})")
    if a.vacio:
        return calibrar_vacio(m, a, ag, fuerza, c)
    salida = os.path.join(config.DATOS, "agarre_" + time.strftime("%Y%m%d_%H%M%S") + ("_sim" if a.sim else ""))
    os.makedirs(salida)
    f_csv = open(os.path.join(salida, "pruebas.csv"), "w", newline="")
    w = csv.writer(f_csv)
    w.writerow(["t", "objeto", "mano", "force_set"] + [f"ang_{i}" for i in range(6)] + [f"fuerza_{i}_gf" for i in range(6)]
               + ["agarrado", "nota"])
    import json
    ruta_v = os.path.join(config.DATOS, "manos_vacio.json")
    vacio_cal = (json.load(open(ruta_v)).get(a.mano, {}).get(",".join(str(v) for v in ag["cerrar"]))
                 if os.path.exists(ruta_v) else None)
    print(f"Mano {a.mano}, objeto {a.objeto}: preforma {ag['preforma']}, cerrar {ag['cerrar']}, FORCE_SET {fuerza}; "
          f"calibracion en vacio: {'SI' if vacio_cal else 'no (usar --vacio antes)'}")
    try:
        while True:
            m.preforma(ag["preforma"], fuerza, 500)
            input("\nMano en PREFORMA. Pon el objeto en la mano y pulsa Enter para CERRAR (Ctrl+C sale): ")
            for fase in ag.get("fases_cierre") or []:        # cierre por fases (esfera: el menique primero)
                m.preforma([int(v) for v in fase], fuerza, 1000)
                time.sleep(ag.get("t_fase_s", 1.2))
            m.preforma(ag["cerrar"], fuerza, 1000)
            print("Cerrando. En vivo (Enter para ABRIR; escribe una nota antes del Enter si quieres):")
            t0, nota = time.time(), None
            while nota is None:
                ang, f = leer(m)
                ok, nd, pul = comprobar(ang, f, k, vacio_cal, fuerza)
                print(f"\r  angulos {ang.astype(int).tolist()}  fuerzas {f.astype(int).tolist()} gf  -> "
                      f"{'AGARRADO' if ok else 'no      '} (pulgar {'si' if pul else 'no'}, {nd} dedos)\033[K", end="", flush=True)
                nota = linea()
                time.sleep(0.1)
            w.writerow([round(time.time() - t0, 2), a.objeto, a.mano, fuerza] + ang.astype(int).tolist()
                       + f.astype(int).tolist() + [int(ok), nota])
            f_csv.flush()
            print(f"\n  Guardado: {'AGARRADO' if ok else 'NO agarrado'}; fuerza max {int(f.max())} gf (FORCE_SET {max(fuerza)})")
            m.preforma(ag["abrir"], fuerza, 500)
            if input("Abierta. Enter para otra prueba, 'q' + Enter para salir: ").strip().lower() == "q":
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        try:
            m.preforma([1000] * 6, 300, 500)
            m.cerrar()
        except Exception:  # noqa: BLE001
            pass
        f_csv.close()
        print(f"\nMano abierta. Pruebas en {salida}/pruebas.csv")


if __name__ == "__main__":
    main()
