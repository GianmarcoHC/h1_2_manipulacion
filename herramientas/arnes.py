"""Hito 0: poner al H1-2 de pie en el arnes por rt/lowcmd (bloque Cuerpo, reto/cuerpo.py), paso a paso.

    ./pc.sh herramientas/arnes.py --sim                       # contra el gemelo (./sim/gemelo.sh abierto)
    ./pc.sh herramientas/arnes.py --sim --operador-auto       # el procedimiento entero solo (prueba)
    ./ejecutar.sh herramientas/arnes.py --robot               # EN EL ROBOT: SIN PROBAR TODAVIA (con el instructor)

Procedimiento (dos personas en el robot: una en la manivela del polipasto y otra en el teclado con el mando):
  0. Robot COLGADO del arnes, pies en el aire, en amortiguacion.
  [t] CONTROLAR: empieza a publicar rt/lowcmd con la postura medida y kp de 0 a 1 (no se mueve) y va en 10 s a la
      postura de pie con los brazos en la POSE DE ESPERA. En el robot, antes pide pasar a Debug (ReleaseMode) si el
      control de Unitree sigue activo. Al terminar tara la carga.
  -   BAJAR el polipasto (en el gemelo: tecla 8 en su ventana, o [-] aqui) hasta que los pies lleven 40-90 %.
  [n] NIVELAR: quieto 2 s, mide el desfase de la IMU (IMU - inclinacion que dan las juntas con los pies planos) y lo
      pone en la referencia del estabilizador. Obligatorio antes de [e].
  [e] DE PIE: enciende el estabilizador de tobillos y pasa el par de sosten de "colgado" a "de pie" en 5 s.
  [b] prueba: lleva el brazo izquierdo adelante (8 s).
  [v] POSE DE ESPERA: brazos en L, por encima de la mesa (8 s). De aqui salen y aqui vuelven los movimientos.
  [p] PRESTAR los brazos al programa del reto (herramientas/nivel1.py), solo de pie y quieto; otra vez [p], o [v],
      los recupera. El cuerpo sigue sosteniendo las piernas. Si el programa calla 2 s, los brazos se DETIENEN donde
      estan y vuelven al operador (reto/brazos.py).
  [c] COLGAR: el par de sosten vuelve a "colgado" y se apaga el estabilizador; despues subir el polipasto.
  ENTER: el SIGUIENTE PASO del procedimiento (t, n, e, b, v, c), con lo que hay que hacer escrito en pantalla.
  [espacio] congelar (sostiene donde esta).  [a] amortiguar (kp 0: cae en la cuerda).
  CONGELADO (espacio, L1, inclinacion, error de seguimiento o LAZO LENTO: < 0.8 x hz pedido 0.5 s) es RECUPERABLE:
      [c] descongela (piernas a la postura de pie, brazos quietos), pies al 40-90 % y ENTER: [n] y [e] otra vez.
      AMORTIGUADO ([a], L2+B, fallo, temperatura, excepcion...) es el FIN: hay que volver a ejecutar.
  [n] y [e] no se aceptan con el lazo lento.
  [q] SALIDA SEGURA (solo colgado: pies < 15 %): lleva los BRAZOS a la POSE DE SOLTAR (abajo, codos 60) y despues
      amortigua: asi, cuando los motores se quedan sin par, los brazos casi no caen. Las piernas no se mueven (al
      soltar cuelgan solas, frenadas). ANTES HAY QUE RETIRAR LA MESA: al bajar, las manos llegan a la altura del
      tablero. Se pide confirmarlo escribiendo SI.
  Las teclas valen en mayuscula o minuscula.
  Si se corta el SSH, el programa SIGUE: congela, y cuando el polipasto lo cuelga (pies < 15 %) amortigua y termina.
  Ctrl+C: el primero congela; el segundo amortigua y sale.
  En el mando: L2+B amortigua, L1 congela.

Cada 0.5 s: fase, Hz del lazo, peor retraso, pitch/roll, carga mandada y estimada, par del estabilizador.
Registro en datos/arnes_<fecha>/registro.csv (50 Hz).
"""
import argparse
import csv
import signal
import json
import math
import os
import select
import shutil
import socket
import sys
import termios
import time
import tty

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config  # noqa: E402
from reto.cuerpo import Cuerpo, NOMBRES  # noqa: E402
from reto.brazos import ServicioBrazos, puerto_de  # noqa: E402


# Asistente: lo que hace ENTER en cada momento y lo que hay que hacer antes
PASOS = [
    ("t", "controlar: el programa toma los motores y va a la postura de pie (robot COLGADO, pies en el aire)"),
    ("n", "nivelar (2 s quieto). ANTES baja el polipasto hasta que los pies lleven 40-90 % (gemelo: tecla 8 en su "
          "ventana) y espera a que el robot este quieto"),
    ("e", "de pie: estabilizador y sosten"),
    ("b", "prueba: brazo izquierdo adelante"),
    ("v", "pose de espera: brazos en L"),
    ("c", "colgar: sosten a 'colgado'. DESPUES sube el polipasto (gemelo: tecla 7), RETIRA LA MESA y sal con q"),
]


class Teclado:
    """Lee teclas sin esperar Enter (terminal en modo cbreak)."""

    def __init__(self, activo=True):
        self.activo = activo and sys.stdin.isatty()
        if self.activo:
            self.fd = sys.stdin.fileno()
            self.antes = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def tecla(self):
        if self.activo and select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None

    def restaurar(self):
        if self.activo:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.antes)

    def preguntar(self, texto):
        """input() normal (con eco y Enter) en medio del modo cbreak."""
        self.restaurar()
        try:
            return input(texto).strip()
        finally:
            if self.activo:
                tty.setcbreak(self.fd)


class Manivela:
    """Manivela simulada del gemelo (puerto UDP). En el robot no existe: el polipasto lo mueve una persona."""

    def __init__(self, puerto):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(0.1)
        self.dir = ("127.0.0.1", puerto)

    def enviar(self, **msg):
        self.s.sendto(json.dumps(msg).encode(), self.dir)
        try:
            return json.loads(self.s.recv(1024))
        except socket.timeout:
            return None


def pasar_a_debug():
    """Robot: si el control de Unitree sigue activo, pide la palabra SOLTAR y llama a ReleaseMode()."""
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
    c = MotionSwitcherClient()
    c.SetTimeout(3.0)
    c.Init()
    for intento in range(3):
        st, res = c.CheckMode()
        nombre = (res or {}).get("name") if st == 0 else "?"
        if st == 0 and not nombre:
            print("Debug: el robot obedece rt/lowcmd.")
            return True
        if intento == 0:
            print(f"Servicio de Unitree activo ('{nombre}'). ReleaseMode() SUELTA LAS PIERNAS: el robot tiene que "
                  f"estar COLGADO, con la persona del mando lista.")
            if input("Escribe SOLTAR para continuar: ").strip() != "SOLTAR":
                return False
        c.ReleaseMode()
        time.sleep(3.0)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int)
    ap.add_argument("--operador-auto", action="store_true", help="solo --sim: hace el procedimiento solo")
    ap.add_argument("--auto-de-pie", type=float, default=3.0,
                    help="--operador-auto: segundos de pie (cuerda floja) antes de mover el brazo (p. ej. para medir la mesa)")
    ap.add_argument("--auto-prestar", type=float, default=0.0,
                    help="--operador-auto: tras la pose de espera, prestar los brazos hasta S segundos (o hasta que el "
                         "programa los devuelva)")
    ap.add_argument("--sincrono", action="store_true",
                    help="solo --sim, con el gemelo --sincrono HZ (el mismo HZ que --hz; sin --hz, el de config: 500): "
                         "el reloj del cuerpo es el de la simulacion, una vuelta por estado. Mas lento, mismo control")
    ap.add_argument("--hz", type=float, help="frecuencia del lazo del cuerpo (por defecto: config; en --sim, 150)")
    args = ap.parse_args()
    if args.operador_auto and not args.sim:
        sys.exit("--operador-auto solo con --sim")
    if args.sincrono and not args.sim:
        sys.exit("--sincrono solo con --sim (el robot real va con su reloj)")

    cfg = config.cargar()
    modo_red = "sim" if args.sim else "robot"
    manivela = None
    if args.sim:
        import yaml
        with open(os.path.join(RAIZ, "sim", "gemelo", "gemelo.yaml")) as f:
            gcfg = yaml.safe_load(f)
        dom = args.dominio if args.dominio is not None else gcfg["dds"]["dominio"]
        manivela = Manivela(gcfg["control_puerto"] + (dom - gcfg["dds"]["dominio"]))

    salida = os.path.join(config.DATOS, "arnes_" + time.strftime("%Y%m%d_%H%M%S") + (f"_sim_d{args.dominio}" if args.sim else ""))
    os.makedirs(salida)
    f_csv = open(os.path.join(salida, "registro.csv"), "w", newline="")
    reg = csv.writer(f_csv)
    reg.writerow(["t", "fase", "pitch_deg", "roll_deg", "carga_mandada", "carga_estimada", "carga_real_sim",
                  "estab", "extra_pitch_Nm", "extra_roll_Nm", "err_max_deg", "err_junta", "hz", "dt_max_ms",
                  # par medido y angulo de caderas (pitch) y rodillas: con esto se revisa la tara en el robot real
                  "tau_cad_izq", "tau_rod_izq", "tau_cad_der", "tau_rod_der",
                  "q_cad_izq", "q_rod_izq", "q_cad_der", "q_rod_der"])

    # En la laptop, Python no llega a 500 Hz y un lazo que lo intenta acapara el interprete (GIL) y deja sin turno
    # a esta consola: en --sim se limita a 150 Hz salvo que se pida otra cosa.
    if args.hz or (args.sim and not args.sincrono):
        cfg["cuerpo"]["hz"] = args.hz or 150
    cuerpo = Cuerpo(modo_red, args.dominio, cfg, sincrono=args.sincrono)
    reloj = cuerpo.reloj                          # de pared; con --sincrono, el de la simulacion
    dom_sim = (args.dominio if args.dominio is not None else 1) if args.sim else None
    servicio = ServicioBrazos(cuerpo, puerto_de(cfg, dom_sim, args.sim), cfg.get("brazos", {}).get("latido_s", 2.0))
    teclado = Teclado(not args.operador_auto)
    if args.sincrono:
        cuerpo.robot.esperar(10.0)                # el reloj sale de rt/lowstate
    fase, t0 = "SIN CONTROL", reloj()
    pose_espera = np.radians(cfg["cuerpo"]["pose_espera_brazos_deg"])
    nivel = None                                  # midiendo el desfase de la IMU: {"t0", "muestras"}
    auto = {"paso": 0, "t": reloj(), "de_pie_s": args.auto_de_pie, "prestar_s": args.auto_prestar,
            "servicio": servicio}
    carga_real = float("nan")
    carga_est = float("nan")
    prox_info = prox_reg = prox_man = prox_est = reloj()
    paso = 0                                      # del asistente (ENTER)
    tarado = False
    aviso_tara = False
    aviso_cuerda = False
    prox_tara = 0.0
    sin_consola = False
    saliendo = False
    k_pendiente = None                            # una tecla que pulsa el operador automatico
    print(__doc__.split("Procedimiento")[1].split("Cada 0.5")[0] if not args.operador_auto else "Operador automatico (gemelo)")
    if not args.operador_auto:
        print(f"\nSiguiente (ENTER): {PASOS[0][1]}")

    def al_cortarse_ssh(*_):
        # El terminal se fue: seguir sosteniendo al robot sin consola (como el equipo anterior)
        nonlocal sin_consola
        sin_consola = True
        sys.stdout = open(os.devnull, "w")
        teclado.activo = False
        if cuerpo.hilo is not None:
            cuerpo.congelar("SSH cortado")
    signal.signal(signal.SIGHUP, al_cortarse_ssh)

    def al_terminar(*_):
        # kill / timeout (SIGTERM): como el segundo Ctrl+C, amortigua y sale guardando el registro. Sin esto el
        # proceso moria sin amortiguar (los motores quedaban sin par de golpe) y sin eventos.csv
        cuerpo.amortiguar("SIGTERM (kill)")
        raise SystemExit(1)
    signal.signal(signal.SIGTERM, al_terminar)

    def piernas_reg():
        e = cuerpo.robot.estado()
        if e is None:
            return [""] * 8
        idx = (1, 3, 7, 9)
        return [f"{e.tau[i]:.2f}" for i in idx] + [f"{math.degrees(e.q[i]):.2f}" for i in idx]

    def lazo_lento_ahora():
        """El lazo va por debajo de lazo_lento_factor x hz pedido: no se nivela ni se pone de pie."""
        hz_min = cuerpo.v["lazo_lento_factor"] * cuerpo.c["hz"]
        if cuerpo.hz_filtrado() < hz_min:
            print(f"\nEl lazo va lento ({cuerpo.hz_filtrado():.0f} Hz, minimo {hz_min:.0f}): de pie el estabilizador "
                  f"oscilaria. Espera a que suba (en la laptop: cierra programas, sin el cargador debil)")
            return True
        return False

    def empezar_nivelar():
        nonlocal fase, nivel
        if lazo_lento_ahora():
            return
        est = carga_real / 100 if not math.isnan(carga_real) else cuerpo.carga_estimada()
        lo, hi = cuerpo.e["carga_min"], cuerpo.e["carga_max"]
        if cuerpo.amortiguado or cuerpo.estab:
            print("\n[n] solo con el robot controlado y el estabilizador apagado (antes de [e])")
        elif cuerpo.en_movimiento():
            print("\nEspera a que termine la postura de pie")
        elif not tarado:
            print("\nFalta la tara: sube el polipasto hasta que los pies queden en el aire (se tara sola)")
        elif not lo <= est <= hi:
            print(f"\nLos pies llevan {est * 100:.0f} %: para nivelar tienen que estar apoyados, entre {lo * 100:.0f} y "
                  f"{hi * 100:.0f} % ({'baja' if est < lo else 'sube'} el polipasto)")
        else:
            nivel = {"t0": reloj(), "muestras": []}
            fase = "NIVELANDO"
            print(f"\n>> Nivelando: {cuerpo.n['t_s']:.0f} s, sin tocar el robot...")

    def atender_nivelar(ahora):
        nonlocal fase, nivel, paso
        m = cuerpo.muestra_nivel()
        if m is not None:
            nivel["muestras"].append(m)
        if ahora - nivel["t0"] < cuerpo.n["t_s"]:
            return
        desfase, texto = cuerpo.evaluar_nivel(nivel["muestras"])
        nivel = None
        if desfase is None:
            fase = "EN POSTURA"
            print(f"\n>> NO nivelado: {texto}. Repite [n]")
            return
        cuerpo.fijar_desfase(desfase)
        fase = "NIVELADO"
        print(f"\n>> Nivelado: {texto}. Referencia del estabilizador: pitch {math.degrees(cuerpo.ref_pitch):.1f}°, "
              f"roll {math.degrees(cuerpo.ref_roll):.1f}°")
        if paso < 2:
            paso = 2
            print(f"Siguiente (ENTER): {PASOS[paso][1]}")

    def orden(k):
        nonlocal fase, paso
        if k == "t" and cuerpo.hilo is None:
            palabra = cfg["seguridad"]["palabra_confirmacion"]
            if args.robot and teclado.preguntar(f"\nEl robot va a moverse. Escribe {palabra} para seguir: ") != palabra:
                print("No se controla.")
                return
            if args.robot and not pasar_a_debug():
                print("\nNo se paso a Debug: no se controla.")
                return
            cuerpo.arrancar()
            time.sleep(cuerpo.c["t_toma_s"])
            cuerpo.ir_a_postura_de_pie(brazos=pose_espera)
            fase = "A LA POSTURA"
            paso = 1
        elif cuerpo.hilo is None:
            print("\nPrimero [t] (controlar)")
        elif cuerpo.congelado and k in ("n", "e", "b", "v"):
            print("\nCONGELADO: primero [c] (descongela y cuelga), o [a] para amortiguar")
        elif k == "e":
            est = carga_real / 100 if not math.isnan(carga_real) else cuerpo.carga_estimada()
            lo, hi = cuerpo.e["carga_min"], cuerpo.e["carga_max"]
            if not lo <= est <= hi:
                print(f"\nLos pies llevan {est * 100:.0f} %: tienen que llevar entre {lo * 100:.0f} y {hi * 100:.0f} % "
                      f"({'baja' if est < lo else 'sube'} el polipasto)")
                return
            if cuerpo.en_movimiento():
                print("\nEspera a que termine la postura de pie")
                return
            if lazo_lento_ahora():
                return
            if not cuerpo.nivelado:
                print("\nPrimero [n] (nivelar): sin el desfase de la IMU el estabilizador inclinaria mal el torso")
                return
            cuerpo.estabilizador(True)
            cuerpo.rampa_carga(1.0)
            fase = "DE PIE"
            paso = 3
        elif k == "n":
            empezar_nivelar()
        elif k == "b":
            if servicio.prestados:
                print("\nBrazos prestados: primero [p] para recuperarlos")
                return
            q = pose_espera.copy()
            q[0] = -0.8                                   # hombro izquierdo adelante (pitch)
            cuerpo.mover_brazos(q, 8.0)
            fase = "BRAZO ADELANTE"
            paso = 4
        elif k == "p":
            if servicio.prestados:
                servicio.prestar(False)
                cuerpo.detener_brazos("el operador recupera los brazos")
                fase = "DE PIE"
                print("\n>> Brazos RECUPERADOS (quietos donde estaban). [v] para la pose de espera")
            elif not (cuerpo.estab and cuerpo.carga >= 1.0) or cuerpo.en_movimiento():
                print("\n[p] solo de pie ([e] hecho) y con los brazos quietos")
            else:
                servicio.prestar(True)
                fase = "BRAZOS PRESTADOS"
                print("\n>> Brazos PRESTADOS al programa del reto. [p] o [v] los recupera; espacio congela todo")
        elif k == "v":
            if servicio.prestados:
                servicio.prestar(False)
                print("\n>> Brazos recuperados del programa del reto")
            cuerpo.mover_brazos(pose_espera, 8.0)
            fase = "POSE DE ESPERA"
            paso = 5
        elif k == "c":
            if servicio.prestados:
                servicio.prestar(False)
                cuerpo.detener_brazos("colgar: el operador recupera los brazos")
            cuerpo.rampa_carga(0.0)
            cuerpo.estabilizador(False)
            if cuerpo.congelado:
                # Tras una parada (espacio, lazo lento, inclinacion...): las piernas vuelven a la postura de pie y los
                # brazos se quedan donde estan. Asi se puede repetir [n] y [e] sin reiniciar el programa
                cuerpo.ir_a_postura_de_pie(brazos=cuerpo.q_obj[13:].copy())
                cuerpo.motivo_parada = ""
                fase = "COLGANDO"
                paso = 1                          # ENTER -> [n]: se repite nivelar y de pie
                print("\n>> Descongelado: piernas a la postura de pie (10 s). Sube el polipasto hasta que los pies "
                      "lleven 40-90 %, espera quieto y sigue con ENTER ([n] y luego [e]); o sube del todo y sal con q")
                return
            fase = "COLGANDO"
            paso = 6
        elif k == " ":
            cuerpo.motivo_parada = "tecla espacio"
            cuerpo.congelar("tecla espacio")
        elif k == "a":
            cuerpo.amortiguar("tecla [a]")
        elif k in ("-", "+") and manivela:
            manivela.enviar(polipasto=-0.01 if k == "-" else 0.01)

    ctrl_c = 0
    try:
        while True:
            try:
                ahora = reloj()
                k = teclado.tecla() or k_pendiente
                k_pendiente = None
                if k:
                    k = k.lower()
                if k in ("\n", "\r"):
                    if paso < len(PASOS):
                        antes = paso
                        orden(PASOS[paso][0])
                        if paso != antes and paso < len(PASOS):
                            print(f"\nSiguiente (ENTER): {PASOS[paso][1]}")
                        elif paso >= len(PASOS):
                            print("\nProcedimiento terminado: cuando el robot cuelgue, q para salir")
                    k = None
                if (cuerpo.hilo is not None and not tarado and fase == "A LA POSTURA" and not cuerpo.en_movimiento()
                        and ahora >= prox_tara):
                    # Tara: colgado, en la postura de pie, la carga estimada es el cero. Si los pies ya tocan el suelo
                    # (polipasto bajo), la tara se comeria ese peso y todo lo de despues estaria mal (el estabilizador
                    # se apagaria creyendo que cuelga): solo se tara si la estimacion sin tara es casi 0. Si no, avisa
                    # y lo vuelve a intentar cada 0.5 s hasta que se suba el polipasto.
                    prox_tara = ahora + 0.5
                    cuerpo.tara = 0.0
                    sin_tara = cuerpo.carga_estimada()
                    # Solo una carga POSITIVA indica pies apoyados; una negativa es desfase del par medido (robot
                    # real colgado: -0.18), y se tara igual mientras no sea absurda (tara_min)
                    if cuerpo.c["tara_min"] <= sin_tara <= cuerpo.c["tara_max"]:
                        cuerpo.tarar()
                        tarado = True
                        fase = "EN POSTURA"
                        print("\n>> Postura de pie lista y carga tarada. Ahora baja el polipasto.")
                    elif not aviso_tara:
                        aviso_tara = True
                        cuerpo.evento(f"tara rechazada: carga sin tara {sin_tara:+.2f}")
                        if sin_tara < cuerpo.c["tara_min"]:
                            print(f"\n>> NO SE PUEDE TARAR: la carga estimada colgado es {sin_tara * 100:.0f} % (minimo "
                                  f"{cuerpo.c['tara_min'] * 100:.0f} %): el par medido no cuadra con el modelo. "
                                  f"Revisa que este COLGADO y quieto; si sigue, [q] y revisar el registro.")
                        else:
                            print(f"\n>> NO SE PUEDE TARAR: los pies parecen cargar ya {sin_tara * 100:.0f} % (maximo "
                                  f"{cuerpo.c['tara_max'] * 100:.0f} %). SUBE EL POLIPASTO hasta que los pies queden en "
                                  f"el aire (gemelo: tecla 7, o Retroceso para reiniciarlo). Se tara solo cuando cuelgue.")
                servicio.atender(cuerpo.estab and cuerpo.carga >= 1.0 and not cuerpo.congelado)
                while servicio.mensajes:
                    print("\n>> " + servicio.mensajes.pop(0))
                    if fase == "BRAZOS PRESTADOS":
                        fase = "DE PIE"
                if nivel is not None:
                    atender_nivelar(ahora)
                if sin_consola and cuerpo.hilo is not None and carga_est < cuerpo.c["carga_salir"]:
                    cuerpo.evento("SSH cortado y robot colgado: fin")
                    break
                if saliendo and not cuerpo.en_movimiento():
                    break                         # en la postura colgada: parar() amortigua y deja de publicar
                if k == "q":
                    if cuerpo.hilo is None or cuerpo.amortiguado:
                        break
                    est = cuerpo.carga_estimada()
                    if cuerpo.carga >= 0.05 or est >= cuerpo.c["carga_salir"]:
                        print(f"\n[q] solo colgado: primero [c] y subir el polipasto hasta que los pies lleven "
                              f"< {cuerpo.c['carga_salir'] * 100:.0f} % (ahora {est * 100:.0f} %). O [a] para amortiguar")
                    elif not saliendo and not args.operador_auto and teclado.preguntar(
                            "\nLos brazos van a BAJAR a la altura de la mesa. ¿MESA RETIRADA? Escribe SI para seguir: "
                            ).upper() != "SI":
                        print("No se sale: retira la mesa y vuelve a pulsar q")
                    elif not saliendo:
                        cuerpo.mover_brazos(np.radians(cfg["cuerpo"]["pose_soltar_brazos_deg"]), cuerpo.c["t_postura_s"])
                        cuerpo.evento("salida segura: brazos a la pose de soltar")
                        fase = "SALIDA SEGURA"
                        print("\n>> Salida segura: brazos a la pose de soltar (10 s), luego amortigua y sale.")
                        saliendo = True
                elif k:
                    orden(k)
                if manivela and ahora >= prox_man:
                    r = manivela.enviar(leer=1)
                    if r:
                        carga_real = r["carga_pies"]
                    prox_man = ahora + 0.2
                if cuerpo.hilo is not None and ahora >= prox_est:
                    carga_est = cuerpo.carga_estimada()
                    prox_est = ahora + 0.5
                    # De pie, la cuerda empieza a llevar peso: alguien subio el polipasto. Con la cuerda a medias el
                    # estabilizador pelea contra ella (el integral se congela) y el robot puede rebotar.
                    if cuerpo.estab and cuerpo.carga >= 1.0 and carga_est < cuerpo.e["aviso_cuerda"]:
                        if not aviso_cuerda:
                            aviso_cuerda = True
                            print(f"\n>> OJO: la cuerda lleva peso (pies {carga_est * 100:.0f} %). De pie NO se sube el "
                                  f"polipasto: para colgar, primero [c] y despues subir")
                    elif carga_est >= cuerpo.e["integral_carga_min"]:
                        aviso_cuerda = False
                if args.operador_auto and not saliendo:
                    fin = operador_auto(auto, cuerpo, manivela, carga_real, orden, ahora)
                    if fin == "q":
                        k_pendiente = "q"         # pasa por la misma comprobacion que la tecla q
                if cuerpo.congelado and not cuerpo.amortiguado and fase != "CONGELADO":
                    fase = "CONGELADO"
                    print(f"\n*** CONGELADO ({cuerpo.motivo_parada or 'parada'}). Sostiene donde esta. Para seguir: [c] "
                          f"(colgar; descongela), polipasto con los pies al 40-90 %, y [n] y [e] otra vez. "
                          f"[a] amortigua (fin)")
                if cuerpo.amortiguado and fase != "AMORTIGUADO":
                    fase = "AMORTIGUADO"
                    print(f"\n*** AMORTIGUADO ({cuerpo.motivo_parada})")
                u = cuerpo.ultimo
                if u and ahora >= prox_reg:
                    reg.writerow([f"{ahora - t0:.3f}", fase, f"{math.degrees(u['pitch']):.3f}", f"{math.degrees(u['roll']):.3f}",
                                  f"{u['carga']:.3f}", f"{carga_est:.3f}", f"{carga_real:.1f}", int(u["estab"]),
                                  f"{u['extra_pitch']:.2f}", f"{u['extra_roll']:.2f}", f"{math.degrees(u['err_max']):.2f}",
                                  NOMBRES[u.get("err_junta", 0)], f"{cuerpo.hz:.0f}", f"{cuerpo.dt_max * 1000:.1f}"] + piernas_reg())
                    prox_reg = ahora + 0.02
                if ahora >= prox_info:
                    real = f" real {carga_real:.0f}%" if not math.isnan(carga_real) else ""
                    if u:
                        linea = (f"{ahora - t0:6.1f}s {fase:14s} {cuerpo.hz:3.0f}Hz pitch {math.degrees(u['pitch']):5.1f} "
                                 f"roll {math.degrees(u['roll']):5.1f} carga {u['carga'] * 100:3.0f}/{carga_est * 100:3.0f}%"
                                 f"{real} estab {u['extra_pitch']:5.1f}Nm")
                        if getattr(cuerpo, "tmax", None) is not None:
                            aviso = "  <<< CALIENTE: COLGAR" if cuerpo.tmax >= cuerpo.temp_falla - 5 else ""
                            linea += f" T {cuerpo.tmax}C {cuerpo.tmax_junta}{aviso}"
                    else:
                        linea = f"{ahora - t0:6.1f}s {fase:14s}{real}"
                    # Una sola linea que se reescribe: si es mas ancha que la terminal, se partiria y \r solo
                    # volveria al comienzo del ultimo trozo (asi salian muchas lineas)
                    ancho = shutil.get_terminal_size((100, 20)).columns - 1
                    print("\r" + linea[:ancho] + "\033[K", end="", flush=True)
                    prox_info = ahora + 0.5
                time.sleep(0.01)
            except KeyboardInterrupt:
                # Primer Ctrl+C: congela (sostiene donde esta). Segundo: amortigua y sale (cae en la cuerda).
                ctrl_c += 1
                if ctrl_c == 1 and cuerpo.hilo is not None and not cuerpo.amortiguado:
                    cuerpo.congelar("Ctrl+C")
                    fase = "CONGELADO"
                    print("\n*** CONGELADO (Ctrl+C otra vez: amortiguar y salir)")
                else:
                    cuerpo.amortiguar("Ctrl+C")
                    time.sleep(0.3)
                    break
    finally:
        teclado.restaurar()
        servicio.cerrar()
        cuerpo.parar()
        f_csv.close()
        with open(os.path.join(salida, "eventos.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "evento"])
            for te, texto in cuerpo.eventos:
                w.writerow([f"{te - t0:.3f}", texto])
        print(f"\nRegistro en {salida}")


def operador_auto(a, cuerpo, manivela, carga_real, orden, ahora):
    """Procedimiento entero en el gemelo. Devuelve True al terminar."""
    t = ahora - a["t"]
    p = a["paso"]
    if cuerpo.congelado:                                       # tras una parada no sigue solo
        return None

    def siguiente():
        a["paso"] += 1
        a["t"] = ahora
        print(f"\n[auto] paso {a['paso']}", flush=True)

    if p == 0:
        orden("t"); siguiente()
    elif p == 1 and t > cuerpo.c["t_postura_s"] + 1:          # postura de pie hecha: bajar el polipasto
        siguiente()
    elif p == 2:                                               # bajar 1 cm cada 0.3 s hasta el 60 %
        if carga_real >= 60:
            siguiente()
        elif t > 0.3:
            manivela.enviar(polipasto=-0.01)
            a["t"] = ahora
    elif p == 3 and t > 2:                                     # quieto: nivelar (reintenta si no sale) y de pie
        if cuerpo.nivelado:
            orden("e"); siguiente()
        elif ahora - a.get("t_nivelar", 0) > cuerpo.n["t_s"] + 1:
            orden("n")
            a["t_nivelar"] = ahora
    elif p == 4 and t > cuerpo.c["t_carga_s"] + 2:            # de pie: aflojar la cuerda 6 cm mas
        if t > cuerpo.c["t_carga_s"] + 2 + 0.3 * 6:
            siguiente()
        elif int((t - cuerpo.c["t_carga_s"] - 2) / 0.3) > a.get("bajados", 0):
            manivela.enviar(polipasto=-0.01)
            a["bajados"] = a.get("bajados", 0) + 1
    elif p == 5 and t > a.get("de_pie_s", 3.0):
        orden("b"); siguiente()
    elif p == 6 and t > 10:
        orden("v"); siguiente()
    elif p == 7 and t > 10 and a.get("prestar_s") and not a.get("prestado_hecho"):
        srv = a["servicio"]
        if not srv.prestados and not srv.devueltos and not a.get("prestado_t"):
            orden("p")
            a["prestado_t"] = ahora
        elif srv.devueltos or not srv.prestados or ahora - a["prestado_t"] > a["prestar_s"]:
            if srv.prestados:
                orden("p")                                     # tiempo agotado: recuperar
            orden("v")
            a["prestado_hecho"] = True
            a["t"] = ahora
    elif p == 7 and t > 10:
        manivela.enviar(polipasto=0.06)                       # tensar la cuerda otra vez
        siguiente()
    elif p == 8 and t > 2:
        orden("c"); siguiente()
    elif p == 9 and t > cuerpo.c["t_carga_s"] + 1:
        if carga_real <= 2:
            siguiente()
        elif t > cuerpo.c["t_carga_s"] + 1 + 0.3 * (a.get("subidos", 0) + 1):
            manivela.enviar(polipasto=0.01)
            a["subidos"] = a.get("subidos", 0) + 1
    elif p == 10 and t > 2:
        return "q"
    return False


if __name__ == "__main__":
    main()
