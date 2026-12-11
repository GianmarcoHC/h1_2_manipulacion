"""Nivel 1 (PDF §4): tocar las cuatro dianas con la yema del indice, detectando el contacto con la propia mano.

Necesita el cuerpo de pie con los BRAZOS PRESTADOS (herramientas/arnes.py, tecla [p]), el servidor de camara y
las manos. En el gemelo:

    ./sim/gemelo.sh --escena dianas --semilla 3 --imperfecciones robot_real --mesa -5.5 0 0 --hz-lowstate 100 --sincrono 100
    ./camara.sh sim --gemelo --escena dianas --semilla 3 --imperfecciones robot_real --mesa -5.5 0 0
    ./pc.sh herramientas/arnes.py --sim --sincrono --hz 100          # Hito 0 hasta [e] de pie y [v]; luego [p] (prestar)
    ./pc.sh herramientas/nivel1.py --sim --camara referencia
    ./pc.sh herramientas/nivel1.py --sim --solo-plan      # ver y planificar, sin mover nada
    ./pc.sh herramientas/nivel1.py --sim --simular-giro 30    # Hito 3: a los 30 s, giro simulado -> salida segura
    ./pc.sh herramientas/nivel1.py --sim --probar-mano derecha    # solo la mano: tactil y fuerza en vivo

Pasos:
  1. Mira: N fotogramas con los brazos en la pose de espera; dianas en el torso (reto/dianas.py) con la pose de la
     camara (--camara: nominal, referencia, provisional; en el Hito 2, la calibracion).
  2. Planifica cada diana (reto/tocar.py): mano de su lado (o la otra si no llega), orientacion del indice, bajada
     en recta comprobada contra el modelo y la mesa medida (reto/choques.py). La que no tiene plan se salta.
  3. Para cada diana: la mano en "senalar" (FORCE_SET antes), va a `alto` sobre la diana (8 s), toma el reposo del
     tactil, baja en recta (8 s) leyendo el tactil y la fuerza del indice; al tocar, DETIENE; anota; sube.
  4. Brazos a la pose de espera, manos abiertas, devuelve los brazos.
Vigilancia en cada paso: si el cuerpo esta congelado o amortiguado, o la fuerza pasa de fuerza_max_gf, para.
Ctrl+C: detiene los brazos donde estan y los devuelve (el operador decide).

Registro en datos/nivel1_<fecha>/: imagen con las dianas, plan.json, registro.csv (tactil y fuerza a ~50 Hz) y
resumen.json. En el gemelo anade la verdad: donde toco la yema, la fuerza maxima y el error a cada diana.
"""
import argparse
import csv
import json
import math
import os
import socket
import sys
import threading
import time
from contextlib import contextmanager

import cv2
import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
from reto import config, dianas, mesa, tocar  # noqa: E402
from reto.brazos import ClienteBrazos, puerto_de  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.mano import ABIERTA, SENALAR, Mano, con_signo, conectadas, FORCE_ACT  # noqa: E402
from reto.supervisor import SalidaSegura, Supervisor  # noqa: E402

LADOS = ("izquierda", "derecha")


class Parar(Exception):
    pass


class Programa:
    def __init__(self, args):
        self.args = args
        self.cfg = config.cargar()
        self.c = self.cfg["nivel1"]
        self.salida = os.path.join(config.DATOS, "nivel1_" + time.strftime("%Y%m%d_%H%M%S") + (f"_sim_d{args.dominio}" if args.sim else ""))
        os.makedirs(self.salida)
        self.t0 = time.monotonic()
        self.f_reg = open(os.path.join(self.salida, "registro.csv"), "w", newline="")
        self.reg = csv.writer(self.f_reg)
        self.reg.writerow(["t", "fase", "diana", "lado", "tactil_max", "tactil_suma", "fuerza_indice_gf",
                           "seguimiento_deg", "contacto"])
        self.eventos = []
        self.brazos = None
        self.manos = {}
        self.sup = None                                   # Hito 3: vigilante y salida segura
        self.movido = False                               # algo se movio (manos o brazos): con error, salida segura
        self.fase, self.lado_activo = "", None
        self.cin = None

    def evento(self, texto):
        t = time.monotonic() - self.t0
        self.eventos.append((round(t, 3), texto))
        print(f"[{t:6.1f}s] {texto}", flush=True)

    # --- cuerpo ----------------------------------------------------------------------------------------------
    def corregir_retraso(self, i, lado, bajada):
        """Robot 10-11 dic: quieto sobre la diana, el brazo real se queda 1-4 cm atras de la consigna (peso y friccion
        con kp bajo; la yema MEDIDA lo dice). Se mide ese error en la punta del indice (consigna - medida), se pasa a
        juntas con la jacobiana (minimos cuadrados amortiguados) y se suma a la consigna de arriba y a toda la bajada:
        la mano real llega donde debe. Una vez por diana; si el error es raro (> max) no se toca nada."""
        c = self.c
        e = self.estado()
        sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
        q_obj, q_med = np.array(e["q_obj"])[sl], np.array(e["q_med"])[sl]
        err = (self.cin.fk(lado, q_obj, punto="indice").translation - self.cin.fk(lado, q_med, punto="indice").translation)
        n_err = float(np.linalg.norm(err))
        if n_err < c.get("retraso_min_m", 0.004) or n_err > c.get("retraso_max_m", 0.06):
            self.evento(f"diana {i}: retraso del brazo {n_err * 100:.1f} cm: no se corrige")
            return bajada
        y0 = self.cin.fk(lado, q_obj, punto="indice").translation

        def dq_para(q):
            """juntas que mueven la yema `err` (cartesiano) desde la postura q (jacobiana numerica, amortiguada)"""
            h, J = 1e-4, np.zeros((3, 7))
            yq = self.cin.fk(lado, q, punto="indice").translation
            for k in range(7):
                dqk = np.zeros(7)
                dqk[k] = h
                J[:, k] = (self.cin.fk(lado, q + dqk, punto="indice").translation - yq) / h
            return np.clip(J.T @ np.linalg.solve(J @ J.T + 0.02 ** 2 * np.eye(3), err), -0.15, 0.15)
        dq = dq_para(q_obj)
        T = self.mover(self.q14(lado, q_obj + dq), c.get("t_corregir_s", 8.0),
                       f"diana {i}: corrige el retraso del brazo ({err[0] * 100:+.1f}, {err[1] * 100:+.1f}, "
                       f"{err[2] * 100:+.1f} cm)")
        self.esperar_quieto(T)
        time.sleep(0.5)
        e2 = self.estado()
        q_med2 = np.array(e2["q_med"])[sl]
        res = (y0 - self.cin.fk(lado, q_med2, punto="indice").translation) * 100
        self.evento(f"diana {i}: tras corregir, la yema medida a ({res[0]:+.1f}, {res[1]:+.1f}, {res[2]:+.1f}) cm del objetivo")
        # Cada punto de la bajada con SU correccion (la misma en cartesiano): con un dq fijo la bajada salia en diagonal
        # (robot 11 dic)
        return [np.asarray(q, float) + dq_para(np.asarray(q, float)) for q in bajada]

    def pausa_regla(self, i, d, lado):
        """--pausa-arriba (calibracion mano-ojo, robot 10 dic): la mano quieta sobre la diana; el operador mide con una
        regla donde esta la YEMA del indice respecto del centro de la cruz y a que altura de la mesa. Se compara con
        lo que creen el modelo (angulos medidos) y la camara. No mueve nada (solo latido)."""
        e = self.estado()
        sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
        y_med = self.cin.fk(lado, np.array(e["q_med"])[sl], punto="indice").translation
        y_obj = self.cin.fk(lado, np.array(e["q_obj"])[sl], punto="indice").translation
        n, z0 = getattr(self, "plano_mesa", ((0.0, 0.0, 1.0), float("nan")))
        h_mod = float(np.dot(n, y_med) - z0 * n[2])
        dd = (y_med - np.asarray(d.p, float)) * 100
        print(f"\n=== PAUSA diana {i} ({lado}). Segun el modelo (angulos medidos) la yema esta a dx {dd[0]:+.1f} cm "
              f"(+ = mas lejos del robot), dy {dd[1]:+.1f} cm (+ = a la izquierda del robot) del centro de la cruz y "
              f"{h_mod * 100:.1f} cm sobre la mesa (consigna: {(y_obj - y_med)[2] * 100:+.1f} cm mas arriba).")
        with self.latiendo(600.0):
            txt = input("Mide con la regla la YEMA respecto del centro de la cruz: 'dx dy altura' en cm (dx + = mas "
                        "lejos del robot, dy + = a la izquierda del robot, altura sobre la mesa), o Enter para no "
                        "medir: ").strip()
        r = {"modelo_cm": [round(float(v), 1) for v in dd[:2]] + [round(h_mod * 100, 1)],
             "yema_med": [float(v) for v in y_med], "yema_obj": [float(v) for v in y_obj]}
        try:
            r["regla_cm"] = [float(v) for v in txt.replace(",", ".").split()][:3] if txt else None
        except ValueError:
            r["regla_cm"] = None
            self.evento(f"diana {i}: no entendi {txt!r}; sin medida")
        self.evento(f"diana {i}: PAUSA: modelo {r['modelo_cm']} cm, regla {r['regla_cm']} cm")
        return r

    def estado(self):
        e = self.brazos.estado()
        if e.get("congelado") or e.get("amortiguado"):
            raise Parar("el cuerpo esta congelado o amortiguado")
        if not e.get("prestados"):
            raise Parar("los brazos ya no estan prestados (el operador los recupero o el programa callo)")
        return e

    def esperar_quieto(self, T, vigilar=None):
        """Espera a que el cuerpo termine el movimiento (latido cada 0.1 s). vigilar(): True para cortar."""
        limite = 4.0 * T + 3.0
        # En el gemelo el limite se cuenta con el reloj del CUERPO (el simulado): con la ventana del gemelo, la camara
        # virtual y el visor a la vez la simulacion puede ir al 17 % del tiempo real, y con el reloj de pared cada
        # bajada se cortaba antes de llegar a la mesa ("SIN CONTACTO (tiempo)", 8 dic). Por si el reloj se para, un
        # tope de pared 20 veces mayor. En el robot, el reloj de pared, como siempre.
        r0 = self.estado().get("reloj") if self.args.sim else None
        t_fin = time.monotonic() + limite * (20.0 if r0 is not None else 1.0)
        while time.monotonic() < t_fin:
            if self.sup is not None:
                self.sup.comprobar(self.fase, self.lado_activo)
            e = self.estado()
            if vigilar is not None and vigilar():
                return "cortado"
            if not e["moviendo"]:
                return "terminado"
            if r0 is not None and e.get("reloj") is not None and e["reloj"] - r0 > limite:
                return "tiempo"
            time.sleep(0.02 if vigilar else 0.1)
        return "tiempo"

    def mover(self, q14, T, texto):
        self.movido = True
        r = self.brazos.mover(q14, T)
        if not r.get("ok"):
            raise Parar(f"el cuerpo no acepta el movimiento ({texto}): {r.get('error')}")
        self.evento(f"{texto} ({r['duracion']:.1f} s)")
        return r["duracion"]

    def camino(self, qs14, T, texto):
        self.movido = True
        r = self.brazos.camino(qs14, T)
        if not r.get("ok"):
            raise Parar(f"el cuerpo no acepta el camino ({texto}): {r.get('error')}")
        self.evento(f"{texto} ({r['duracion']:.1f} s)")
        return r["duracion"]

    def latido(self):
        """Latido al cuerpo, como mucho cada 0.3 s (planificando o esperando a las manos)."""
        if self.brazos is None or self.args.solo_plan:
            return
        ahora = time.monotonic()
        if ahora - getattr(self, "_t_latido", 0.0) >= 0.3:
            self._t_latido = ahora
            self.brazos.latido()
            if self.sup is not None and self.sup.ref is not None:
                self.sup.comprobar(self.fase or "esperando", self.lado_activo)

    @contextmanager
    def latiendo(self, max_s=30.0):
        """Latido desde otro hilo mientras el programa calcula (percepcion, planificacion), como mucho max_s: si el
        calculo se cuelga, el latido se acaba y el cuerpo recupera los brazos igual."""
        if self.brazos is None or self.args.solo_plan:
            yield
            return
        cli = ClienteBrazos(self.brazos.dir[1])           # su propio socket (no se cruzan las respuestas)
        parar = threading.Event()

        def latir():
            t0 = time.monotonic()
            while not parar.wait(0.4) and time.monotonic() - t0 < max_s:
                try:
                    cli.latido()
                except IOError:
                    pass
        h = threading.Thread(target=latir, daemon=True)
        h.start()
        try:
            yield
        finally:
            parar.set()
            h.join(1.0)

    # --- mano ------------------------------------------------------------------------------------------------
    def leer_mano(self, lado):
        m = self.manos[lado]
        punta, yema = m.tactil_indice()
        f6 = np.array(con_signo(m._leer(FORCE_ACT, 6)), float)
        self.f6_ultimo = f6                       # los 6 dedos: un dedo DOBLADO que toca la mesa tambien es contacto
        return np.concatenate([punta, yema]), float(f6[3])

    def reposo_mano(self, lado, n=10):
        ts, fs, f6s = [], [], []
        for _ in range(n):
            t, f = self.leer_mano(lado)
            self.latido()
            ts.append(t)
            fs.append(f)
            f6s.append(self.f6_ultimo)
            time.sleep(0.02)
        self.f6_base = np.mean(f6s, axis=0)
        return np.mean(ts, axis=0), float(np.mean(fs))

    # --- programa --------------------------------------------------------------------------------------------
    def conectar(self):
        a = self.args
        self.brazos = ClienteBrazos(puerto_de(self.cfg, a.dominio if a.sim else None, a.sim))
        e = self.brazos.pedir(intentos=10, orden="estado")   # ~5 s: arnes puede tardar en atender
        self.evento(f"cuerpo: prestados {e['prestados']}, de pie {e['de_pie']}, congelado {e['congelado']}")
        if not a.solo_plan and not (e["prestados"] and e["de_pie"]):
            raise Parar("hace falta el robot DE PIE con los brazos PRESTADOS (arnes.py: [e], [v] y [p])")
        self.q_espera = np.radians(self.cfg["cuerpo"]["pose_espera_brazos_deg"])
        self.q_inicio = np.array(e["q_obj"])
        self.lados = conectadas(self.cfg)
        if len(self.lados) < 2:
            self.evento(f"solo la mano {', '.join(self.lados)} (config red.manos.conectadas): la otra no se usa")
        if not a.solo_plan:
            for lado in self.lados:
                m = Mano(lado, sim=a.sim, dominio=a.dominio)
                if not m.conectar():
                    raise Parar(f"sin la mano {lado} ({m.ip}:{m.puerto})")
                self.manos[lado] = m
            self.sup = Supervisor(self.cfg, "sim" if a.sim else "robot", a.dominio if a.sim else None, self.brazos,
                                  self.manos, a.puerto_camara or self.cfg["camara"]["puerto"], self.salida)

    def mirar(self):
        from reto.camara import FuenteServidor
        a = self.args
        R, t = mesa.pose_camara(self.cfg, a.camara)
        fuente = FuenteServidor(a.puerto_camara or self.cfg["camara"]["puerto"])
        fs = []
        t_fin = time.monotonic() + 15
        while len(fs) < a.n_fotos and time.monotonic() < t_fin:
            f = fuente.siguiente()
            if f is not None:
                fs.append(f)
            self.latido()
        fuente.cerrar()
        if not fs:
            raise Parar("sin fotogramas de la camara")
        with self.latiendo():
            res = dianas.detectar(fs, self.cfg, R, t)
            med = mesa.medir(fs, self.cfg, R, t)
            cv2.imwrite(os.path.join(self.salida, "dianas.png"), dianas.dibujar(fs[-1].color, res))
        self.evento(f"camara {a.camara}: {len(res.dianas)} dianas ({res.motivo or 'ok'}); mesa a z {res.z_mesa_torso:.3f} "
                    f"en el torso, normal {np.round(res.normal_torso, 3).tolist()}")
        for i, d in enumerate(res.dianas):
            self.evento(f"  diana {i}: ({d.p[0]:.3f}, {d.p[1]:+.3f}, {d.p[2]:.3f}) confianza {d.confianza:.2f}")
        return res, med

    def planificar(self, res, med):
        cin = self.cin = Cinematica(self.cfg)
        mesa_med = {"centro": med.centro, "yaw_deg": med.yaw_deg, "normal": res.normal_torso, "z": None}
        # La caja del tablero pasa por el plano medido bajo el centro de la mesa
        n = np.array(res.normal_torso)
        c = np.array(med.centro if med.centro is not None else (0.5, 0.0))
        mesa_med["z"] = float(res.z_mesa_torso - (n[0] * c[0] + n[1] * c[1]) / n[2]) if med.centro is not None \
            else res.z_mesa_torso
        if med.centro is None:
            mesa_med.pop("centro")
        ch = Choques(self.cfg, mesa_med)
        n = np.asarray(res.normal_torso, float)
        # el plano de la mesa (altura en el origen del torso) + la correccion medida tocando (la D435i la pone baja)
        self.plano_mesa = (n / np.linalg.norm(n), float(res.z_mesa_torso) + self.c.get("correccion_altura_mesa_m", 0.0))
        q_desde = {"izquierda": self.q_espera[:7], "derecha": self.q_espera[7:]}
        planes = []
        for i, d in enumerate(res.dianas):
            t0 = time.monotonic()
            # El desfase medido de cada brazo es del robot REAL (el gemelo no lo tiene)
            c_plan = self.c if self.args.robot else dict(self.c, correccion_mano_m=None)
            p = tocar.elegir(cin, ch, d.p, res.normal_torso, q_desde, c_plan, self.latido, getattr(self, "dedos", None),
                            self.lados)
            if p is None:
                self.evento(f"  diana {i}: SIN PLAN (fuera de alcance o sin holgura): se salta")
                continue
            dd = (getattr(self, "dedos", None) or {}).get(p.lado) or SENALAR
            libre = tocar.camino_libre(ch, p.lado, q_desde[p.lado], p.q_alto, self.c["holgura_camino"], dedos=dd)
            self.evento(f"  diana {i}: mano {p.lado}, indice {p.alfa_deg:.0f} grados abajo, giro {p.psi_deg:+.0f}, "
                        f"yema girada {p.giro_deg:.0f}; holgura {p.holgura_m * 100:.1f} cm, desvio {p.desvio_mm:.1f} mm"
                        f"{'' if libre else ', CAMINO POR ARRIBA'} ({time.monotonic() - t0:.1f} s)")
            planes.append((i, d, p, libre))
        # Orden: primero las de la izquierda (de fuera hacia dentro), luego las de la derecha: un cambio de mano
        planes.sort(key=lambda x: (x[2].lado != "izquierda", -abs(x[1].p[1])))
        with open(os.path.join(self.salida, "plan.json"), "w") as f:
            json.dump([{"diana": i, "p": d.p, "lado": p.lado, "alfa": p.alfa_deg, "psi": p.psi_deg, "giro": p.giro_deg,
                        "q_alto": p.q_alto.tolist(), "bajada": [q.tolist() for q in p.bajada],
                        "holgura_m": p.holgura_m, "desvio_mm": p.desvio_mm, "camino_libre": libre}
                       for i, d, p, libre in planes], f, indent=1)
        return planes, ch

    def q14(self, lado, q7, otro=None):
        q = (otro if otro is not None else self.q_espera).copy()
        if lado == "izquierda":
            q[:7] = q7
        else:
            q[7:] = q7
        return q

    def tocar(self, i, d, p, libre):
        c = self.c
        lado = p.lado
        m = self.manos[lado]
        resultado = {"diana": i, "lado": lado, "p": d.p}
        # Ir arriba de la diana (por encima si el camino directo pasa cerca de la mesa)
        self.lado_activo = lado
        self.fase = f"diana {i}: ir"
        if not libre:
            arriba = p.q_alto.copy()
            arriba[3] -= 0.3                              # codo mas recogido: la mano mas alta
            T = self.mover(self.q14(lado, arriba), c["t_ir_s"], f"diana {i}: por arriba")
            self.esperar_quieto(T)
        T = self.mover(self.q14(lado, p.q_alto), c["t_ir_s"], f"diana {i}: mano {lado} sobre la diana")
        self.esperar_quieto(T)
        time.sleep(0.5)
        bajada = list(p.bajada)
        if c.get("corregir_retraso", False):
            bajada = self.corregir_retraso(i, lado, bajada)
        if self.args.pausa_arriba:
            resultado["regla"] = self.pausa_regla(i, d, lado)
        base_t, base_f = self.reposo_mano(lado)
        # Bajar en recta leyendo la mano
        estado = {"contacto": None, "max_f": 0.0, "max_t": 0.0}

        def vigilar():
            tac, f = self.leer_mano(lado)
            dt_ = float(np.max(tac - base_t))
            suma = float(np.sum(tac - base_t))
            df = f - base_f
            estado["max_t"], estado["max_f"] = max(estado["max_t"], dt_), max(estado["max_f"], abs(df))
            seg = (self.sup.ultimo.get("seguimiento_deg", float("nan")) if self.sup is not None else float("nan"))
            # Contacto (robot real, equipo anterior, nov 2026): el TACTIL no responde por Modbus TCP, y con el indice
            # estirado la fuerza del indice BAJA al tocar (-6 a -121 gf): se mira |df|, en `persistencia` lecturas
            # seguidas (hay lecturas sueltas corruptas). De respaldo, la yema MEDIDA (juntas medidas) bajo la mesa.
            senal = abs(df) > c["umbral_fuerza_gf"] or (c.get("usar_tactil", False) and
                                                        (dt_ > c["umbral_tactil"] or suma > c["umbral_tactil_suma"]))
            # Otro dedo (doblado) que empuja la mesa: gemelo con las imperfecciones del 11 dic, el menique derecho llego
            # a 1274 gf bajando (corte) sin que el indice lo notara
            otros = np.abs(getattr(self, "f6_ultimo", np.zeros(6)) - getattr(self, "f6_base", np.zeros(6)))
            otros[3] = 0.0
            if float(np.max(otros)) > c.get("umbral_otros_dedos_gf", 200):
                senal = True
                estado["otro_dedo"] = int(np.argmax(otros))
            estado["seguidas"] = estado.get("seguidas", 0) + 1 if senal else 0
            por_pos = False
            if c.get("limite_posicion_m") is not None and getattr(self, "plano_mesa", None) is not None:
                e = self.brazos.estado()
                if e.get("q_med") is not None:
                    sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
                    y = self.cin.fk(lado, np.array(e["q_med"])[sl], punto="indice").translation
                    n, z0 = self.plano_mesa
                    h = float(n @ y - n[2] * z0)                # altura de la yema medida sobre el plano
                    estado["h_min"] = min(estado.get("h_min", 1.0), h)
                    por_pos = h < -c["limite_posicion_m"]
            toca = estado["seguidas"] >= c.get("persistencia", 3) or por_pos
            if toca and estado.get("por") is None:
                estado["por"] = "posicion" if por_pos and estado["seguidas"] < c.get("persistencia", 3) else "fuerza"
            self.reg.writerow([f"{time.monotonic() - self.t0:.3f}", "bajando", i, lado, f"{dt_:.0f}", f"{suma:.0f}",
                               f"{df:.0f}", f"{seg:.2f}", int(toca)])
            if estado["contacto"] is None and toca:
                self.brazos.detener()
                estado["contacto"] = {"t": time.monotonic() - self.t0, "tactil": dt_, "fuerza_gf": df,
                                      "por": estado.get("por")}
                return True
            return False

        self.fase = f"diana {i}: bajar"
        # Segunda correccion CERCA de la mesa (gemelo con las imperfecciones medidas el 11 dic: corregida arriba a 0.1
        # cm, el brazo se desviaba ~2 cm al bajar 6 cm): se baja hasta `corregir_cerca_m` sobre la diana, se para, se
        # vuelve a medir y corregir, y se termina de bajar
        h_cerca = c.get("corregir_cerca_m") if c.get("corregir_retraso", False) else None
        k = None
        if h_cerca:
            alturas = np.linspace(c["alto"], -c["hundir"], len(bajada) + 1)[1:]
            cand = [j for j, h in enumerate(alturas) if h >= h_cerca]
            k = cand[-1] if cand and cand[-1] < len(bajada) - 1 else None
        if k is not None:
            T = self.camino([self.q14(lado, q) for q in bajada[:k + 1]], c["t_bajar_s"] * (k + 1) / len(bajada),
                            f"diana {i}: bajando hasta {h_cerca * 100:.0f} cm")
            fin = self.esperar_quieto(T, vigilar)
            if estado["contacto"] is None:
                resto = self.corregir_retraso(i, lado, bajada[k + 1:])
                T = self.camino([self.q14(lado, q) for q in resto], c["t_bajar_s"] * len(resto) / len(bajada),
                                f"diana {i}: bajando el resto")
                fin = self.esperar_quieto(T, vigilar)
        else:
            qs = [self.q14(lado, q) for q in bajada]
            T = self.camino(qs, c["t_bajar_s"], f"diana {i}: bajando")
            fin = self.esperar_quieto(T, vigilar)
        if estado["contacto"] is not None:
            # Medir unos instantes quieto en contacto (la fuerza que queda) y vigilar el maximo
            t_fin = time.monotonic() + 0.4
            while time.monotonic() < t_fin:
                tac, f = self.leer_mano(lado)
                estado["max_f"] = max(estado["max_f"], abs(f - base_f))
                estado["max_t"] = max(estado["max_t"], float(np.max(tac - base_t)))
                if self.sup is not None:
                    self.sup.comprobar(self.fase, lado)
                seg = self.sup.ultimo.get("seguimiento_deg", float("nan")) if self.sup is not None else float("nan")
                # tras el contacto, el registro sigue 0.4 s (para comparar las senales: analizar_contacto.py)
                self.reg.writerow([f"{time.monotonic() - self.t0:.3f}", "bajando", i, lado,
                                   f"{float(np.max(tac - base_t)):.0f}", f"{float(np.sum(tac - base_t)):.0f}",
                                   f"{f - base_f:.0f}", f"{seg:.2f}", 1])
                if abs(f - base_f) > c["fuerza_max_gf"]:
                    break
                time.sleep(0.02)
            e = self.brazos.estado()
            estado["contacto"].update(q_obj=e["q_obj"], q_med=e["q_med"])
            self.evento(f"diana {i}: CONTACTO por {estado['contacto'].get('por')} (tactil +{estado['contacto']['tactil']:.0f}, "
                        f"fuerza indice {estado['contacto']['fuerza_gf']:+.0f} gf; maxima |df| {estado['max_f']:.0f} gf; "
                        f"yema medida minima {estado.get('h_min', float('nan')) * 1000:+.1f} mm)")
        else:
            self.evento(f"diana {i}: SIN CONTACTO al final de la bajada ({fin})")
        resultado.update(contacto=estado["contacto"], fuerza_max_gf=estado["max_f"], tactil_max=estado["max_t"])
        if estado["max_f"] > c["fuerza_max_gf"]:
            self.evento(f"diana {i}: fuerza {estado['max_f']:.0f} gf > {c['fuerza_max_gf']} gf")
        self.fase = f"diana {i}: subir"
        T = self.mover(self.q14(lado, p.q_alto), c["t_subir_s"], f"diana {i}: subiendo")
        self.esperar_quieto(T)
        return resultado

    def correr(self):
        a = self.args
        self.conectar()
        res, med = self.mirar()
        if self.sup is not None and med.ok:
            self.sup.usar_mesa(*mesa.pose_camara(self.cfg, a.camara), mesa.plano_torso(med))
        if not res.dianas:
            raise Parar(f"no se ven dianas: {res.motivo}")
        self.dedos = None
        palabra = self.cfg["seguridad"]["palabra_confirmacion"]
        if a.robot and not a.solo_plan:
            # Con latido mientras se escribe: sin el, el cuerpo recuperaba los brazos a los latido_s (2 s) y el programa
            # empezaba con "los brazos ya no estan prestados" (robot, 10 dic). Si nadie escribe en 120 s, se pierden.
            with self.latiendo(120.0):
                conf = input(f"Las manos y los brazos van a moverse. Escribe {palabra} para seguir: ").strip()
            if conf != palabra:
                raise Parar("no confirmado")
        if not a.solo_plan:
            self.cin = Cinematica(self.cfg)
            self.sup.empezar()
            if a.simular_giro:
                self.sup.simular_giro(a.simular_giro)
            self.fase = "manos"
            self.movido = True
            # Las manos en "senalar" ANTES de planificar: el plan usa los angulos MEDIDOS (un dedo averiado que se
            # quedo abierto entra en el modelo de choques)
            for lado in self.lados:
                self.manos[lado].preforma(SENALAR, self.c["force_set_gf"], 500)
                self.latido()
            self.dedos = {}
            for lado in self.lados:
                self.manos[lado].esperar(SENALAR, latido=self.latido)
                ang = [int(v) for v in self.manos[lado].estado().angulo]
                self.dedos[lado] = ang
                malos = [i for i, (x, y) in enumerate(zip(ang, SENALAR)) if abs(x - y) > 60]
                if malos:
                    self.evento(f"OJO mano {lado}: DOF {malos} no llegan a 'senalar' (ANGLE_ACT {ang}, pedido "
                                f"{SENALAR}): el plan usa donde estan de verdad")
            self.evento("manos en 'senalar' (FORCE_SET escrito antes)")
        with self.latiendo(60.0):
            planes, _ = self.planificar(res, med)
        if a.solo_plan:
            return {"dianas": len(res.dianas), "con_plan": len(planes)}
        resultados = []
        lado_activo = None
        for i, d, p, libre in planes:
            if lado_activo is not None and lado_activo != p.lado:
                T = self.mover(self.q_espera, self.c["t_ir_s"], f"mano {lado_activo} a la pose de espera")
                self.esperar_quieto(T)
            lado_activo = p.lado
            resultados.append(self.tocar(i, d, p, libre))
        return {"dianas": len(res.dianas), "con_plan": len(planes), "resultados": resultados}

    def terminar(self, motivo_error=None):
        """Sin error: brazos a la espera, manos abiertas, brazos devueltos. Con error (cualquiera, Ctrl+C incluido):
        SALIDA SEGURA del supervisor (congelar, abrir, subir, espera, devolver). Nunca lanza."""
        if motivo_error is not None and self.sup is not None and not self.args.solo_plan and self.movido:
            self.sup.salida_segura(motivo_error, self.cin, getattr(self, "q_espera", None),
                                   self.c["t_subir_s"])
            for m in self.manos.values():
                try:
                    m.cerrar()
                except Exception:  # noqa: BLE001
                    pass
            self.evento(f"salida segura hecha ({motivo_error})")
            return
        try:
            if self.brazos is not None and not self.args.solo_plan and hasattr(self, "q_espera"):
                if motivo_error is None:
                    T = self.mover(self.q_espera, self.c["t_ir_s"], "brazos a la pose de espera")
                    self.esperar_quieto(T)
                else:
                    self.brazos.detener()
        except Exception as e:  # noqa: BLE001
            self.evento(f"al terminar: {e}")
        for lado, m in self.manos.items():
            try:
                m.preforma(ABIERTA, self.c["force_set_gf"], 500)
                m.cerrar()
            except Exception:  # noqa: BLE001
                pass
        try:
            if self.brazos is not None and not self.args.solo_plan:
                self.brazos.devolver()
                self.evento("brazos devueltos al operador")
        except Exception as e:  # noqa: BLE001
            self.evento(f"no se pudieron devolver los brazos: {e}")


def probar_mano(args):
    """La mano en 'senalar' y el tactil y la fuerza del indice en vivo (calibrar los umbrales con la bascula). No mueve
    los brazos ni usa la camara. Ctrl+C: abre la mano y sale."""
    cfg = config.cargar()
    c = cfg["nivel1"]
    m = Mano(args.probar_mano, sim=args.sim, dominio=args.dominio)
    if not m.conectar():
        print(f"sin la mano {args.probar_mano} ({m.ip}:{m.puerto})")
        return 1
    m.preforma(SENALAR, c["force_set_gf"], 300)
    m.esperar(SENALAR)
    print("Mano en 'senalar'. Reposo (no tocar el indice)...", flush=True)
    ts, fs = [], []
    for _ in range(20):
        punta, yema = m.tactil_indice()
        ts.append(np.concatenate([punta, yema]))
        fs.append(float(con_signo(m._leer(FORCE_ACT, 6))[3]))
        time.sleep(0.05)
    base_t, base_f = np.mean(ts, axis=0), float(np.mean(fs))
    ruido = float(np.std([t.sum() for t in ts]))
    print(f"Reposo: suma del tactil {base_t.sum():.0f} (ruido de la suma {ruido:.1f}), FORCE_ACT indice {base_f:.0f} gf. "
          f"Umbrales: taxel +{c['umbral_tactil']}, suma +{c['umbral_tactil_suma']}, fuerza +{c['umbral_fuerza_gf']} gf.\n"
          "Aprieta la yema contra la bascula y compara. Ctrl+C para terminar.", flush=True)
    try:
        while True:
            punta, yema = m.tactil_indice()
            t = np.concatenate([punta, yema]) - base_t
            f = float(con_signo(m._leer(FORCE_ACT, 6))[3]) - base_f
            toca = t.max() > c["umbral_tactil"] or t.sum() > c["umbral_tactil_suma"] or f > c["umbral_fuerza_gf"]
            print(f"\rtaxel max +{t.max():5.0f}  suma +{t.sum():6.0f}  punta +{t[:9].sum():5.0f}  yema +{t[9:].sum():6.0f}  "
                  f"FORCE_ACT +{f:5.0f} gf  {'CONTACTO' if toca else '        '}\033[K", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        m.preforma(ABIERTA, c["force_set_gf"], 300)
        m.cerrar()
        print("\nMano abierta.")
    return 0


def verdad_gemelo(cfg_dom, empezar=False):
    """Toques registrados por el gemelo (donde toco la yema, fuerza, diana mas cercana) y su arbitro (pasos, giro,
    inclinacion, velocidad del brazo, fuerza por dedo, contactos no previstos). empezar=True: el arbitro mide desde
    ahora."""
    import yaml
    with open(os.path.join(RAIZ, "sim", "gemelo", "gemelo.yaml")) as f:
        g = yaml.safe_load(f)
    puerto = g["control_puerto"] + (cfg_dom - g["dds"]["dominio"])
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.0)
    try:
        s.sendto(json.dumps({"toques": 1, "arbitro": "empezar" if empezar else 1}).encode(), ("127.0.0.1", puerto))
        return json.loads(s.recvfrom(1 << 20)[0])
    except (socket.timeout, OSError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1, help="--sim: dominio del gemelo")
    ap.add_argument("--camara", choices=mesa.POSES, default="provisional", help="pose de la camara en el torso")
    ap.add_argument("--puerto-camara", type=int)
    ap.add_argument("--n-fotos", type=int, default=5)
    ap.add_argument("--solo-plan", action="store_true", help="mirar y planificar, sin mover nada")
    ap.add_argument("--simular-giro", type=float, metavar="S",
                    help="PRUEBA del Hito 3: a los S s de empezar a moverse, el supervisor ve un giro de 6 grados "
                         "(salida segura). Para tapar la camara: taparla con la mano")
    ap.add_argument("--pausa-arriba", action="store_true",
                    help="robot: parar sobre cada diana y pedir la medida con regla de la yema (calibracion mano-ojo)")
    ap.add_argument("--probar-mano", choices=LADOS,
                    help="solo la mano: 'senalar' y el tactil y la fuerza del indice en vivo (calibrar con la bascula)")
    args = ap.parse_args()
    if args.probar_mano:
        return probar_mano(args)

    prog = Programa(args)
    resumen, error = {}, None
    if args.sim:
        verdad_gemelo(args.dominio, empezar=True)
    try:
        resumen = prog.correr()
    except SalidaSegura as e:
        error = str(e)
        prog.evento(f"SUPERVISOR: {error}")
    except Parar as e:
        error = str(e)
        prog.evento(f"PARADA: {error}")
    except KeyboardInterrupt:
        error = "Ctrl+C"
        prog.evento("Ctrl+C: brazos detenidos donde estan")
    except Exception as e:  # noqa: BLE001  (mano, camara o cuerpo que no responden: parar igual)
        error = repr(e)
        prog.evento(f"FALLO: {error}")
    finally:
        prog.terminar(error)
    if args.sim:
        v = verdad_gemelo(args.dominio)
        if v is not None:
            resumen["verdad_gemelo"] = {"toques": v.get("toques"), "dianas": v.get("dianas"),
                                        "dianas_torso": v.get("dianas_torso"), "arbitro": v.get("arbitro")}
            arb = v.get("arbitro") or {}
            if arb:
                seg = prog.cfg["seguridad"]
                fmax = max(max(x) for x in arb["fuerza_dedo_max_gf"].values())
                prog.evento(f"gemelo (arbitro): pie movido {arb['paso_max_cm']:.1f} cm (paso si >= 5), giro "
                            f"{arb['yaw_max_deg']:.2f} grados (max {seg['yaw_max_deg']}), roll/pitch cambian "
                            f"{arb['droll_max_deg']:.1f}/{arb['dpitch_max_deg']:.1f} grados, brazo "
                            f"{arb['vel_brazo_max']:.2f} rad/s (max {seg['velocidad_articular_max']}), fuerza de dedo "
                            f"{fmax:.0f} gf, contactos no previstos con la mesa {arb['contactos_no_previstos']}")
            for t in v.get("toques") or []:
                prog.evento(f"gemelo: toque {t['lado']} a {t.get('error_cm', float('nan')):.2f} cm de {t.get('diana')}, "
                            f"fuerza max {t['f_max_gf']:.0f} gf")
    if prog.sup is not None:
        resumen["supervisor"] = prog.sup.resumen()
        prog.sup.cerrar()
    resumen.update(error=error, eventos=prog.eventos, camara=args.camara)
    with open(os.path.join(prog.salida, "resumen.json"), "w") as f:
        json.dump(resumen, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    prog.f_reg.close()
    print(f"Registro en {prog.salida}")
    return 1 if error else 0


if __name__ == "__main__":
    sys.exit(main())
