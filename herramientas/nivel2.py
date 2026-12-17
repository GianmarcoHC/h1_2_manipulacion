"""Nivel 2 (PDF §4): coger y colocar. Cada objeto, uno a uno, a su bandeja, con la mano de su lado.

Necesita lo mismo que el nivel 1: el cuerpo de pie con los BRAZOS PRESTADOS (arnes.py [p]), el servidor de camara
y las manos. En el gemelo:

    ./sim/gemelo.sh --escena objetos --semilla 3 --imperfecciones robot_real --mesa -7.5 0 0 --hz-lowstate 100 --sincrono 100
    ./camara.sh sim --gemelo --escena objetos --semilla 3 --imperfecciones robot_real --mesa -7.5 0 0 --fps-sim 3
    ./pc.sh herramientas/arnes.py --sim --sincrono --hz 100 --operador-auto --auto-prestar 1800
    ./pc.sh herramientas/nivel2.py --sim --camara calibracion
    ./pc.sh herramientas/nivel2.py --sim --camara calibracion --solo-plan     # mirar y planificar, sin mover

Maquina de estados (una vuelta por objeto; cada cambio se anota en eventos y en el registro):
    MIRAR -> PLANIFICAR -> PREFORMA -> APROXIMAR -> BAJAR -> CERRAR -> COMPROBAR -> LEVANTAR -> COMPROBAR_ARRIBA
    -> TRANSPORTAR -> BAJAR_SUELTA -> ABRIR -> RETIRAR -> ESPERA -> (MIRAR el siguiente) ... -> FIN
    COMPROBAR sin objeto entre los dedos -> ABRIR, RETIRAR, y otro intento (nivel2.intentos) mirando otra vez.
    Cualquier error, el supervisor o Ctrl+C -> SALIDA_SEGURA (la del supervisor: congelar, subir, abrir, espera).
Solo se cogen los objetos de una bandeja del lado de una mano conectada (red.manos.conectadas): con solo la izquierda,
los de A y B; los de C y D se anotan como "sin mano" (la izquierda no llega a esas bandejas: mapa de alcance).

Agarre (PDF §6.4): la tabla nivel2.objetos[...].agarre (orientacion, preforma, FORCE_SET), medida en el banco
(sim/banco_agarre.py). FORCE_SET se escribe SIEMPRE antes de cerrar (reto/mano.py preforma). El agarre se comprueba
ANTES de levantar: un dedo que se para lejos de cerrado CON fuerza tiene algo delante (PDF §6.4.3); hace falta el
pulgar y al menos `dedos_min` dedos mas. Despues de levantar se comprueba otra vez (no se ha caido).

Registro en datos/nivel2_<fecha>/: registro.csv (~25 Hz en los movimientos: estado, angulos y fuerzas de la mano,
seguimiento), una imagen de la camara de cada objeto antes de cogerlo y de la mesa al terminarlo, plan.json y
resumen.json. En el gemelo, la verdad: donde quedo cada objeto (dentro de su bandeja, quieto, de pie).
"""
import argparse
import copy
import csv
import json
import math
import os
import sys
import threading
import time
from contextlib import contextmanager

import cv2
import numpy as np
import pinocchio as pin

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reto import agarre, config, dianas, geometria, mesa, objetos  # noqa: E402
from reto.brazos import ClienteBrazos, puerto_de  # noqa: E402
from reto.cinematica import Cinematica  # noqa: E402
from reto.choques import Choques  # noqa: E402
from reto.mano import ABIERTA, FORCE_ACT, Mano, con_signo, conectadas  # noqa: E402
from reto.supervisor import SalidaSegura, Supervisor  # noqa: E402
from nivel1 import Parar, verdad_gemelo  # noqa: E402

LADO_BANDEJA = {"A": "izquierda", "B": "izquierda", "C": "derecha", "D": "derecha"}


class Programa:
    def __init__(self, args):
        self.args = args
        self.cfg = config.cargar()
        if args.bandejas:                                   # asignacion de bandejas solo para esta tirada
            config.aplicar_bandejas(self.cfg, args.bandejas)
        # SOLO MANO IZQUIERDA (nivel2.solo_izquierda): cada objeto a la bandeja de su ronda (A o B: las dos de la
        # izquierda); entre rondas el operador cambia las bandejas
        si = self.cfg["nivel2"].get("solo_izquierda") or {}
        self.rondas = si.get("rondas") if si.get("activo") and not args.bandejas else None
        if getattr(args, "rondas", None):                   # p. ej. "esfera,cubo;cilindro,prisma": [A, B] por ronda
            self.rondas = [[x.strip() for x in r.split(",")] for r in args.rondas.split(";") if r.strip()]
            todos = [x for r in self.rondas for x in r]
            malos = [x for x in todos if x not in self.cfg["nivel2"]["objetos"]]
            if malos or any(len(r) != 2 for r in self.rondas) or len(set(todos)) != len(todos):
                raise SystemExit(f"--rondas {args.rondas!r}: cada ronda 'A,B' con objetos de {list(self.cfg['nivel2']['objetos'])}, sin repetir")
        if self.rondas:
            for ronda in self.rondas:
                for letra, nombre in zip("AB", ronda):
                    self.cfg["nivel2"]["objetos"][nombre]["bandeja"] = letra
        if getattr(args, "probar_agarre", None) and args.agarre:
            self.cambiar_agarre(args.probar_agarre, args.mano, args.agarre)
        self.c = self.cfg["nivel2"]
        self.salida = os.path.join(config.DATOS, "nivel2_" + time.strftime("%Y%m%d_%H%M%S") + (f"_sim_d{args.dominio}" if args.sim else ""))
        os.makedirs(self.salida)
        self.t0 = time.monotonic()
        self.f_reg = open(os.path.join(self.salida, "registro.csv"), "w", newline="")
        self.reg = csv.writer(self.f_reg)
        self.reg.writerow(["t", "estado", "objeto", "lado"] + [f"ang_{i}" for i in range(6)]
                          + [f"fuerza_{i}_gf" for i in range(6)] + ["seguimiento_deg"])
        self.eventos, self.estados = [], []
        self.brazos, self.manos, self.sup, self.cin = None, {}, None, None
        self.movido = False
        self.fase, self.lado_activo, self.objeto_activo = "", None, ""
        self.fuente = None

    def cambiar_agarre(self, nombre, lado, texto):
        """--agarre dz=0.01,fuerza=150,...: cambia el agarre de ese objeto (de esa mano) solo para esta prueba."""
        ref = self.cfg["nivel2"]["objetos"][nombre]
        lado = lado or LADO_BANDEJA[ref["bandeja"]]
        clave = "agarre_derecha" if lado == "derecha" and ref.get("agarre_derecha") else "agarre"
        ag = ref[clave]
        if (nombre == "prisma" and lado == "izquierda" and ref.get("agarre_orientaciones")
                and self.cfg["escena"].get("prisma_de_pie")):
            clave, ag = "agarre_orientaciones[0] (de pie)", ref["agarre_orientaciones"][0]   # el prisma va DE PIE
        for par in texto.split(","):
            k, _, v = par.partition("=")
            k, v = k.strip(), float(v)
            if k == "fuerza":
                ag["fuerza_gf"] = [int(v)] * 4 + list(np.broadcast_to(ag["fuerza_gf"], (6,))[4:])
            elif k == "pulgar":
                ag["fuerza_gf"] = list(np.broadcast_to(ag["fuerza_gf"], (6,))[:4]) + [int(v)] * 2
            else:
                ag[k] = v
                if k == "alfa":
                    ag["alfas"] = [v]
        self.agarre_cambiado = {clave: dict(ag)}

    def evento(self, texto):
        t = time.monotonic() - self.t0
        self.eventos.append((round(t, 3), texto))
        print(f"[{t:6.1f}s] {texto}", flush=True)

    def estado_maquina(self, nuevo, objeto=None):
        """Cambio de estado de la maquina (explicita: PDF §5)."""
        if objeto is not None:
            self.objeto_activo = objeto
        self.fase = nuevo
        self.estados.append((round(time.monotonic() - self.t0, 3), nuevo, self.objeto_activo))
        self.evento(f"-> {nuevo}" + (f" ({self.objeto_activo})" if self.objeto_activo else ""))

    # --- cuerpo (como el nivel 1) ------------------------------------------------------------------------------
    def estado(self):
        e = self.brazos.estado()
        if e.get("congelado") or e.get("amortiguado"):
            raise Parar("el cuerpo esta congelado o amortiguado")
        if not e.get("prestados"):
            raise Parar("los brazos ya no estan prestados (el operador los recupero o el programa callo)")
        return e

    def esperar_quieto(self, T, vigilar=None):
        """Espera el fin del movimiento; en el gemelo con el reloj del cuerpo (como nivel1). vigilar(): True corta."""
        limite = 4.0 * T + 3.0
        r0 = self.estado().get("reloj") if self.args.sim else None
        t_fin = time.monotonic() + limite * (20.0 if r0 is not None else 1.0)
        while time.monotonic() < t_fin:
            if self.sup is not None:
                self.sup.comprobar(self.fase, self.lado_activo)
            e = self.estado()
            if vigilar is not None and vigilar():
                return "cortado"
            self.registrar()
            if not e["moviendo"]:
                return "terminado"
            if r0 is not None and e.get("reloj") is not None and e["reloj"] - r0 > limite:
                return "tiempo"
            time.sleep(0.04)
        return "tiempo"

    def mover(self, q14, T, texto):
        self.movido = True
        r = self.brazos.mover(q14, T)
        if not r.get("ok"):
            raise Parar(f"el cuerpo no acepta el movimiento ({texto}): {r.get('error')}")
        self.evento(f"{texto} ({r['duracion']:.1f} s)")
        return self.esperar_quieto(r["duracion"])

    def camino(self, qs14, T, texto, vigilar=None):
        self.movido = True
        r = self.brazos.camino(qs14, T)
        if not r.get("ok"):
            raise Parar(f"el cuerpo no acepta el camino ({texto}): {r.get('error')}")
        self.evento(f"{texto} ({r['duracion']:.1f} s)")
        return self.esperar_quieto(r["duracion"], vigilar)

    def latido(self):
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
        """Latido desde otro hilo mientras el programa calcula (como nivel1): si el calculo se cuelga, el latido se
        acaba a los max_s y el cuerpo recupera los brazos igual."""
        if self.brazos is None or self.args.solo_plan:
            yield
            return
        cli = ClienteBrazos(self.brazos.dir[1])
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

    def q14(self, lado, q7, base=None):
        q = (base if base is not None else self.q_espera).copy()
        if lado == "izquierda":
            q[:7] = q7
        else:
            q[7:] = q7
        return q

    # --- mano --------------------------------------------------------------------------------------------------
    def leer_mano(self, lado):
        m = self.manos[lado]
        ang = np.array(m.estado().angulo, float)
        f = np.array(con_signo(m._leer(FORCE_ACT, 6)), float)
        return ang, f

    def registrar(self):
        """Una fila del registro (como mucho ~25 Hz): estado, mano activa y seguimiento del brazo."""
        ahora = time.monotonic()
        if ahora - getattr(self, "_t_reg", 0.0) < 0.04 or self.lado_activo not in self.manos:
            return
        self._t_reg = ahora
        try:
            ang, f = self.leer_mano(self.lado_activo)
        except Exception:  # noqa: BLE001
            return
        self.f_max = np.maximum(getattr(self, "f_max", np.zeros(6)), f)
        seg = self.sup.ultimo.get("seguimiento_deg", float("nan")) if self.sup is not None else float("nan")
        self.reg.writerow([f"{ahora - self.t0:.3f}", self.fase, self.objeto_activo, self.lado_activo]
                          + [int(v) for v in ang] + [int(v) for v in f] + [f"{seg:.2f}"])

    def esperar_mano(self, lado, s, fuerza_max=None):
        """Espera s con latido y registro. fuerza_max: si un dedo pasa de esto, corta y devuelve False (el programa
        reacciona ANTES que el corte del supervisor: un mal agarre es un reintento, no el fin de la tirada)."""
        t_fin = time.monotonic() + s
        while time.monotonic() < t_fin:
            self.latido()
            if fuerza_max is not None:
                _, f = self.leer_mano(lado)
                if f.max() > fuerza_max:
                    self.evento(f"fuerza {f.max():.0f} gf en el dedo {int(np.argmax(f))} (> {fuerza_max}): se suelta y se reintenta")
                    return False
            self.registrar()
            if self.sup is not None:
                self.sup.comprobar(self.fase, lado)
            time.sleep(0.03)
        return True

    def cerrar_mano(self, lado, ag):
        """Cierra como en el robot real (referencia, nov 2026): FORCE_SET = el del objeto + la fuerza BASE que marca
        cada dedo con la mano abierta (el firmware compara con FORCE_ACT en bruto: con base alta un dedo no se mueve),
        hasta 800; velocidad baja (`velocidad_cerrar`: el sobreimpulso crece con la velocidad, ~3000 gf a 750); y
        espera a que los dedos se PAREN (en el robot cierran a ~150 cuentas/s: 6 s), con el limite de fuerza propio.
        Devuelve False si algun dedo paso de fuerza_reintento_gf."""
        c = self.c
        m = self.manos[lado]
        self.ag_activo = ag
        _, base = self.leer_mano(lado)
        f_obj = np.broadcast_to(np.asarray(ag["fuerza_gf"], float), (6,))
        fuerza = np.clip(f_obj + np.maximum(base, 0.0), 0, self.cfg["seguridad"]["force_set_max_gf"]).astype(int)
        self.force_set_escrito = fuerza
        # Cierre por FASES (ag["fases_cierre"]: lista de ANGLE_SET intermedios; p. ej. la esfera, que rueda si la toca un
        # dedo antes que los demas: primero el pulgar, que la bloquea, y luego los dedos). Cada fase espera t_fase_s.
        for fase in ag.get("fases_cierre") or []:
            m.preforma([int(v) for v in fase], fuerza.tolist(), ag.get("velocidad_cerrar", c["velocidad_cerrar"]))
            if not self.esperar_mano(lado, ag.get("t_fase_s", 1.2), c["fuerza_reintento_gf"]):
                return False
        m.preforma(ag["cerrar"], fuerza.tolist(), ag.get("velocidad_cerrar", c["velocidad_cerrar"]))
        t_fin, ang_prev = time.monotonic() + c["t_cerrar_max_s"], None
        time.sleep(0.3)
        while time.monotonic() < t_fin:
            if not self.esperar_mano(lado, 0.3, c["fuerza_reintento_gf"]):
                return False
            ang, _ = self.leer_mano(lado)
            if ang_prev is not None and np.max(np.abs(ang - ang_prev)) <= 6:
                return True                                   # parados (como en la referencia: <= 6 cuentas en 0.3 s)
            ang_prev = ang
        return True

    def vacio_de(self, lado, ag):
        """La calibracion del cierre en vacio de esa mano con ese cierre (datos/manos_vacio.json), o None."""
        if ag is None:
            return None
        ruta = os.path.join(config.DATOS, "manos_vacio.json")
        if not os.path.exists(ruta):
            return None
        return json.load(open(ruta)).get(lado, {}).get(",".join(str(v) for v in ag["cerrar"]))

    def escapado(self, lado, ag):
        """El objeto se fue de la mano: TODOS los dedos que cierran (los que la preforma deja abiertos) con menos de
        `escape_frac` de su FORCE_SET (referencia: 0.25), en dos lecturas seguidas."""
        _, f = self.leer_mano(lado)
        fs = getattr(self, "force_set_escrito", np.broadcast_to(np.asarray(ag["fuerza_gf"], float), (6,)))
        cierran = [i for i in range(5) if ag["cerrar"][i] < ag["preforma"][i]]
        bajo = bool(cierran) and all(f[i] < self.c["escape_frac"] * fs[i] for i in cierran)
        self._n_escape = getattr(self, "_n_escape", 0) + 1 if bajo else 0
        return self._n_escape >= 2

    def agarre_ok(self, lado):
        """(ok, texto): el pulgar y al menos dedos_min dedos parados lejos de cerrado y con fuerza (PDF §6.4.3)."""
        k = self.c.get("comprobacion_derecha") if lado == "derecha" and self.c.get("comprobacion_derecha") \
            else self.c["comprobacion"]
        ang, f = self.leer_mano(lado)
        vac = self.vacio_de(lado, getattr(self, "ag_activo", None))
        if vac:                                   # con la calibracion del cierre en vacio (probar_agarre.py --vacio)
            tope, res = vac["tope"], vac["residuo_gf"]
            fz = getattr(self, "force_set_escrito", np.full(6, 300.0))
            # Los DEDOS (0-3): basta pararse lejos de su tope de vacio (robot 11 dic: con el cubo bien cogido el medio y
            # el indice marcaban 13-17 gf; el indice real BAJA al tocar). El pulgar, tambien con fuerza
            sin_f = k.get("dedos_sin_fuerza", True)
            con = [((ang[i] > tope[i] + k.get("margen_tope", 40)) and (f[i] > k["fuerza_min_gf"] or (sin_f and i < 4)))
                   or (f[i] - res[i] > 0.5 * fz[i]) for i in range(5)]
        else:
            con = [(ang[i] > k["angulo_min"]) and (f[i] > k["fuerza_min_gf"]) for i in range(5)]
        con[4] = con[4] and f[4] > k.get("fuerza_pulgar_min_gf", 0)  # el pulgar, apretando de verdad
        n_dedos = sum(con[:4])
        ok = (con[4] or not k.get("pulgar", True)) and n_dedos >= k["dedos_min"]
        return ok, f"angulos {ang.astype(int).tolist()} fuerzas {f.astype(int).tolist()} gf -> pulgar {'si' if con[4] else 'NO'}, " \
                   f"{n_dedos} dedos con algo"

    # --- programa ----------------------------------------------------------------------------------------------
    def conectar(self):
        a = self.args
        self.brazos = ClienteBrazos(puerto_de(self.cfg, a.dominio if a.sim else None, a.sim))
        e = self.brazos.pedir(intentos=10, orden="estado")
        self.evento(f"cuerpo: prestados {e['prestados']}, de pie {e['de_pie']}, congelado {e['congelado']}")
        if not a.solo_plan and not (e["prestados"] and e["de_pie"]):
            raise Parar("hace falta el robot DE PIE con los brazos PRESTADOS (arnes.py: [e], [v] y [p])")
        self.q_espera = np.radians(self.cfg["cuerpo"]["pose_espera_brazos_deg"])
        self.lados = conectadas(self.cfg)
        self.evento(f"manos conectadas: {', '.join(self.lados)}")
        if not a.solo_plan:
            # Con latido: desde la primera orden el cuerpo espera un latido cada < 2 s, y conectar las manos y el
            # supervisor (y la cinematica) puede tardar mas con la CPU cargada ("brazos ya no prestados", 9 dic)
            with self.latiendo():
                for lado in self.lados:
                    m = Mano(lado, sim=a.sim, dominio=a.dominio)
                    if not m.conectar():
                        raise Parar(f"sin la mano {lado} ({m.ip}:{m.puerto})")
                    self.manos[lado] = m
                self.sup = Supervisor(self.cfg, "sim" if a.sim else "robot", a.dominio if a.sim else None, self.brazos,
                                      self.manos, a.puerto_camara or self.cfg["camara"]["puerto"], self.salida)

    def fotos(self, n):
        from reto.camara import FuenteServidor
        fuente = FuenteServidor(self.args.puerto_camara or self.cfg["camara"]["puerto"])
        fs, t_fin = [], time.monotonic() + 15
        while len(fs) < n and time.monotonic() < t_fin:
            f = fuente.siguiente()
            if f is not None:
                fs.append(f)
            self.latido()
        fuente.cerrar()
        if not fs:
            raise Parar("sin fotogramas de la camara")
        return fs

    def mirar(self, etiqueta):
        """Objetos en el torso (los brazos en la pose de espera) y la mesa medida."""
        R, t = mesa.pose_camara(self.cfg, self.args.camara)
        fs = self.fotos(self.args.n_fotos)
        # Latido desde otro hilo mientras se calcula (como el nivel 1): con la CPU cargada la percepcion pasaba de 2 s y
        # el cuerpo recuperaba los brazos ("los brazos ya no estan prestados", gemelo 8 dic)
        with self.latiendo():
            pl, motivo = dianas._plano(fs, self.cfg, R, t)
            if pl is None:
                raise Parar(f"no se ve la mesa: {motivo}")
            med = pl[3]
            excl = objetos.excluir_manos(self.cin, self.q_espera, self.cfg)
            res = objetos.detectar(fs, self.cfg, R, t, excluir=excl, plano=pl)
            self.normal_mesa = res.normal_torso
            cv2.imwrite(os.path.join(self.salida, f"{etiqueta}.png"), objetos.dibujar(fs[-1].color, res))
        self.evento(f"{etiqueta}: {len(res.objetos)} objetos: " + "; ".join(
            f"{o.nombre} ({o.p[0]:.3f}, {o.p[1]:+.3f}) giro {o.giro_deg:+.0f} alto {o.alto * 100:.1f} cm conf {o.confianza:.2f}"
            for o in res.objetos))
        return res, med, pl

    def a_mesa_medida(self, xy, med):
        """Un punto de la mesa (config, marco nominal del torso) llevado a donde la camara ve la mesa."""
        return mesa.a_mesa_medida(self.cfg, xy, med)

    def bandejas_torso(self, med):
        """Centro de cada bandeja en el torso: su sitio en la mesa (config) llevado a donde la camara ve la mesa."""
        out = {k: self.a_mesa_medida(v, med) for k, v in mesa.bandejas(self.cfg).items()}
        # nivel2.correccion_bandeja_m: {letra: [dx, dy]} en el torso, medido en el robot (17 dic: en B la mano dejaba el
        # objeto 3 cm a la IZQUIERDA del centro -> B [0, -0.03]). Para todo lo que va a esa bandeja (se suma a corr_suelta)
        for k, d in (self.c.get("correccion_bandeja_m") or {}).items():
            if k in out:
                out[k] = (out[k][0] + float(d[0]), out[k][1] + float(d[1]))
        return out

    def choques(self, res, med):
        mesa_med = {"normal": res.normal_torso, "z": res.z_mesa_torso}
        if med is not None and med.centro is not None:
            n = np.array(res.normal_torso)
            c = np.array(med.centro)
            mesa_med.update(centro=med.centro, yaw_deg=med.yaw_deg,
                            z=float(res.z_mesa_torso - (n[0] * c[0] + n[1] * c[1]) / n[2]))
        return Choques(self.cfg, mesa_med)

    def planificar(self, o, res, med, ch, lado=None, relevo=None, holgura_vecinos=None, destino_xy=None, giro_suelta=None,
                    destino_nombre="cruz"):
        """Plan de un objeto a SU bandeja con la mano de ese lado; o (nivel 3) con `lado` a un punto de RELEVO de la
        mesa (relevo = (x, y) nominal): se deja ahi, sobre el tablero, para que lo coja la otra mano."""
        ref = self.cfg["nivel2"]["objetos"].get(o.nombre)
        if ref is None:
            return None, "objeto no reconocido"
        lado = lado or LADO_BANDEJA[ref["bandeja"]]
        if lado not in self.lados:
            return None, f"sin mano: su bandeja {ref['bandeja']} es de la mano {lado}, que no esta conectada"
        c = self.c if holgura_vecinos is None else dict(self.c, holgura_vecinos=holgura_vecinos)
        if destino_xy is not None:                                    # nivel 4: la cruz (ya en el torso, vista)
            bxy, destino = tuple(destino_xy), destino_nombre
            c = dict(c, fondo_bandeja=0.0, borde_bandeja=0.0)        # se deja sobre el tablero
        elif relevo is not None:
            bxy, destino = self.a_mesa_medida(relevo, med), "relevo"
            c = dict(c, fondo_bandeja=0.0, borde_bandeja=0.0)        # se deja sobre el tablero
        else:
            bxy, destino = self.bandejas_torso(med)[ref["bandeja"]], f"bandeja {ref['bandeja']}"
            bo = self.cfg["escena"].get("bandeja_por_objeto", {}).get(o.nombre)
            if bo is not None:                                        # alto de SU bandeja real (2.5-4.5 cm)
                c = dict(c, borde_bandeja=bo["alto"])
        q_desde = self.q_espera[:7] if lado == "izquierda" else self.q_espera[7:]
        # Los DEMAS objetos vistos, como obstaculos para la mano (cilindros sobre el tablero)
        n = np.asarray(res.normal_torso, float)
        obst = []
        for x in res.objetos:
            if x is o:
                continue
            # Un "?" pegado al objeto (centro a < fragmento_m) es un TROZO de el, no otro objeto (robot 11 dic: la esfera
            # gris sale partida en dos por sus sombras y el trozo bloqueaba todos los planes)
            # (y a veces el trozo se lleva el nombre de otro objeto: robot 11 dic, "cubo" pegado a la esfera). Dos objetos
            # reales no pueden tener los centros a menos de 5 cm (el mas estrecho mide 5 cm)
            if math.hypot(x.p[0] - o.p[0], x.p[1] - o.p[1]) < self.c.get("fragmento_m", 0.05):
                continue
            zb = res.z_mesa_torso - (n[0] * x.p[0] + n[1] * x.p[1]) / n[2]
            obst.append((x.p[0], x.p[1], zb, max(x.ancho, x.largo) / 2 + 0.005, x.alto))
        ch.poner_obstaculos(obst)
        t0 = time.monotonic()
        # nivel2.correccion_altura_mesa_m (robot 17 dic, --calibrar-altura): la mano real quedaba ~2 cm MAS ALTA que lo
        # que calcula el modelo sobre la mesa de la camara (pulgar +2.2, indice +1.8 cm de media en 4 paradas): se
        # planifica con la mesa esa cantidad mas abajo
        plan, motivo = agarre.planificar(self.cin, ch, lado, o, ref, bxy,
                                         res.z_mesa_torso + c.get("correccion_altura_mesa_m", 0.0), q_desde, c,
                                         latido=self.latido, normal=res.normal_torso, giro_suelta=giro_suelta)
        if plan is not None:
            plan.destino = destino
            self.evento(f"  plan {o.nombre}: mano {lado}, dedos {plan.alfa_deg:.0f} grados abajo, psi {plan.psi_deg:+.0f} "
                        f"({destino}: psi {plan.psi_bandeja_deg:+.0f}); holgura de paso "
                        f"{plan.holgura_min_m * 100:.1f} cm ({time.monotonic() - t0:.1f} s)")
        return plan, motivo

    def coger_y_dejar(self, o, plan, ref):
        """Un objeto. Devuelve dict con el resultado. Lanza Parar/SalidaSegura ante un error."""
        c, lado = self.c, plan.lado
        ag = ref["agarre"]
        m = self.manos[lado]
        self.lado_activo = lado
        self.f_max = np.zeros(6)
        destino = getattr(plan, "destino", f"bandeja {ref['bandeja']}")
        r = {"objeto": o.nombre, "lado": lado, "bandeja": ref["bandeja"], "destino": destino, "p_visto": o.p,
             "t0": time.monotonic() - self.t0}
        self.estado_maquina("PREFORMA", o.nombre)
        pre = getattr(plan, "preforma", None) or ag["preforma"]       # estrecha si hay vecinos cerca (reto/agarre.py)
        if list(pre) != list(ag["preforma"]):
            self.evento(f"{o.nombre}: preforma ESTRECHA {list(pre)} (vecinos cerca)")
        m.preforma(pre, ag["fuerza_gf"], 1000)                         # FORCE_SET antes (reto/mano.py)
        self.esperar_mano(lado, 1.2)
        self.estado_maquina("APROXIMAR")
        self.mover(self.q14(lado, plan.q_alto), c["t_mover_s"], f"{o.nombre}: mano {lado} sobre el objeto")
        bajada = self.corregir_retraso(o.nombre, lado, plan.q_alto, plan.bajada, "sobre el objeto")
        self.estado_maquina("BAJAR")

        def vigilar_bajada():
            _, f = self.leer_mano(lado)
            return f.max() > c["fuerza_bajada_max_gf"]                 # choca con algo al bajar: parar ahi
        # Robot 17 dic (usuario): el afinado de abajo centraba bien, pero al bajar la mano ya iba descentrada y tocaba la
        # esfera. Se baja hasta tener los dedos ~1.5 cm SOBRE el objeto, se CENTRA ahi (afinar, en horizontal) y se baja
        # en vertical con esa correccion; abajo, un ultimo afinado si aun hace falta
        n_m = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)
        alt = agarre.agarre_de(ref, lado, o)["alto"]                # el de la tabla (el visto sale 1-2 cm bajo)
        h_pre = alt * (1.0 - (ag.get("altura_dedos") if ag.get("altura_dedos") is not None else 0.5)) \
            + c.get("afinar_sobre_objeto_m", 0.015)
        z_fin = self.cin.fk(lado, np.asarray(plan.bajada[-1], float)).translation @ n_m
        k_af = next((k for k, q in enumerate(plan.bajada)
                     if self.cin.fk(lado, np.asarray(q, float)).translation @ n_m - z_fin <= h_pre), 0)
        tramo1, tramo2 = list(bajada[:k_af + 1]), list(bajada[k_af + 1:])
        fin = self.camino([self.q14(lado, q) for q in tramo1], max(c["t_bajar_s"] * len(tramo1) / len(bajada), 2.0),
                          f"{o.nombre}: bajando hasta encima del objeto", vigilar_bajada)
        if fin != "cortado" and tramo2:
            dq1 = self.afinar(o.nombre, lado, plan.bajada[k_af], "encima del objeto (antes de bajar)", vigilar_bajada)
            tramo2 = [np.asarray(q, float) + dq1 for q in tramo2]
            bajada = tramo1 + tramo2
            fin = self.camino([self.q14(lado, q) for q in tramo2], max(c["t_bajar_s"] * len(tramo2) / len(plan.bajada), 2.0),
                              f"{o.nombre}: bajando en vertical", vigilar_bajada)
        if fin == "cortado":
            self.brazos.detener()
            self.evento(f"{o.nombre}: la mano toco algo al bajar (fuerza > {c['fuerza_bajada_max_gf']} gf): se cierra ahi")
        else:
            dq = self.afinar(o.nombre, lado, plan.bajada[-1], "junto al objeto", vigilar_bajada)
            bajada = list(bajada[:-1]) + [np.asarray(bajada[-1], float) + dq]
        # Donde quedo la mano DE VERDAD (juntas medidas) frente a la consigna: el error de seguimiento en el TCP
        e = self.estado()
        if e.get("q_med") is not None:
            sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
            t_obj = self.cin.fk(lado, np.array(e["q_obj"])[sl]).translation
            t_med = self.cin.fk(lado, np.array(e["q_med"])[sl]).translation
            r["tcp_error_mm"] = np.round((t_med - t_obj) * 1000, 1).tolist()
            self.evento(f"{o.nombre}: TCP medido - consigna al cerrar: {r['tcp_error_mm']} mm")
        self.estado_maquina("CERRAR")
        if not self.cerrar_mano(lado, ag):
            self.soltar_y_subir(lado, bajada[-1], plan.q_alto, ag, o.nombre)
            r["resultado"] = "fuerza alta al cerrar"
            return r
        self.estado_maquina("COMPROBAR")
        ok, txt = self.agarre_ok(lado)
        self.evento(f"{o.nombre}: {'AGARRADO' if ok else 'NO AGARRADO'}: {txt}")
        r["agarre"] = txt
        if not ok:
            self.soltar_y_subir(lado, bajada[-1], plan.q_alto, ag, o.nombre)
            r["resultado"] = "no agarrado"
            return r
        self.estado_maquina("LEVANTAR")

        def vigilar_fuerza():
            _, f = self.leer_mano(lado)
            return f.max() > c["fuerza_reintento_gf"]
        if self.camino([self.q14(lado, q) for q in plan.subida], c["t_subir_s"], f"{o.nombre}: levantando",
                       vigilar_fuerza) == "cortado":
            self.brazos.detener()
            self.evento(f"{o.nombre}: fuerza > {c['fuerza_reintento_gf']} gf al levantar: se suelta y se reintenta")
            self.soltar_y_subir(lado, plan.subida[0], plan.q_alto, ag, o.nombre)
            r["resultado"] = "fuerza alta al levantar"
            return r
        self.estado_maquina("COMPROBAR_ARRIBA")
        ok, txt = self.agarre_ok(lado)
        self.evento(f"{o.nombre}: arriba {'lo sigue sujetando' if ok else 'YA NO LO SUJETA'}: {txt}")
        if not ok:
            self.soltar_y_subir(lado, plan.subida[-1], None, ag, o.nombre)
            r["resultado"] = "se cayo al levantar"
            return r
        self.estado_maquina("TRANSPORTAR")
        self._n_escape = 0
        r_mov = self.brazos.mover(self.q14(lado, plan.q_transporte), c["t_mover_s"])
        if not r_mov.get("ok"):
            raise Parar(f"el cuerpo no acepta el transporte: {r_mov.get('error')}")
        self.movido = True
        self.evento(f"{o.nombre}: a {destino} ({r_mov['duracion']:.1f} s)")
        if self.esperar_quieto(r_mov["duracion"], lambda: self.escapado(lado, ag)) == "cortado":
            self.brazos.detener()
            self.evento(f"{o.nombre}: SE ESCAPO de la mano en el transporte (los dedos sin fuerza): se abre y se reintenta")
            m.preforma(ag["abrir"], ag["fuerza_gf"], 500)
            self.esperar_mano(lado, c["t_abrir_s"])
            r["resultado"] = "se escapo en el transporte"
            return r
        bajada_suelta = self.corregir_retraso(o.nombre, lado, plan.q_transporte, plan.bajada_suelta, "sobre la bandeja")
        self.estado_maquina("BAJAR_SUELTA")
        # Contacto detectado por la mano (como el nivel 1): las fuerzas de los dedos suben al apoyar el objeto en la
        # bandeja o si el pulgar toca su fondo o su borde. Se para ahi (antes el pulgar llegaba a 1200 gf: corte)
        _, f_base = self.leer_mano(lado)

        def vigilar_suelta():
            _, f = self.leer_mano(lado)
            # +contacto_suelta sobre la fuerza del agarre, o un tope ABSOLUTO por debajo del corte: con el cubo el pulgar ya
            # aguanta ~1000 gf (en su tope, recibe el empuje de los dedos) y +250 pasaba del corte de 1200 (gemelo, 9 dic)
            return float(np.max(f - f_base)) > ag.get("contacto_suelta_gf", c["contacto_suelta_gf"]) \
                or float(np.max(f)) > c["fuerza_suelta_abs_gf"]                    # por objeto (17 dic: cubo 140)
        # Se baja hasta `afinar_suelta_m` sobre el final, se afina en horizontal (que el objeto caiga en el CENTRO y no
        # empuje la pared: robot 17 dic, movia la bandeja) y se sigue bajando con esa correccion
        n_m = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)
        z_fin = self.cin.fk(lado, np.asarray(plan.bajada_suelta[-1], float)).translation @ n_m
        k_af = next((k for k, q in enumerate(plan.bajada_suelta)
                     if self.cin.fk(lado, np.asarray(q, float)).translation @ n_m - z_fin <= c.get("afinar_suelta_m", 0.03)),
                    len(bajada_suelta) - 1)
        tramo1, tramo2 = bajada_suelta[:k_af + 1], bajada_suelta[k_af + 1:]
        fin = self.camino([self.q14(lado, q) for q in tramo1], c["t_bajar_s"] * len(tramo1) / max(len(bajada_suelta), 1),
                          f"{o.nombre}: bajando a la bandeja", vigilar_suelta)
        if fin != "cortado" and tramo2:
            dq = self.afinar(o.nombre, lado, plan.bajada_suelta[k_af], "sobre el fondo de la bandeja", vigilar_suelta)
            fin = self.camino([self.q14(lado, np.asarray(q, float) + dq) for q in tramo2],
                              max(c["t_bajar_s"] * len(tramo2) / max(len(bajada_suelta), 1), 2.0),
                              f"{o.nombre}: bajando al fondo", vigilar_suelta)
        if fin == "cortado":
            self.brazos.detener()
            self.evento(f"{o.nombre}: apoyado en la bandeja (fuerza +{c['contacto_suelta_gf']} gf): se suelta ahi")
        elif ag.get("bajar_extra_m", c.get("bajar_extra_m", 0)) > 0:
            # Sin contacto al final de lo planificado: el objeto esta en la mano mas ARRIBA de lo que cree el modelo (gemelo
            # 12 dic: el cubo, torcido en la mano, se soltaba 2 cm sobre el fondo y caia de lado). Seguir bajando DESPACIO en
            # recta hasta tocar (como pide el usuario: el objeto toca la bandeja y entonces se suelta), como mucho bajar_extra_m
            q_ahora = np.array(self.estado()["q_obj"])
            q7e = q_ahora[:7] if lado == "izquierda" else q_ahora[7:]
            Te = self.cin.fk(lado, q7e)
            ne = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)
            extra = agarre.recta(self.cin, lado, Te.translation, Te.translation - ag.get("bajar_extra_m", c["bajar_extra_m"]) * ne, Te.rotation, q7e,
                                 paso=0.005)
            if extra:
                fin2 = self.camino([self.q14(lado, q) for q in extra], c.get("t_bajar_extra_s", 5.0),
                                   f"{o.nombre}: sin tocar todavia: sigue bajando despacio hasta tocar", vigilar_suelta)
                if fin2 == "cortado":
                    self.brazos.detener()
                    self.evento(f"{o.nombre}: apoyado en la bandeja al seguir bajando: se suelta ahi")
                else:
                    self.evento(f"{o.nombre}: bajo {ag.get('bajar_extra_m', c['bajar_extra_m']) * 100:.0f} cm mas sin notar el contacto: se suelta ahi")
        if self.args.sim:                         # gemelo: donde esta DE VERDAD el objeto al soltarlo (diagnostico)
            v = verdad_objetos(self.args.dominio) or {}
            vo, vb = (v.get("objetos") or {}).get(o.nombre), (v.get("bandejas") or {})
            letra = ref["bandeja"] + ("2" if self.rondas and any(o.nombre in rr for rr in self.rondas[1:]) else "")
            if vo and letra in vb:
                d_ = np.array(vo["torso"]) - np.array(vb[letra])
                r["verdad_al_soltar"] = {"dx_cm": round(d_[0] * 100, 1), "dy_cm": round(d_[1] * 100, 1),
                                         "dz_cm": round(d_[2] * 100, 1), "inclinado": vo["inclinado_deg"]}
                self.evento(f"{o.nombre}: (gemelo) al soltar, el objeto esta a ({d_[0] * 100:+.1f}, {d_[1] * 100:+.1f}, "
                            f"{d_[2] * 100:+.1f}) cm del centro del fondo de {letra}, inclinado {vo['inclinado_deg']:.0f}")
        # Soltar (PDF §6.4.5): parado al apoyar, SUBIR `subir_antes_de_abrir` con el objeto (holgura de los dedos sobre el
        # fondo: abrir dentro de la bandeja barria el fondo o el borde, 1100-1600 gf, corte), ABRIR del todo (el objeto
        # cae 1-2 cm), y subir en recta desde donde esta la mano. Aflojar y subir lo arrastraba (8 dic).
        self.estado_maquina("ABRIR")
        q_ahora = np.array(self.estado()["q_obj"])
        q7 = q_ahora[:7] if lado == "izquierda" else q_ahora[7:]
        T = self.cin.fk(lado, q7)
        p0 = T.translation.copy()
        h_sub = ag.get("subir_antes_de_abrir", c["subir_antes_de_abrir"])    # por objeto: los altos caen mal
        n = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)    # "arriba" = normal de la mesa
        sube = agarre.recta(self.cin, lado, p0, p0 + h_sub * n, T.rotation, q7, paso=0.01)
        if sube:
            # Vigilada: con el cubo el pulgar izquierdo (en su tope) aguanta ~1000 gf y al subir con el peso llego a 1201
            # (corte, gemelo nivel 3, 10 dic). Si un dedo pasa de fuerza_subir_max_gf se para ahi y se abre ahi.
            def vigilar_subida():
                _, f = self.leer_mano(lado)
                return float(np.max(f)) > c.get("fuerza_subir_max_gf", 1100)
            fin_sub = self.camino([self.q14(lado, q) for q in sube], c["t_mover_s"],
                                  f"{o.nombre}: {h_sub * 100:.1f} cm arriba antes de abrir", vigilar_subida)
            if fin_sub == "cortado":
                self.brazos.detener()
                self.evento(f"{o.nombre}: un dedo paso de {c.get('fuerza_subir_max_gf', 1100)} gf al subir: se abre aqui")
                q_ahora = np.array(self.estado()["q_obj"])
                q7 = q_ahora[:7] if lado == "izquierda" else q_ahora[7:]
                p0 = self.cin.fk(lado, q7).translation.copy()
            else:
                q7, p0 = sube[-1], p0 + h_sub * n
        # Abrir SOLO LO JUSTO dentro de la bandeja (gemelo 12 dic: abriendo del todo los dedos chocaban con las paredes de 4.5
        # cm y tumbaban el cilindro): cada dedo abre `abrir_suelta_delta` cuentas desde donde esta; del todo ya fuera
        ag_suelta = dict(ag)
        delta = ag.get("abrir_suelta_delta", c.get("abrir_suelta_delta", 0))     # por objeto (17 dic: cubo y esfera 200)
        if delta:
            ang_ahora, _ = self.leer_mano(lado)
            ab = np.array(ag["abrir"], float)
            parcial = np.minimum(ab, ang_ahora + delta)
            parcial[5] = ab[5]                                  # la rotacion del pulgar, como en abrir
            ag_suelta["abrir"] = [int(v) for v in np.maximum(parcial, ang_ahora)]
        parados = self.abrir_vigilado(lado, ag_suelta, c["velocidad_abrir"])
        if parados:
            # Un dedo no pudo abrir (empujaba el fondo o el borde de la bandeja): retirarse asi engancha el objeto (gemelo
            # 12 dic, esfera: anular a 1244 gf, corte). Primero subir un poco en recta y volver a abrir del todo.
            # Primero ALIVIAR: los dedos atascados abren hacia fuera contra la pared o el fondo; cerrarlos un poco (hacia el
            # objeto) los separa. Subir con ellos apretando la pared los encajaba mas (gemelo 12 dic: 1324 gf, corte)
            ang_ahora, _ = self.leer_mano(lado)
            alivio = [int(v) for v in ag_suelta["abrir"]]
            for i in parados:
                alivio[i] = int(max(0, ang_ahora[i] - c.get("alivio_dedo", 150)))
            m.preforma(alivio, ag["fuerza_gf"], c["velocidad_abrir"])
            self.esperar_mano(lado, 1.0)
            mas = agarre.recta(self.cin, lado, p0, p0 + 0.015 * n, T.rotation, q7, paso=0.005)
            if mas:
                self.camino([self.q14(lado, q) for q in mas], c["t_mover_s"] / 2,
                            f"{o.nombre}: dedos {sorted(parados)} sin abrir: 1.5 cm arriba y abrir otra vez")
                q7, p0 = mas[-1], p0 + 0.015 * n
            m.preforma(ag_suelta["abrir"], ag["fuerza_gf"], c["velocidad_abrir"])
            self.esperar_mano(lado, c["t_abrir_s"])
            parados = set()
        self.estado_maquina("RETIRAR")
        arriba = agarre.recta(self.cin, lado, p0, p0 + c["levantar"] * n, T.rotation, q7)
        if arriba:
            self.camino([self.q14(lado, q) for q in arriba], c["t_subir_s"], f"{o.nombre}: subiendo")
        else:
            self.camino([self.q14(lado, q) for q in plan.subida_suelta], c["t_subir_s"], f"{o.nombre}: subiendo")
        if parados or ag_suelta["abrir"] != list(ag["abrir"]):   # ya fuera de la bandeja: terminar de abrir
            m.preforma(ag["abrir"], ag["fuerza_gf"], c["velocidad_abrir"])
        r["resultado"] = ("dejado en la bandeja" if destino.startswith("bandeja") else
                          "dejado en la cruz" if destino == "cruz" else "dejado en el relevo")
        r["fuerza_max_gf"] = self.f_max.astype(int).tolist()
        r["t_s"] = round(time.monotonic() - self.t0 - r["t0"], 1)
        return r

    def corregir_retraso(self, nombre, lado, q_arriba, puntos, donde):
        """Como el nivel 1 (robot 10-11 dic): quieto en q_arriba, el brazo real se queda 1.5-2.4 cm corto y bajo (peso y
        friccion con kp bajo; robot 11 dic, nivel 2: la esfera y el cilindro no se cogieron por eso). Se mide el error
        en el TCP (consigna - medida), se pasa a juntas con la jacobiana (minimos cuadrados amortiguados), se lleva la
        consigna de arriba ahi y se corrige CADA punto de la bajada con su propia jacobiana (con un dq fijo la bajada
        salia en diagonal). Si el error es muy pequeno o raro, no se toca nada."""
        c = self.c
        if not c.get("corregir_retraso", True):
            return list(puntos)
        self.esperar_quieto(0.5)
        e = self.estado()
        if e.get("q_med") is None:
            return list(puntos)
        sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
        q_obj, q_med = np.array(e["q_obj"])[sl], np.array(e["q_med"])[sl]
        err = self.cin.fk(lado, q_obj).translation - self.cin.fk(lado, q_med).translation
        n_err = float(np.linalg.norm(err))
        if n_err < c.get("retraso_min_m", 0.004) or n_err > c.get("retraso_max_m", 0.06):
            self.evento(f"{nombre}: retraso del brazo {donde} {n_err * 100:.1f} cm: no se corrige")
            return list(puntos)

        def dq_para(q):
            h, J = 1e-4, np.zeros((3, 7))
            yq = self.cin.fk(lado, q).translation
            for k in range(7):
                dqk = np.zeros(7)
                dqk[k] = h
                J[:, k] = (self.cin.fk(lado, q + dqk).translation - yq) / h
            return np.clip(J.T @ np.linalg.solve(J @ J.T + 0.02 ** 2 * np.eye(3), err), -0.15, 0.15)
        q_a = np.asarray(q_arriba, float)
        self.mover(self.q14(lado, q_a + dq_para(q_a)), c.get("t_corregir_s", 4.0),
                   f"{nombre}: corrige el retraso del brazo {donde} ({err[0] * 100:+.1f}, {err[1] * 100:+.1f}, "
                   f"{err[2] * 100:+.1f} cm)")
        return [np.asarray(q, float) + dq_para(np.asarray(q, float)) for q in puntos]

    def afinar(self, nombre, lado, q_plan, donde, vigilar=None):
        """Segunda correccion, ABAJO (como el nivel 1 a ~2 cm): la de arriba no basta, al bajar el brazo se vuelve a
        desviar (robot 17 dic: al cerrar, la mano real 1.0-1.6 cm a la IZQUIERDA de lo planificado en 3 de 5 agarres; el
        usuario lo vio). Se mide donde esta la mano (juntas medidas) frente al punto PLANIFICADO q_plan (sin corregir) y
        se mueve solo en horizontal (en el plano de la mesa). Devuelve el dq aplicado (ceros si no se toca)."""
        c = self.c
        cero = np.zeros(7)
        if not c.get("afinar_abajo", True) or self.args.solo_plan:
            return cero
        self.esperar_quieto(0.5)
        e = self.estado()
        if e.get("q_med") is None:
            return cero
        sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
        q_obj, q_med = np.array(e["q_obj"])[sl], np.array(e["q_med"])[sl]
        n = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)
        err = self.cin.fk(lado, np.asarray(q_plan, float)).translation - self.cin.fk(lado, q_med).translation
        err = err - (err @ n) * n                                    # solo en el plano de la mesa
        n_err = float(np.linalg.norm(err))
        if n_err < c.get("afinar_min_m", 0.005) or n_err > c.get("afinar_max_m", 0.04):
            self.evento(f"{nombre}: {donde}, la mano a {n_err * 100:.1f} cm en horizontal de lo planificado: no se afina")
            return cero
        h, J = 1e-4, np.zeros((3, 7))
        y0 = self.cin.fk(lado, q_obj).translation
        for k in range(7):
            dqk = np.zeros(7)
            dqk[k] = h
            J[:, k] = (self.cin.fk(lado, q_obj + dqk).translation - y0) / h
        dq = np.clip(J.T @ np.linalg.solve(J @ J.T + 0.02 ** 2 * np.eye(3), err), -0.15, 0.15)
        fin = self.camino([self.q14(lado, q_obj + dq)], c.get("t_afinar_s", 3.0),
                          f"{nombre}: afina {donde} ({err[0] * 100:+.1f}, {err[1] * 100:+.1f} cm)", vigilar)
        if fin == "cortado":
            self.brazos.detener()
            self.evento(f"{nombre}: al afinar un dedo toco algo: se queda ahi")
        return dq

    def abrir_vigilado(self, lado, ag, velocidad):
        """Abre la mano; un dedo que al ABRIRSE empuja algo (el pulgar contra la pared de la bandeja: 1150-1730 gf en el
        gemelo, 9 dic) se queda donde esta. El limite de fuerza de la Inspire solo actua al cerrar."""
        c = self.c
        m = self.manos[lado]
        objetivo = np.array(ag["abrir"], float)
        m.preforma(objetivo.astype(int).tolist(), ag["fuerza_gf"], velocidad)
        parados = set()
        t_fin = time.monotonic() + c["t_abrir_s"]
        while time.monotonic() < t_fin:
            self.latido()
            self.registrar()
            ang, f = self.leer_mano(lado)
            nuevos = [i for i in range(6) if f[i] > c["fuerza_abrir_max_gf"] and i not in parados]
            if nuevos:
                for i in nuevos:
                    objetivo[i] = ang[i]
                parados.update(nuevos)
                m.preforma(objetivo.astype(int).tolist(), ag["fuerza_gf"], velocidad)
                self.evento(f"  al abrir, dedo(s) {nuevos} empujaban algo ({f[nuevos].astype(int).tolist()} gf): "
                            "se quedan donde estan")
            if self.sup is not None:
                self.sup.comprobar(self.fase, lado)
            time.sleep(0.05)
        return parados

    def soltar_y_subir(self, lado, q_abajo, q_arriba, ag, nombre):
        """Agarre fallido: subir un poco ANTES de abrir (si el pulgar esta encajado contra el objeto, abrir no lo libera:
        ya esta abierto, lo empuja el brazo; gemelo 9 dic, 1324 gf al soltar para reintentar), abrir y subir."""
        self.estado_maquina("ABRIR")
        q_ahora = np.array(self.estado()["q_obj"])
        q7 = q_ahora[:7] if lado == "izquierda" else q_ahora[7:]
        T = self.cin.fk(lado, q7)
        n = np.asarray(getattr(self, "normal_mesa", (0.0, 0.0, 1.0)), float)
        sube = agarre.recta(self.cin, lado, T.translation, T.translation + 0.015 * n, T.rotation, q7, paso=0.01)
        if sube:
            # Vigilada como la de la suelta: al reintentar el cubo el indice ya iba a ~950 gf y subiendo llego a 1294 (corte,
            # gemelo nivel 3, 10 dic)
            lim = self.c.get("fuerza_subir_max_gf", 1100)
            fin = self.camino([self.q14(lado, q) for q in sube], self.c["t_mover_s"], f"{nombre}: 1.5 cm arriba antes de abrir",
                              lambda: float(np.max(self.leer_mano(lado)[1])) > lim)
            if fin == "cortado":
                self.brazos.detener()
                self.evento(f"{nombre}: un dedo paso de {lim} gf al subir: se abre aqui")
        self.abrir_vigilado(lado, ag, 500)
        self.estado_maquina("RETIRAR")
        if q_arriba is not None:
            self.mover(self.q14(lado, q_arriba), self.c["t_subir_s"], f"{nombre}: subiendo sin el objeto")

    def correr(self):
        a = self.args
        self.cin = Cinematica(self.cfg)                   # antes de conectar: cargarla no lleva latido
        # nivel2.limites_juntas_deg: limites MAS ESTRECHOS que el URDF, solo en el nivel 2 (robot 17 dic: con la esfera cerca
        # de la linea media, y 0.02, la IK pedia el hombro izquierdo en roll -15 grados y el brazo real se quedaba 5 cm
        # corto hacia dentro, seguimiento 7.9 grados; con roll -3 y +11..+23 llegaba bien)
        for lado, juntas in (self.c.get("limites_juntas_deg") or {}).items():
            lo, hi = self.cin.lim[lado]
            lo, hi = lo.copy(), hi.copy()
            for j, (l_min, l_max) in juntas.items():          # (no usar `a`: en correr() es self.args)
                if l_min is not None:
                    lo[int(j)] = max(lo[int(j)], np.radians(l_min))
                if l_max is not None:
                    hi[int(j)] = min(hi[int(j)], np.radians(l_max))
            self.cin.lim[lado] = (lo, hi)
        self.conectar()
        self.estado_maquina("MIRAR")
        if a.en_el_aire:
            res, med = self.objeto_en_el_aire(), None
        else:
            res, med, pl = self.mirar("mesa_inicio")
        if self.sup is not None and med is not None and med.ok:
            self.sup.usar_mesa(*mesa.pose_camara(self.cfg, a.camara), mesa.plano_torso(med))
        ch = self.choques(res, med)
        # MEMORIA de posiciones (robot 17 dic, idea del usuario): lo que se vio al empezar. Si al ir a por un objeto la
        # camara no lo ve (o lo ve raro), se usa lo memorizado: en el nivel 2 nadie mueve los objetos
        self.memoria = {o.nombre: (o, res, med) for o in res.objetos if o.nombre != "?"}
        if a.nivel4:
            return self.correr_nivel4(res, med, ch)
        self.estado_maquina("PLANIFICAR")
        planes = {}
        for o in res.objetos:
            with self.latiendo():
                p, mot = (self.planificar(o, res, med, ch, lado=a.mano, relevo=tuple(o.p[:2])) if a.en_el_aire
                          else self.planificar(o, res, med, ch))
            planes[o.nombre] = (p, mot)
            if p is None:
                self.evento(f"  {o.nombre}: SIN PLAN ({mot})")
        with open(os.path.join(self.salida, "plan.json"), "w") as f:
            json.dump({n: ({"lado": p.lado, "psi": p.psi_deg, "alfa": p.alfa_deg, "psi_bandeja": p.psi_bandeja_deg,
                            "p_agarre": p.p_agarre, "p_suelta": p.p_suelta, "holgura_min_m": p.holgura_min_m,
                            "q_alto": p.q_alto.tolist(), "bajada": [q.tolist() for q in p.bajada],
                            "q_transporte": p.q_transporte.tolist()} if p else {"sin_plan": mot})
                       for n, (p, mot) in planes.items()}, f, indent=1)
        resumen = {"vistos": [o.nombre for o in res.objetos], "con_plan": [n for n, (p, _) in planes.items() if p]}
        if a.solo_plan:
            return resumen
        self.confirmar()
        if a.simular_giro:
            self.sup.simular_giro(a.simular_giro)
        resultados = []
        if getattr(a, "calibrar_altura", None):
            return self.correr_calibrar_altura(resumen, ch, res, med)
        if a.nivel3:
            return self.correr_nivel3(resumen, ch)
        if a.en_el_aire:
            return self.correr_en_el_aire(resumen, ch, res)
        if a.probar_agarre:
            return self.correr_probar_agarre(resumen, ch)
        # Los que no tienen plan al principio (p. ej. otro objeto estorba a la mano) se prueban DESPUES de los demas: al
        # quitar los otros puede salir (como un "orden de recogida")
        orden = [n for n, (p, _) in planes.items() if p is not None] + [n for n, (p, _) in planes.items() if p is None]
        hechos = set()
        if self.rondas:
            for k, ronda in enumerate(self.rondas, start=1):
                self.evento(f"RONDA {k}: {ronda[0]} -> A, {ronda[1]} -> B (mano izquierda)")
                self.ciclo([n for n in orden if n in ronda] + [n for n in ronda if n not in orden], ch, resultados,
                           hechos)
                if k < len(self.rondas):
                    self.cambiar_bandejas(k, self.rondas[k])
        else:
            self.ciclo(orden, ch, resultados, hechos)
        self.estado_maquina("MIRAR", "")
        self.mirar("mesa_final")
        for n, (p, mot) in planes.items():
            if p is None and not any(r.get("objeto") == n for r in resultados):
                resultados.append({"objeto": n, "resultado": f"sin plan: {mot}"})
        self.estado_maquina("FIN", "")
        resumen.update(resultados=resultados, colocados_segun_robot=sorted(hechos))
        if getattr(self, "ronda1_gemelo", None) is not None:
            resumen["ronda1_gemelo"] = self.ronda1_gemelo
        return resumen

    def confirmar(self):
        """Palabra de confirmacion (en el robot) y el supervisor empieza a vigilar."""
        palabra = self.cfg["seguridad"]["palabra_confirmacion"]
        if self.args.robot:
            # Con latido mientras se escribe (sin el, el cuerpo recuperaba los brazos a los 2 s: robot, nivel 1, 10 dic)
            with self.latiendo(120.0):
                conf = input(f"Las manos y los brazos van a moverse. Escribe {palabra} para seguir: ").strip()
            if conf != palabra:
                raise Parar("no confirmado")
        self.sup.empezar()

    def cambiar_bandejas(self, k, siguiente):
        """Entre rondas (solo izquierda): el operador quita las bandejas A y B con sus objetos y pone las de los dos
        siguientes. En el gemelo lo hace su "operador" (mensaje cambiar_bandejas)."""
        self.estado_maquina("CAMBIO_BANDEJAS", "")
        color = {"cubo": "blanca", "esfera": "roja", "cilindro": "azul", "prisma": "naranja"}
        texto = (f"RONDA {k} terminada. CAMBIA LAS BANDEJAS: quita la de A y la de B (con sus objetos) y pon la "
                 f"{color.get(siguiente[0], '')} ({siguiente[0]}) en A (cerca) y la {color.get(siguiente[1], '')} "
                 f"({siguiente[1]}) en B (lejos). Sin tocar los otros objetos.")
        self.evento(texto)
        if self.args.sim:
            r = control_gemelo(self.args.dominio, {"cambiar_bandejas": 1})
            self.ronda1_gemelo = (r or {}).get("ronda1")
            self.evento(f"gemelo: el operador cambio las bandejas; quedaron dentro: {self.ronda1_gemelo}")
            self.esperar_quieto(2.0)
        else:
            with self.latiendo(600.0):
                input(">>> Cuando esten cambiadas (y tus manos fuera de la mesa), pulsa Enter: ")
        self.evento(f"RONDA {k + 1}")

    def elegir(self, nombre, res):
        """El objeto `nombre` de una mirada. Si hay posicion memorizada, el mas cercano a ella; uno a mas de
        `memoria_max_m` de lo memorizado y con confianza < `memoria_conf_min` no se cree (robot 17 dic: tras dejar el
        cubo salio un "prisma" falso de conf 0.03 en el borde del fondo de la mesa)."""
        cands = [x for x in res.objetos if x.nombre == nombre]
        mem = getattr(self, "memoria", {}).get(nombre)
        if not cands:
            return None
        if mem is None:
            return max(cands, key=lambda x: x.confianza)
        p0 = np.asarray(mem[0].p[:2], float)
        o = min(cands, key=lambda x: float(np.linalg.norm(np.asarray(x.p[:2]) - p0)))
        lejos = float(np.linalg.norm(np.asarray(o.p[:2]) - p0))
        if lejos > self.c.get("memoria_max_m", 0.06) and o.confianza < self.c.get("memoria_conf_min", 0.2):
            self.evento(f"{nombre}: el visto esta a {lejos * 100:.0f} cm de lo memorizado y con conf {o.confianza:.2f}: no se cree")
            return None
        return o

    def ciclo(self, pendientes, ch, resultados, hechos):
        """Coge y deja los objetos de `pendientes` en orden (mirando otra vez antes de cada uno). Los que no tienen
        plan se aplazan una vez (al quitar los otros puede salir)."""
        pendientes = list(pendientes)
        aplazado_con = {}                                 # nombre -> cuantos hechos habia cuando se aplazo
        while pendientes:
            nombre = pendientes.pop(0)
            for intento in range(1, self.c["intentos"] + 1):
                # Mirar otra vez antes de cada agarre (el objeto pudo moverse; PDF §6.2.6)
                self.estado_maquina("MIRAR", nombre)
                res2, med2, _ = self.mirar(f"antes_{nombre}_{intento}")
                o = self.elegir(nombre, res2)
                # Robot 17 dic: la esfera se vio al empezar y no al ir a por ella (0 objetos; otra vez como "?" y 3.5 cm
                # corrida, con objetos falsos en el borde del fondo): se saltaba. Ahora se vuelve a mirar `remirar` veces
                # y, si sigue sin verse, se usa la posicion MEMORIZADA (y la mesa de aquella mirada)
                for k_m in range(1, self.c.get("remirar", 2) + 1):
                    if o is not None:
                        break
                    self.evento(f"{nombre}: no se ve: se mira otra vez ({k_m})")
                    self.esperar_quieto(1.0)
                    res2, med2, _ = self.mirar(f"antes_{nombre}_{intento}_otra{k_m}")
                    o = self.elegir(nombre, res2)
                if o is None and nombre in getattr(self, "memoria", {}):
                    o, res2, med2 = self.memoria[nombre]
                    res2 = copy.copy(res2)                    # sin los ya dejados en su bandeja (no son obstaculos)
                    res2.objetos = [x for x in res2.objetos if x.nombre not in hechos]
                    self.evento(f"{nombre}: no se ve: se usa su posicion MEMORIZADA ({o.p[0]:.3f}, {o.p[1]:+.3f})")
                elif o is not None:
                    self.memoria[nombre] = (o, res2, med2)
                if o is None:
                    self.evento(f"{nombre}: ya no se ve: se salta")
                    resultados.append({"objeto": nombre, "resultado": "no se ve"})
                    break
                self.estado_maquina("PLANIFICAR")
                with self.latiendo():
                    plan, mot = self.planificar(o, res2, med2, ch)
                if plan is None:
                    if pendientes and aplazado_con.get(nombre) != len(hechos):
                        aplazado_con[nombre] = len(hechos)
                        pendientes.append(nombre)
                        self.evento(f"{nombre}: SIN PLAN por ahora ({mot[:80]}): se prueba despues de los demas")
                        break
                    self.evento(f"{nombre}: SIN PLAN ({mot})")
                    resultados.append({"objeto": nombre, "resultado": f"sin plan: {mot}"})
                    break
                r = self.coger_y_dejar(o, plan, agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], plan.lado, o))
                r["intento"] = intento
                self.estado_maquina("ESPERA")
                self.mover(self.q_espera, self.c["t_mover_s"], "brazos a la pose de espera")
                resultados.append(r)
                if r["resultado"] == "dejado en la bandeja":
                    hechos.add(nombre)
                    break

    def correr_probar_agarre(self, resumen, ch):
        """Coge SOLO un objeto, lo levanta, lo sostiene, lo vuelve a dejar donde estaba y abre (sin transporte)."""
        nombre, a, c = self.args.probar_agarre, self.args, self.c
        self.estado_maquina("MIRAR", nombre)
        res, med, _ = self.mirar(f"prueba_{nombre}")
        o = next((x for x in res.objetos if x.nombre == nombre), None)
        if o is None:
            raise Parar(f"no se ve {nombre}")
        self.estado_maquina("PLANIFICAR")
        with self.latiendo():
            plan, mot = self.planificar(o, res, med, ch, lado=a.mano)
        if plan is None:
            raise Parar(f"{nombre}: sin plan ({mot})")
        ref = agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], plan.lado, o)
        etapa = getattr(a, "etapa", "sujetar")
        self.evento(f"PRUEBA {nombre}: etapa '{etapa}' con la mano {plan.lado}")
        if etapa == "bandeja":                    # el ciclo entero del nivel 2, con este objeto solo
            r = self.coger_y_dejar(o, plan, ref)
            r["etapa"] = etapa
            self.estado_maquina("ESPERA")
            self.mover(self.q_espera, c["t_mover_s"], "brazos a la pose de espera")
            self.evento(f"PRUEBA {nombre} ({plan.lado}), etapa bandeja: {r.get('resultado')}")
            if self.args.sim:
                time.sleep(1.0)
            resumen.update(prueba_agarre=r)
            self.estado_maquina("FIN", "")
            return resumen
        ag, lado, m = ref["agarre"], plan.lado, self.manos[plan.lado]
        self.lado_activo, self.f_max = lado, np.zeros(6)
        r = {"objeto": nombre, "lado": lado, "agarre": dict(ag), "p_visto": o.p, "etapa": etapa}
        self.estado_maquina("PREFORMA", nombre)
        m.preforma(ag["preforma"], ag["fuerza_gf"], 1000)
        self.esperar_mano(lado, 1.2)
        self.estado_maquina("APROXIMAR")
        self.mover(self.q14(lado, plan.q_alto), c["t_mover_s"], f"{nombre}: mano {lado} sobre el objeto")
        bajada = self.corregir_retraso(nombre, lado, plan.q_alto, plan.bajada, "sobre el objeto")
        self.estado_maquina("BAJAR")
        self.camino([self.q14(lado, q) for q in bajada], c["t_bajar_s"], f"{nombre}: bajando")
        e = self.estado()
        sl = slice(0, 7) if lado == "izquierda" else slice(7, 14)
        r["tcp_error_mm"] = np.round((self.cin.fk(lado, np.array(e["q_med"])[sl]).translation
                                      - self.cin.fk(lado, np.array(e["q_obj"])[sl]).translation) * 1000, 1).tolist()
        self.estado_maquina("CERRAR")
        self.cerrar_mano(lado, ag)
        ok, txt = self.agarre_ok(lado)
        r["cerrar"] = txt
        self.evento(f"PRUEBA {nombre}: al cerrar {'AGARRADO' if ok else 'NO agarrado'}: {txt}")
        if ok and etapa == "cerrar":
            r["resultado"] = "agarrado (etapa cerrar: no se levanta)"
        elif ok:
            self.estado_maquina("LEVANTAR")
            self.camino([self.q14(lado, q) for q in plan.subida], c["t_subir_s"], f"{nombre}: levantando")
            self.esperar_mano(lado, getattr(a, "sostener", 3.0), c["fuerza_reintento_gf"])
            ok2, txt2 = self.agarre_ok(lado)
            r["arriba"] = txt2
            self.evento(f"PRUEBA {nombre}: arriba, {getattr(a, 'sostener', 3.0):.0f} s despues, "
                        f"{'LO SUJETA' if ok2 else 'YA NO LO SUJETA'}: {txt2}")
            self.estado_maquina("BAJAR_SUELTA")
            self.camino([self.q14(lado, q) for q in list(reversed(plan.subida))[1:] + [bajada[-1]]],
                        c["t_bajar_s"], f"{nombre}: devolviendolo a su sitio")
            r["resultado"] = "sujeto arriba" if ok2 else "se cayo arriba"
        else:
            r["resultado"] = "no agarrado"
        self.soltar_y_subir(lado, bajada[-1], plan.q_alto, ag, nombre)
        self.estado_maquina("ESPERA")
        self.mover(self.q_espera, c["t_mover_s"], "brazos a la pose de espera")
        r["fuerza_max_gf"] = self.f_max.astype(int).tolist()
        self.evento(f"PRUEBA {nombre} ({lado}): {r['resultado']}; fuerza max por dedo {r['fuerza_max_gf']} gf; error del TCP "
                    f"al bajar {r['tcp_error_mm']} mm")
        resumen.update(prueba_agarre=r)
        self.estado_maquina("FIN", "")
        return resumen

    def objeto_en_el_aire(self):
        """--en-el-aire: SIN mesa ni camara. Un objeto VIRTUAL (medidas de la tabla) sobre una mesa virtual a la altura
        de la real (z del torso medida en el nivel 1 del robot, 11 dic: -0.079), en --punto. El plan sale igual que en
        la mesa (misma pose de la mano, palma abajo): la mano baja hasta donde estaria el objeto, en el aire."""
        from reto.objetos import Objeto, ResultadoObjetos
        a = self.args
        ref = self.cfg["nivel2"]["objetos"][a.probar_agarre]
        lado = a.mano or LADO_BANDEJA[ref["bandeja"]]
        # El prisma de pie, cogido por arriba, a x 0.40 solo tiene plan con la muneca girada 80 grados (13 dic): mas lejos
        x0 = 0.44 if a.probar_agarre == "prisma" else 0.40
        x, y = (float(v) for v in a.punto.split(",")) if a.punto else (x0, 0.12 if lado == "izquierda" else -0.12)
        z = a.z_mesa
        k, giro = 0, 0.0
        if a.probar_agarre == "prisma" and ref.get("orientaciones") and self.cfg["escena"].get("prisma_de_pie"):
            # Robot 13 dic: el prisma va DE PIE (orientacion 1); antes se probaba tumbado (4 cm, otro agarre)
            ref = dict(ref, **ref["orientaciones"][0])
            k = 1
        if getattr(a, "echado", False):
            # 12 dic (banco): el cilindro ECHADO se ve como una caja alargada 8 x 5 x 5 (orientacion 1) y se coge con los
            # dedos cruzando su eje. Solo en memoria, para esta prueba: la tabla de la config no cambia
            if a.probar_agarre != "cilindro":
                raise Parar("--echado es solo para el cilindro")
            ref["orientaciones"] = [{"alto": 0.05, "ancho": 0.05, "largo": 0.08, "forma": "caja"}]
            ref["agarre_orientaciones"] = [dict(ref["agarre"], psi_desvios=[10, 20])]
            ref = dict(ref, **ref["orientaciones"][0])
            k, giro = 1, float(a.giro)
        o = Objeto(a.probar_agarre, (x, y, z + ref["alto"] / 2), giro, ref["alto"], ref["ancho"], ref["largo"],
                   0.0, 0.0, 1.0, 0, (0, 0), orientacion=k)
        self.normal_mesa = (0.0, 0.0, 1.0)
        self.evento(f"EN EL AIRE: {a.probar_agarre}{' ECHADO (eje a %.0f grados)' % giro if getattr(a, 'echado', False) else (' DE PIE' if k else '')} virtual en ({x:.2f}, {y:+.2f}), mesa virtual a z {z:.3f} del torso "
                    f"(sin camara); mano {lado}")
        return ResultadoObjetos(True, objetos=[o], normal_torso=(0.0, 0.0, 1.0), z_mesa_torso=z)

    def pedir(self, texto, max_s=600.0):
        """Espera lo que escriba el operador (Enter) SIN dejar de vigilar: latido al cuerpo y el supervisor midiendo cada
        0.3 s (self.latido). Robot 13 dic: antes, mientras se esperaba, el supervisor no media; la IMU derivo 6.8 grados en
        2.5 min (2.7 grados/min) sin que se siguiera su deriva, y al volver el giro "por la IMU" dio -7.3 grados con las
        piernas quietas (0.01): salida segura falsa. Si pasan max_s sin respuesta, se para."""
        import select
        print(texto, end="", flush=True)
        t_fin = time.monotonic() + max_s
        while time.monotonic() < t_fin:
            self.latido()
            self.registrar()
            if select.select([sys.stdin], [], [], 0.2)[0]:
                linea = sys.stdin.readline()
                if not linea:                                   # stdin cerrado (sin terminal): como Enter
                    return ""
                return linea.rstrip("\n")
        raise Parar(f"sin respuesta del operador en {max_s:.0f} s")

    def correr_en_el_aire(self, resumen, ch, res):
        """La pose REAL de agarre (palma abajo, como sobre la mesa) pero en el aire: tu pones el objeto entre los dedos,
        cierra, lo sueltas, lo levanta y lo sostiene, lo baja y abre con tu mano debajo."""
        nombre, a, c = self.args.probar_agarre, self.args, self.c
        o = res.objetos[0]
        self.estado_maquina("PLANIFICAR", nombre)
        with self.latiendo():
            # Sin bandeja: el destino es el mismo sitio (no se transporta; asi la bandeja no limita el plan)
            plan, mot = self.planificar(o, res, None, ch, lado=a.mano, relevo=tuple(o.p[:2]))
        if plan is None:
            raise Parar(f"{nombre}: sin plan en el aire ({mot}); probar otro --punto")
        ref = agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], plan.lado, o)
        ag, lado, m = ref["agarre"], plan.lado, self.manos[plan.lado]
        etapa = getattr(a, "etapa", "sujetar")
        self.lado_activo, self.f_max = lado, np.zeros(6)
        r = {"objeto": nombre, "lado": lado, "agarre": dict(ag), "en_el_aire": True, "p_virtual": list(o.p),
             "etapa": etapa}
        self.estado_maquina("PREFORMA", nombre)
        m.preforma(ag["preforma"], ag["fuerza_gf"], 1000)
        self.esperar_mano(lado, 1.2)
        self.estado_maquina("APROXIMAR")
        self.mover(self.q14(lado, plan.q_alto), c["t_mover_s"], f"{nombre}: mano {lado} sobre el sitio del objeto")
        self.estado_maquina("BAJAR")
        # Como en la mesa: compensar lo que el brazo real se queda atras/abajo (13 dic: sin esto, en el aire la mano
        # bajaba ~2 cm mas que en la mesa y los dedos tocaban la mano del operador)
        bajada = self.corregir_retraso(nombre, lado, plan.q_alto, plan.bajada, "sobre el sitio del objeto")
        self.camino([self.q14(lado, q) for q in bajada], c["t_bajar_s"], f"{nombre}: bajando (en el aire)")
        self.estado_maquina("COLOCAR")
        self.pedir(f"\n>>> Pon {nombre} entre los dedos COMO SI ESTUVIERA EN LA MESA (apoyado en tu mano, como si fuera "
                   "el tablero) y pulsa Enter: la mano cierra. ")
        self.estado_maquina("CERRAR")
        self.cerrar_mano(lado, ag)
        ok, txt = self.agarre_ok(lado)
        r["cerrar"] = txt
        self.evento(f"EN EL AIRE {nombre}: al cerrar {'AGARRADO' if ok else 'NO agarrado'}: {txt}")
        if ok and etapa != "cerrar":
            self.pedir(">>> RETIRA tu mano de debajo (pero cerca, por si cae) y pulsa Enter: lo levanta. ")
            self.estado_maquina("LEVANTAR")
            self.camino([self.q14(lado, q) for q in plan.subida], c["t_subir_s"], f"{nombre}: levantando")
            self.esperar_mano(lado, getattr(a, "sostener", 3.0), c["fuerza_reintento_gf"])
            ok2, txt2 = self.agarre_ok(lado)
            r["arriba"] = txt2
            self.evento(f"EN EL AIRE {nombre}: arriba, {getattr(a, 'sostener', 3.0):.0f} s despues, "
                        f"{'LO SUJETA' if ok2 else 'YA NO LO SUJETA'}: {txt2}")
            self.estado_maquina("BAJAR_SUELTA")
            self.camino([self.q14(lado, q) for q in list(reversed(plan.subida))[1:] + [bajada[-1]]],
                        c["t_bajar_s"], f"{nombre}: bajandolo")
            r["resultado"] = "sujeto arriba" if ok2 else "se cayo arriba"
        else:
            r["resultado"] = "agarrado (etapa cerrar)" if ok else "no agarrado"
        self.pedir(">>> Pon tu mano DEBAJO del objeto y pulsa Enter: la mano abre. ")
        self.estado_maquina("ABRIR")
        self.abrir_vigilado(lado, ag, 500)
        self.estado_maquina("RETIRAR")
        self.mover(self.q14(lado, plan.q_alto), c["t_subir_s"], f"{nombre}: subiendo sin el objeto")
        self.estado_maquina("ESPERA")
        self.mover(self.q_espera, c["t_mover_s"], "brazos a la pose de espera")
        r["fuerza_max_gf"] = self.f_max.astype(int).tolist()
        self.evento(f"EN EL AIRE {nombre} ({lado}): {r['resultado']}; fuerza max por dedo {r['fuerza_max_gf']} gf")
        resumen.update(prueba_agarre=r)
        self.estado_maquina("FIN", "")
        return resumen

    def correr_calibrar_altura(self, resumen, ch, res, med):
        """--calibrar-altura OBJ: la mano con la pose y la preforma de agarre de OBJ (palma abajo, dedos alfa grados) va a
        varios puntos de la mesa VACIA y se para con la punta del PULGAR (lo mas bajo de la mano) a varias alturas sobre la
        mesa medida por la camara. En cada parada el programa dice a que altura cree el MODELO (juntas MEDIDAS y mesa de la
        camara) que esta cada yema; el operador mide con una cinta la del pulgar y la del indice y lo escribe. Al final: el
        error medio (medido - modelo). Es la misma cadena que usa el agarre (camara, mesa, retraso del brazo corregido)."""
        a, c = self.args, self.c
        nombre = a.calibrar_altura
        ref = agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], "izquierda", None)
        ag, lado, m = ref["agarre"], "izquierda", self.manos["izquierda"]
        n = np.asarray(res.normal_torso, float)
        n = n / np.linalg.norm(n)
        z0 = res.z_mesa_torso + c.get("correccion_altura_mesa_m", 0.0)     # la misma correccion que el agarre
        R = agarre.orientacion(ag["alfa"], ag.get("psi", 0.0), n)
        puntos = [tuple(float(v) for v in p.split(",")) for p in a.puntos.split(";")]
        alturas = [float(v) / 100.0 for v in a.alturas.split(",")]
        dedos = {"pulgar": ("thumb",), "indice": ("index",), "medio": ("middle",), "anular": ("ring",),
                 "menique": ("pinky",)}
        salida = open(os.path.join(self.salida, "calibrar_altura.csv"), "w")
        salida.write("x,y,altura_pedida_cm," + ",".join(f"modelo_{d}_cm" for d in dedos) +
                     ",medido_pulgar_cm,medido_indice_cm\n")
        self.lado_activo, self.f_max = lado, np.zeros(6)
        m.preforma(ag["preforma"], ag["fuerza_gf"], 1000)
        self.esperar_mano(lado, 1.2)
        q_prev = self.q_espera[:7]
        errores = {"pulgar": [], "indice": []}

        def plano(x, y):
            return np.array([x, y, z0 - (n[0] * x + n[1] * y) / n[2]])

        def tocando():
            _, f = self.leer_mano(lado)
            return bool(np.any(f[:5] > c.get("calibrar_altura_toque_gf", 250)))
        self.evento(f"CALIBRAR ALTURA con la pose de agarre de {nombre} (alfa {ag['alfa']}, preforma {ag['preforma']}); mesa "
                    f"de la camara a z {z0:.3f} del torso; alturas del PULGAR {[round(h * 100, 1) for h in alturas]} cm")
        for (x, y) in puntos:
            base = plano(x, y)
            with self.latiendo():
                off = agarre.tcp_sobre_dedos(self.cin, ch, lado, R, q_prev, ag["preforma"], n, base + 0.15 * n)
            if off is None:
                self.evento(f"  ({x:.2f}, {y:+.2f}): sin IK: se salta")
                continue
            p_alto = base + (max(alturas) + off + 0.06) * n
            q_alto, ok, _, _ = self.cin.ik(lado, pin.SE3(R, p_alto), q_prev)
            if not ok:
                self.evento(f"  ({x:.2f}, {y:+.2f}): sin IK arriba: se salta")
                continue
            self.estado_maquina("APROXIMAR", f"punto ({x:.2f}, {y:+.2f})")
            self.mover(self.q14(lado, q_alto), c["t_mover_s"], f"mano sobre ({x:.2f}, {y:+.2f})")
            q_ant, p_ant = q_alto, p_alto
            for h in sorted(alturas, reverse=True):
                p_h = base + (h + off) * n
                tramo = agarre.recta(self.cin, lado, p_ant, p_h, R, q_ant)
                if tramo is None:
                    self.evento(f"  pulgar a {h * 100:.1f} cm: sin IK: se salta")
                    continue
                tramo = self.corregir_retraso("calibrar", lado, q_ant, tramo, f"sobre {h * 100:.1f} cm")
                self.estado_maquina("BAJAR")
                if self.camino([self.q14(lado, q) for q in tramo], c["t_bajar_s"], f"pulgar a {h * 100:.1f} cm",
                               vigilar=tocando) == "cortado":
                    self.evento("  un dedo toco algo (> 250 gf): se para aqui y se sube")
                    self.brazos.detener()
                    break
                q_ant, p_ant = tramo[-1], p_h
                self.esperar_quieto(1.0)
                e = self.estado()
                q_med = np.array(e["q_med"])[:7]
                ang, _ = self.leer_mano(lado)
                ch.poner({lado: q_med}, dedos={lado: ang.astype(int).tolist()})
                pref = "L_"
                mod = {}
                for d, claves in dedos.items():
                    hs = [float((ch.punto_mas_bajo(lado, b, n) - plano(x, y)) @ n)
                          for b in (mujoco_nombre(ch, i) for i in range(ch.m.nbody))
                          if b.startswith(pref) and any(k in b for k in claves)]
                    mod[d] = min(hs) * 100 if hs else float("nan")
                self.evento(f"  ({x:.2f}, {y:+.2f}), pulgar pedido a {h * 100:.1f} cm. MODELO (juntas medidas): " +
                            ", ".join(f"{d} {v:.1f}" for d, v in mod.items()) + " cm")
                txt = self.pedir(">>> Mide con la cinta, desde la MESA, la punta del PULGAR y la del INDICE (cm), p. ej. "
                                 "'1.8 4.0' (Enter = saltar): ").replace(",", ".").split()
                med_p = float(txt[0]) if len(txt) > 0 else float("nan")
                med_i = float(txt[1]) if len(txt) > 1 else float("nan")
                if not np.isnan(med_p):
                    errores["pulgar"].append(med_p - mod["pulgar"])
                if not np.isnan(med_i):
                    errores["indice"].append(med_i - mod["indice"])
                salida.write(f"{x:.3f},{y:.3f},{h * 100:.1f}," + ",".join(f"{v:.2f}" for v in mod.values()) +
                             f",{med_p},{med_i}\n")
                salida.flush()
            self.estado_maquina("SUBIR")
            self.mover(self.q14(lado, q_alto), c["t_subir_s"], "subiendo")
            q_prev = q_alto
        salida.close()
        self.estado_maquina("ESPERA")
        self.mover(self.q_espera, c["t_mover_s"], "brazos a la pose de espera")
        r = {d: (round(float(np.mean(v)), 2), round(float(np.max(np.abs(v))), 2), len(v)) for d, v in errores.items() if v}
        for d, (med_e, max_e, k) in r.items():
            self.evento(f"CALIBRAR ALTURA, {d}: medido - modelo = {med_e:+.2f} cm de media (max {max_e:.2f}, {k} medidas)")
        if not r:
            self.evento("CALIBRAR ALTURA: sin medidas")
        resumen.update(calibrar_altura=r, z_mesa_torso=z0)
        self.estado_maquina("FIN", "")
        return resumen

    # ------------------------------------------------------------------ NIVEL 4
    def ajustar_nivel4(self, nombre):
        """La suelta del nivel 4 es sobre el tablero (sin paredes): se cambian en la tabla del objeto (todas sus
        orientaciones) los parametros de suelta por los de nivel4.agarre (+ nivel4.por_objeto[nombre])."""
        c4 = self.cfg["nivel4"]
        cambios = dict(c4.get("agarre") or {}, **((c4.get("por_objeto") or {}).get(nombre) or {}))
        ref = self.cfg["nivel2"]["objetos"][nombre]
        ref["agarre"] = dict(ref["agarre"], **cambios)
        if ref.get("agarre_orientaciones"):
            ref["agarre_orientaciones"] = [dict(x, **cambios) for x in ref["agarre_orientaciones"]]
        return cambios

    def buscar_cruz(self, res, med, etiqueta):
        """La cruz del nivel 4 (una pegatina como las dianas del nivel 1) en el CENTRO del tablero: la diana vista mas
        cercana al centro medido de la mesa, a menos de nivel4.cruz_buscar_m, y no encima de un objeto."""
        c4 = self.cfg["nivel4"]
        if c4.get("cruz_xy"):
            return tuple(float(v) for v in c4["cruz_xy"]), "nivel4.cruz_xy (config)"
        centro = mesa.centro_tablero(self.cfg, med)
        R, t = mesa.pose_camara(self.cfg, self.args.camara)
        fs = self.fotos(self.args.n_fotos)
        with self.latiendo():
            rd = dianas.detectar(fs, self.cfg, R, t)
            cv2.imwrite(os.path.join(self.salida, f"{etiqueta}.png"), dianas.dibujar(fs[-1].color, rd))
        self.evento(f"{etiqueta}: {len(rd.dianas)} cruces vistas; centro del tablero ({centro[0]:.3f}, {centro[1]:+.3f})")
        d, dist = dianas.cruz_central(rd.dianas, res.objetos, centro, c4.get("cruz_buscar_m", 0.10))
        if d is None:
            return None, dist
        return (float(d.p[0]), float(d.p[1])), f"vista a {dist * 100:.1f} cm del centro del tablero (conf {d.confianza:.2f})"

    def correr_nivel4(self, res, med, ch):
        """NIVEL 4 (merito, PDF §4): el objeto `--nivel4` (no redondo) sobre la cruz del centro del tablero GIRADO 90
        grados respecto de como esta; cumple con el centro a <= 1.5 cm de la cruz y el giro a <= 15 grados. La mano gira
        la muneca entre coger y soltar (el objeto no gira en la mano).
        Con la izquierda (hombro en roll >= -5) sobre la cruz la muneca solo llega a psi -60..-15: 90 grados de una vez
        no caben (modelo, 17 dic). Por eso, si no hay plan directo, en DOS agarres: (1) se gira g1 en un punto
        intermedio de nivel4.intermedios, donde la muneca tiene mas recorrido (en (0.42, 0.10) va de -100 a +10), y
        (2) se lleva a la cruz girando lo que falta (casi siempre 0). Se mira otra vez antes del segundo agarre. Al
        final la camara mide el error (y hay que comprobarlo con la regla)."""
        a, c4 = self.args, self.cfg["nivel4"]
        nombre = a.nivel4
        if nombre not in self.cfg["nivel2"]["objetos"]:
            raise Parar(f"--nivel4 {nombre}: no esta en la tabla ({list(self.cfg['nivel2']['objetos'])})")
        cambios = self.ajustar_nivel4(nombre)
        if c4.get("psi_agarre_rango") is not None:     # coger con la muneca como en el nivel 2; el giro, al soltar
            self.c = dict(self.c, psi_agarre_rango=c4["psi_agarre_rango"])
        T0 = float(c4["giro_deg"])
        self.evento(f"NIVEL 4: {nombre} a la cruz girado {T0:+.0f} grados (suelta sobre el tablero: {cambios})")
        cruz, txt = self.buscar_cruz(res, med, "cruz")
        if cruz is None:
            raise Parar(f"no se encuentra la cruz: {txt} (o pon nivel4.cruz_xy en la config)")
        self.evento(f"cruz en ({cruz[0]:.3f}, {cruz[1]:+.3f}): {txt}")
        o = self.elegir(nombre, res)
        if o is None:
            raise Parar(f"no se ve {nombre}")
        ref0 = agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], "izquierda", o)
        cuadrado = abs(ref0["ancho"] - ref0["largo"]) < c4.get("cuadrado_m", 0.015)
        sim = 90.0 if cuadrado else 180.0                 # simetria de la planta: un giro de 90 en un cuadrado no se ve
        giro0 = o.giro_deg
        self.evento(f"{nombre}: en ({o.p[0]:.3f}, {o.p[1]:+.3f}) giro {giro0:+.0f}"
                    + (" (planta CUADRADA: la camara no distingue 90 grados; cuenta el giro de la muneca)" if cuadrado else ""))
        resumen = {"nivel": 4, "objeto": nombre, "cruz": cruz, "cruz_como": txt, "p_inicial": o.p, "giro_inicial": giro0,
                   "planta_cuadrada": cuadrado, "pasos": []}
        self.estado_maquina("PLANIFICAR", nombre)
        with self.latiendo(600.0):
            pasos, mot = self.plan_nivel4(o, res, med, ch, cruz, T0)
        if pasos is None:
            resumen.update(con_plan=False, sin_plan=mot)
            self.evento(f"{nombre}: SIN PLAN ({mot})")
            return resumen
        T = sum(g for _, g, _ in pasos)                  # +90 o -90 (iguales para una planta rectangular)
        objetivo = giro0 + T
        resumen.update(con_plan=True, giro_pedido=objetivo,
                       plan=[{"destino": d, "giro": g} for _, g, d in pasos])
        self.evento(f"{nombre}: PLAN NIVEL 4: " + "; ".join(
            f"{'girar ' + format(g, '+.0f') + ' y ' if abs(g) > 0.5 else ''}dejar en "
            f"{'la cruz' if d == cruz else '(' + format(d[0], '.2f') + ', ' + format(d[1], '+.2f') + ')'}" for _, g, d in pasos))
        if a.solo_plan:
            return resumen
        self.confirmar()
        plan = pasos[0][0]
        donde = tuple(o.p[:2])                              # donde esta el objeto ahora (para encontrarlo al volver a mirar)
        terminado = True
        for k, (_, g, dxy) in enumerate(pasos, start=1):
            hecho = False
            for intento in range(1, self.c["intentos"] + 1):
                if k > 1 or intento > 1:                    # mirar otra vez y planificar este agarre con lo visto
                    self.estado_maquina("MIRAR", nombre)
                    res, med, _ = self.mirar(f"nivel4_agarre{k}_{intento}")
                    o = min((x for x in res.objetos if x.nombre in (nombre, "?")),
                            key=lambda x: math.hypot(x.p[0] - donde[0], x.p[1] - donde[1]), default=None)
                    if o is None or math.hypot(o.p[0] - donde[0], o.p[1] - donde[1]) > 0.08:
                        raise Parar(f"{nombre}: no se ve cerca de ({donde[0]:.2f}, {donde[1]:+.2f})")
                    o = copy.copy(o)
                    o.nombre = nombre
                    donde = tuple(o.p[:2])
                    self.estado_maquina("PLANIFICAR", nombre)
                    with self.latiendo():
                        plan, mot = self.planificar(o, res, med, ch, lado=a.mano, destino_xy=dxy, giro_suelta=g,
                                                    destino_nombre="cruz" if dxy == cruz else "punto intermedio")
                    if plan is None:
                        raise Parar(f"{nombre}: sin plan para el agarre {k} ({mot})")
                plan.destino = "cruz" if dxy == cruz else "punto intermedio"
                self.evento(f"{nombre}: agarre {k}/{len(pasos)} (intento {intento}): a {plan.destino}, el objeto gira "
                            f"{g:+.0f} grados (la muneca de psi {plan.psi_deg:+.0f} a {plan.psi_bandeja_deg:+.0f})")
                r = self.coger_y_dejar(o, plan, agarre.agarre_de(self.cfg["nivel2"]["objetos"][nombre], plan.lado, o))
                r.update(paso=k, intento=intento)
                self.estado_maquina("ESPERA")
                self.mover(self.q_espera, self.c["t_mover_s"], "brazos a la pose de espera")
                resumen["pasos"].append(r)
                if r["resultado"].startswith("dejado"):
                    donde, hecho = tuple(dxy), True
                    break
                self.evento(f"{nombre}: agarre {k}, intento {intento}: {r['resultado']}: se mira otra vez")
            if not hecho:
                self.evento(f"{nombre}: agarre {k}: {self.c['intentos']} intentos sin conseguirlo: se para")
                terminado = False
                break
        resumen["terminado"] = terminado
        # Medir
        self.estado_maquina("MIRAR", "")
        resf, _, _ = self.mirar("mesa_final")
        of = min((x for x in resf.objetos if x.nombre in (nombre, "?")),
                 key=lambda x: math.hypot(x.p[0] - cruz[0], x.p[1] - cruz[1]), default=None)
        if of is not None:
            err_cm = 100 * math.hypot(of.p[0] - cruz[0], of.p[1] - cruz[1])
            err_g = abs(((of.giro_deg - objetivo + sim / 2) % sim) - sim / 2)
            ok = err_cm <= c4.get("tolerancia_cm", 1.5) and err_g <= c4.get("tolerancia_deg", 15)
            resumen.update(p_final=of.p, giro_final=of.giro_deg, error_cm=round(err_cm, 1), error_giro_deg=round(err_g, 1),
                           cumple_segun_camara=ok)
            self.evento(f"NIVEL 4 (camara): {nombre} a {err_cm:.1f} cm de la cruz, giro {of.giro_deg:+.0f} (pedido "
                        f"{objetivo:+.0f}, error {err_g:.0f} grados{', mod 90' if cuadrado else ''}) -> "
                        f"{'CUMPLE' if ok else 'NO cumple'} (<= {c4.get('tolerancia_cm', 1.5)} cm y <= "
                        f"{c4.get('tolerancia_deg', 15)} grados). Compruebalo con la regla.")
        else:
            self.evento("NIVEL 4: la camara no ve el objeto en la cruz al final")
        self.estado_maquina("FIN", "")
        return resumen

    def plan_nivel4(self, o, res, med, ch, cruz, T0):
        """[(plan del primer agarre, giro, destino_xy), (None, giro, destino_xy)...] o (None, motivo). Primero directo
        a la cruz con +-T0; si no, por un punto intermedio libre: g1 alli y T - g1 en la cruz (el segundo se comprueba
        con el objeto supuesto en el intermedio, girado g1; en la tirada se vuelve a planificar con lo visto)."""
        c4, lado = self.cfg["nivel4"], self.args.mano
        for T in (T0, -T0):
            p, mot = self.planificar(o, res, med, ch, lado=lado, destino_xy=cruz, giro_suelta=T)
            if p is not None:
                return [(p, T, cruz)], ""
        self.evento(f"  {o.nombre}: directo a la cruz no ({mot[:70]}): por un punto intermedio")
        otros = [x for x in res.objetos if x is not o and math.hypot(x.p[0] - o.p[0], x.p[1] - o.p[1]) > 0.05]
        libres = []
        Rc, tc = mesa.pose_camara(self.cfg, self.args.camara)
        n = np.asarray(res.normal_torso, float)
        for xy in c4.get("intermedios", []):
            P = tuple(self.a_mesa_medida(xy, med))
            zP = res.z_mesa_torso - (n[0] * P[0] + n[1] * P[1]) / n[2]
            if not geometria.visible(P, zP, Rc, tc, self.cfg, c4.get("intermedio_margen_px", 50))[0]:
                continue                                # alli no se volveria a ver bien el objeto
            if math.hypot(P[0] - cruz[0], P[1] - cruz[1]) < c4.get("intermedio_libre_m", 0.10):
                continue
            if any(math.hypot(P[0] - x.p[0], P[1] - x.p[1]) < c4.get("intermedio_libre_m", 0.10) for x in otros):
                continue
            libres.append(P)
        if not libres:
            return None, "ningun punto intermedio libre y visible (nivel4.intermedios)"
        res_sin = copy.copy(res)
        res_sin.objetos = otros
        for T in (T0, -T0):
            for f in c4.get("fracciones_giro", [1.0, 0.667, 0.5, 0.333]):
                g1 = round(T * f)
                for P in libres:
                    p1, _ = self.planificar(o, res, med, ch, lado=lado, destino_xy=P, giro_suelta=g1,
                                            destino_nombre="punto intermedio")
                    if p1 is None:
                        continue
                    o2 = copy.copy(o)
                    o2.p = (P[0], P[1], o.p[2])
                    o2.giro_deg = ((o.giro_deg + g1 + 90.0) % 180.0) - 90.0
                    p2, _ = self.planificar(o2, res_sin, med, ch, lado=lado, destino_xy=cruz, giro_suelta=T - g1)
                    if p2 is not None:
                        return [(p1, g1, P), (None, T - g1, cruz)], ""
        return None, "ni directo ni por los puntos intermedios"

    def correr_nivel3(self, resumen, ch):
        """NIVEL 3 (PDF §4): los cuatro a la vez, alguno en el lado contrario a su bandeja, y el instructor puede mover
        uno mientras se transporta otro. En cada vuelta: MIRAR otra vez todo (el plan no se calcula una sola vez), y
        para cada objeto pendiente un plan DIRECTO con la mano de su bandeja o, si esa mano no llega (mapa de alcance),
        un RELEVO: la otra mano lo deja en un punto del centro de la mesa al que llegan las dos (nivel3.relevos) y en
        la vuelta siguiente lo coge la mano correcta. Se elige el directo antes que el relevo y, entre iguales, el mas
        cercano al robot. Un objeto con nivel3.intentos_max acciones fallidas se abandona."""
        c3 = self.cfg["nivel3"]
        resultados, hechos, fallos = [], set(), {}
        otra = {"izquierda": "derecha", "derecha": "izquierda"}
        # SOLO MANO IZQUIERDA (nivel2.solo_izquierda): las mismas rondas que el nivel 2 (A y B cambian de color entre
        # rondas); en cada ronda solo se cogen SUS dos objetos y los otros dos son obstaculos. Sin relevo: la derecha no
        # coge. Lo que la izquierda no alcanza (mas de ~12 cm a la derecha de la linea media) queda sin plan.
        if self.rondas:
            vuelta = 0
            for k, ronda in enumerate(self.rondas, start=1):
                self.evento(f"NIVEL 3, RONDA {k}: {ronda[0]} -> A, {ronda[1]} -> B (mano izquierda)")
                vuelta = self.vueltas_nivel3(c3, otra, ch, resultados, hechos, fallos, vuelta, set(ronda), relevo=False)
                if k < len(self.rondas):
                    self.cambiar_bandejas(k, self.rondas[k])
        else:
            self.vueltas_nivel3(c3, otra, ch, resultados, hechos, fallos, 0, None, relevo=True)
        self.estado_maquina("FIN", "")
        resumen.update(resultados=resultados, colocados_segun_robot=sorted(hechos), nivel=3)
        return resumen

    def vueltas_nivel3(self, c3, otra, ch, resultados, hechos, fallos, vuelta0, solo, relevo):
        """Vueltas del nivel 3: MIRAR todo, elegir el mejor candidato, cogerlo y dejarlo; hasta que no quede ninguno.
        solo: nombres que se pueden coger en esta ronda (None = todos). Devuelve la ultima vuelta."""
        vuelta = vuelta0
        for _ in range(c3["vueltas_max"]):
            vuelta += 1
            self.estado_maquina("MIRAR", "")
            res, med, _ = self.mirar(f"vuelta_{vuelta}")
            pend = [o for o in res.objetos if o.nombre in self.cfg["nivel2"]["objetos"] and o.nombre not in hechos
                    and fallos.get(o.nombre, 0) < c3["intentos_max"] and (solo is None or o.nombre in solo)]
            if solo is not None:
                vistos = {o.nombre for o in res.objetos}
                for n in sorted(solo - hechos - vistos):
                    self.evento(f"  {n}: no se ve en esta vuelta")
            if not pend:
                break
            self.estado_maquina("PLANIFICAR", "")
            cands = self.candidatos_nivel3(pend, res, med, ch, c3, otra, None, relevo)
            if not cands:
                # Todos bloqueados por vecinos: se acepta rozar uno (empujarlo un poco; en la vuelta siguiente se mira otra vez)
                self.evento(f"nivel 3: todos bloqueados; se acepta rozar un vecino ({c3['holgura_vecinos_relajada'] * 100:.1f} cm)")
                cands = self.candidatos_nivel3(pend, res, med, ch, c3, otra, c3["holgura_vecinos_relajada"], relevo)
            if not cands:
                self.evento("nivel 3: ningun objeto pendiente tiene plan: fin")
                break
            cands.sort(key=lambda t: (t[0], t[1]))
            _, _, o, p = cands[0]
            self.evento(f"vuelta {vuelta}: {o.nombre} con la mano {p.lado} -> {p.destino}"
                        f" ({len(pend)} pendientes, {len(cands)} con plan)")
            r = self.coger_y_dejar(o, p, agarre.agarre_de(self.cfg["nivel2"]["objetos"][o.nombre], p.lado, o))
            r["vuelta"] = vuelta
            self.estado_maquina("ESPERA")
            self.mover(self.q_espera, self.c["t_mover_s"], "brazos a la pose de espera")
            resultados.append(r)
            if r["resultado"] == "dejado en la bandeja":
                hechos.add(o.nombre)
            elif r["resultado"] != "dejado en el relevo":
                fallos[o.nombre] = fallos.get(o.nombre, 0) + 1
        return vuelta

    def candidatos_nivel3(self, pend, res, med, ch, c3, otra, holgura, relevo=True):
        cands = []
        for o in pend:
            ref = self.cfg["nivel2"]["objetos"][o.nombre]
            lado = LADO_BANDEJA[ref["bandeja"]]
            with self.latiendo():
                p, mot = self.planificar(o, res, med, ch, holgura_vecinos=holgura)
            if p is not None:
                cands.append((0, o.p[0], o, p))
                continue
            if not relevo or otra[lado] not in self.lados:
                self.evento(f"  {o.nombre}: sin plan ({mot[:100]})")
                continue
            # relevo libre: sin otro objeto a menos de relevo_libre_m
            for xy in c3["relevos"]:
                xy_t = self.a_mesa_medida(xy, med)
                if all(np.hypot(x.p[0] - xy_t[0], x.p[1] - xy_t[1]) > c3["relevo_libre_m"] for x in res.objetos if x is not o):
                    with self.latiendo():
                        p, mot2 = self.planificar(o, res, med, ch, lado=otra[lado], relevo=xy, holgura_vecinos=holgura)
                    if p is not None:
                        cands.append((1, o.p[0], o, p))
                        break
            else:
                self.evento(f"  {o.nombre}: ni directo ({mot}) ni relevo")
        return cands


    def terminar(self, motivo_error=None):
        """Igual que el nivel 1: sin error, espera + manos abiertas + devolver; con error, SALIDA SEGURA."""
        if motivo_error is not None and self.sup is not None and not self.args.solo_plan and self.movido:
            self.estado_maquina("SALIDA_SEGURA")
            self.sup.salida_segura(motivo_error, self.cin, getattr(self, "q_espera", None), self.c["t_subir_s"])
            for m in self.manos.values():
                try:
                    m.cerrar()
                except Exception:  # noqa: BLE001
                    pass
            self.evento(f"salida segura hecha ({motivo_error})")
            return
        try:
            if self.brazos is not None and not self.args.solo_plan and hasattr(self, "q_espera") and self.movido:
                if motivo_error is None:
                    self.mover(self.q_espera, self.c["t_mover_s"], "brazos a la pose de espera")
                else:
                    self.brazos.detener()
        except Exception as e:  # noqa: BLE001
            self.evento(f"al terminar: {e}")
        for m in self.manos.values():
            try:
                m.preforma(ABIERTA, 300, 500)
                m.cerrar()
            except Exception:  # noqa: BLE001
                pass
        try:
            if self.brazos is not None and not self.args.solo_plan:
                self.brazos.devolver()
                self.evento("brazos devueltos al operador")
        except Exception as e:  # noqa: BLE001
            self.evento(f"no se pudieron devolver los brazos: {e}")


def mujoco_nombre(ch, i):
    import mujoco
    return mujoco.mj_id2name(ch.m, mujoco.mjtObj.mjOBJ_BODY, i) or ""


def control_gemelo(dominio, msg):
    """Un mensaje al puerto de control del gemelo; su respuesta (dict) o None."""
    import socket
    import yaml
    with open(os.path.join(RAIZ, "sim", "gemelo", "gemelo.yaml")) as f:
        g = yaml.safe_load(f)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    try:
        s.sendto(json.dumps(msg).encode(), ("127.0.0.1", g["control_puerto"] + (dominio - g["dds"]["dominio"])))
        return json.loads(s.recvfrom(1 << 20)[0])
    except (OSError, ValueError):
        return None


def verdad_objetos(dominio):
    """Verdad del gemelo (objetos y bandejas en el torso) por el puerto de control."""
    import socket
    import yaml
    with open(os.path.join(RAIZ, "sim", "gemelo", "gemelo.yaml")) as f:
        g = yaml.safe_load(f)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.0)
    try:
        s.sendto(json.dumps({"objetos": 1, "arbitro": 1}).encode(),
                 ("127.0.0.1", g["control_puerto"] + (dominio - g["dds"]["dominio"])))
        return json.loads(s.recvfrom(1 << 20)[0])
    except (OSError, ValueError):
        return None


def colocado(v, nombre, bandeja, cfg):
    """Segun la verdad del gemelo: el objeto dentro de su bandeja (su centro a menos de lado/2 - 1 cm del centro),
    quieto y de pie (no tumbado: inclinado < 20 grados, salvo la esfera)."""
    o, b = v["objetos"].get(nombre), v["bandejas"].get(bandeja)
    if o is None or b is None:
        return False, "sin datos"
    lado = cfg["escena"]["bandeja"]["lado"]
    dx, dy = o["torso"][0] - b[0], o["torso"][1] - b[1]
    dentro = max(abs(dx), abs(dy)) < lado / 2 - 0.01
    de_pie = o["inclinado_deg"] < 20 or cfg["nivel2"]["objetos"][nombre].get("forma") == "esfera"
    quieto = o["vel"] < 0.01
    ok = dentro and de_pie and quieto
    return ok, (f"{'COLOCADO' if ok else 'NO colocado'}: a ({dx * 100:+.1f}, {dy * 100:+.1f}) cm del centro de {bandeja}, "
                f"inclinado {o['inclinado_deg']:.0f} grados, velocidad {o['vel']:.3f} m/s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modo = ap.add_mutually_exclusive_group(required=True)
    modo.add_argument("--sim", action="store_true")
    modo.add_argument("--robot", action="store_true")
    ap.add_argument("--dominio", type=int, default=1)
    ap.add_argument("--camara", choices=mesa.POSES, default="provisional")
    ap.add_argument("--puerto-camara", type=int)
    ap.add_argument("--n-fotos", type=int, default=3)
    ap.add_argument("--solo-plan", action="store_true", help="mirar y planificar, sin mover nada")
    ap.add_argument("--simular-giro", type=float, metavar="S", help="PRUEBA del Hito 3 (como nivel1.py)")
    ap.add_argument("--probar-agarre", metavar="OBJETO", help="PRUEBA DE AGARRE: coge SOLO ese objeto, lo levanta, lo "
                    "sostiene 3 s y lo vuelve a dejar donde estaba (sin bandeja). Para ajustar la tabla con el objeto real")
    ap.add_argument("--agarre", metavar="K=V,...", help="con --probar-agarre: cambia el agarre para esta prueba, p. ej. "
                    "dz=0.01,dh=0.02,alfa=40,fuerza=150,pulgar=300 (fuerza: los 4 dedos; pulgar: el pulgar)")
    ap.add_argument("--mano", choices=("izquierda", "derecha"), help="con --probar-agarre: que mano (por defecto la de su bandeja)")
    ap.add_argument("--etapa", choices=("cerrar", "sujetar", "bandeja"), default="sujetar",
                    help="con --probar-agarre, hasta donde llega (para escalar paso a paso con un solo objeto): "
                         "cerrar = baja, cierra, comprueba y abre (no levanta); sujetar = ademas lo levanta, lo sostiene "
                         "--sostener s y lo devuelve a su sitio (por defecto); bandeja = el ciclo entero hasta SU bandeja")
    ap.add_argument("--en-el-aire", action="store_true",
                    help="con --probar-agarre: SIN mesa ni camara. La mano baja con la pose real de agarre (palma abajo) "
                         "hasta donde estaria el objeto; tu se lo pones, cierra, lo sueltas, lo levanta y sostiene, lo "
                         "baja y abre con tu mano debajo (pide Enter en cada paso)")
    ap.add_argument("--punto", metavar="X,Y", help="con --en-el-aire: donde esta el objeto virtual en el torso (m); por "
                    "defecto 0.40,+-0.12 (lado de la mano)")
    ap.add_argument("--z-mesa", type=float, default=-0.079, help="con --en-el-aire: altura de la mesa virtual en el "
                    "torso (m); por defecto la de la mesa real (nivel 1, 11 dic)")
    ap.add_argument("--echado", action="store_true", help="con --en-el-aire y el cilindro: el cilindro ECHADO (eje "
                    "horizontal, 8 x 5 x 5 cm); los dedos cruzan su eje (giro + 90, +-10/20 grados). Solo para esta prueba")
    ap.add_argument("--giro", type=float, default=0.0, help="con --echado: direccion del eje del cilindro en planta "
                    "(grados; 0 = hacia delante)")
    ap.add_argument("--calibrar-altura", metavar="OBJETO", help="MESA VACIA: la mano con la pose de agarre de OBJETO "
                    "baja a varias alturas en --puntos; en cada una mides con una cinta el pulgar y el indice y lo comparas "
                    "con el modelo")
    ap.add_argument("--puntos", default="0.42,0.10;0.48,0.10;0.42,0.00", help="con --calibrar-altura: x,y;x,y;... (torso, m)")
    ap.add_argument("--alturas", default="5,3,1.5", help="con --calibrar-altura: alturas de la punta del pulgar (cm)")
    ap.add_argument("--sostener", type=float, default=3.0, help="con --etapa sujetar: segundos arriba (por defecto 3)")
    ap.add_argument("--nivel3", action="store_true", help="NIVEL 3: los cuatro a la vez, mirando en cada vuelta, con "
                    "relevo por la mesa si la mano de la bandeja no llega (necesita las dos manos conectadas)")
    ap.add_argument("--nivel4", metavar="OBJETO", help="NIVEL 4 (merito): OBJETO (no redondo: cubo o prisma) a la cruz "
                    "del centro del tablero, girado nivel4.giro_deg (90) respecto de como esta")
    ap.add_argument("--rondas", metavar="A,B;A,B", help="SOLO IZQUIERDA: que objeto va a A (cerca) y cual a B (fondo) en "
                    "cada ronda, p. ej. \"esfera,cubo;cilindro,prisma\" (por defecto nivel2.solo_izquierda.rondas). Si el "
                    "instructor cambia las bandejas de sitio o de color")
    ap.add_argument("--bandejas", metavar="OBJ=B,...", help="asignacion de bandejas para ESTA tirada, p. ej. "
                    "cilindro=C,esfera=D,cubo=A,prisma=B (por defecto: nivel2.bandejas de la config)")
    args = ap.parse_args()
    if args.en_el_aire and not args.probar_agarre:
        ap.error("--en-el-aire va con --probar-agarre OBJETO")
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
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        error = repr(e)
        prog.evento(f"FALLO: {error}")
    finally:
        prog.terminar(error)
    if args.sim:
        time.sleep(1.0)
        v = verdad_objetos(args.dominio)
        if v is not None and v.get("objetos"):
            ver = {}
            r1 = resumen.get("ronda1_gemelo") or getattr(prog, "ronda1_gemelo", None) or {}   # aunque acabe en salida segura
            for n, ref in prog.cfg["nivel2"]["objetos"].items():
                if prog.rondas and n in prog.rondas[0]:   # ronda 1: lo que anoto el "operador" al cambiar las bandejas
                    x = r1.get(n)
                    lado = prog.cfg["escena"]["bandeja"]["lado"]
                    ok = bool(x) and x["bandeja"] == ref["bandeja"] and max(abs(x["dx"]), abs(x["dy"])) < lado / 2 - 0.01 \
                        and (x["inclinado_deg"] < 20 or ref.get("forma") == "esfera") and x["vel"] < 0.01
                    txt = (f"{'COLOCADO' if ok else 'NO colocado'} (ronda 1): " + (
                        f"en {x['bandeja']} a ({x['dx'] * 100:+.1f}, {x['dy'] * 100:+.1f}) cm, inclinado "
                        f"{x['inclinado_deg']:.0f} grados" if x else "no estaba en ninguna bandeja"))
                else:
                    ok, txt = colocado(v, n, ref["bandeja"] + ("2" if prog.rondas else ""), prog.cfg)
                ver[n] = {"colocado": ok, "texto": txt}
                prog.evento(f"gemelo: {n} -> {txt}")
            resumen["verdad_gemelo"] = {"objetos": v["objetos"], "bandejas": v["bandejas"], "colocados": ver,
                                        "arbitro": v.get("arbitro")}
            arb = v.get("arbitro") or {}
            if arb:
                fmax = max(max(x) for x in arb["fuerza_dedo_max_gf"].values())
                prog.evento(f"gemelo (arbitro): pie movido {arb['paso_max_cm']:.1f} cm, giro {arb['yaw_max_deg']:.2f} "
                            f"grados, fuerza de dedo {fmax:.0f} gf, contactos no previstos {arb['contactos_no_previstos']}")
    if prog.sup is not None:
        resumen["supervisor"] = prog.sup.resumen()
        prog.sup.cerrar()
    resumen.update(error=error, eventos=prog.eventos, estados=prog.estados, camara=args.camara)
    with open(os.path.join(prog.salida, "resumen.json"), "w") as f:
        json.dump(resumen, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    prog.f_reg.close()
    print(f"Registro en {prog.salida}")
    return 1 if error else 0


if __name__ == "__main__":
    sys.exit(main())
