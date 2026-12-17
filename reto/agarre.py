"""Planificacion del nivel 2: coger un objeto de la mesa y dejarlo en su bandeja (bloque "Planificacion", PDF §5).

    plan = planificar(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c)

Entra el objeto visto (reto/objetos.py: centro en el torso, giro en planta, alto) y su fila de la tabla
`nivel2.objetos` (el agarre de ese objeto); sale el plan en ARTICULARES, dentro de los limites del URDF:

    q_alto        la mano sobre el objeto, `alto_aproximacion` por encima del agarre, ya en la orientacion de agarre
    bajada        puntos de paso en RECTA hasta el agarre (descenso final; solo aqui la mano baja de la altura de
                  seguridad)
    subida        en recta, `levantar` hacia arriba con el objeto
    q_transporte  la mano sobre su bandeja, con el objeto colgando por encima de la altura de seguridad
    bajada_suelta en recta hasta dejar el objeto a `holgura_suelta` del fondo de la bandeja (segundo descenso final)
    subida_suelta en recta, otra vez arriba, con la mano abierta

El agarre (PDF §6.4.1), medido en el banco (sim/banco_agarre.py): la palma hacia abajo, los dedos `alfa` grados bajo
el horizonte y apuntando en planta a `psi`; el TCP (entre dedos y pulgar) `dz` bajo la parte de arriba del objeto
menos 3 cm y `dh` mas alla de su centro, en la direccion de los dedos. Los dedos cierran por el lado de alla y el
pulgar por el de aca: la pinza va a lo largo de psi, asi que en una caja psi se pone a lo largo de su lado CORTO.
Se prueban psi alrededor del de la tabla y se queda el primero que tiene IK en todos los puntos, no choca con la mesa
ni consigo mismo y deja los puntos de paso (menos los descensos) por encima de la altura de seguridad.
"""
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

from reto.cinematica import rotacion


@dataclass
class PlanObjeto:
    lado: str
    nombre: str
    p: tuple
    psi_deg: float
    alfa_deg: float
    psi_bandeja_deg: float
    q_alto: np.ndarray
    bajada: list
    subida: list
    q_transporte: np.ndarray
    bajada_suelta: list
    subida_suelta: list
    p_agarre: tuple = ()
    p_suelta: tuple = ()
    holgura_min_m: float = float("nan")     # la menor holgura con la mesa de los puntos de paso (sin descensos)
    notas: list = field(default_factory=list)

    @property
    def q_agarre(self):
        return self.bajada[-1]


def orientacion(alfa_deg, psi_deg, normal=(0.0, 0.0, 1.0)):
    """Palma hacia la mesa (-normal), dedos `alfa` grados bajo el plano de la mesa, apuntando en planta a psi.
    normal: la de la mesa en el torso (con el torso inclinado no es z: 8 dic, el gemelo de pie va ~5.7 grados)."""
    n = np.asarray(normal, float) / np.linalg.norm(normal)
    a = np.radians(alfa_deg)
    h = _horizontal(psi_deg, n)
    dedos = np.cos(a) * h - np.sin(a) * n
    return rotacion(dedos, -n)


def _horizontal(psi_deg, n):
    """La direccion psi (en planta del torso) llevada al plano de la mesa."""
    v = np.array([np.cos(np.radians(psi_deg)), np.sin(np.radians(psi_deg)), 0.0])
    v = v - (v @ n) * n
    return v / np.linalg.norm(v)


_CHOQUES = None


def _choques_propio():
    """Modelo de choques para medir la mano cuando el que llama no pasa uno (banco, pruebas)."""
    global _CHOQUES
    if _CHOQUES is None:
        from reto.choques import Choques
        _CHOQUES = Choques()
    return _CHOQUES


DEDOS_PINZA = ("index", "middle")        # yemas que pinzan contra el pulgar


def tcp_sobre_dedos(cin, ch, lado, R, q_semilla, dedos, n, p_ref=None, solo=None):
    """Altura del TCP sobre el punto MAS BAJO de la mano (con los dedos en `dedos`), a lo largo de la normal de la mesa,
    con la mano en la orientacion R. La mano es rigida: no depende de donde este ni de la IK. Se pone el brazo en
    q_semilla, se pasan los vertices de los dedos al marco del TCP y se giran a R (robot 17 dic: con la IK en p_ref,
    15 cm sobre el objeto, los psi positivos no tenian IK y se descartaban: el prisma y el cubo girados salian a psi
    -64/-71, con el brazo retorcido). p_ref: no se usa (compatibilidad)."""
    import mujoco
    ch = ch or _choques_propio()
    q = np.asarray(q_semilla, float)
    ch.poner({lado: q}, dedos={lado: list(dedos)})
    T = cin.fk(lado, q)
    m, d = ch.m, ch.d
    pref = "L_" if lado == "izquierda" else "R_"
    V = []
    for b in range(m.nbody):
        nombre = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
        if not (nombre.startswith(pref) and (solo is None or any(dd in nombre for dd in solo))):
            continue
        for g in np.where(m.geom_bodyid == b)[0]:
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or (m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0):
                continue
            mid = m.geom_dataid[g]
            Vg = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            V.append(d.geom_xpos[g] + Vg @ d.geom_xmat[g].reshape(3, 3).T)
    if not V:
        return None
    v_tcp = (np.vstack(V) - T.translation) @ T.rotation          # en el marco del TCP
    h = (v_tcp @ np.asarray(R, float).T) @ np.asarray(n, float)   # con la mano en R, a lo largo de la normal
    return float(-h.min())


def recta(cin, lado, p0, p1, R, q_semilla, paso=0.015):
    """IK sobre la recta p0 -> p1 (sin p0) con la orientacion R; None si algun punto no tiene IK."""
    n = max(2, int(np.ceil(np.linalg.norm(np.asarray(p1) - p0) / paso)))
    qs, q = [], q_semilla
    for s in np.linspace(0, 1, n + 1)[1:]:
        q, ok, _, _ = cin.ik(lado, pin.SE3(R, np.asarray(p0) + s * (np.asarray(p1) - p0)), q)
        if not ok:
            return None
        qs.append(q)
    return qs


def _ang(v):
    return ((v + 180.0) % 360.0) - 180.0


def psis_candidatos(ref, giro_deg, ag, lado):
    """psi a probar, el mejor primero. La tabla esta medida con la mano IZQUIERDA: la derecha es su espejo (-psi).
    Caja: la pinza (a lo largo de psi) perpendicular a dos caras, nunca por las aristas: cuadrada, giro + k 90; alargada,
    a lo largo de su lado corto (giro + 90 + k 180, giro = direccion del lado largo). Se prueban las orientaciones
    validas de la mas cercana a la de la tabla a la mas lejana, cada una +-`psi_desvio` (cajas) o, si no es caja,
    la de la tabla +-psi_paso hasta psi_rango."""
    base = ag["psi"] if lado == "izquierda" else -ag["psi"]
    if ref.get("forma") == "caja":
        cuadrada = abs(ref["largo"] - ref["ancho"]) <= 0.01
        paso_k = 90.0 if cuadrada else 180.0
        # La pinza de la izquierda va a lo largo de los dedos (dedos alla, pulgar aca): en una caja alargada los dedos
        # cruzan el lado corto (giro + 90). La de la derecha con el pulgar averiado es LATERAL (el indice aprieta contra
        # el pulgar fijo, de lado: eje y del TCP): los dedos van a lo largo del lado largo (giro). Sin esto la derecha
        # pinzaba el prisma por su lado de 8 cm y lo volcaba (8 dic).
        lateral = ag.get("pinza") == "lateral"
        ref0 = giro_deg if (cuadrada or lateral) else giro_deg + 90.0
        validas = sorted({round(_ang(ref0 + k * paso_k), 3) for k in range(-4, 5)},
                         key=lambda v: abs(_ang(v - base)))
        ds = ag.get("psi_desvios", [ag.get("psi_desvio", 10)])     # p. ej. [10, 20, 30]: hasta 30 de la cara (el
        out = []                                                   # prisma de 4 cm a 30: 4.6 cm de cuerda)
        for v in validas:
            out.append(v)
            for d in ds:
                out += [_ang(v + d), _ang(v - d)]
        if ag.get("psi_minimo_giro"):
            # Robot 17 dic: cerca de la linea media la izquierda no llega con psi > ~7 (la muneca); con el cubo a giro +27
            # y el prisma de pie a -71 se saltaba a la otra cara (psi -63 / -71: el brazo se retorcia). Se ordena por lo
            # que gira la mano (|psi - tabla|) + lo que se aparta de la cara: primero 20 grados fuera de la cara que 70 de giro
            coste = {}
            for v in validas:
                coste.setdefault(v, abs(_ang(v - base)))
                for d in ds:
                    for w in (_ang(v + d), _ang(v - d)):
                        coste.setdefault(w, abs(_ang(w - base)) + d)
            out = sorted(dict.fromkeys(out), key=lambda w: coste[w])
        return out
    paso = ag.get("psi_paso", 15)
    out = [base]
    for k in range(1, int(ag.get("psi_rango", 60) / paso) + 1):
        out += [_ang(base + k * paso), _ang(base - k * paso)]
    return out


def _plan_arriba(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c, latido=None, normal=(0.0, 0.0, 1.0),
                 giro_suelta=None):
    """Agarre desde arriba (pinza dedos-pulgar). PlanObjeto o (None, motivo). obj: objetos.Objeto; ref:
    nivel2.objetos[nombre]; c: config nivel2. z_mesa: altura del plano de la mesa en el origen del torso; normal: la de
    la mesa en el torso. Todo lo "vertical" (orientacion, bajar, subir, alturas) va a lo largo de la normal de la mesa."""
    ag = ref["agarre"]
    n = np.asarray(normal, float) / np.linalg.norm(normal)

    def plano(x, y):                          # punto del plano de la mesa bajo (x, y) del torso
        return np.array([x, y, z_mesa - (n[0] * x + n[1] * y) / n[2]])
    centro = np.asarray(obj.p, float)
    base = plano(centro[0], centro[1])        # bajo el objeto, en el tablero
    motivos = []
    alto_seg = c["altura_seguridad"]
    # c["psi_agarre_rango"] = [min, max] (mano izquierda; la derecha en espejo): solo agarres con la muneca ahi. Nivel 4
    # (robot 17 dic): para soltar girado 90, el plan cogia con psi -71..-77 y el cubo no se agarraba (el error del brazo
    # caia de lado, entre pulgar y dedos); en el nivel 2 se cogia con psi -30..+4 y salia bien
    rango = c.get("psi_agarre_rango")
    if rango is not None and lado == "derecha":
        rango = (-rango[1], -rango[0])
    for alfa, psi in [(a, ps) for a in ag.get("alfas", [ag["alfa"]]) for ps in psis_candidatos(ref, obj.giro_deg, ag, lado)]:
        if rango is not None and not (rango[0] <= psi <= rango[1]):
            continue
        if latido:
            latido()
        R = orientacion(alfa, psi, n)
        h = _horizontal(psi, n)
        # TCP: (alto - 3 cm + dz) sobre el tablero, dh mas alla en la direccion de los dedos, dl de lado (eje y del TCP:
        # con el pulgar derecho averiado el objeto va hacia el pulgar fijo)
        h_tcp = obj.alto - 0.03 + ag["dz"]                       # altura del TCP sobre el fondo del objeto
        h_tcp_tabla = h_tcp
        if ag.get("altura_dedos") is not None:
            # Robot 12 dic: con el TCP a (alto - 3 cm) la punta del pulgar abierto bajaba hasta la mesa (0.1 cm en el
            # modelo con el cubo y el cilindro). Ahora la mano baja solo hasta que su punto MAS BAJO (con la preforma de
            # bajada) queda a `altura_dedos` x alto sobre el tablero: coge el objeto por su parte de arriba y no roza
            # la mesa, la bandeja ni los objetos vecinos
            # Robot 13 dic: con la mano a 30 grados el PULGAR cuelga ~2 cm mas que el indice y el medio; medido sobre el
            # punto mas bajo (el pulgar), el indice y el medio quedaban casi encima del cubo (lo cogian con dos dedos por
            # el borde y lo giraban). altura_de: "pinza" -> la altura es la de las yemas del INDICE y el MEDIO, y el
            # pulgar (punto mas bajo de la mano) nunca a menos de `holgura_mesa_dedos` de la mesa
            p_ref = base + 0.15 * n
            off = tcp_sobre_dedos(cin, ch, lado, R, q_desde, ag["preforma"], n, p_ref)
            if off is None:
                motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: sin IK para medir la mano")
                continue
            h_tcp = ag["altura_dedos"] * obj.alto + off
            if ag.get("altura_de") == "pinza":
                off_p = tcp_sobre_dedos(cin, ch, lado, R, q_desde, ag["preforma"], n, p_ref, solo=DEDOS_PINZA)
                h_tcp = max(ag["altura_dedos"] * obj.alto + off_p, c.get("holgura_mesa_dedos", 0.01) + off)
        pa = base + h_tcp * n + ag["dh"] * h + ag.get("dl", 0.0) * R[:, 1]
        p_alto = pa + c["alto_aproximacion"] * n
        q_alto, ok, _, _ = cin.ik(lado, pin.SE3(R, p_alto), q_desde)
        if not ok:
            motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: sin IK arriba")
            continue
        bajada = recta(cin, lado, p_alto, pa, R, q_alto)
        if bajada is None:
            motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: sin IK en la bajada")
            continue
        # Levantar: la mano termina a la MISMA altura que con el agarre de la tabla (robot 13 dic: cogiendo el cubo 3.3 cm
        # mas arriba, subir otros 15 cm quedaba fuera de alcance con los dedos hacia delante y el plan acababa con la
        # muneca girada 80 grados); el objeto sube al menos `levantar_min`
        levantar = max(c["levantar"] - max(h_tcp - h_tcp_tabla, 0.0), c.get("levantar_min", 0.08))
        p_sub = pa + levantar * n
        subida = recta(cin, lado, pa, p_sub, R, bajada[-1])
        if subida is None:
            motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: sin IK al levantar")
            continue
        # corr_suelta: desfase SISTEMATICO medido de donde cae el objeto respecto del centro de la bandeja (el objeto no
        # queda en la mano justo donde supone el modelo: se desliza al cerrar); se apunta a la bandeja menos ese desfase
        bx, by = np.asarray(bandeja_xy, float) + np.asarray(ag.get("corr_suelta", (0.0, 0.0)), float)
        pb = plano(bx, by)
        # Suelta: el fondo del objeto a holgura_suelta del fondo de la bandeja; transporte: colgando, su fondo a
        # altura_seguridad sobre el borde (y nunca por debajo de donde se levanto)
        h_suelta = c["fondo_bandeja"] + ag.get("holgura_suelta", c["holgura_suelta"]) + h_tcp   # por objeto (esfera)
        h_trans = max(c["borde_bandeja"] + alto_seg + h_tcp, float((p_sub - pb) @ n))
        plan = None
        # Nivel 4: el objeto se deja GIRADO giro_suelta grados (la mano gira lo mismo: el objeto no gira en la mano); con
        # simetria de 180 (caja de planta rectangular) valen tambien +-180
        psis_b = ([psi] + [psi + k for k in (-30, 30, -60, 60, -90, 90)] if giro_suelta is None else
                  sorted({_ang(psi + giro_suelta + k) for k in (-180, 0, 180)}, key=lambda v: abs(v - psi)))
        for psi_b in psis_b:
            Rb = orientacion(alfa, psi_b, n)
            hb = _horizontal(psi_b, n)
            centro_off = -ag["dh"] * hb - ag.get("dl", 0.0) * Rb[:, 1]     # el OBJETO centrado en la bandeja
            p_tr = pb + h_trans * n - centro_off
            p_su = pb + h_suelta * n - centro_off
            q_tr, ok, _, _ = cin.ik(lado, pin.SE3(Rb, p_tr), subida[-1])
            if not ok:
                continue
            baj_s = recta(cin, lado, p_tr, p_su, Rb, q_tr)
            if baj_s is None:
                continue
            sub_s = recta(cin, lado, p_su, p_su + c["levantar"] * n, Rb, baj_s[-1])
            if sub_s is None:
                continue
            plan = PlanObjeto(lado, obj.nombre, tuple(obj.p), float(psi), float(alfa), float(psi_b), q_alto,
                              bajada, subida, q_tr, baj_s, sub_s, tuple(pa), tuple(p_su))
            break
        if plan is None:
            motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: la bandeja no se alcanza")
            continue
        # Vecinos (nivel 3: objetos juntos): la mano ABIERTA no puede pasar cerca de otro objeto al llegar y al bajar
        preforma = list(ag["preforma"])
        if ch is not None and getattr(ch, "n_obst", 0):
            hv = min(_holgura_vecinos(ch, lado, q, preforma) for q in [q_alto] + bajada[::2] + [bajada[-1]])
            est = c.get("preforma_estrecha_dedos")
            if hv < c.get("holgura_vecinos", 0.01) and est:
                # 12 dic (gemelo): con la mano ABIERTA del todo hacen falta ~15 cm entre objetos. Probar con los cuatro
                # dedos a medio abrir (el pulgar como en la preforma): la mano ocupa menos al bajar
                estrecha = [min(v, est) if i < 4 else v for i, v in enumerate(preforma)]
                hv2 = min(_holgura_vecinos(ch, lado, q, estrecha) for q in [q_alto] + bajada[::2] + [bajada[-1]])
                if hv2 >= c.get("holgura_vecinos", 0.01):
                    hv, preforma = hv2, estrecha
            if hv < c.get("holgura_vecinos", 0.01):
                motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: la mano pasa a {hv * 100:.1f} cm de otro objeto")
                continue
        # Holguras: los puntos de paso que NO son descensos, por encima de la altura de seguridad (PDF §5)
        if ch is not None:
            abierta, cerrada = preforma, ag["cerrar"]
            hs = []
            for q, dedos in ((q_alto, abierta), (subida[-1], cerrada), (plan.q_transporte, cerrada),
                             (plan.subida_suelta[-1], [1000] * 6)):
                ch.poner({lado: q}, dedos={lado: dedos})
                if ch.choca_consigo(lado):
                    hs = None
                    break
                hs.append(ch.holgura_mesa(lado))
            if hs is None:
                motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: el brazo choca consigo")
                continue
            plan.holgura_min_m = float(min(hs))
            if plan.holgura_min_m < c["holgura_paso_min"]:
                motivos.append(f"alfa {alfa:.0f} psi {psi:.0f}: punto de paso a {plan.holgura_min_m * 100:.1f} cm de la mesa")
                continue
        plan.notas = motivos[:]
        plan.preforma = preforma                       # la que dejo pasar a la mano (estrecha si los vecinos estan cerca)
        if preforma != list(ag["preforma"]):
            plan.notas.append("preforma estrecha (vecinos cerca)")
        return plan, ""
    return None, "; ".join(motivos[:4]) + (" ..." if len(motivos) > 4 else "")


# --- agarre LATERAL sin pulgar ----------------------------------------------------------------------------------
def orientacion_lateral(phi_deg, signo, beta_deg):
    """La palma mira en planta hacia phi (horizontal); los dedos, perpendiculares (signo elige hacia que lado) y
    beta grados hacia abajo. Devuelve (R, n, perp)."""
    n = np.array([np.cos(np.radians(phi_deg)), np.sin(np.radians(phi_deg)), 0.0])
    perp = signo * np.array([-n[1], n[0], 0.0])
    dedos = np.cos(np.radians(beta_deg)) * perp - np.sin(np.radians(beta_deg)) * np.array([0.0, 0.0, 1.0])
    return rotacion(dedos, n), n, perp


def phis_candidatos(ref, giro_deg, ag, lado):
    """phi a probar (tabla medida con la IZQUIERDA; la derecha es el espejo: -phi). En una caja la palma va plana
    contra una cara: giro + k 90 (+-psi_desvio), de la mas cercana a la de la tabla a la mas lejana."""
    base = ag["phi"] if lado == "izquierda" else -ag["phi"]
    if ref.get("forma") == "caja":
        validas = sorted({round(_ang(giro_deg + k * 90.0), 3) for k in range(-4, 5)}, key=lambda v: abs(_ang(v - base)))
        d = ag.get("psi_desvio", 10)
        out = []
        for v in validas[:3]:
            out += [v, _ang(v + d), _ang(v - d)]
        return out
    paso = ag.get("psi_paso", 15)
    out = [base]
    for k in range(1, int(ag.get("psi_rango", 45) / paso) + 1):
        out += [_ang(base + k * paso), _ang(base - k * paso)]
    return out


def _plan_lateral(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c, latido=None):
    """Agarre lateral: baja al lado del objeto con la mano abierta (palma vertical, a `separacion` de el), entra en
    horizontal hasta que la palma lo toca, cierra los 4 dedos (lo aprietan contra la palma; el pulgar no hace falta:
    el derecho esta averiado) y sube. Al soltar: abre, se aparta en horizontal y sube."""
    ag = ref["agarre"]
    signo = ag["signo"] if lado == "izquierda" else -ag["signo"]
    sep = ag.get("separacion", 0.07)
    motivos = []
    for beta, phi in [(b, ph) for b in ag.get("betas", [ag["beta"]]) for ph in phis_candidatos(ref, obj.giro_deg, ag, lado)]:
        if latido:
            latido()
        R, n, perp = orientacion_lateral(phi, signo, beta)
        centro = np.array(obj.p, float)
        off = ag["o_n"] * n + ag["o_f"] * perp + np.array([0.0, 0.0, ag["dz"]])
        pg = centro + off
        pre = pg - sep * n
        p_alto = pre + [0.0, 0.0, c["alto_aproximacion"]]
        q_alto, ok, _, _ = cin.ik(lado, pin.SE3(R, p_alto), q_desde)
        if not ok:
            motivos.append(f"beta {beta:.0f} phi {phi:.0f}: sin IK arriba")
            continue
        baj = recta(cin, lado, p_alto, pre, R, q_alto)
        ent = recta(cin, lado, pre, pg, R, baj[-1]) if baj else None
        if ent is None:
            motivos.append(f"beta {beta:.0f} phi {phi:.0f}: sin IK en la bajada")
            continue
        p_sub = pg + [0.0, 0.0, c["levantar"]]
        subida = recta(cin, lado, pg, p_sub, R, ent[-1])
        if subida is None:
            motivos.append(f"beta {beta:.0f} phi {phi:.0f}: sin IK al levantar")
            continue
        bx, by = bandeja_xy
        fondo = obj.p[2] - obj.alto / 2                      # el fondo del objeto, bajo su centro
        off_z = pg[2] - fondo
        z_suelta = z_mesa + c["fondo_bandeja"] + ag.get("holgura_suelta", c["holgura_suelta"]) + off_z
        z_trans = max(z_mesa + c["borde_bandeja"] + c["altura_seguridad"] + off_z, p_sub[2])
        plan = None
        for dphi in (0, -20, 20, -40, 40, -60, 60):
            Rb, nb, perpb = orientacion_lateral(phi + dphi, signo, beta)
            offb = ag["o_n"] * nb + ag["o_f"] * perpb       # del centro del objeto al TCP, con la mano girada
            p_tr = np.array([bx, by, z_trans]) + offb
            p_su = np.array([bx, by, z_suelta]) + offb
            q_tr, ok, _, _ = cin.ik(lado, pin.SE3(Rb, p_tr), subida[-1])
            if not ok:
                continue
            baj_s = recta(cin, lado, p_tr, p_su, Rb, q_tr)
            if baj_s is None:
                continue
            p_atras = p_su - sep * nb                        # apartarse en horizontal, y luego subir
            atras = recta(cin, lado, p_su, p_atras, Rb, baj_s[-1])
            arriba = recta(cin, lado, p_atras, p_atras + [0.0, 0.0, c["levantar"]], Rb, atras[-1]) if atras else None
            if arriba is None:
                continue
            plan = PlanObjeto(lado, obj.nombre, tuple(obj.p), float(phi), float(beta), float(phi + dphi), q_alto,
                              baj + ent, subida, q_tr, baj_s, atras + arriba, tuple(pg), tuple(p_su))
            break
        if plan is None:
            motivos.append(f"beta {beta:.0f} phi {phi:.0f}: la bandeja no se alcanza")
            continue
        if ch is not None:
            hs = []
            for q, dedos in ((q_alto, ag["preforma"]), (subida[-1], ag["cerrar"]), (plan.q_transporte, ag["cerrar"]),
                             (plan.subida_suelta[-1], ag["abrir"])):
                ch.poner({lado: q}, dedos={lado: dedos})
                if ch.choca_consigo(lado):
                    hs = None
                    break
                hs.append(ch.holgura_mesa(lado))
            if hs is None:
                motivos.append(f"beta {beta:.0f} phi {phi:.0f}: el brazo choca consigo")
                continue
            plan.holgura_min_m = float(min(hs))
            if plan.holgura_min_m < c["holgura_paso_min"]:
                motivos.append(f"beta {beta:.0f} phi {phi:.0f}: punto de paso a {plan.holgura_min_m * 100:.1f} cm de la mesa")
                continue
        plan.notas = motivos[:]
        return plan, ""
    return None, "; ".join(motivos[:4]) + (" ..." if len(motivos) > 4 else "")


def _holgura_vecinos(ch, lado, q, dedos):
    ch.poner({lado: q}, dedos={lado: dedos})
    return ch.holgura_obstaculos(lado)


def agarre_de(ref, lado, obj=None):
    """La fila de la tabla con el agarre de ESA mano: `agarre_derecha` si existe y es la derecha (pulgar averiado:
    otro agarre), si no `agarre`. Si el objeto se vio en otra orientacion (obj.orientacion = k > 0, p. ej. el prisma DE
    PIE), las medidas de ref["orientaciones"][k-1] y, si hay, el agarre ref["agarre_orientaciones"][k-1]."""
    k = int(getattr(obj, "orientacion", 0) or 0)
    if k and ref.get("orientaciones") and k <= len(ref["orientaciones"]):
        ref = dict(ref, **ref["orientaciones"][k - 1])
        ags = ref.get("agarre_orientaciones") or []
        if k <= len(ags) and lado == "izquierda":
            ref = dict(ref, agarre=ags[k - 1])
    if lado == "derecha" and ref.get("agarre_derecha"):
        return dict(ref, agarre=ref["agarre_derecha"])
    return ref


def planificar(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c, latido=None, normal=(0.0, 0.0, 1.0),
               giro_suelta=None):
    """PlanObjeto o (None, motivo). Tipo de agarre de la tabla: "arriba" (por defecto) o "lateral"."""
    ref = agarre_de(ref, lado, obj)
    if ref["agarre"].get("tipo", "arriba") == "lateral":
        return _plan_lateral(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c, latido)
    return _plan_arriba(cin, ch, lado, obj, ref, bandeja_xy, z_mesa, q_desde, c, latido, normal, giro_suelta)
