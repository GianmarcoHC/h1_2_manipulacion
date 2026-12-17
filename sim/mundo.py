"""La estacion del reto (PDF §4) en MJCF: mesa, zona de recogida, bandejas y lo que hay encima.

Lo que hay encima de la mesa (`escena`):
  "objetos"   los cuatro objetos de ejemplo (niveles 2 y 3)
  "dianas"    cuatro cruces de cinta masking (dos tiras a 90 grados, como en la mesa real), al azar en la zona
              de recogida (nivel 1); medidas y color en config/reto.yaml (escena.diana). Al azar con una
              `semilla`: la misma semilla da las mismas dianas (gemelo y camara virtual tienen que usar la misma).
              Cada una tiene un sitio "diana_<i>" en su centro: es la verdad para medir el error de la yema.
  "vacia"     solo la mesa y las bandejas

La usan los dos simuladores, para que sea la misma:
  - sim/generar_escena.py  -> escena para unitree_mujoco (C++)
  - sim/gemelo/modelo.py   -> el gemelo propio (Python)

Marco del mundo: el robot mira hacia +x, su izquierda es +y, el suelo es z = 0, la pelvis arranca en x = y = 0.
Las medidas salen de config/reto.yaml (seccion `escena`).

La mesa es un cuerpo "mesa" (origen en el centro del tablero, a la altura de su superficie) con el labio, las asas
(escena.carrito) y los cuatro ArUco de las esquinas (escena.aruco). escena.mesa_colocacion la desplaza y la gira
respecto de donde deberia estar: solo para probar en el gemelo la medida y la colocacion de la mesa.
Los ArUco necesitan sus texturas: assets(cfg) (dentro de <asset>) las declara y genera los PNG si faltan.

Bandejas (vista desde arriba, el robot abajo, como la figura del PDF):
        B (izq., lejos)     D (der., lejos)
        A (izq., cerca)     C (der., cerca)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from reto import config  # noqa: E402

from reto.mesa import X_PECHO, esquinas_aruco as _esquinas_aruco, bandejas as _bandejas  # noqa: E402
GROSOR_TABLERO = 0.03

# Objetos de ejemplo (el instructor elige los reales al empezar el Hito 1):
# nombre, tipo MuJoCo, medidas (semiejes / radio, semialto), posicion relativa al centro del tablero (dx, dy),
# color, masa (kg). Rigidos, 30-300 g, 3-8 cm de ancho, colores distintos (PDF §4).
OBJETOS = [   # los REALES de referencia (nov 2026); el prisma TUMBADO (lado largo en y, como antes)
    ("cubo", "box", "0.03 0.03 0.03", (-0.05, 0.10), "0.95 0.95 0.95 1", 0.0605),
    ("esfera", "sphere", "0.035", (0.06, 0.03), "0.85 0.12 0.10 1", 0.0623),   # ROJA: la real lleva stickers rojos desde el 17 dic (antes gris azulado "0.45 0.55 0.62 1")
    ("cilindro", "cylinder", "0.025 0.04", (-0.04, -0.05), "0.10 0.30 0.80 1", 0.0329),
    ("prisma", "box", "0.02 0.05 0.02", (0.05, -0.13), "0.95 0.45 0.05 1", 0.0478),
]


def _caja(nombre, centro, medias, rgba, extra=""):
    x, y, z = centro
    sx, sy, sz = medias
    return (f'    <geom name="{nombre}" type="box" pos="{x:.4f} {y:.4f} {z:.4f}" '
            f'size="{sx:.4f} {sy:.4f} {sz:.4f}" rgba="{rgba}" {extra}/>\n')


def _bandeja(letra, cx, cy, z_mesa, lado, borde, rgba, extra=""):
    """Base de lado x lado y cuatro paredes de `borde` de alto."""
    h, e = lado / 2, 0.004
    s = _caja(f"bandeja_{letra}_base", (cx, cy, z_mesa + 0.002), (h, h, 0.002), rgba, extra)
    zp = z_mesa + borde / 2
    s += _caja(f"bandeja_{letra}_n", (cx + h - e, cy, zp), (e, h, borde / 2), rgba, extra)
    s += _caja(f"bandeja_{letra}_s", (cx - h + e, cy, zp), (e, h, borde / 2), rgba, extra)
    s += _caja(f"bandeja_{letra}_e", (cx, cy + h - e, zp), (h, e, borde / 2), rgba, extra)
    s += _caja(f"bandeja_{letra}_o", (cx, cy - h + e, zp), (h, e, borde / 2), rgba, extra)
    return s


def solo_izquierda(cfg):
    """La config del modo de dos rondas con la mano izquierda (nivel2.solo_izquierda), o None si no esta activo."""
    si = (cfg.get("nivel2") or {}).get("solo_izquierda") or {}
    return si if si.get("activo") else None


def _bandejas_libres(cfg, cx, z_mesa):
    """Modo solo izquierda: las bandejas son CUERPOS LIBRES y pesados (~10 kg, no se mueven al tocarlas): las de la
    ronda 1 en A y B; las de la ronda 2 (nombres A2, B2) aparcadas en el suelo a la izquierda, fuera de la imagen. El
    "operador" del gemelo (mensaje cambiar_bandejas) las cambia moviendo sus qpos: asi la camara virtual, que copia
    el qpos, tambien lo ve."""
    import math
    esc = cfg["escena"]
    b, bpo = esc["bandeja"], esc.get("bandeja_por_objeto", {})
    col = esc.get("mesa_colocacion") or {}
    dx, dy, yaw = col.get("dx", 0.0), col.get("dy", 0.0), math.radians(col.get("yaw_deg", 0.0))
    sitio = _bandejas(cfg)
    w = ""
    for r, ronda in enumerate(solo_izquierda(cfg)["rondas"]):
        for k, (letra, obj) in enumerate(zip("AB", ronda)):
            bo = bpo.get(obj, {})
            suf = letra if r == 0 else letra + "2"
            if r == 0:
                bx, by = sitio[letra]
                lx, ly = bx - cx, by
                x = cx + dx + lx * math.cos(yaw) - ly * math.sin(yaw)
                y = dy + lx * math.sin(yaw) + ly * math.cos(yaw)
                z = z_mesa + 0.0005
            else:
                x, y, z = cx, 1.3 + 0.25 * k, 0.0005
            w += (f'    <body name="bandeja_{suf}" pos="{x:.4f} {y:.4f} {z:.4f}" quat="{math.cos(yaw / 2):.5f} 0 0 '
                  f'{math.sin(yaw / 2):.5f}">\n      <freejoint name="bandeja_{suf}"/>\n')
            w += "  " + _bandeja(suf, 0.0, 0.0, 0.0, b["lado"], bo.get("alto", b["borde"]),
                                 bo.get("rgba", "0.35 0.35 0.40 1"), 'density="50000"').replace("\n    <geom", "\n      <geom")
            w += "    </body>\n"
    return w


DIR_ARUCO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "escena", "aruco")


def esquinas_aruco(cfg=None):
    """{nombre: (id, x, y)}: centro de cada ArUco en el marco de la mesa (reto/mesa.py)."""
    return _esquinas_aruco(cfg or config.cargar())


def png_aruco(cfg, ident, px_lado=200):
    """Ruta del PNG del marcador `ident` con su margen blanco (lo genera si no existe)."""
    a = cfg["escena"]["aruco"]
    ruta = os.path.join(DIR_ARUCO, f"{a['diccionario']}_{ident}_m{int(round(a['margen'] * 100))}.png")
    if not os.path.exists(ruta):
        import cv2
        import numpy as np
        dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a["diccionario"]))
        img = cv2.aruco.generateImageMarker(dic, ident, px_lado)
        b = int(round(px_lado * a["margen"]))
        img = cv2.copyMakeBorder(img, b, b, b, b, cv2.BORDER_CONSTANT, value=255)
        os.makedirs(DIR_ARUCO, exist_ok=True)
        cv2.imwrite(ruta, np.ascontiguousarray(img))
    return ruta


def assets(cfg=None):
    """Texturas y materiales de los ArUco (para dentro de <asset>)."""
    cfg = cfg or config.cargar()
    s = ""
    for nombre, (ident, _, _) in esquinas_aruco(cfg).items():
        s += (f'    <texture name="tex_aruco_{ident}" type="2d" file="{png_aruco(cfg, ident)}"/>\n'
              f'    <material name="mat_aruco_{ident}" texture="tex_aruco_{ident}" texrepeat="1 1" specular="0" '
              f'shininess="0" reflectance="0"/>\n')
    return s


def geometria(cfg=None):
    """Datos de la estacion: borde y centro de la mesa, altura, centros de las bandejas."""
    cfg = cfg or config.cargar()
    esc = cfg["escena"]
    m = esc["mesa"]
    x0 = X_PECHO + esc["d_borde_mesa"]
    return {"x_borde": x0, "x_centro": x0 + m["largo_x"] / 2, "z_mesa": m["alto"], "bandejas": _bandejas(cfg)}


# Dianas del nivel 1 (PDF §4: "pegatinas de 2 cm con una cruz"; en la mesa real, cruces de cinta masking)
SEPARACION_DIANAS = 0.12       # m: minima entre centros. Cruz de 10 cm: radio 5.1 cm (punta de una tira), asi que
                               # dos cruces giradas no se tocan; y la mano no tapa la vecina
MARGEN_DIANAS = 0.05           # m: del centro al borde de la zona de recogida (la cruz entera queda dentro)
ESCENAS = ("objetos", "dianas", "vacia")


def posiciones_objetos(cfg=None, semilla=0):
    """{nombre: (x, y, giro rad)} de los objetos en el mundo. Semilla 0: los sitios fijos de OBJETOS. Otra semilla:
    al azar dentro de la zona de recogida, cada uno en la MITAD del lado de su bandeja (nivel 2: "cada uno colocado
    en el lado de su bandeja"; A, B izquierda, y > 0), sin pasar de nivel2.alcance_x_max (lo que la mano alcanza para
    coger, mapa del 8 dic) y a >= 11 cm de los demas, girados al azar."""
    import numpy as np
    cfg = cfg or config.cargar()
    cx = geometria(cfg)["x_centro"]
    if not semilla:
        return {n: (cx + dx, dy, 0.0) for n, _, _, (dx, dy), _, _ in OBJETOS}
    zr = cfg["escena"]["zona_recogida"]
    tabla = (cfg.get("nivel2") or {}).get("objetos", {})
    rng = np.random.default_rng(1000 + semilla)
    hx, hy = zr["x"] / 2 - 0.045, zr["y"] / 2 - 0.045
    # Nivel 3: `nivel3.contrarios_sim` objetos (los primeros de un orden al azar) van al lado CONTRARIO a su bandeja
    n_contra = int((cfg.get("nivel3") or {}).get("contrarios_sim", 0))
    contrarios = set(rng.permutation([n for n, *_ in OBJETOS])[:n_contra]) if n_contra else set()
    si = solo_izquierda(cfg)
    for _ in range(1000):
        res = {}
        for nombre, *_ in OBJETOS:
            if si:                                       # todos al alcance de la mano izquierda (limites en el TORSO)
                # Como en el robot: se colocan MIDIENDO DESDE LA MESA (su borde cercano, con escena.mesa_colocacion), con
                # los limites dados en el torso nominal (borde cercano en x = 0.074 + d_borde_mesa)
                esc_ = cfg["escena"]
                col = esc_.get("mesa_colocacion") or {}
                off = (0.074 + esc_["d_borde_mesa"] + esc_["mesa"]["largo_x"] / 2) - (cx + col.get("dx", 0.0))
                for _ in range(300):
                    x = rng.uniform(si.get("x_min_sim", 0.38), si.get("x_max_sim", 0.49)) - off
                    if nombre in contrarios:        # nivel 3: en la mitad DERECHA (contraria a las bandejas A y B),
                        # hasta donde llega la izquierda (mapa de plan, 11 dic: y -0.12)
                        y = rng.uniform(si.get("y_min_contra_sim", -0.12), -0.03)
                    else:
                        y = rng.uniform(si.get("y_min_sim", -0.06), si.get("y_max_sim", hy))
                    xt, yt = x + off, y                     # en el torso
                    zt = si.get("zona_tapada_sim")          # [x_max, y_min]: bajo el antebrazo izquierdo, la camara no ve
                    if zt and xt < zt[0] and yt > zt[1]:
                        continue
                    if all((x - a) ** 2 + (y - b) ** 2 >= si.get("separacion_sim", 0.10) ** 2 for a, b, _ in res.values()):
                        res[nombre] = (float(x), float(y), float(rng.uniform(-np.pi / 2, np.pi / 2)))
                        break
                continue
            izq = tabla.get(nombre, {}).get("bandeja", "A") in ("A", "B")
            if nombre in contrarios:
                izq = not izq
            x_max = min(cx + hx, float((cfg.get("nivel2") or {}).get("alcance_x_max", cx + hx)))
            for _ in range(300):
                x = rng.uniform(cx - hx, x_max)
                y = rng.uniform(0.03, hy) * (1 if izq else -1)
                sep = 0.09 if n_contra else 0.11            # nivel 3: tres pueden caer en la misma mitad
                if all((x - a) ** 2 + (y - b) ** 2 >= sep ** 2 for a, b, _ in res.values()):
                    res[nombre] = (float(x), float(y), float(rng.uniform(-np.pi / 2, np.pi / 2)))
                    break
        if len(res) == len(OBJETOS):
            return res
    raise RuntimeError("no caben los objetos en la zona de recogida")


def dianas(cfg=None, semilla=0, n=4):
    """Posiciones de las dianas en el mundo: lista de (x, y, giro en rad). Mismas para la misma semilla."""
    import numpy as np
    cfg = cfg or config.cargar()
    zr = cfg["escena"]["zona_recogida"]
    cx = geometria(cfg)["x_centro"]
    rng = np.random.default_rng(semilla)
    hx, hy = zr["x"] / 2 - MARGEN_DIANAS, zr["y"] / 2 - MARGEN_DIANAS
    for _ in range(1000):                 # si las primeras dejan sin hueco a las demas, se sortean todas otra vez
        res = []
        for _ in range(200 * n):
            x, y = cx + rng.uniform(-hx, hx), rng.uniform(-hy, hy)
            if all((x - a) ** 2 + (y - b) ** 2 >= SEPARACION_DIANAS ** 2 for a, b, _ in res):
                res.append((float(x), float(y), float(rng.uniform(0, np.pi / 2))))
                if len(res) == n:
                    return res
    raise RuntimeError("no caben las dianas en la zona de recogida con esa separacion")


def _diana(i, x, y, giro, z_mesa, dc):
    """Cruz de cinta masking: dos tiras superpuestas a 90 grados. Solo visual (no choca): lo que toca el dedo es el
    tablero. El centro (el cruce de las tiras) es el sitio "diana_<i>"."""
    import math
    a, l = dc["ancho_cinta"] / 2, dc["largo_tira"] / 2
    rgba = " ".join(f"{v:.3f}" for v in dc["color"]) + " 1"
    q = f"{math.cos(giro / 2):.5f} 0 0 {math.sin(giro / 2):.5f}"
    sin_choque = 'contype="0" conaffinity="0"'
    return (f'    <body name="diana_{i}" pos="{x:.4f} {y:.4f} {z_mesa:.4f}" quat="{q}">\n'
            f'      <geom name="diana_{i}_tira_a" type="box" pos="0 0 0.0012" size="{l:.4f} {a:.4f} 0.0001" '
            f'rgba="{rgba}" {sin_choque}/>\n'
            f'      <geom name="diana_{i}_tira_b" type="box" pos="0 0 0.0014" size="{a:.4f} {l:.4f} 0.0001" '
            f'rgba="{rgba}" {sin_choque}/>\n'
            f'      <site name="diana_{i}" pos="0 0 0.0015" size="0.002" rgba="1 0 0 0"/>\n'
            f'    </body>\n')


def _mesa(cfg, cx, z_mesa):
    """El cuerpo "mesa": tablero, patas, labio y asas (carrito), los ArUco, la zona de recogida y las bandejas
    (encima de la mesa: se mueven con ella), colocado con escena.mesa_colocacion."""
    import math
    esc = cfg["escena"]
    m = esc["mesa"]
    col = esc.get("mesa_colocacion") or {}
    dx, dy, yaw = col.get("dx", 0.0), col.get("dy", 0.0), math.radians(col.get("yaw_deg", 0.0))
    color = " ".join(f"{v:.3f}" for v in esc.get("color_mesa", [0.92, 0.92, 0.90])) + " 1"
    hx, hy = m["largo_x"] / 2, m["ancho_y"] / 2
    w = (f'    <body name="mesa" pos="{cx + dx:.4f} {dy:.4f} {z_mesa:.4f}" '
         f'quat="{math.cos(yaw / 2):.6f} 0 0 {math.sin(yaw / 2):.6f}">\n')
    w += "  " + _caja("tablero", (0, 0, -GROSOR_TABLERO / 2), (hx, hy, GROSOR_TABLERO / 2), color)
    for i, (px, py) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        w += "  " + _caja(f"pata_{i}", (px * (hx - 0.03), py * (hy - 0.03), -z_mesa / 2 - GROSOR_TABLERO / 2),
                          (0.02, 0.02, (z_mesa - GROSOR_TABLERO) / 2), "0.4 0.4 0.4 1")
    car = esc.get("carrito") or {}
    if car.get("activo"):
        a, e = car["labio_alto"], car["labio_grosor"] / 2
        w += "  " + _caja("labio_lejos", (hx + e, 0, a / 2), (e, hy + 2 * e, a / 2), color)
        w += "  " + _caja("labio_cerca", (-hx - e, 0, a / 2), (e, hy + 2 * e, a / 2), color)
        w += "  " + _caja("labio_izq", (0, hy + e, a / 2), (hx, e, a / 2), color)
        w += "  " + _caja("labio_der", (0, -hy - e, a / 2), (hx, e, a / 2), color)
        r, ya, za = car["asa_radio"], car["asa_y"], car["asa_alto"]
        for lado, sy in (("izq", 1), ("der", -1)):
            w += (f'      <geom name="asa_{lado}" type="capsule" fromto="{-hx:.4f} {sy * ya:.4f} {za:.4f} '
                  f'{hx:.4f} {sy * ya:.4f} {za:.4f}" size="{r:.4f}" rgba="0.15 0.15 0.15 1"/>\n')
            for k, sx in (("a", 1), ("b", -1)):
                w += (f'      <geom name="asa_{lado}_poste_{k}" type="capsule" fromto="{sx * hx:.4f} {sy * ya:.4f} 0 '
                      f'{sx * hx:.4f} {sy * ya:.4f} {za:.4f}" size="{r:.4f}" rgba="0.15 0.15 0.15 1"/>\n')
    if esc.get("aruco"):
        ar = esc["aruco"]
        h = ar["lado"] * (1 + 2 * ar["margen"]) / 2          # medio lado del papel
        for nombre, (ident, x, y) in esquinas_aruco(cfg).items():
            # Plano con la textura entera una vez; x del plano = fondo de la mesa (arriba en la imagen)
            w += (f'      <geom name="aruco_{ident}" type="plane" pos="{x:.4f} {y:.4f} 0.0004" '
                  f'size="{h:.4f} {h:.4f} 0.001" material="mat_aruco_{ident}" contype="0" conaffinity="0"/>\n')
    zr, b = esc["zona_recogida"], esc["bandeja"]
    w += "  " + _caja("zona_recogida", (0, 0, 0.0005), (zr["x"] / 2, zr["y"] / 2, 0.0005),
                      "0.6 0.8 0.6 0.5" if esc.get("zona_visible", True) else "0 0 0 0", 'contype="0" conaffinity="0"')
    # Bandejas reales (10 dic): del color de su objeto y con su alto (escena.bandeja_por_objeto, segun nivel2.bandejas)
    de_letra = {v: k for k, v in cfg.get("nivel2", {}).get("bandejas", {}).items()}
    bpo = esc.get("bandeja_por_objeto", {})
    for letra, (bx, by) in ({} if solo_izquierda(cfg) else _bandejas(cfg)).items():   # solo izquierda: libres
        bo = bpo.get(de_letra.get(letra), {})
        w += _bandeja(letra, bx - cx, by, 0.0, b["lado"], bo.get("alto", b["borde"]), bo.get("rgba", "0.35 0.35 0.40 1"))
    return w + "    </body>\n"


def worldbody(cfg=None, escena="objetos", semilla=0):
    """Elementos de la estacion para meter dentro de <worldbody>. escena: "objetos", "dianas" o "vacia"."""
    if escena not in ESCENAS:
        raise ValueError(f"escena {escena!r}: tiene que ser una de {ESCENAS}")
    cfg = cfg or config.cargar()
    esc = cfg["escena"]
    m, zr, b = esc["mesa"], esc["zona_recogida"], esc["bandeja"]
    g = geometria(cfg)
    cx, z_mesa = g["x_centro"], g["z_mesa"]

    w = _mesa(cfg, cx, z_mesa)

    if escena == "dianas":
        # Dentro del cuerpo "mesa" (pegadas al tablero: se mueven con escena.mesa_colocacion), en su marco
        extra = "".join("  " + _diana(i, x - cx, y, giro, 0.0, esc["diana"])
                        for i, (x, y, giro) in enumerate(dianas(cfg, semilla)))
        return w[:w.rindex("    </body>\n")] + extra + "    </body>\n"
    if escena == "vacia":
        return w
    pos = posiciones_objetos(cfg, semilla)
    if solo_izquierda(cfg):
        w += _bandejas_libres(cfg, cx, z_mesa)
    for nombre, tipo, size, _, rgba, masa in OBJETOS:
        if nombre == "prisma" and esc.get("prisma_de_pie"):
            size = "0.02 0.02 0.05"                      # de pie: 4 x 4 x 10 cm de alto
        alto = float(size.split()[-1])   # semialto (caja, cilindro) o radio (esfera)
        x, y, giro = pos[nombre]
        q = f'{math.cos(giro / 2):.5f} 0 0 {math.sin(giro / 2):.5f}'
        w += (f'    <body name="obj_{nombre}" pos="{x:.4f} {y:.4f} {z_mesa + alto + 0.001:.4f}" quat="{q}">\n'
              f'      <freejoint name="obj_{nombre}"/>\n'
              f'      <geom name="obj_{nombre}" type="{tipo}" size="{size}" rgba="{rgba}" mass="{masa}" '
              f'friction="1.0 0.01 0.001"/>\n'
              f'    </body>\n')
    return w


ASSETS_SUELO = """    <texture type="skybox" builtin="flat" rgb1="0 0 0" rgb2="0 0 0" width="512" height="3072" />
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4"
      rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300" />
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2" />
"""
SUELO_Y_LUZ = """    <light pos="0.5 0 2.5" dir="0 0 -1" directional="true" />
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane" />
"""
VISUAL = """  <statistic center="0.4 0 1.0" extent="1.2" />
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.2 0.2 0.2" specular="0.3 0.3 0.3"/>
    <rgba haze="0.15 0.25 0.35 1" />
    <global azimuth="-150" elevation="-25" offwidth="1280" offheight="960"/>
  </visual>
"""
