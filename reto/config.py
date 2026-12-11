"""Lee config/reto.yaml y da las rutas del repositorio.

Uso:
    from reto import config
    cfg = config.cargar()
    cfg["seguridad"]["yaw_max_deg"]          # 5.0
    config.RAIZ                              # carpeta reto_manipulacion/
"""
import json
import os

try:
    import yaml
except ImportError:          # en el robot, con el python del curso: se lee la copia JSON (desplegar.sh)
    yaml = None

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(RAIZ, "config", "reto.yaml")
CONFIG_JSON = os.path.join(RAIZ, "config", "reto.json")   # copia generada por desplegar.sh (no editar)
DATOS = os.path.join(RAIZ, "datos")
# Modelo oficial de Unitree con manos Inspire (de xr_teleoperate, licencia Apache 2.0): URDF para la IK
# (pinocchio) y MJCF para MuJoCo.
MODELO_MANOS = os.path.join(RAIZ, "modelo", "h1_2_manos_oficial")
URDF_MANOS = os.path.join(MODELO_MANOS, "h1_2.urdf")
MJCF_MANOS = os.path.join(MODELO_MANOS, "h1_2.xml")


def _mezclar(base, extra):
    for k, v in extra.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _mezclar(base[k], v)
        else:
            base[k] = v
    return base


def cargar(ruta=CONFIG):
    if yaml is None:
        if not os.path.exists(CONFIG_JSON):
            raise RuntimeError("Sin pyyaml y sin config/reto.json: despliega desde la laptop (./desplegar.sh)")
        with open(CONFIG_JSON, encoding="utf-8") as f:
            return aplicar_bandejas(json.load(f))
    with open(ruta, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    # Solo para PRUEBAS (gemelo): RETO_CONFIG_EXTRA=otro.yaml cambia unas claves sin tocar config/reto.yaml
    extra = os.environ.get("RETO_CONFIG_EXTRA")
    if extra:
        with open(extra, encoding="utf-8") as f:
            _mezclar(cfg, yaml.safe_load(f) or {})
    return aplicar_bandejas(cfg)


def aplicar_bandejas(cfg, texto=None):
    """La asignacion objeto -> bandeja esta en UN sitio: nivel2.bandejas ({cubo: A, ...}); se copia a cada objeto
    (objetos[n].bandeja, que es lo que usa el codigo). texto: "cilindro=C,esfera=D,..." (nivel2.py --bandejas) la
    cambia para esa tirada. Comprueba letras A-D y que no se repita ninguna bandeja."""
    n2 = cfg.get("nivel2") or {}
    asig = dict(n2.get("bandejas") or {})
    if texto:
        for par in texto.split(","):
            nombre, _, b = par.strip().partition("=")
            asig[nombre.strip()] = b.strip().upper()
        n2["bandejas"] = asig
    objs = n2.get("objetos") or {}
    for nombre, b in asig.items():
        if nombre not in objs:
            raise ValueError(f"nivel2.bandejas: objeto {nombre!r} desconocido (hay {sorted(objs)})")
        if b not in ("A", "B", "C", "D"):
            raise ValueError(f"nivel2.bandejas: {nombre} -> {b!r}: tiene que ser A, B, C o D")
        objs[nombre]["bandeja"] = b
    usadas = [o.get("bandeja") for o in objs.values() if o.get("bandeja")]
    if len(usadas) != len(set(usadas)):
        raise ValueError(f"nivel2.bandejas: una bandeja repetida: { {n: o.get('bandeja') for n, o in objs.items()} }")
    return cfg


def exportar_json():
    """Escribe config/reto.json desde reto.yaml (para el robot sin pyyaml). Lo llama desplegar.sh."""
    with open(CONFIG_JSON, "w", encoding="utf-8") as f:
        json.dump(cargar(), f, indent=1, ensure_ascii=False)


def red(modo, cfg=None):
    """(dominio, interfaz) del DDS para modo 'sim' o 'robot'."""
    if modo not in ("sim", "robot"):
        raise ValueError(f"modo debe ser 'sim' o 'robot', no {modo!r}")
    r = (cfg or cargar())["red"][modo]
    return int(r["dominio"]), str(r["interfaz"])
