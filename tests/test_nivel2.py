"""Nivel 2: identidad de los objetos, orientaciones del agarre y planificacion contra el modelo (sin robot)."""
import numpy as np
import pinocchio as pin

from reto import agarre, config, mesa, objetos
from reto.choques import Choques
from reto.cinematica import Cinematica, rotacion
from reto.objetos import Objeto

CFG = config.cargar()
TABLA = CFG["nivel2"]["objetos"]
Z_MESA = CFG["escena"]["mesa"]["alto"] - CFG["cinematica"]["altura_pelvis"]


def _obs(nombre, **cambio):
    r = TABLA[nombre]
    o = {"tono": r["tono"] if r["tono"] is not None else 0.0, "saturacion": r["saturacion"], "alto": r["alto"], "ancho": r["ancho"], "largo": r["largo"]}
    o.update(cambio)
    return o


def test_asignar_uno_a_uno():
    obs = [_obs("prisma"), _obs("cubo", saturacion=30), _obs("cilindro", alto=0.095), _obs("esfera")]
    nombres = [n for n, _, _ in objetos.asignar(obs, TABLA, CFG["nivel2"]["percepcion"])]
    assert nombres == ["prisma", "cubo", "cilindro", "esfera"]


def test_desconocido_sin_nombre():
    obs = [_obs("cubo", tono=150, alto=0.14, ancho=0.12, largo=0.12)]
    (nombre, coste, conf), = objetos.asignar(obs, TABLA, CFG["nivel2"]["percepcion"])
    assert nombre is None and conf == 0.0


def test_psi_caja_alineada_y_espejo():
    ag = dict(TABLA["cubo"]["agarre"])
    izq = agarre.psis_candidatos(TABLA["cubo"], 20.0, ag, "izquierda")
    tol = max(ag.get("psi_desvios", [ag.get("psi_desvio", 10)]))
    assert all(abs(((p - 20.0 + 45) % 90) - 45) <= tol + 1e-6 for p in izq)   # caras del cubo (con sus desvios)
    ag["psi"] = -30
    assert agarre.psis_candidatos(TABLA["esfera"], 0.0, ag, "derecha")[0] == 30     # la derecha es el espejo


def test_prisma_pinza_lado_corto():
    psis = agarre.psis_candidatos(TABLA["prisma"], 0.0, TABLA["prisma"]["agarre"], "izquierda")
    assert abs(abs(psis[0]) - 90.0) < 1e-6          # lado largo en x (giro 0): la pinza va en y


def test_plan_y_alcance():
    cin, ch = Cinematica(CFG), Choques(CFG)
    q0 = np.radians(CFG["cuerpo"]["pose_espera_brazos_deg"])[:7]
    ref = TABLA["cubo"]
    ban = mesa.bandejas(CFG)

    def obj(x, y):
        return Objeto("cubo", (x, y, Z_MESA + ref["alto"] / 2), 0.0, ref["alto"], ref["ancho"], ref["largo"],
                      0, 0, 1, 1, (0, 0))
    plan, _ = agarre.planificar(cin, ch, "izquierda", obj(0.45, 0.10), ref, ban["A"], Z_MESA, q0, CFG["nivel2"])
    assert plan is not None
    assert plan.holgura_min_m >= CFG["nivel2"]["holgura_paso_min"]
    tcp = cin.fk("izquierda", plan.bajada[-1]).translation
    assert np.linalg.norm(tcp - np.array(plan.p_agarre)) < 0.006
    plan2, motivo = agarre.planificar(cin, ch, "izquierda", obj(0.60, 0.10), ref, ban["A"], Z_MESA, q0, CFG["nivel2"])
    assert plan2 is None and motivo                  # el fondo de la zona no se alcanza (mapa del 8 dic)


def test_izquierda_no_llega_a_c_ni_d():
    cin = Cinematica(CFG)
    q0 = np.radians(CFG["cuerpo"]["pose_espera_brazos_deg"])[:7]
    for k in ("C", "D"):
        x, y = mesa.bandejas(CFG)[k]
        assert not any(cin.ik("izquierda", pin.SE3(rotacion((np.cos(np.radians(p)), np.sin(np.radians(p)), -0.5),
                                                            (0, 0, -1)), np.array([x, y, Z_MESA + 0.10])), q0)[1]
                       for p in range(-90, 91, 30))


def test_asignacion_de_bandejas():
    import copy
    import pytest
    c = copy.deepcopy(CFG)
    config.aplicar_bandejas(c, "cilindro=C,esfera=D,cubo=A,prisma=B")
    assert {n: o["bandeja"] for n, o in c["nivel2"]["objetos"].items()} == \
        {"cubo": "A", "esfera": "D", "cilindro": "C", "prisma": "B"}
    with pytest.raises(ValueError):
        config.aplicar_bandejas(copy.deepcopy(CFG), "cubo=B,esfera=B")       # bandeja repetida
    with pytest.raises(ValueError):
        config.aplicar_bandejas(copy.deepcopy(CFG), "cubo=E")                 # no existe
