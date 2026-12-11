"""Pruebas de las medidas de seguridad del Cuerpo (sin DDS: robot falso)."""
import math
import types

import numpy as np
import pytest

pytest.importorskip("pinocchio")
from reto.cuerpo import Cuerpo  # noqa: E402
from reto.mensajes import EstadoRobot, Imu  # noqa: E402


class _MotorState:
    def __init__(self, temp):
        self.temperature = [temp, temp]


def _cuerpo():
    c = Cuerpo.__new__(Cuerpo)
    c._preparar()
    c.q_obj = c.postura_pie.copy()
    c.robot = types.SimpleNamespace(estado=lambda: c._estado_falso)
    return c


def _estado(q, pitch=0.0, roll=0.0, fallo=()):
    return EstadoRobot(t=0.0, q=np.asarray(q, float), dq=np.zeros(27), tau=np.zeros(27),
                       imu=Imu(roll, pitch, 0.0, np.zeros(3)), mode_machine=6, motores_en_fallo=list(fallo))


def _msg(temp=30):
    return types.SimpleNamespace(motor_state=[_MotorState(temp) for _ in range(27)])


def test_consignas_recortadas_a_los_limites():
    c = _cuerpo()
    q = c.recortar(np.full(27, 10.0))
    lo, hi = c.limites
    assert np.all(q <= hi) and np.all(q < 10)


def test_duracion_alargada_por_velocidad_y_minima_de_brazos():
    c = _cuerpo()
    vmax = c.seg["velocidad_articular_max"]
    assert c.duracion_segura(np.zeros(27), np.full(27, 1.0), 1.0) == pytest.approx(1.875 / vmax)
    assert c.duracion_segura(np.zeros(27), np.zeros(27), 1.0, minima=8.0) == 8.0


def test_kp_de_brazos_por_encima_del_tope_no_arranca():
    from reto import config
    cfg = config.cargar()
    cfg["cuerpo"]["kp_brazo"] = [200] * 7
    c = Cuerpo.__new__(Cuerpo)
    with pytest.raises(ValueError):
        c._preparar(cfg)


def test_motor_en_fallo_amortigua():
    c = _cuerpo()
    c._vigilar(_estado(c.q_obj, fallo=[3]), _msg(), c.q_obj, False, 1.0, 0.0)
    assert c.amortiguado and "left_knee" in c.motivo_parada


def test_temperatura_alta_amortigua():
    c = _cuerpo()
    c._vigilar(_estado(c.q_obj), _msg(temp=c.temp_falla + 1), c.q_obj, False, 1.0, 0.0)
    assert c.amortiguado and "temperatura" in c.motivo_parada


def test_inclinacion_de_pie_apaga_estabilizador_y_congela_sin_amortiguar():
    c = _cuerpo()
    inclinado = _estado(c.q_obj, pitch=c.ref_pitch + math.radians(15))
    c._estado_falso = inclinado
    c._vigilar(inclinado, _msg(), c.q_obj, False, 1.0, 0.0)          # colgado (sin estabilizador): nada
    assert not c.congelado
    c.estab = True
    c._vigilar(inclinado, _msg(), c.q_obj, True, 1.0, 0.0)           # de pie: piernas firmes, la cuerda lo recoge
    assert c.congelado and not c.estab and not c.amortiguado and "inclinacion" in c.motivo_parada


def test_error_de_seguimiento_sostenido_congela():
    c = _cuerpo()
    q_med = c.q_obj.copy()
    q_med[16] += 0.5                                                  # codo 0.5 rad fuera de su consigna
    c._estado_falso = _estado(q_med)
    c._vigilar(c._estado_falso, _msg(), c.q_obj, False, 1.0, 0.0)
    assert not c.congelado                                            # todavia no: hace falta que dure
    c._vigilar(c._estado_falso, _msg(), c.q_obj, False, 1.0, c.v["error_tiempo_s"] + 0.01)
    assert c.congelado and "left_elbow" in c.motivo_parada and not c.amortiguado


def test_par_recortado_al_maximo():
    c = _cuerpo()
    tau = np.clip(np.full(27, 1e4), -c.par_max, c.par_max)
    assert tau[3] == 300 and tau[16] == 18


def test_amortiguar_es_una_rampa_que_deja_kd():
    c = _cuerpo()
    c.factor = 1.0
    c.amortiguar("prueba")
    f0, f1, t0, T = c.rampa_kp
    assert c.amortiguado and f0 == 1.0 and f1 == 0.0 and T == c.c["t_soltar_s"]
    assert c.kd.min() > 0                         # el kd de cada junta queda: frena
    c.amortiguar("otra")                          # una segunda vez no reinicia nada
    assert c.motivo_parada == "prueba"


def test_tara_resta_la_carga_medida_colgado():
    c = _cuerpo()
    q = c.postura_pie.copy()
    colgado = c.din.par(q, 0.0, c.pitch_plano, 0.0)
    est = _estado(q, pitch=c.pitch_plano)
    est.tau = colgado + 3.0                       # un sesgo en el par medido
    c._estado_falso = est
    c.tarar()
    assert abs(c.carga_estimada()) < 1e-6
    assert any("tara" in t for _, t in c.eventos)


# --- nivelar ---------------------------------------------------------------------------------------------------
def test_inclinacion_pies_planos_de_la_postura_de_pie():
    c = _cuerpo()
    geo = np.degrees(c.din.inclinacion_pies_planos(c.postura_pie))
    assert geo[:, 1] == pytest.approx([5.8, 5.8], abs=0.2)          # pitch: -(cadera + rodilla + tobillo)
    assert geo[:, 0].mean() == pytest.approx(0.0, abs=0.05)          # roll: simetrico


def test_nivelar_mide_el_desfase_de_la_imu_y_mueve_la_referencia():
    c = _cuerpo()
    q = c.postura_pie.copy()
    q[4] += math.radians(1.0)                                         # el tobillo cedio 1 grado: el torso tambien
    q[10] += math.radians(1.0)
    pitch_geo = c.din.inclinacion_pies_planos(q)[:, 1].mean()
    c._estado_falso = _estado(q, pitch=pitch_geo + math.radians(-5.4))   # IMU que marca 5.4 de menos
    muestras = [c.muestra_nivel() for _ in range(50)]
    desfase, texto = c.evaluar_nivel(muestras)
    assert desfase is not None, texto
    assert math.degrees(desfase[1]) == pytest.approx(-5.4, abs=0.01)
    c.fijar_desfase(desfase)
    assert c.nivelado
    assert math.degrees(c.ref_pitch - c.pitch_plano) == pytest.approx(-5.4, abs=0.01)


def test_nivelar_rechaza_si_se_mueve_o_un_pie_no_esta_plano():
    c = _cuerpo()
    q = c.postura_pie.copy()
    c._estado_falso = _estado(q, pitch=c.pitch_plano)
    m = c.muestra_nivel()
    movido = [(m[0], m[1] + math.radians(i % 2), m[2], m[3]) for i in range(50)]          # oscila 0.5 grados
    assert c.evaluar_nivel(movido)[0] is None
    girando = [(m[0], m[1], m[2], math.radians(10)) for _ in range(50)]
    assert c.evaluar_nivel(girando)[0] is None
    un_pie = [(m[0], m[1], math.radians(3), m[3]) for _ in range(50)]
    assert c.evaluar_nivel(un_pie)[0] is None
    enorme = [(m[0], math.radians(12), m[2], m[3]) for _ in range(50)]
    assert c.evaluar_nivel(enorme)[0] is None
    assert not c.nivelado


def test_lazo_lento_de_pie_apaga_estabilizador_y_congela_sin_amortiguar():
    """Gemelo 7 dic: el lazo cayo de 100 a 64 Hz y a los 2 s el balanceo crecio. Recuperable (no amortigua)."""
    c = _cuerpo()
    c.c["hz"] = 100
    periodo = 0.01
    t = 0.0
    for _ in range(200):                                             # a su ritmo: nada
        t += periodo
        c._medir_lazo(t, periodo, periodo)
    assert not c.lazo_lento and c.hz_filtrado() == pytest.approx(100, rel=0.01)
    for _ in range(10):                                              # un salto suelto de 40 ms: tampoco
        t += 0.04 if _ == 0 else periodo
        c._medir_lazo(t, 0.04 if _ == 0 else periodo, periodo)
    assert not c.lazo_lento
    for _ in range(40):                                              # 0.6 s a ~64 Hz: lento
        t += 1 / 64
        c._medir_lazo(t, 1 / 64, periodo)
    assert c.lazo_lento
    c._estado_falso = _estado(c.q_obj)
    c._vigilar(c._estado_falso, _msg(), c.q_obj, False, 1.0, t)     # colgado: nada
    assert not c.congelado
    c.estab = True
    c._vigilar(c._estado_falso, _msg(), c.q_obj, True, 1.0, t)
    assert c.congelado and not c.estab and not c.amortiguado and "lazo lento" in c.motivo_parada
    for _ in range(100):                                             # vuelve a su ritmo: se puede seguir
        t += periodo
        c._medir_lazo(t, periodo, periodo)
    assert not c.lazo_lento


def test_lowstate_callado_congela_sin_amortiguar():
    """Un corte de rt/lowstate congela (los brazos no caen), deja el estabilizador y no amortigua (usuario, 7 dic)."""
    c = _cuerpo()
    c.c["lowstate_callado_amortiguar_s"] = 0
    c.e["carga_apagar"] = -1.0                                     # el robot falso no tiene pares: sin "colgando"
    edad = {"v": 0.0}
    c._estado_falso = _estado(c.q_obj)
    c.robot = types.SimpleNamespace(estado=lambda: c._estado_falso, mensaje=lambda: None, edad=lambda: edad["v"])
    c.estab = True
    c.factor = 1.0
    edad["v"] = 0.5
    try:
        c._vuelta(0.0, 0.01)
    except Exception:  # noqa: BLE001  (el resto de la vuelta puede necesitar mas del robot falso)
        pass
    assert c.congelado and c.estab and not c.amortiguado and "callado" in c.motivo_parada
    edad["v"] = 60.0
    try:
        c._vuelta(1.0, 0.01)
    except Exception:  # noqa: BLE001
        pass
    assert not c.amortiguado                                       # 0 = nunca solo: decide el operador
    c.c["lowstate_callado_amortiguar_s"] = 5
    try:
        c._vuelta(2.0, 0.01)
    except Exception:  # noqa: BLE001
        pass
    assert c.amortiguado
