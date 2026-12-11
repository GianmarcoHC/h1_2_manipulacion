"""Pruebas de reto/cinematica.py y reto/geometria.py.   ./pc.sh -m pytest tests/"""
import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")
from reto import config, geometria  # noqa: E402
from reto.cinematica import Cinematica, rotacion  # noqa: E402


@pytest.fixture(scope="module")
def cin():
    return Cinematica()


def test_rotacion_es_ortonormal_y_respeta_dedos_y_palma():
    R = rotacion([1, 1, 0], [0, 0, -1])
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(R), 1.0)
    assert np.allclose(R[:, 0], np.array([1, 1, 0]) / np.sqrt(2))
    assert np.allclose(R[:, 2], [0, 0, -1])


def test_ik_recupera_posturas_alcanzables(cin):
    rng = np.random.default_rng(3)
    aciertos = 0
    for k in range(40):
        lado = ("izquierda", "derecha")[k % 2]
        lo, hi = cin.lim[lado]
        q = rng.uniform(lo, hi)
        T = cin.fk(lado, q)
        _, ok, _, _ = cin.ik(lado, T, np.clip(q + rng.normal(0, 0.3, 7), lo, hi))
        aciertos += ok
    assert aciertos >= 38


def test_ik_respeta_limites(cin):
    T = pin.SE3(np.eye(3), np.array([2.0, 0.5, 0.0]))          # inalcanzable
    q, ok, _, _ = cin.ik("izquierda", T, np.zeros(7))
    lo, hi = cin.lim["izquierda"]
    assert not ok
    assert np.all(q >= lo - 1e-9) and np.all(q <= hi + 1e-9)


def test_brazos_simetricos(cin):
    """Misma postura en espejo -> TCP en espejo respecto del plano y = 0."""
    q = np.array([-0.4, 0.2, 0.1, 1.0, 0.3, 0.1, 0.2])
    espejo = q * np.array([1, -1, -1, 1, -1, 1, -1])
    pi, pd = cin.fk("izquierda", q).translation, cin.fk("derecha", espejo).translation
    assert np.allclose(pi * [1, -1, 1], pd, atol=0.003)


def test_camara_nominal_mira_hacia_abajo_y_ve_la_mesa():
    cfg = config.cargar()
    R, t = geometria.pose_camara_nominal(cfg, 0.2)
    eje = R[:, 2]
    assert np.isclose(np.degrees(np.arcsin(-eje[2])), cfg["camara"]["inclinacion_torso_deg"], atol=1.0)
    z_mesa = cfg["escena"]["mesa"]["alto"] - cfg["cinematica"]["altura_pelvis"]
    uv, dentro = geometria.proyectar([[0.6, 0.0, z_mesa]], R, t, cfg)
    assert dentro[0] and abs(uv[0, 0] - cfg["camara"]["cx"]) < 10
