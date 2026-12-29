"""자전거 모델: 닫힌 식·극한 경우와 맞춰 보는 시험."""
import numpy as np
import pytest

from bicycle import BicycleCar, OVERSTEER_PARAMS

CAR = BicycleCar()
OS = BicycleCar(**OVERSTEER_PARAMS)


def test_understeer_gradient_signs():
    assert CAR.understeer_gradient > 0
    assert OS.understeer_gradient < 0
    neutral = CAR.with_(Cr=CAR.Cf * CAR.a / CAR.b)  # b/Cf = a/Cr
    assert neutral.understeer_gradient == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize("V", [5.0, 15.0, 30.0])
def test_eigenvalues_match_closed_form(V):
    p1, p0 = CAR.characteristic_coeffs(V)
    assert np.allclose(np.sort_complex(CAR.poles(V)), np.sort_complex(np.roots([1, p1, p0])))


@pytest.mark.parametrize("car", [CAR, OS])
@pytest.mark.parametrize("V", [8.0, 20.0, 35.0])
def test_steady_state_yaw_gain_matches_formula(car, V):
    if V >= car.critical_speed:
        pytest.skip("정상 상태 없음(불안정)")
    A, B = car._ss(V)
    x = -np.linalg.solve(A, B[:, 0])          # 정상 상태 [β, r] per unit δ
    assert x[1] == pytest.approx(float(car.steady_yaw_rate_gain(V)), rel=1e-9)


def test_understeer_always_stable():
    for V in (1.0, 10.0, 30.0, 60.0):
        assert CAR.is_stable(V)


def test_oversteer_critical_speed():
    Vc = OS.critical_speed
    assert np.isfinite(Vc) and Vc > 0
    assert OS.is_stable(0.9 * Vc)
    assert not OS.is_stable(1.1 * Vc)
    # 임계속도에서 p0 = 0 (고유값 하나가 0 을 지남)
    assert OS.characteristic_coeffs(Vc)[1] == pytest.approx(0.0, abs=1e-6)


def test_characteristic_speed_peak_of_yaw_gain():
    Vch = CAR.characteristic_speed
    V = np.linspace(1, 80, 4000)
    g = CAR.steady_yaw_rate_gain(V)
    assert V[np.argmax(g)] == pytest.approx(Vch, rel=0.01)
    # 이 속도에서 yaw 이득은 중립 조향(V/L)의 절반
    assert float(CAR.steady_yaw_rate_gain(Vch)) == pytest.approx(0.5 * Vch / CAR.L, rel=1e-9)


def test_step_steer_converges_to_steady_state():
    V = 20.0
    t = np.linspace(0, 8, 4001)
    d = 0.02 * np.ones_like(t)
    r = CAR.simulate(t, d, V)
    assert r["r"][-1] == pytest.approx(0.02 * float(CAR.steady_yaw_rate_gain(V)), rel=1e-3)
    assert r["beta"][-1] == pytest.approx(0.02 * CAR.steady_sideslip_gain(V), rel=1e-3)
    # 정상 상태 횡가속도 = V·r
    assert r["ay"][-1] == pytest.approx(V * r["r"][-1], rel=1e-3)


def test_freq_response_dc_equals_steady_state():
    V = 20.0
    H = CAR.freq_response([1e-6], V)[0]
    assert H[1].real == pytest.approx(float(CAR.steady_yaw_rate_gain(V)), rel=1e-6)
    assert H[2].real == pytest.approx(V * float(CAR.steady_yaw_rate_gain(V)), rel=1e-6)


def test_yaw_damping_decreases_with_speed():
    z = []
    for V in (10.0, 20.0, 40.0):
        p = CAR.poles(V)
        z.append(float(-p.real[0] / abs(p[0])))
    assert z[0] > z[1] > z[2]
