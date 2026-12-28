"""해석해·극한 경우와 맞춰 보는 시험."""
import numpy as np
import pytest

from quartercar import QuarterCar, iso8608_profile, ISO8608_GD0, ride_metrics, rms_from_psd, sine_road, step_road
from quartercar.roads import N0

CAR = QuarterCar()


def test_undamped_frequencies_match_eigenvalues():
    car = CAR.with_(cs=0.0)
    ev = car.poles()
    f_eig = np.sort(np.abs(ev.imag[ev.imag > 1e-9])) / (2 * np.pi)
    assert np.allclose(car.undamped_natural_frequencies(), f_eig, rtol=1e-9)
    assert np.allclose(ev.real, 0.0, atol=1e-8)  # 감쇠가 없으면 극점이 허수축 위


def test_body_frequency_in_stiff_tire_limit():
    car = CAR.with_(kt=1e13)  # 타이어가 사실상 강체 → 차체 고유진동수 sqrt(ks/ms)/(2pi)
    f_body = car.undamped_natural_frequencies()[0]
    assert f_body == pytest.approx(np.sqrt(car.ks / car.ms) / (2 * np.pi), rel=1e-4)


def test_wheel_hop_frequency_in_soft_spring_limit():
    car = CAR.with_(ks=1e-3)  # 서스펜션이 없다시피 → 바퀴 고유진동수 sqrt(kt/mu)/(2pi)
    f_hop = car.undamped_natural_frequencies()[1]
    assert f_hop == pytest.approx(np.sqrt(car.kt / car.mu) / (2 * np.pi), rel=1e-4)


def test_default_frequencies_are_passenger_car_range():
    f1, f2 = CAR.undamped_natural_frequencies()
    assert 0.8 < f1 < 1.6      # 차체 상하 진동 1 Hz 안팎
    assert 8.0 < f2 < 14.0     # 바퀴 상하 진동(wheel hop) 10 Hz 안팎


def test_damping_ratios_stable_and_positive():
    assert np.all(CAR.poles().real < 0)
    z = CAR.damping_ratios()
    assert len(z) == 2 and np.all((z > 0) & (z < 1))


def test_dc_gain_and_step_final_value():
    h = 0.05
    t = np.arange(0, 10, 0.001)
    r = CAR.simulate(t, step_road(t, h))
    assert r["zs"][-1] == pytest.approx(h, abs=1e-5)
    assert r["zu"][-1] == pytest.approx(h, abs=1e-5)
    assert abs(r["susp"][-1]) < 1e-5 and abs(r["tire_defl"][-1]) < 1e-5
    assert abs(r["acc"][-1]) < 1e-3
    # DC 에서 노면→차체 변위 전달함수는 1
    assert abs(CAR.freq_response([1e-4])[0, 3]) == pytest.approx(1.0, abs=1e-6)


def test_step_initial_tire_deflection():
    # t=0+ 에서 바퀴는 아직 못 움직여 타이어 변형 zu-zr = -h
    t = np.arange(0, 0.01, 0.0005)
    r = CAR.simulate(t, step_road(t, 0.05))
    assert r["tire_defl"][1] == pytest.approx(-0.05, rel=0.02)


def test_sine_steady_state_matches_frequency_response():
    f = 1.2
    amp = 0.01
    t = np.arange(0, 60, 0.001)
    r = CAR.simulate(t, sine_road(t, amp, f))
    k = int(40 / 0.001)  # 과도 응답이 사라진 뒤
    H = CAR.freq_response([f])[0]
    for ch, key in [(0, "acc"), (1, "susp"), (2, "tire_defl")]:
        peak = np.max(np.abs(r[key][k:]))
        assert peak == pytest.approx(amp * abs(H[ch]), rel=2e-3)


def test_road_variance_matches_psd_integral():
    # ISO 8608: 분산 = ∫ Gd(n) dn, Gd = Gd0 (n/n0)^-2 → Gd0 n0^2 (1/n_min - 1/n_max)
    gd0 = ISO8608_GD0["B"]
    n_min, n_max = 0.011, 2.83
    t, z, _ = iso8608_profile("B", speed=20.0, duration=1500.0, n_min=n_min, n_max=n_max, seed=3)
    expected = gd0 * N0**2 * (1 / n_min - 1 / n_max)
    assert np.var(z) == pytest.approx(expected, rel=0.15)


def test_time_domain_rms_matches_frequency_domain():
    v = 20.0
    n_min, n_max = 0.011, 2.83
    dt = 0.002
    t, zr, comp = iso8608_profile("B", v, duration=400.0, dt=dt, n_min=n_min, n_max=n_max, seed=1)
    res = CAR.simulate(t, zr)
    m = ride_metrics(CAR, res, skip=int(20 / dt))
    gd0 = ISO8608_GD0["B"]
    acc_f = rms_from_psd(CAR, v, gd0, v * n_min, v * n_max, channel=0)
    susp_f = rms_from_psd(CAR, v, gd0, v * n_min, v * n_max, channel=1)
    assert m["ride_acc_rms"] == pytest.approx(acc_f, rel=0.12)
    assert m["susp_rms"] == pytest.approx(susp_f, rel=0.12)


def test_rougher_road_and_higher_speed_raise_acceleration():
    def acc(cls, v):
        t, z, _ = iso8608_profile(cls, v, duration=200.0, n_min=0.05, seed=2)
        return ride_metrics(CAR, CAR.simulate(t, z), skip=5000)["ride_acc_rms"]
    assert acc("C", 20) > 1.8 * acc("B", 20)
    assert acc("B", 30) > acc("B", 10)


def test_softer_damping_lowers_ride_rms_but_raises_dyn_load_beyond_optimum():
    # 주파수 영역 RMS 로 확인(잡음 없음): 감쇠를 키우면 차체 가속도 RMS 는 (어느 점부터) 커진다.
    v, gd0 = 20.0, ISO8608_GD0["B"]
    lo, hi = v * 0.011, v * 2.83
    acc = [rms_from_psd(CAR.with_(cs=c), v, gd0, lo, hi, channel=0) for c in (300, 1000, 5000)]
    tire = [rms_from_psd(CAR.with_(cs=c), v, gd0, lo, hi, channel=2) for c in (300, 1000, 5000)]
    assert acc[2] > acc[1]      # 너무 단단한 댐퍼는 승차감 악화
    assert tire[1] < tire[0]    # 적당한 감쇠는 접지 변동을 줄임
