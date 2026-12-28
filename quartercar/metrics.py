"""승차감·접지력 지표."""
import numpy as np

from .model import G


def rms(x, skip=0):
    x = np.asarray(x)[skip:]
    return float(np.sqrt(np.mean(x * x)))


def ride_metrics(car, res, skip=0):
    """simulate() 결과에서 지표를 뽑는다.

    ride_acc_rms      차체 가속도 RMS [m/s^2] (가중치 없음 — ISO 2631-1 의 Wk 주파수 가중은 적용하지 않음)
    dyn_load_ratio    동적 타이어 하중 RMS / 정적 하중 [-]  (작을수록 접지 변동이 작다)
    wheel_lift_frac   동적 하중이 정적 하중을 넘어 접지력이 0 이 되는 시간 비율 [-]
    susp_rms          서스펜션 변위 RMS [m] (작동 공간)
    """
    skip = int(skip)
    dyn = car.kt * res["tire_defl"][skip:]  # zu-zr: 늘어나면 +, 접지력 감소. 하중 변화 = -kt (zu-zr)
    load = car.static_load - dyn
    return dict(
        ride_acc_rms=rms(res["acc"], skip),
        dyn_load_ratio=float(np.sqrt(np.mean(dyn**2)) / car.static_load),
        wheel_lift_frac=float(np.mean(load <= 0.0)),
        susp_rms=rms(res["susp"], skip),
        peak_acc=float(np.max(np.abs(res["acc"][skip:]))),
        peak_susp=float(np.max(np.abs(res["susp"][skip:]))),
    )
