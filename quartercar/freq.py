"""주파수 영역에서 RMS 를 계산한다(시간 시뮬레이션과 교차 확인용)."""
import numpy as np

from .roads import road_psd_time


def rms_from_psd(car, speed, gd0, f_lo, f_hi, channel=0, n=4000):
    """노면 PSD 에 대한 응답 RMS.  channel: 0 차체 가속도, 1 서스펜션 변위, 2 타이어 변형.
    f_lo..f_hi [Hz] 는 시간 주파수(= 공간 주파수 × 속도)."""
    f = np.geomspace(f_lo, f_hi, n)
    h = car.freq_response(f)[:, channel]
    s = np.abs(h) ** 2 * road_psd_time(f, speed, gd0)
    return float(np.sqrt(np.trapezoid(s, f)))
