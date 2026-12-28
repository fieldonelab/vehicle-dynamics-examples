"""노면 입력: 계단, 정현, ISO 8608 노면 거칠기."""
from __future__ import annotations

import numpy as np

# ISO 8608 등급 구간의 대표(기하 평균) 값 Gd(n0), n0 = 0.1 cycle/m [m^3]. 등급 A 가 가장 매끈.
ISO8608_GD0 = {"A": 16e-6, "B": 64e-6, "C": 256e-6, "D": 1024e-6, "E": 4096e-6}
N0 = 0.1  # 기준 공간 주파수 [cycle/m]


def step_road(t, h=0.05, t0=0.0):
    """높이 h 인 계단(t0 부터)."""
    return np.where(np.asarray(t) >= t0, h, 0.0)


def sine_road(t, amp, f_hz):
    """정현 노면 amp*sin(2 pi f t)."""
    return amp * np.sin(2 * np.pi * f_hz * np.asarray(t))


def road_psd_time(f_hz, speed, gd0, n_exp=2.0):
    """속도 v 로 달릴 때 시간 주파수 f 에서의 노면 변위 PSD [m^2/Hz].
    Gd(n) = Gd0 (n/n0)^-2,  n = f/v,  G(f) = Gd(n)/v."""
    f = np.asarray(f_hz, dtype=float)
    n = f / speed
    return gd0 * (n / N0) ** (-n_exp) / speed


def iso8608_profile(road_class_or_gd0, speed, duration, dt=0.002, n_min=0.011, n_max=2.83,
                    n_components=2000, seed=0):
    """ISO 8608 PSD 를 따르는 노면 높이 시간열을 무작위 위상 합성으로 만든다.

    반환: t, zr, 구성 성분(주파수 [Hz], 진폭 [m]).
    성분은 공간 주파수 n_min..n_max 를 로그 간격으로 나눈 구간마다 하나이며, 진폭은
    a_k = sqrt(2 Gd(n_k) dn_k) 이므로 분산이 PSD 적분과 같다.
    n_min 이 낮을수록(긴 파장) 기록이 길어야 한다: 한 성분이 한 주기 이상 들어가도록 duration >= speed/n_min 권장.
    """
    gd0 = ISO8608_GD0[road_class_or_gd0] if isinstance(road_class_or_gd0, str) else float(road_class_or_gd0)
    rng = np.random.default_rng(seed)
    edges = np.geomspace(n_min, n_max, n_components + 1)
    n_k = np.sqrt(edges[:-1] * edges[1:])
    dn = np.diff(edges)
    gd = gd0 * (n_k / N0) ** -2.0
    amp = np.sqrt(2.0 * gd * dn)
    phase = rng.uniform(0, 2 * np.pi, n_components)
    f_k = n_k * speed
    t = np.arange(0.0, duration, dt)
    zr = np.zeros_like(t)
    # 성분이 많아도 (n_t × n_components) 배열을 한 번에 만들지 않도록 조각 단위로 더한다.
    for i in range(0, n_components, 200):
        sl = slice(i, i + 200)
        zr += (amp[sl, None] * np.sin(2 * np.pi * f_k[sl, None] * t[None, :] + phase[sl, None])).sum(axis=0)
    return t, zr, dict(f_hz=f_k, amp=amp, n=n_k)
