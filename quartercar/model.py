"""2자유도 quarter-car 모델.

   zs : 차체(스프링 위 질량 ms)의 수직 변위       [m]   (위쪽 +)
   zu : 바퀴(스프링 아래 질량 mu)의 수직 변위     [m]
   zr : 노면 높이(입력)                           [m]

   ms*zs'' = -ks (zs-zu) - cs (zs'-zu')
   mu*zu'' =  ks (zs-zu) + cs (zs'-zu') - kt (zu-zr)

변위는 정적 평형 위치에서 잰다(중력은 정적 처짐에 흡수되므로 식에 나타나지 않는다).
상태 x = [zs, zu, zs', zu'], 입력 u = zr.
출력: 차체 가속도 zs'', 서스펜션 변위 zs-zu, 타이어 변형 zu-zr.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from scipy import signal

G = 9.81  # m/s^2

# 일반적인 승용차 규모의 대표값(교과서에서 흔히 쓰는 크기). 출처·한계는 README 「매개변수」 참고.
DEFAULT_PARAMS = dict(ms=290.0, mu=59.0, ks=16000.0, cs=1000.0, kt=190000.0)


@dataclass(frozen=True)
class QuarterCar:
    ms: float = DEFAULT_PARAMS["ms"]  # 1/4 차체 질량 [kg]
    mu: float = DEFAULT_PARAMS["mu"]  # 바퀴(스프링 아래) 질량 [kg]
    ks: float = DEFAULT_PARAMS["ks"]  # 서스펜션 스프링 상수 [N/m]
    cs: float = DEFAULT_PARAMS["cs"]  # 댐퍼 감쇠 계수 [N s/m]
    kt: float = DEFAULT_PARAMS["kt"]  # 타이어 수직 강성 [N/m]

    def with_(self, **kw) -> "QuarterCar":
        return replace(self, **kw)

    # ---- 행렬 ----
    def matrices(self):
        ms, mu, ks, cs, kt = self.ms, self.mu, self.ks, self.cs, self.kt
        A = np.array([
            [0, 0, 1, 0],
            [0, 0, 0, 1],
            [-ks / ms, ks / ms, -cs / ms, cs / ms],
            [ks / mu, -(ks + kt) / mu, cs / mu, -cs / mu],
        ], dtype=float)
        B = np.array([[0], [0], [0], [kt / mu]], dtype=float)
        # 출력: [차체 가속도, 서스펜션 변위, 타이어 변형, 차체 변위, 바퀴 변위]
        C = np.vstack([
            A[2],
            [1, -1, 0, 0],
            [0, 1, 0, 0],
            [1, 0, 0, 0],
            [0, 1, 0, 0],
        ])
        D = np.array([[0], [0], [-1], [0], [0]], dtype=float)
        return A, B, C, D

    def ss(self) -> signal.StateSpace:
        return signal.StateSpace(*self.matrices())

    # ---- 해석적 양 ----
    @property
    def static_load(self) -> float:
        """타이어 정적 수직 하중 (ms+mu) g [N]."""
        return (self.ms + self.mu) * G

    def undamped_natural_frequencies(self) -> np.ndarray:
        """감쇠 없는 두 고유진동수 [Hz] (오름차순). 닫힌 식:
        ms mu w^4 - (ms (ks+kt) + mu ks) w^2 + ks kt = 0"""
        ms, mu, ks, kt = self.ms, self.mu, self.ks, self.kt
        b = ms * (ks + kt) + mu * ks
        disc = b * b - 4 * ms * mu * ks * kt
        w2 = np.array([(b - np.sqrt(disc)), (b + np.sqrt(disc))]) / (2 * ms * mu)
        return np.sqrt(w2) / (2 * np.pi)

    def poles(self) -> np.ndarray:
        return np.linalg.eigvals(self.matrices()[0])

    def damping_ratios(self) -> np.ndarray:
        """극점에서 읽은 감쇠비(켤레 쌍당 하나, 고유진동수 오름차순)."""
        p = self.poles()
        p = p[p.imag > 1e-9]
        p = p[np.argsort(np.abs(p))]
        return -p.real / np.abs(p)

    # ---- 주파수 응답 ----
    def freq_response(self, f_hz: np.ndarray):
        """노면 변위 zr → [차체 가속도, 서스펜션 변위, 타이어 변형, 차체 변위, 바퀴 변위] 복소 응답. (len(f), 5)"""
        A, B, C, D = self.matrices()
        w = 2 * np.pi * np.asarray(f_hz, dtype=float)
        M = 1j * w[:, None, None] * np.eye(4)[None] - A[None]
        X = np.linalg.solve(M, np.broadcast_to(B, (len(w), 4, 1)).astype(complex))  # (n,4,1)
        return (C[None] @ X)[:, :, 0] + D[:, 0][None, :]

    # ---- 시간 응답 ----
    def simulate(self, t: np.ndarray, zr: np.ndarray, x0=None) -> dict:
        """균일 간격 시간 t 와 노면 높이 zr(t) 로 응답을 계산한다(입력은 구간별 선형으로 본다)."""
        t = np.asarray(t, dtype=float)
        zr = np.asarray(zr, dtype=float)
        _, y, x = signal.lsim(self.ss(), U=zr, T=t, X0=x0 if x0 is not None else np.zeros(4), interp=True)
        return dict(
            t=t, zr=zr, acc=y[:, 0], susp=y[:, 1], tire_defl=y[:, 2], zs=y[:, 3], zu=y[:, 4],
        )
