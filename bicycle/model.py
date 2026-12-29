"""선형 단일 트랙(자전거) 모델 — 횡속도(또는 차체 미끄럼각 β)와 요 각속도 r 의 2자유도.

운동 방정식(소각·일정 종방향 속도 V, 교과서식):
    m V (dβ/dt + r) = Cf (δ - β - a r / V) + Cr (-β + b r / V)
    Iz dr/dt        = a Cf (δ - β - a r / V) - b Cr (-β + b r / V)

기호: m 질량, Iz 요 관성모멘트, a/b 무게중심~앞/뒤 차축 거리, L=a+b,
Cf/Cr 앞/뒤 차축 코너링 강성 [N/rad](좌우 바퀴 합), δ 앞바퀴 조향각, β 미끄럼각.
참고: Gillespie(1992) 6장, Rajamani *Vehicle Dynamics and Control* 2장, Jazar 10장 등의 선형 모델.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from scipy.signal import lsim, StateSpace

# 일반 승용차 규모의 대표값(특정 차량과 무관)
DEFAULT_PARAMS = dict(m=1500.0, Iz=2500.0, a=1.2, b=1.5, Cf=90_000.0, Cr=110_000.0)
# 뒤 차축 강성을 낮춰 오버스티어가 되게 한 예
OVERSTEER_PARAMS = dict(DEFAULT_PARAMS, Cr=50_000.0)


@dataclass(frozen=True)
class BicycleCar:
    m: float = DEFAULT_PARAMS["m"]
    Iz: float = DEFAULT_PARAMS["Iz"]
    a: float = DEFAULT_PARAMS["a"]
    b: float = DEFAULT_PARAMS["b"]
    Cf: float = DEFAULT_PARAMS["Cf"]
    Cr: float = DEFAULT_PARAMS["Cr"]

    def with_(self, **kw) -> "BicycleCar":
        return replace(self, **kw)

    @property
    def L(self) -> float:
        return self.a + self.b

    # ---- 정상 상태(원선회) ----
    @property
    def understeer_gradient(self) -> float:
        """K = m/L · (b/Cf − a/Cr)  [rad/(m/s²)]. >0 언더스티어, <0 오버스티어, =0 중립."""
        return self.m / self.L * (self.b / self.Cf - self.a / self.Cr)

    def steady_yaw_rate_gain(self, V):
        """정상 상태 r/δ = V / (L + K V²)  [1/s]."""
        V = np.asarray(V, float)
        return V / (self.L + self.understeer_gradient * V**2)

    def steady_sideslip_gain(self, V: float) -> float:
        """정상 상태 β/δ  (dβ/dt = dr/dt = 0 인 상태 방정식의 해)."""
        A, B = self._ss(V)
        return float(-np.linalg.solve(A, B[:, 0])[0])

    @property
    def characteristic_speed(self) -> float:
        """언더스티어에서 yaw 이득이 최대가 되는 속도 V_ch = sqrt(L/K)."""
        K = self.understeer_gradient
        return float(np.sqrt(self.L / K)) if K > 0 else float("inf")

    @property
    def critical_speed(self) -> float:
        """오버스티어(K<0)에서 정상 상태가 발산하는 속도 V_crit = sqrt(−L/K). 아니면 inf."""
        K = self.understeer_gradient
        return float(np.sqrt(-self.L / K)) if K < 0 else float("inf")

    # ---- 상태공간 ----
    def _ss(self, V):
        m, Iz, a, b, Cf, Cr = self.m, self.Iz, self.a, self.b, self.Cf, self.Cr
        A = np.array([
            [-(Cf + Cr) / (m * V), -1.0 - (a * Cf - b * Cr) / (m * V**2)],
            [-(a * Cf - b * Cr) / Iz, -(a**2 * Cf + b**2 * Cr) / (Iz * V)],
        ])
        B = np.array([[Cf / (m * V)], [a * Cf / Iz]])
        return A, B

    def state_space(self, V: float) -> StateSpace:
        """x=[β, r], u=δ. 출력 y=[β, r, ay]  (ay = V (β' + r) = 횡가속도 [m/s²])."""
        A, B = self._ss(V)
        C = np.vstack([np.eye(2), V * (A[0] + np.array([0.0, 1.0]))])
        D = np.vstack([[0.0], [0.0], [V * B[0, 0]]])
        return StateSpace(A, B, C, D)

    def poles(self, V: float) -> np.ndarray:
        return np.linalg.eigvals(self._ss(V)[0])

    def is_stable(self, V: float) -> bool:
        return bool(np.all(self.poles(V).real < 0))

    def characteristic_coeffs(self, V: float):
        """s² + p1 s + p0 = 0 의 (p1, p0) — 닫힌 식(고유값 시험용)."""
        m, Iz, a, b, Cf, Cr, L = self.m, self.Iz, self.a, self.b, self.Cf, self.Cr, self.L
        p1 = (Cf + Cr) / (m * V) + (a**2 * Cf + b**2 * Cr) / (Iz * V)
        p0 = Cf * Cr * L**2 / (m * Iz * V**2) + (b * Cr - a * Cf) / Iz
        return p1, p0

    # ---- 응답 ----
    def simulate(self, t, delta, V: float):
        """조향각 시간열 δ(t) [rad] 에 대한 응답. 반환 dict: beta, r, ay."""
        t = np.asarray(t, float)
        _, y, _ = lsim(self.state_space(V), U=np.asarray(delta, float), T=t)
        return dict(beta=y[:, 0], r=y[:, 1], ay=y[:, 2])

    def freq_response(self, f, V: float):
        """δ → [β, r, ay] 의 복소 주파수 응답. 형태 (len(f), 3)."""
        A, B = self._ss(V)
        ss = self.state_space(V)
        w = 2 * np.pi * np.asarray(f, float)
        H = np.empty((len(w), 3), complex)
        for i, wi in enumerate(w):
            H[i] = (ss.C @ np.linalg.solve(1j * wi * np.eye(2) - ss.A, ss.B) + ss.D)[:, 0]
        return H
