"""그림 생성: python scripts/make_bicycle_figures.py → figures/07_bicycle_*.png"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from bicycle import BicycleCar, OVERSTEER_PARAMS

OUT = Path(__file__).resolve().parent.parent / "figures"
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"figure.dpi": 130, "axes.grid": True, "grid.alpha": .3, "axes.spines.top": False,
                     "axes.spines.right": False, "font.size": 10})
NAVY, AMBER, GREY = "#13314D", "#E8A317", "#868C95"
US, OS = BicycleCar(), BicycleCar(**OVERSTEER_PARAMS)


def fig_step_and_gain():
    t = np.linspace(0, 4, 2001)
    d = np.deg2rad(2.0) * (t >= 0.2)
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.6))
    for V, c in [(10, GREY), (20, NAVY), (30, AMBER)]:
        r = US.simulate(t, d, V)
        ax[0].plot(t, np.rad2deg(r["r"]), color=c, label=f"{V} m/s")
        ax[1].plot(t, r["ay"], color=c)
    ax[0].set(xlabel="time [s]", ylabel="yaw rate [deg/s]", title="2° step steer: yaw rate"); ax[0].legend()
    ax[1].set(xlabel="time [s]", ylabel="lateral acc. [m/s²]", title="2° step steer: lateral acceleration")
    V = np.linspace(1, 50, 400)
    ax[2].plot(V, US.steady_yaw_rate_gain(V), color=NAVY, label=f"understeer (K={US.understeer_gradient*9.81*57.3:.1f} deg/g)")
    Vo = np.linspace(1, 0.98 * OS.critical_speed, 300)
    ax[2].plot(Vo, OS.steady_yaw_rate_gain(Vo), color=AMBER, label=f"oversteer (V_crit={OS.critical_speed:.0f} m/s)")
    ax[2].plot(V, V / US.L, color=GREY, ls="--", label="neutral V/L")
    ax[2].axvline(US.characteristic_speed, color=NAVY, ls=":")
    ax[2].set(xlabel="speed [m/s]", ylabel="steady yaw-rate gain r/δ [1/s]", title="Steady-state yaw gain", ylim=(0, 6)); ax[2].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(OUT / "07_bicycle_steer_response.png"); plt.close(fig)


def fig_stability():
    V = np.linspace(2, 60, 300)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    for car, c, lab in [(US, NAVY, "understeer"), (OS, AMBER, "oversteer")]:
        P = np.array([car.poles(v) for v in V])
        ax[0].plot(P.real, P.imag, ".", ms=2, color=c, label=lab)
        ax[0].plot(P[0].real, P[0].imag, "o", color=c, mfc="none")
    ax[0].axvline(0, color="k", lw=.8)
    ax[0].set(xlabel="real part [1/s]", ylabel="imag part [rad/s]", title="Poles vs. speed (2→60 m/s, circle = 2 m/s)"); ax[0].legend()
    f = np.geomspace(0.05, 5, 400)
    for V0, c in [(10, GREY), (20, NAVY), (30, AMBER)]:
        H = US.freq_response(f, V0)
        ax[1].semilogx(f, np.abs(H[:, 1]), color=c, label=f"{V0} m/s")
    ax[1].set(xlabel="frequency [Hz]", ylabel="|r/δ| [1/s]", title="Yaw-rate frequency response (understeer)"); ax[1].legend()
    fig.tight_layout(); fig.savefig(OUT / "08_bicycle_stability.png"); plt.close(fig)


if __name__ == "__main__":
    fig_step_and_gain(); fig_stability(); print("saved")
