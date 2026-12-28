"""그림 생성: python scripts/make_figures.py  → figures/*.png  (고정 난수 씨앗, 같은 결과)"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import NullFormatter, ScalarFormatter

from quartercar import ISO8608_GD0, QuarterCar, iso8608_profile, ride_metrics, rms_from_psd, road_psd_time, sine_road, step_road

OUT = Path(__file__).resolve().parent.parent / "figures"
OUT.mkdir(exist_ok=True)
CAR = QuarterCar()
plt.rcParams.update({"figure.dpi": 130, "axes.grid": True, "grid.alpha": .3, "axes.spines.top": False,
                     "axes.spines.right": False, "font.size": 10})
NAVY, AMBER, GREY = "#13314D", "#E8A317", "#868C95"


def fig_freq():
    f = np.geomspace(0.1, 50, 800)
    H = CAR.freq_response(f)
    f1, f2 = CAR.undamped_natural_frequencies()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    ax[0].loglog(f, np.abs(H[:, 3]) , color=NAVY, label="body  zs/zr")
    ax[0].loglog(f, np.abs(H[:, 4]), color=AMBER, label="wheel  zu/zr")
    ax[0].set(xlabel="frequency [Hz]", ylabel="displacement transmissibility [-]", title="Road to body / wheel displacement")
    ax[0].axvline(f1, color=GREY, ls=":"); ax[0].axvline(f2, color=GREY, ls=":"); ax[0].legend()
    ax[1].loglog(f, np.abs(H[:, 0]) / 9.81, color=NAVY)
    ax[1].set(xlabel="frequency [Hz]", ylabel="body acc. per road amplitude [g / m]", title="Road to body acceleration")
    ax[1].axvline(f1, color=GREY, ls=":"); ax[1].axvline(f2, color=GREY, ls=":")
    ax[1].text(f1, ax[1].get_ylim()[0] * 3, f" {f1:.2f} Hz", color=GREY); ax[1].text(f2, ax[1].get_ylim()[0] * 3, f" {f2:.1f} Hz", color=GREY)
    fig.suptitle("Frequency response of the 2-DOF quarter car (dotted: undamped natural frequencies)", fontsize=10)
    fig.tight_layout(); fig.savefig(OUT / "01_frequency_response.png"); plt.close(fig)


def fig_step():
    t = np.arange(0, 2.0, 0.0005)
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 6.2), sharex=True)
    for cs, c in [(500, GREY), (1000, NAVY), (2500, AMBER)]:
        car = CAR.with_(cs=cs)
        r = car.simulate(t, step_road(t, 0.05, 0.1))
        ax[0].plot(t, r["zs"] * 1000, color=c, label=f"cs = {cs} N·s/m (ζ_body ≈ {car.damping_ratios()[0]:.2f})")
        ax[1].plot(t, r["acc"], color=c)
        ax[2].plot(t, -car.kt * r["tire_defl"] / car.static_load, color=c)
    ax[0].plot(t, step_road(t, 0.05, 0.1) * 1000, "k--", lw=.8, label="road (50 mm step)")
    ax[0].set(ylabel="body displacement [mm]"); ax[0].legend(fontsize=8)
    ax[1].set(ylabel="body acceleration [m/s²]")
    ax[2].set(ylabel="dyn. tire load / static [-]", xlabel="time [s]")
    fig.suptitle("Response to a 50 mm step", fontsize=10); fig.tight_layout(); fig.savefig(OUT / "02_step_response.png"); plt.close(fig)


def fig_sine():
    f1, f2 = CAR.undamped_natural_frequencies()
    t = np.arange(0, 12, 0.001)
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5), sharex=True)
    for f, c, lab in [(f1, NAVY, f"{f1:.2f} Hz (body mode)"), (3 * f1, GREY, f"{3*f1:.1f} Hz (isolation range)")]:
        r = CAR.simulate(t, sine_road(t, 0.01, f))
        ax[0].plot(t, r["zs"] * 1000, color=c, label=lab)
        ax[1].plot(t, r["acc"], color=c)
    ax[0].plot(t, sine_road(t, 0.01, f1) * 1000, "k--", lw=.6, label="road at body-mode frequency (10 mm)")
    ax[0].set(ylabel="body displacement [mm]"); ax[0].legend(fontsize=8)
    ax[1].set(ylabel="body acceleration [m/s²]", xlabel="time [s]")
    fig.suptitle("Sinusoidal road, 10 mm amplitude", fontsize=10); fig.tight_layout(); fig.savefig(OUT / "03_sine_road.png"); plt.close(fig)


def fig_road():
    v = 20.0
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    n = np.geomspace(0.011, 2.83, 200)
    for off, (k, c) in zip((0, 1, 2), zip("ABC", [GREY, NAVY, AMBER])):
        t, z, _ = iso8608_profile(k, v, duration=30.0, dt=0.005, n_components=600, seed=4)
        ax[0].plot(t * v, (z - z.mean()) * 1000 - 70 * off, lw=.8, color=c)
        ax[0].text(2, -70 * off + 22, f"class {k}", color=c, fontsize=9)
    ax[0].set(xlabel="distance [m]", ylabel="road height [mm] (offset per class)", title="Synthesized profiles, 600 m")
    ax[0].set_yticks([])
    for k, c in zip("ABCD", [GREY, NAVY, AMBER, "#B3261E"]):
        ax[1].loglog(n, ISO8608_GD0[k] * (n / 0.1) ** -2, color=c, label=f"class {k}")
    ax[1].set(xlabel="spatial frequency n [cycle/m]", ylabel="Gd(n) [m³]", title="ISO 8608 class-center PSD (waviness w = 2)"); ax[1].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(OUT / "04_iso8608_roads.png"); plt.close(fig)


def fig_tradeoff():
    """감쇠 스윕: 승차감(차체 가속도)과 접지 변동(동적 하중 비)은 서로 당긴다. 주파수 영역 RMS(잡음 없음)."""
    v, gd0 = 20.0, ISO8608_GD0["B"]
    lo, hi = v * 0.011, v * 2.83
    cs_list = np.geomspace(200, 6000, 40)
    acc = np.array([rms_from_psd(CAR.with_(cs=c), v, gd0, lo, hi, 0) for c in cs_list])
    tire = np.array([rms_from_psd(CAR.with_(cs=c), v, gd0, lo, hi, 2) * CAR.kt / CAR.static_load for c in cs_list])
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    ax[0].semilogx(cs_list, acc, color=NAVY, label="body acceleration RMS [m/s²]")
    ax2 = ax[0].twinx(); ax2.plot(cs_list, tire, color=AMBER, label="dynamic tire load / static")
    ax2.grid(False); ax2.spines["right"].set_visible(True)
    ax[0].set(xlabel="damping cs [N·s/m]", ylabel="body acc. RMS [m/s²]", title="Damping sweep (class B, 20 m/s)")
    ax2.set_ylabel("dyn. tire load ratio [-]")
    h1, l1 = ax[0].get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels(); ax[0].legend(h1 + h2, l1 + l2, fontsize=8)
    # 스프링 × 감쇠 지도
    ks_list = np.linspace(8000, 30000, 23); cs2 = np.geomspace(300, 5000, 23)
    Z = np.array([[rms_from_psd(CAR.with_(ks=k, cs=c), v, gd0, lo, hi, 0) for c in cs2] for k in ks_list])
    im = ax[1].pcolormesh(cs2, ks_list / 1000, Z, shading="auto", cmap="Greys")
    ax[1].set_xscale("log"); ax[1].set(xlabel="damping cs [N·s/m]", ylabel="spring ks [kN/m]", title="Body acc. RMS [m/s²]")
    ax[1].plot([CAR.cs], [CAR.ks / 1000], "o", color=AMBER, mec=NAVY, label="default"); ax[1].legend(fontsize=8)
    fig.colorbar(im, ax=ax[1]); ax[1].grid(False)
    for a in (ax[0], ax[1]):
        a.set_xticks([300, 1000, 3000]); a.xaxis.set_major_formatter(ScalarFormatter()); a.xaxis.set_minor_formatter(NullFormatter())
    fig.tight_layout(); fig.savefig(OUT / "05_parameter_sweep.png"); plt.close(fig)


def fig_speed():
    gd = ISO8608_GD0
    speeds = np.array([10, 15, 20, 25, 30, 35]) * 1.0  # m/s
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for k, c in zip("ABC", [GREY, NAVY, AMBER]):
        acc = [rms_from_psd(CAR, v, gd[k], v * 0.011, v * 2.83, 0) for v in speeds]
        tire = [rms_from_psd(CAR, v, gd[k], v * 0.011, v * 2.83, 2) * CAR.kt / CAR.static_load for v in speeds]
        ax[0].plot(speeds * 3.6, acc, "o-", color=c, label=f"class {k}")
        ax[1].plot(speeds * 3.6, tire, "o-", color=c, label=f"class {k}")
    ax[0].set(xlabel="speed [km/h]", ylabel="body acc. RMS [m/s²]", title="Ride vs. speed"); ax[0].legend(fontsize=8)
    ax[1].set(xlabel="speed [km/h]", ylabel="dyn. tire load ratio [-]", title="Road holding vs. speed")
    fig.tight_layout(); fig.savefig(OUT / "06_speed_road_class.png"); plt.close(fig)


if __name__ == "__main__":
    for fn in (fig_freq, fig_step, fig_sine, fig_road, fig_tradeoff, fig_speed):
        fn(); print("ok", fn.__name__)
