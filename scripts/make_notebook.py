"""notebooks/quarter_car.ipynb 를 만든다(실행은 jupyter nbconvert --execute)."""
import nbformat as nbf
from pathlib import Path

nb = nbf.v4.new_notebook()
M = nbf.v4.new_markdown_cell
C = nbf.v4.new_code_cell
nb.cells = [
M("""# 1/4 차량 동역학 예제

2자유도 quarter-car 모델로 계단·정현·ISO 8608 노면에 대한 승차감과 접지 지표를 본다. 모델·매개변수 출처·한계는 저장소 README 를 본다.

$$m_s \\ddot z_s = -k_s (z_s-z_u) - c_s(\\dot z_s-\\dot z_u),\\qquad m_u \\ddot z_u = k_s (z_s-z_u) + c_s(\\dot z_s-\\dot z_u) - k_t (z_u - z_r)$$"""),
C("""import numpy as np, matplotlib.pyplot as plt
from quartercar import QuarterCar, step_road, sine_road, iso8608_profile, ISO8608_GD0, ride_metrics, rms_from_psd
plt.rcParams.update({"figure.dpi": 100, "axes.grid": True, "grid.alpha": .3})
car = QuarterCar()
print(car)
f1, f2 = car.undamped_natural_frequencies()
print(f"감쇠 없는 고유진동수: 차체 {f1:.2f} Hz, 바퀴 {f2:.2f} Hz")
print("감쇠비(차체, 바퀴):", np.round(car.damping_ratios(), 3))"""),
M("## 1. 계단 노면 (50 mm)"),
C("""t = np.arange(0, 2, 0.0005)
r = car.simulate(t, step_road(t, 0.05, 0.1))
fig, ax = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
ax[0].plot(t, r["zs"]*1000, label="body"); ax[0].plot(t, r["zu"]*1000, label="wheel"); ax[0].plot(t, r["zr"]*1000, "k--", lw=.8, label="road")
ax[0].set_ylabel("height [mm]"); ax[0].legend()
ax[1].plot(t, r["acc"]); ax[1].set_ylabel("body acc. [m/s²]"); ax[1].set_xlabel("time [s]")
plt.show()
m = ride_metrics(car, r)
{k: round(v, 4) for k, v in m.items()}"""),
M("## 2. 정현 노면: 공진과 차단 영역"),
C("""t = np.arange(0, 12, 0.001)
fig, ax = plt.subplots(figsize=(7, 3.5))
for f in (f1, 3*f1):
    r = car.simulate(t, sine_road(t, 0.01, f)); ax.plot(t, r["zs"]*1000, label=f"{f:.2f} Hz")
ax.set_xlabel("time [s]"); ax.set_ylabel("body displacement [mm]"); ax.legend(); plt.show()"""),
M("## 3. ISO 8608 노면 — 시간 시뮬레이션과 주파수 영역 계산이 맞는지"),
C("""v, dt, cls = 20.0, 0.002, "B"
t, zr, _ = iso8608_profile(cls, v, duration=400, dt=dt, seed=1)
res = car.simulate(t, zr)
m = ride_metrics(car, res, skip=int(20/dt))
acc_f = rms_from_psd(car, v, ISO8608_GD0[cls], v*0.011, v*2.83, channel=0)
print(f"차체 가속도 RMS  시간 시뮬레이션 {m['ride_acc_rms']:.3f}  |  주파수 영역 {acc_f:.3f}  m/s²")
print(f"동적 하중비 RMS {m['dyn_load_ratio']:.3f},  바퀴 떠오름 시간 비율 {m['wheel_lift_frac']:.4f}")"""),
M("## 4. 감쇠 스윕: 승차감과 접지의 절충"),
C("""cs_list = np.geomspace(200, 6000, 30)
lo, hi = v*0.011, v*2.83
acc  = [rms_from_psd(car.with_(cs=c), v, ISO8608_GD0["B"], lo, hi, 0) for c in cs_list]
tire = [rms_from_psd(car.with_(cs=c), v, ISO8608_GD0["B"], lo, hi, 2)*car.kt/car.static_load for c in cs_list]
fig, ax = plt.subplots(figsize=(6.5, 3.5)); ax.semilogx(cs_list, acc, label="body acc. RMS [m/s²]"); ax.set_xlabel("cs [N·s/m]")
ax2 = ax.twinx(); ax2.plot(cs_list, tire, color="C1"); ax2.set_ylabel("dyn. tire load ratio"); ax2.grid(False)
ax.legend(loc="upper center"); plt.show()
print("승차감 최소 cs ≈", round(cs_list[int(np.argmin(acc))]), " / 접지 변동 최소 cs ≈", round(cs_list[int(np.argmin(tire))]))"""),
]
nb.metadata["kernelspec"] = {"display_name": "Python 3", "language": "python", "name": "python3"}
nbf.write(nb, Path(__file__).resolve().parent.parent / "notebooks" / "quarter_car.ipynb")
