[English](README.en.md) | [한국어](README.md)

# Vehicle dynamics examples

[Repository diagram](docs/구조도.md)

[![test](https://github.com/fieldonelab/vehicle-dynamics-examples/actions/workflows/test.yml/badge.svg)](https://github.com/fieldonelab/vehicle-dynamics-examples/actions/workflows/test.yml)
[![license: MIT](https://img.shields.io/badge/code-MIT-blue.svg)](LICENSE)

This Python example uses NumPy, SciPy and Matplotlib to solve a textbook two-degree-of-freedom quarter-car model. It calculates ride comfort (RMS body acceleration) and tire-load variation for step, sinusoidal and ISO 8608 road inputs. The repository includes parameter sweeps, a notebook, tests against analytical solutions and a two-degree-of-freedom bicycle model for lateral and yaw response.

Field One Lab created these examples with representative parameters. They contain no client data or specifications for a particular vehicle and make no claims about actual vehicle performance.

![Frequency response](figures/01_frequency_response.png)

## Quick start

```sh
pip install -e ".[dev]"
pytest -q --cov=quartercar --cov=bicycle
python scripts/make_figures.py && python scripts/make_bicycle_figures.py   # figures/*.png
```

## Quarter-car model

The sprung mass moves vertically by zs and the unsprung mass by zu. The road height zr is the input.

```
ms zs'' = -ks (zs-zu) - cs (zs'-zu')
mu zu'' =  ks (zs-zu) + cs (zs'-zu') - kt (zu-zr)
```

Displacements are relative to static equilibrium, which accounts for gravity. Both suspension and tire are linear. The calculation continues even when the wheel would lose contact.

| Parameter | Value | Meaning |
|---|---|---|
| ms | 290 kg | Quarter-body sprung mass |
| mu | 59 kg | Unsprung wheel and suspension mass |
| ks | 16,000 N/m | Suspension spring stiffness |
| cs | 1,000 N·s/m | Damping coefficient |
| kt | 190,000 N/m | Vertical tire stiffness |

These passenger-car-scale values reflect textbook orders of magnitude rather than a specific published table. Typical scales are a few hundred kilograms of sprung mass, a suspension frequency near 1 Hz, wheel resonance near 10 Hz and tire stiffness roughly ten times the suspension stiffness. The test `test_default_frequencies_are_passenger_car_range` checks the frequency range.

**References for concepts and scale** include Gillespie, *Fundamentals of Vehicle Dynamics* (SAE, 1992), Rill, *Road Vehicle Dynamics: Fundamentals and Modeling* (CRC Press, 2011), Jazar, *Vehicle Dynamics: Theory and Application* (Springer, 3rd ed., 2017), ISO 8608:2016 (road profile PSD classes A–E), and ISO 2631-1:1997 (whole-body vibration frequency weighting, omitted here). Page and table numbers have not been verified. Check the edition before publication.

## Metrics and default results

| Metric | Definition and interpretation |
|---|---|
| `ride_acc_rms` | Unweighted RMS body acceleration in m/s². Lower values indicate a smoother ride. |
| `dyn_load_ratio` | RMS dynamic tire load divided by static load. Smaller values indicate more consistent contact. |
| `wheel_lift_frac` | Fraction of time the dynamic load overcomes the static load and contact force reaches zero. Ideally zero. |
| `susp_rms` | RMS suspension displacement in metres, a measure of working space. |

- Undamped natural frequencies are **1.13 Hz** for the body and **9.41 Hz** for the wheel. Damping ratios are 0.21 and 0.15, respectively.
- On an ISO 8608 class B road at 20 m/s (72 km/h), RMS body acceleration is **0.647 m/s²** in the time simulation and **0.648 m/s²** in the frequency-domain calculation, a 0.2% difference. The RMS dynamic load ratio is 0.148.
- The damping sweep at that speed and road class minimizes body acceleration near cs = 730 N·s/m and load variation near cs = 2,600 N·s/m. The two objectives favor different settings.

| Step response | Sinusoidal road |
|---|---|
| ![Step response](figures/02_step_response.png) | ![Sine response](figures/03_sine_road.png) |
| ![ISO 8608 roads](figures/04_iso8608_roads.png) | ![Parameter sweep](figures/05_parameter_sweep.png) |

![Speed and road class](figures/06_speed_road_class.png)

## Bicycle model for steering response and stability

![Steering response](figures/07_bicycle_steer_response.png)
![Stability](figures/08_bicycle_stability.png)

The linear single-track model has sideslip and yaw-rate states β and r, front steering angle δ and constant speed V.

```
 m V (β' + r) = Cf (δ − β − a r/V) + Cr (−β + b r/V)
 Iz r'        = a Cf (δ − β − a r/V) − b Cr (−β + b r/V)
```

| Quantity | Formula | Default result |
|---|---|---|
| Understeer gradient | K = m/L · (b/Cf − a/Cr) | K = 1.8 deg/g (understeer) |
| Steady-state yaw gain | r/δ = V / (L + K V²) | Peaks at characteristic speed √(L/K) ≈ 29 m/s |
| Stability | p₀ > 0 in s² + p₁ s + p₀ = 0 | Understeer is stable at all speeds in this model |
| Critical oversteer speed | √(−L/K), K < 0 | Reducing Cr to 50,000 N/rad gives K = −2.3 deg/g and steady-state divergence near 26 m/s |

Parameters are representative of a passenger car (m = 1,500 kg, Iz = 2,500 kg·m², a = 1.2 m, b = 1.5 m, Cf = 90,000 N/rad and Cr = 110,000 N/rad). The equations follow the form in Gillespie (1992), chapter 6, and Rajamani, *Vehicle Dynamics and Control*, chapter 2. Tests in `tests/test_bicycle.py` compare closed-form results with state-space eigenvalues and steady-state solutions. See `bicycle/model.py`. The model assumes linear tires without saturation, small angles, constant speed and no roll.

## Run and validate

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
pytest -q
python scripts/make_figures.py
jupyter notebook notebooks/quarter_car.ipynb
```

`quartercar/model.py` implements the model, natural frequencies and frequency/time responses. `roads.py` constructs step, sinusoidal and ISO 8608 inputs, `metrics.py` calculates metrics and `freq.py` calculates RMS from the PSD.

Tests compare undamped state-matrix eigenvalues with the roots of ms·mu·ω⁴ − (ms(ks+kt)+mu·ks)·ω² + ks·kt = 0 and check the limiting cases kt→∞ (√(ks/ms)) and ks→0 (√(kt/mu)). Other checks cover the final step response and initial tire deformation, sinusoidal steady-state amplitude against frequency response times input amplitude, road variance against the PSD integral, and time-domain against frequency-domain RMS. Trend tests cover acceleration increasing with roughness and speed, and ride comfort deteriorating with excessive damping.

## Limitations

The quarter-car model omits pitch, roll, left/right wheel correlation, nonlinear dampers, bump stops and a tire contact-loss model. The unweighted acceleration metric cannot be compared directly with ISO 2631-1 comfort criteria. Synthetic roads use random phases and a class-center PSD over 0.011–2.83 cycles/m. They are not measured road profiles.

## Open-source comparisons

Licenses were checked through the GitHub API on December 28, 2026. SciPy (BSD-3-Clause) supplies `scipy.signal.lsim`. The project compared linear-system analysis approaches with python-control (BSD-3-Clause) and lists Project Chrono (BSD-3-Clause) for multibody dynamics beyond this example. Small public quarter-car repositories were surveyed to compare equations with textbook models. The implementation was written independently without consulting their code.

## License and contact

Code uses the [MIT License](LICENSE), with scope described in [NOTICE](NOTICE). Figures and documentation use [CC BY 4.0](LICENSE-CC-BY-4.0.md). Attribute them to Field One Lab.

Field One Lab and its partners offer reasonably priced remote software development, technical services for government-funded projects, engineering analysis and simulation (including dynamics), and AI solutions. Contact contact@fieldonelab.com · https://fieldonelab.com

When updating the Korean README, update README.en.md in the same change.
