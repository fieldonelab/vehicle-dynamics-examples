[English](README.en.md) | [한국어](README.md)

# 차량 동역학 예제 (vehicle-dynamics-examples)

[저장소 구조도](docs/구조도.md)

[![test](https://github.com/fieldonelab/vehicle-dynamics-examples/actions/workflows/test.yml/badge.svg)](https://github.com/fieldonelab/vehicle-dynamics-examples/actions/workflows/test.yml)
[![license: MIT](https://img.shields.io/badge/code-MIT-blue.svg)](LICENSE)

교과서에 나오는 **2자유도 1/4 차량(quarter-car)** 모델을 Python(numpy·scipy·matplotlib)으로 푼 예제입니다. 계단·정현·ISO 8608 노면 입력에 대한 **승차감(차체 가속도 RMS)** 과 **타이어 접지 변동**을 계산하고, 매개변수를 훑는 그림과 노트북, 해석해로 검증하는 시험을 담았습니다.

> 필드원랩이 직접 만든 **견본**입니다. 고객 자료·특정 차량의 제원이 아니며, 실제 차량의 성능을 말하지 않습니다.

![주파수 응답](figures/01_frequency_response.png)

**3줄로 재현**

```sh
pip install -e ".[dev]"
pytest -q --cov=quartercar --cov=bicycle      # 해석해 시험 + 커버리지
python scripts/make_figures.py && python scripts/make_bicycle_figures.py   # figures/*.png
```

포함: ① 1/4 차량(2자유도 수직 진동) ② **자전거(2자유도 횡·요) 모델의 조향 응답·안정성**(아래 「자전거 모델」).

## 모델

```
 차체 ms ─┬─ ks ─┬─ cs     zs  (차체 변위)
          │      │
 바퀴 mu ─┴──────┘         zu  (바퀴 변위)
          │ kt
 노면 ───────────          zr  (노면 높이, 입력)

 ms zs'' = -ks (zs-zu) - cs (zs'-zu')
 mu zu'' =  ks (zs-zu) + cs (zs'-zu') - kt (zu-zr)
```

변위는 정적 평형에서 잰다(중력은 정적 처짐에 들어가 식에 나오지 않음). 선형·수직 한 방향·타이어는 선형 스프링(바퀴가 노면에서 떠도 계산을 그대로 이어 감)입니다.

## 매개변수와 출처

| 기호 | 값 | 뜻 |
|---|---|---|
| ms | 290 kg | 1/4 차체 질량 |
| mu | 59 kg | 바퀴·서스펜션 질량 |
| ks | 16 000 N/m | 스프링 상수 |
| cs | 1 000 N·s/m | 감쇠 계수 |
| kt | 190 000 N/m | 타이어 수직 강성 |

위 값은 **일반 승용차 규모의 대표값**으로, 차량 동역학 교재에서 흔히 쓰는 크기(차체 질량 수백 kg, 서스펜션 고유진동수 1 Hz 안팎, 바퀴 공진 10 Hz 안팎, 타이어 강성 약 10배의 스프링 상수)에 맞춘 것입니다. **특정 표의 값을 그대로 옮긴 것이 아니며**, 공개 문헌의 크기와 같은 수준임을 시험(`test_default_frequencies_are_passenger_car_range`)으로 확인합니다.

참고 문헌(개념·크기 확인용):
1. T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992 — 승차감·1/4 차량 모델.
2. G. Rill, *Road Vehicle Dynamics: Fundamentals and Modeling*, CRC Press, 2011.
3. R. N. Jazar, *Vehicle Dynamics: Theory and Application*, Springer, 3rd ed., 2017.
4. ISO 8608:2016, *Mechanical vibration — Road surface profiles — Reporting of measured data*(노면 PSD 등급 A–E).
5. ISO 2631-1:1997, *Mechanical vibration and shock — Evaluation of human exposure to whole-body vibration*(주파수 가중 — 이 예제는 적용하지 않음).

> 이 목록의 쪽·표 번호는 확인하지 않았습니다. 공개 전에 사용 판본을 확인해 주세요.

## 지표

| 지표 | 정의 | 읽는 법 |
|---|---|---|
| `ride_acc_rms` | 차체 가속도 RMS [m/s²] | 작을수록 승차감이 좋음(**가중치 없음**) |
| `dyn_load_ratio` | 동적 타이어 하중 RMS / 정적 하중 | 작을수록 접지가 안정 |
| `wheel_lift_frac` | 동적 하중이 정적 하중을 넘어 접지력이 0 이 된 시간 비율 | 0 이어야 함 |
| `susp_rms` | 서스펜션 변위 RMS [m] | 작동 공간 |

## 결과(기본 매개변수)

- 감쇠 없는 고유진동수: 차체 **1.13 Hz**, 바퀴 **9.41 Hz**. 감쇠비: 차체 0.21, 바퀴 0.15.
- ISO 8608 B 등급, 20 m/s(72 km/h): 차체 가속도 RMS 시간 시뮬레이션 **0.647 m/s²**, 주파수 영역 계산 **0.648 m/s²**(0.2 % 차이). 동적 하중비 RMS 0.148.
- 감쇠 스윕(B 등급, 20 m/s): 승차감은 cs ≈ 730 N·s/m, 접지 변동은 cs ≈ 2 600 N·s/m 에서 최소 — **둘을 동시에 최소로 만들 수 없는 절충**이 보입니다.

| | |
|---|---|
| ![계단](figures/02_step_response.png) | ![정현](figures/03_sine_road.png) |
| ![노면](figures/04_iso8608_roads.png) | ![스윕](figures/05_parameter_sweep.png) |

![속도·노면 등급](figures/06_speed_road_class.png)

## 자전거 모델(조향 응답·안정성)

![조향 응답](figures/07_bicycle_steer_response.png)
![안정성](figures/08_bicycle_stability.png)

선형 단일 트랙 모델(상태 β·r, 입력 앞바퀴 조향각 δ, 일정 속도 V):

```
 m V (β' + r) = Cf (δ − β − a r/V) + Cr (−β + b r/V)
 Iz r'        = a Cf (δ − β − a r/V) − b Cr (−β + b r/V)
```

| 항목 | 식 | 기본값 결과 |
|---|---|---|
| 언더스티어 구배 | K = m/L · (b/Cf − a/Cr) | K = 1.8 deg/g (언더스티어) |
| 정상 상태 요 이득 | r/δ = V / (L + K V²) | 특성 속도 V_ch = √(L/K) ≈ 29 m/s 에서 최대 |
| 안정 조건 | 특성식 s² + p₁ s + p₀ = 0 의 p₀ > 0 | 언더스티어는 전 속도 안정 |
| 오버스티어 임계속도 | V_crit = √(−L/K) (K < 0) | Cr 를 50 000 N/rad 로 낮춘 예: K = −2.3 deg/g, V_crit ≈ 26 m/s 에서 정상 상태 발산 |

매개변수(m 1 500 kg, Iz 2 500 kg·m², a 1.2 m, b 1.5 m, Cf 90 000 N/rad, Cr 110 000 N/rad)는 **일반 승용차 규모의 대표값**이며 특정 차량과 무관합니다. 식은 Gillespie(1992) 6장, Rajamani *Vehicle Dynamics and Control* 2장 등 교과서의 선형 자전거 모델과 같은 형태이고, 이 저장소의 시험(`tests/test_bicycle.py`)이 닫힌 식과 상태공간 고유값·정상 상태 해가 일치하는지 확인합니다. 코드: `bicycle/model.py`. 한계: 선형 타이어(포화 없음)·소각·일정 속도·롤 없음.

## 실행

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
pytest -q                        # 해석해로 검증 28개 (1/4 차량 12개 + 자전거 모델 16개)
python scripts/make_figures.py   # figures/*.png 다시 만들기(난수 씨앗 고정)
jupyter notebook notebooks/quarter_car.ipynb
```

코드: `quartercar/model.py`(모델·고유진동수·주파수 응답·시간 응답), `roads.py`(계단·정현·ISO 8608 합성), `metrics.py`(지표), `freq.py`(PSD 로 RMS).

## 검증(tests/)

- 감쇠 없는 고유진동수의 닫힌 식 `ms·mu·ω⁴ − (ms(ks+kt)+mu·ks)·ω² + ks·kt = 0` 과 상태행렬 고유값 일치, 극한(kt→∞: √(ks/ms), ks→0: √(kt/mu)).
- 계단 입력의 최종값·초기 타이어 변형, 정현 입력의 정상 상태 진폭 = 주파수 응답 × 입력 진폭.
- 합성 노면의 분산 = PSD 적분, 시간 시뮬레이션 RMS = 주파수 영역 RMS.
- 경향: 거친 노면·높은 속도에서 가속도 증가, 감쇠를 과하게 키우면 승차감 악화.

## 한계

- 1/4 차량이라 **피치·롤·좌우 바퀴 상관이 없다**. 선형 스프링·댐퍼만(비선형 댐퍼, 범프 스톱, 타이어 접지 상실 모델 없음).
- 승차감 지표에 **ISO 2631-1 주파수 가중을 적용하지 않았다**. 쾌적성 기준 값과 직접 비교하지 말 것.
- ISO 8608 합성 노면은 등급 중심값의 PSD 를 따르는 무작위 위상 합성이며 실제 노면 측정이 아니다. 공간 주파수 범위는 0.011–2.83 cycle/m.
- 매개변수는 대표값이며 특정 차량과 무관하다.

## 비교·참고한 오픈소스(코드를 가져오지 않음)

| 이름 | 라이선스(2026-12-28 GitHub API 확인) | 쓰임 |
|---|---|---|
| SciPy | BSD-3-Clause | 이 저장소가 **의존**(`scipy.signal.lsim`) |
| python-control | BSD-3-Clause | 선형 시스템 해석의 접근 비교 |
| Project Chrono | BSD-3-Clause | 다물체 차량 동역학 — 이 예제 범위를 넘을 때 참고 |

공개된 소규모 quarter-car 예제 저장소 몇 개를 훑어 모델식이 교과서와 같은지만 확인했고 코드는 보지 않고 새로 작성했습니다.

## 라이선스

- 코드: [MIT](LICENSE)(적용 범위 안내: [NOTICE](NOTICE))
- 그림·문서: [CC BY 4.0](LICENSE-CC-BY-4.0.md) — 출처 「필드원랩 (Field One Lab)」

## 문의

필드원랩은 용역 전문 회사이며 협력 네트워크와 함께 일합니다. SW 개발 · 국책 과제 기술 용역 · 공학 해석·시뮬레이션(동역학 해석 포함) · AI 솔루션을 합리적인 가격에 비대면으로 진행합니다.
contact@fieldonelab.com · https://fieldonelab.com

한국어 README를 고치면 README.en.md도 함께 고칩니다.
