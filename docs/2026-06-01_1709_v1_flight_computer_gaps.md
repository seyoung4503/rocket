# 비행 컴퓨터(GNC) 미완성 계층 — 갭 분석 — 2026-06-01 17:09 KST

"아직 비행 컴퓨터를 전부 만들었다기엔 부족한 요소" 를 한 곳에 정리한 *완성도
레퍼런스*. 목표 아키텍처(`docs/gnc_control_architecture.md`) 대비 각 계층의
**현재 상태 / 갭 / 구현 스케치 / 우선순위**.

> 메뉴(알고리즘 후보 나열)는 `docs/2026-05-30_0120_v1_unexplored_backlog.md`,
> 순서 합의는 `docs/roadmap.md` 의 "Navigation-first" 섹션. 이 문서는 *왜
> 부족한지 + 진짜 hardware 관점에서 무엇이 문제인지* 를 설명.

---

## 0. 목표 스택 대비 현황 한눈에

```
Sensors        ✅ 있음 (단, full-state 측정 — 비현실)
   ↓
Navigation     ⚠️ EMA 저역통과뿐 — EKF/UKF·자세추정기·관측기 전부 없음   ← 제일 얇음
   ↓
MPC/Guidance   ✅ 충분 (여러 MPC + LandingGuidance)
   ↓
PID Tracking   ✅ (LQR/LQG ❌)
   ↓
RL Residual    ⚠️ env 인프라만, 학습 정책 없음
   ↓
Safety Filter  ❌ 전용 계층 없음 (제약이 MPC/clamp 에 암묵적)
   ↓
Vehicle        ✅
```

**한 줄**: 그동안 *물리·액추에이터*(EDF roll/vane/RCS)를 깊게 팠고, **추정
(Navigation)·안전(Safety Filter) 계층이 가장 미완성**. 진짜 hardware 로 갈 때
이 둘이 곧 병목이 된다.

---

## 1. Navigation / 상태추정 ⚠️ (최우선 갭) — ★ 병목으로 입증됨

> **2026-06-01 19:49 업데이트**: 현실 센서 + v1 EKF 를 구현·재측정한 결과
> worst-case **90% → 0%** 전면 붕괴 (`docs/2026-06-01_1949_v1_realistic_sensors_ekf.md`).
> 18→90% 의 모든 진전이 *완벽한 상태 지식* 가정이었음이 드러남. 아래 갭이
> 비행 컴퓨터 완성의 *실제* 병목임이 정량적으로 확인됨.

### 1.1 Sensors — *full-state 측정* 이라는 비현실 가정

**현재** (`src/rocketsim/navigation/sensors.py`, `LandingEnv._measure`):
position·velocity·attitude·angular-rate 를 **직접** 측정하고 Gaussian 노이즈만
얹음. 코드 주석: *"not a real IMU mechanization yet."*

**갭 / 왜 문제**: 진짜 기체는 그 상태들을 *직접 못 잼*.
- **IMU** (가속도계+자이로): 가속도·각속도만, **bias + drift + 스케일오차**.
  위치/속도는 *적분* 해야 얻고, 적분하면 오차가 누적(dead-reckoning drift).
- **고도계(baro/range)**: z 만, 노이즈/지연.
- **GPS/vision**: 위치, 저주파·지연·간헐적.
- 즉 *부분적·간접적·편향된·드리프트하는* 측정 → **추정기 없이는 상태를 모름.**
  지금은 "센서가 진짜 상태를 거의 알려준다" 라 추정 문제가 인위적으로 쉬움.

**구현 스케치**: `SensorModel` 을 IMU(accel/gyro + bias random-walk) +
baro + 저주파 GPS 로 분리. measured 벡터가 *full-state 가 아니게* 만들면
EKF 의 존재 이유가 생김. ~반나절~1일.

### 1.2 Estimator — EMA → EKF/UKF

**현재**: `LowPassStateEstimator` — noise_scale 로 강도 스케일하는
저역통과/complementary. *"deliberately simpler than an EKF."* 동역학 모델을
안 쓰고, 이종 센서 융합 불가, 지연 보상 없음.

**갭**: 부분 측정(§1.1)을 받으면 EMA 로는 위치/속도를 복원 못 함. 정통은
**dynamics 로 예측(propagate) + 측정으로 보정(update)** 하는 Kalman 계열.
- **EKF** — 비선형(자세 quaternion) 정통. PX4/ArduPilot 표준.
- **UKF** — 강한 비선형에 더 정확.
- 효과: noisy/divert_hard 에서 추정 지연·노이즈 직접 감소.

**구현 스케치**: 14-state(또는 bias 포함 확장) EKF. predict = `state_derivative`
선형화, update = 센서 모델 H. ~1일. 시작은 위치/속도만 EKF, 자세는 §1.3.

### 1.3 Attitude estimator — 별도 부재

**현재**: 자세를 직접 측정 + nlerp 저역통과. 진짜 자세 추정기 없음.

**갭**: 실제 자세는 **자이로 적분 + 가속도/지자기 보정**. 정통:
- **Mahony / Madgwick** — PX4/ArduPilot 의 경량 표준. ~3-4시간.
- **MEKF** (Multiplicative EKF) — quaternion 정통 EKF.

### 1.4 온라인 관측기 — 외란/파라미터 추정 부재

**현재**: 없음. 바람·질량·drag·thrust_misalign 을 추정 안 함(PID 적분항이
*간접* 흡수만).

**갭 / 가치**:
- **Wind observer** (외란 상태 augmentation + Kalman) — hard/divert_hard 직격.
- **Mass / drag / bias 식별** — thrust-가속도 관찰로 역추정.
- 이번 세션 인사이트와 연결: divert_hard 병목이 위치/속도 외란 → 외란을
  *추정* 하면 feed-forward 로 직접 상쇄 가능.

---

## 2. Control — LQR / LQG ❌ (정통 누락, 선택)

**현재**: tracking 계층이 PID(HoverPID) 뿐. LQR/LQG grep 0건.

**갭**: PID 는 강건하지만 다변수 최적성이 없음. **LQR**(상태피드백 최적) +
**LQG**(LQR+Kalman)는 정통 패키지 — guidance(MPC) 아래 tracking 대안으로
비교 가치. 단 *성능 병목은 아님*(현재 PID 가 잘 함) → 정통성/완성도 목적.

**구현 스케치**: 선형화 모델로 Riccati 풀어 K 게인, HoverPID 자리에 LQR
tracker. ~3-4시간. LQG 는 §1.2 EKF 와 결합.

---

## 3. RL Residual ⚠️ (인프라만)

**현재**: `LandingEnv` 에 residual 모드(base PID + bounded policy 보정)는
있으나 **학습된 정책 없음**. 이전 PPO 시도 흔적만.

**갭**: 아키텍처상 마지막 계층("모델오차/외란 작게 보정"). MPC+PID 가
잡지 못하는 *잔차* 를 학습. 인프라가 이미 있어 진입장벽 낮음.

**구현 스케치**: `train.py`/`train_curriculum.py` 로 residual PPO 학습 →
`*_residual` 컨트롤러로 평가. 1-2일.

---

## 4. Safety Filter ❌ (전용 계층 부재)

**현재**: 제약(추력·짐벌·기울기·속도 한계)이 각 MPC/컨트롤러 내부에
*암묵적* clamp 로만 존재. **독립된 최종 안전 계층 없음.**

**갭 / 왜 중요**: 아키텍처의 마지막 방어선 —
`u_final = safety_filter(u_base + u_rl)`. RL 보정이나 MPC 가 위험한 명령을
내도 *물리/안전 한계로 자르는* 단일 지점. 특히 RL(§3) 도입하면 **필수**
(학습 정책의 폭주 방지). hardware 안전성의 핵심.

**구현 스케치**: `controllers/safety_filter.py` — Command 받아 throttle/gimbal/
rcs wrench 를 액추에이터 물리한계 + 자세/속도 envelope 로 clamp,
control-barrier-function 스타일 가능. ~3-4시간(기본), CBF 면 더.

---

## 5. 우선순위 추천 (임팩트 × 정통성 × hardware 필요성)

| 순위 | 항목 | 근거 | 노력 |
|---|---|---|---|
| 1 | **현실적 Sensor + EKF** (§1.1+1.2) | hardware 가면 *반드시* 필요, 지금 추정이 인위적으로 쉬움 | ~1.5일 |
| 2 | **Safety Filter** (§4) | RL 전제조건 + 안전성, 비교적 빠름 | ~3-4h |
| 3 | **자세 추정기 Mahony** (§1.3) | 경량 표준, EKF 보완 | ~3-4h |
| 4 | **Wind observer** (§1.4) | divert_hard 직격 | ~반나절 |
| 5 | LQR/LQG, RL residual | 정통성/frontier, 병목 아님 | 각 0.5-2일 |

> 액추에이터 트랙(RCS 튜닝·자세보조·scp_warm_rcs)과 별개 트랙.
> 90% worst-case 까지 온 지금, **완성도 갭은 추정·안전 계층**이 핵심.

---

## 6. 관련 문서

- 목표 아키텍처: `docs/gnc_control_architecture.md`
- 알고리즘 메뉴(체크리스트): `docs/2026-05-30_0120_v1_unexplored_backlog.md`
- 구현 순서 합의: `docs/roadmap.md` (Navigation-first, 2026-05-28)
- 현 세션 anchor: `docs/2026-06-01_1707_v1_session_handoff.md`
