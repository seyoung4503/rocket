# 세션 핸드오프 — 2026-06-07 00:26 KST

이전 핸드오프(`2026-06-01_1707`) 이후 **Navigation(EKF/MEKF) 전체 작업**을 반영한
최신 anchor. 이 문서 하나로 다음 세션 재개 가능.

---

## 1. 현재 상태 한 줄

> **현실 센서(IMU+GPS+baro+자력계) + 튜닝된 결합 EKF 까지 완성. 현실 기준
> worst-case 60% / 대부분 80-100%.** 브랜치 `roll-pid-autotuning` 에 25커밋
> (미푸시). 시뮬 GNC 가 "완벽 상태 가정" → "실제 알 수 있는 만큼"으로 넘어옴.

---

## 2. 브랜치 / PR

| 브랜치 | 상태 |
|---|---|
| `main` | PR #1 까지 (PR #2 revert 상태) |
| `automated-tuning` (PR #3), `edf-vane-roll-control` (PR #4) | OPEN, review 대기 |
| **`roll-pid-autotuning`** | **이번+지난 세션 작업 25커밋, 로컬만 (미푸시, PR 없음)** |

- `edf-vane-roll-control`(PR #4) 기반 분기. `tune_controller.py` 는 PR #3 에서
  가져옴(중복 — 머지 순서 주의).
- ★ **머지/푸시는 명시 "머지/merge/push" 키워드 시에만.** (`memory/pr-merge-explicit`)
- working tree clean, 미커밋 없음.

---

## 3. 누적 진행 — 두 개의 성능 "세계"

이번 세션의 핵심 깨달음: **이전 성공률은 *완벽한 상태 지식* 가정이었다.**

```
[이상화 세계 — lowpass, 컨트롤러가 참값을 공짜로 앎] = 천장(상한)
  divert_hard worst-case:  18% → ... → 90% (RCS, 질량 반영)

[현실 세계 — 현실 센서 + EKF, 알 수 있는 만큼만 앎] = 실제
  현실 센서 + 조잡한 cascaded EKF:        0-3%   ← 붕괴
  + 결합 MEKF + 자력계:                   43-97% ← 회복
  + divert target-shift 수정:             divert 0→67
  + Q/R Optuna 튜닝:                      worst 60% / 대부분 80-100% ★ 현재
```

### 현재 best (n=50, actuator_rcs, `--edf-roll --edf-rcs`)

| 시나리오 | 이상화(lowpass, 상한) | **현실(mekf 튜닝)** |
|---|---|---|
| calm | 100% | 100% |
| moderate | 100% | 92% |
| hard | 87% | **60%** ← worst |
| divert | 100% | 82% |
| divert_hard | 87% | 72% |
| spin | 100% | 98% |

남은 갭(hard 27pp)= 추정 정밀도의 근본 한계 + 추가 센서 영역.

---

## 4. 이번 세션 작업 (시간순, 모두 커밋됨)

1. **Roll-PID 자동튜닝** (`actuator_roll_tuned`): worst 44→50
2. **캔트 RCS 팬 어레이**: 모델(`make_canted_quad`, 배분행렬)+`RcsWrapper`+env
   `edf_rcs`. worst 44→72(무게0)→**90**(질량+0.4kg 반영). 통제실험 귀인: 질량효과
   +20 / RCS +26.
3. **현실 센서 + cascaded EKF**: full-state→IMU/GPS/baro. 90%→**0% 붕괴 발견** —
   Navigation 이 진짜 병목임 입증. (가속도계 자세기준이 짐벌에 오염)
4. **결합 MEKF + 자력계**(`CoupledEkfStateEstimator`, 15-state ESKF): 자세를
   GPS·자력계 잔차로 보정 → 0→43-97% 회복.
5. **divert = target-shift 수정**: pad 텔레포트→GPS 연속+컨트롤러 setpoint 점프.
   divert 0→67, divert_hard 10→47.
6. **Q/R Optuna 튜닝** (`mekf` 타겟): worst 43→**60**, divert_hard 47→72.

---

## 5. 코드 인프라 (신규/핵심)

```
src/rocketsim/navigation/
  sensors.py    RealisticSensorSuite (IMU+GPS+baro+mag), SensorReading
  ekf.py        EkfStateEstimator (cascaded — 참고용/열등)
  mekf.py       CoupledEkfStateEstimator (15-state ESKF) ★ 현재 추정기
                기본 Q/R = Optuna 튜닝값 baked-in
src/rocketsim/controllers/
  rcs_wrapper.py  RcsWrapper (roll + 측방향 RCS + 자세보조옵션)
  roll_wrapper.py RollPIDWrapper
src/rocketsim/vehicle.py   make_canted_quad, rcs_*, 배분행렬
src/rocketsim/dynamics.py  Command.rcs_*, RCS 배분+clamp
src/rocketsim/envs/landing_env.py
  make_landing_env(edf_rcs, rcs_array_mass, realistic_sensors, ...)
  _pad_shift_accum (divert target-shift)
scripts/evaluate_navigation.py
  --estimator {lowpass,ekf,mekf}, *_rcs/*_roll 컨트롤러
scripts/tune_controller.py
  TARGETS: actuator, scp_warm, actuator_roll, mekf(kind=estimator)
tests/  test_dynamics.py (18), test_ekf.py (7)  — 전부 통과
```

### 핵심 재현 명령

```bash
# 현재 best (현실 센서 + 튜닝 EKF)
.venv/bin/python scripts/evaluate_navigation.py \
  --difficulties calm,moderate,hard,divert,divert_hard,spin \
  --controllers actuator_rcs --modes estimated --episodes 50 --workers 6 \
  --edf-roll --edf-rcs --estimator mekf

# 이상화 상한과 비교하려면 --estimator lowpass
# EKF Q/R 재튜닝
.venv/bin/python scripts/tune_controller.py mekf --trials 40 --episodes 20 \
  --scenarios moderate,hard,divert,divert_hard --workers 6 --edf-roll \
  --storage .tuning/mekf.db

.venv/bin/python tests/test_dynamics.py && .venv/bin/python tests/test_ekf.py
```

---

## 6. 다음 후보 (우선순위)

### A) 현실 성능 더 끌어올리기 (hard 60% → ↑)
1. **속도 센서(optical flow / GPS 도플러)** — vel 추정오차가 hard 갭의 핵심.
   직접 측정하면 큰 회복 기대. sensors.py 에 vel 측정 + EKF update 추가.
2. **RCS 게인을 추정기와 함께 재튜닝** — 현재 RcsWrapper 게인은 *이상화 기준*.
   추정오차 환경에선 안 맞을 수 있음 → `actuator_rcs` 타겟으로 재튜닝.
3. **컨트롤러를 추정오차에 robust 하게** (또는 soft-landing 스펙 현실화 검토).

### B) GNC 완성도 (갭 문서 `2026-06-01_1709`)
4. **Safety Filter** — 전용 안전 한계 계층 (RL 전제조건).
5. cascaded EKF 는 폐기 후보 (mekf 가 우월).

### C) 하드웨어 (메모리: STM32 F4-Discovery 세팅됨)
6. **sim→real bridge** — 실제 IMU 읽기, PID/EKF 를 보드에 포팅. 현실 센서·EKF
   작업이 이걸 위한 준비였음.

### D) 정리
7. **브랜치 push + PR** (25커밋) — 명시 시.

---

## 7. 핵심 맥락 (코드만 봐선 모를 것)

- **두 성능 숫자의 의미**: lowpass(이상화)=천장, mekf(현실)=실제. 갭=정확히 모르는
  비용. 앞으로 **모든 성능은 `--estimator mekf` 로 측정** (lowpass 는 상한 참고용).
- **자동 튜닝이 비직관적 최적 찾음**: EKF 가 "센서를 ~3배 덜 믿어라"(r_scale 2.99),
  RCS 가 "측방향 병진"이 roll 보다 중요. 사람 직관 ≠ 최적.
- **TVC 자세추정의 함정**: 가속도계로 자세 잡으면 짐벌에 오염 → 결합 EKF 가 GPS·
  자력계로 잡아야 함. (cascaded EKF 가 실패한 이유)
- divert 는 **target-shift** 로 모델링해야 model-based 필터와 호환.

---

## 8. 다음 세션 첫 메시지 추천

```
"roll-pid-autotuning 브랜치. docs/2026-06-07_0026_v1_session_handoff.md 읽었어.
[X] 부터 하자."
```
[X]: "optical-flow 속도센서" / "RCS 게인 추정기와 재튜닝" / "Safety Filter" /
     "STM32 하드웨어 bridge" / "브랜치 push+PR"
