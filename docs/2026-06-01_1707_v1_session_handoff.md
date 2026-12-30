> ⚠️ **SUPERSEDED** by `docs/2026-06-07_0026_v1_session_handoff.md`
> (현실 센서 + EKF/MEKF + Q/R 튜닝 작업 반영). 최신 anchor 는 그쪽.

# 세션 핸드오프 — 2026-06-01 17:07 KST

오전 핸드오프(`2026-06-01_1145_v1_session_handoff.md`) 이후 진행된 작업을
반영한 *갱신본*. 이 문서가 최신 anchor 입니다.

---

## 1. 현재 상태 한 줄

> **roll-PID 자동튜닝(44→50%) + 캔트 RCS 팬 어레이(44→90%, 질량 반영·귀인 완료)
> 로 worst-case 대폭 상승. 새 브랜치 `roll-pid-autotuning` (미푸시). PR #3/#4
> 여전히 review 대기.**

---

## 2. 브랜치 / PR 상태

| 브랜치 | 상태 | PR |
|---|---|---|
| `main` | PR #1 까지. PR #2 revert 상태 | — |
| `automated-tuning` | OPEN, review 대기 | **#3** ⏸️ |
| `edf-vane-roll-control` | OPEN, review 대기 | **#4** ⏸️ |
| **`roll-pid-autotuning`** | **이번 세션 작업, 로컬만 (미푸시)** | 없음 |

- `roll-pid-autotuning` 은 **`edf-vane-roll-control`(PR #4) 기반**으로 분기.
  PR #4 의 roll wrapper/vane/spin + PR #3 의 `tune_controller.py` 둘 다 필요해서
  후자를 가져옴 (PR #3 미머지라 *중복* — 머지 순서 주의, §7).
- ★ **머지는 사용자 명시 "머지/merge" 키워드 있을 때만.** (`memory/pr-merge-explicit.md`)

---

## 3. 누적 진행 — worst-case (진짜 EDF, divert_hard 기준)

```
PID baseline (roll 물리 없음, 비현실):                18%
  ↓ ... (PR #1) actuator/SCP/warm:                   60%
  ↓ (PR #3) Optuna 15-param:                          64%   ← 이상화 시뮬
  ↓ [현실 EDF roll 물리 ON]:                            0%   ← cliff
  ↓ (PR #4) vane + roll PID:                           44%   ← 진짜 EDF 회복
  ↓ ──────────── 이번 세션 ────────────
  ↓ roll-PID 자동튜닝 (actuator_roll_tuned):           50%
  ↓ 캔트 RCS 어레이 (actuator_rcs, 질량 반영):          90%  ★ 현재 best
```

**핵심**: 90% 는 진짜 EDF roll 외란 + RCS 질량 페널티(+0.4kg) 다 반영한 값.

---

## 4. 이번 세션에 한 것

### 4.1 Roll-PID 자동튜닝 (커밋 1f476f7, 4315853)

- `tune_controller.py` 가져옴 + **`actuator_roll` 타겟**(MPC 6 + roll PID 3 합동)
- 튜닝 러너에 **EDF 물리 토글**(`--edf-roll/--edf-vane`) — 핵심: 안 켜면
  cliff 없는 이상화 시뮬을 튜닝하게 됨
- n=50: worst-case **44 → 50%**, divert 86→100%
- 자료: `docs/2026-06-01_1438_v1_roll_pid_autotuning.md`

### 4.2 캔트 RCS 팬 어레이 (커밋 e53b6db, 380d115, b1b8e2a, 0cde1ce)

하드웨어 설계 논의("옆면 미니팬이 roll·RCS·자세제어 겸함")에서 출발.

- **모델**: `make_canted_quad` + 배분행렬 B(6×4), `state_derivative` 가 desired
  wrench 를 pinv 분배 + 팬당 clamp → "팬 4개=4DOF" 커플링/권한한계가 물리적으로
  emerge. 스로틀 독립. 기본 권한 측방향 5.6N(0.23g), roll 1.35N·m.
- **컨트롤러** `RcsWrapper`: roll PID→mz + 수평 PD→fx/fy(직접 측방향) +
  자세보조(옵션, 기본 OFF)
- **env**: `make_landing_env(edf_rcs=True)` → 9-dim action
- **질량 페널티**: 붐+팬 = 점질량 4개(+0.4kg) → mass 2.9, I_zz 2.4배, T/W 1.41
- **n=50 + 통제 실험 귀인** (worst-case): vane 가벼움 44 → vane 무거움 64
  (+20, 질량/관성이 고정크기 roll 외란 거부) → RCS 무거움 **90** (+26, 순수
  측방향 병진). 페널티가 *오히려* 성능 올림(직관 반대, 물리적으로 옳음).
- 단위테스트 7개 추가 (총 18 통과)
- 자료: `docs/2026-06-01_1635_v1_rcs_fan_array.md`

---

## 5. 코드 인프라 — 신규/변경

```
src/rocketsim/vehicle.py
  + rcs_fan_positions/dirs/fan_max/reversible, rcs_B 사전계산
  + make_canted_quad(radius, cant_deg)
src/rocketsim/dynamics.py
  + Command.rcs_fx/fy/mz/mx/my, state_derivative 배분+clamp
src/rocketsim/envs/landing_env.py
  + make_landing_env(edf_rcs, rcs_radius/cant_deg/fan_max/reversible/array_mass)
  + 9-dim action, _enable_rcs_action, 질량/관성 페널티
src/rocketsim/controllers/rcs_wrapper.py   ★ 새 — RcsWrapper
scripts/tune_controller.py     ★ (PR#3서 가져옴) + actuator_roll 타겟 + --edf-roll/vane
scripts/evaluate_navigation.py
  + actuator_roll_tuned, pid_rcs/actuator_rcs/scp_warm_rcs, --edf-rcs
tests/test_dynamics.py         + RCS 단위테스트 7개
```

### 재현 명령

```bash
# RCS best (질량 페널티 포함)
.venv/bin/python scripts/evaluate_navigation.py \
  --difficulties hard,noisy,divert,divert_hard,spin \
  --controllers actuator_rcs --modes estimated \
  --episodes 50 --workers 6 --edf-roll --edf-rcs

# roll-PID 튜닝 재개
.venv/bin/python scripts/tune_controller.py actuator_roll \
  --trials 40 --episodes 20 --edf-roll --edf-vane \
  --storage .tuning/actuator_roll.db

.venv/bin/python tests/test_dynamics.py   # 18 pass
```

---

## 6. 비행 컴퓨터(GNC) 완성도 — 빠진 계층

목표: `Sensors → Navigation → MPC → PID/LQR → RL → Safety Filter → Vehicle`
(`docs/gnc_control_architecture.md`)

| 계층 | 상태 |
|---|---|
| Sensors | ✅ 기본 노이즈 모델 |
| **Navigation/상태추정** | ⚠️ EMA 저역통과뿐. **EKF/UKF·자세추정기 없음** |
| MPC/Guidance | ✅ |
| PID Tracking | ✅ (LQR/LQG ❌) |
| RL Residual | ⚠️ 인프라만, 학습 정책 없음 |
| **Safety Filter** | ❌ 전용 계층 없음 (암묵적 clamp) |
| 온라인 관측기 | ❌ wind/mass/drag/bias 추정 없음 |

→ **그동안 물리·액추에이터(EDF roll/vane/RCS)에 집중. Navigation·Safety Filter 가
가장 얇음.** 원래 "Navigation-first" 우선순위였음.

**상세 갭 분석**: `docs/2026-06-01_1709_v1_flight_computer_gaps.md` — 각 계층의
현재 상태/갭/구현 스케치/우선순위 (Sensor+EKF 1순위, Safety Filter 2순위).

---

## 7. 다음 후보

### A) 액추에이터 계속
1. **RCS 게인 자동튜닝** — `tune_controller.py` 에 `actuator_rcs` 타겟 추가 (90→더)
2. **자세보조 ON 실험** — `RcsWrapper(kp_att, kd_att)` 켜고 저스로틀 효과 격리 측정
3. **scp_warm_rcs** — SCP inner + RCS

### B) 빠진 GNC 계층 (완성도)
4. **EKF/UKF Navigation** — 진짜 hardware 가면 EMA 로 부족. 임팩트·정통성 큼
5. **Safety Filter** — 독립 안전 한계 계층

### 부수 인사이트
- edf_roll cliff 는 **roll 관성↑만으로도 완화** (vane 44→64) → 플라이휠 설계 유효

---

## 8. 환경 주의

- `roll-pid-autotuning` 미푸시 — 푸시/PR 은 사용자 명시 시.
- `.tuning/` gitignore 추가됨 (이 브랜치).
- PR #3 먼저 머지되면 `tune_controller.py` 충돌 → PR#3 버전 + actuator_roll
  타겟/EDF 토글만 재적용.
- Python 3.14, .venv (numpy/cvxpy+CLARABEL/optuna 4.8/torch).

---

## 9. 다음 세션 첫 메시지 추천

```
"main 아니고 roll-pid-autotuning 브랜치야.
docs/2026-06-01_1707_v1_session_handoff.md 읽었어. [X] 부터 하자."
```
[X]: "RCS 게인 튜닝" / "자세보조 ON 실험" / "EKF Navigation" / "Safety Filter"
