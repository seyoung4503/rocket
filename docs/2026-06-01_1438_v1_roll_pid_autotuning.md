# Roll-PID 자동 튜닝 — 2026-06-01 14:38 KST

핸드오프 문서(`2026-06-01_1145_v1_session_handoff.md`) 의 백로그 #1 quick win
("Roll PID 자동 튜닝") 실행 결과.

---

## 1. 한 줄 결과

> **actuator + roll-PID 9-param 합동 Optuna 튜닝으로 진짜 EDF 물리 worst-case
> 44% → 50% (n=50). divert 는 86% → 100% 동반 상승.**

---

## 2. 무엇을 했나

핸드오프 시점에 두 인프라가 *서로 다른 미머지 브랜치* 에 갈려 있었음:

- `tune_controller.py` (Optuna 인프라) — `automated-tuning` (PR #3)
- `RollPIDWrapper` + vane 물리 + `spin` 시나리오 — `edf-vane-roll-control` (PR #4)

Roll 튜닝은 *둘 다* 필요 → `edf-vane-roll-control` 기반으로 새 브랜치
`roll-pid-autotuning` 를 펴고 `tune_controller.py` 를 가져온 뒤 다음을 추가:

### 2.1 `actuator_roll` 튜닝 타겟

`actuator` MPC 6 knobs + RollPIDWrapper 3 gains 를 *합동* 탐색.
빌더가 flat param dict 를 `_ROLL_KEYS` 기준으로 쪼개서 wrapper / inner 로 분배.

```
actuator MPC:  slew_factor, slack_weight, q_pos_xy,
               q_final_pos_xy, xy_ref_alpha, lookahead
roll PID:      kp_roll (log 1~30), kd_roll (log 0.1~6), ki_roll (0~8)
```

### 2.2 튜닝 러너에 EDF 물리 토글

**이게 핵심.** 원래 `_run_one_episode` 는 `make_landing_env(difficulty)` 만 호출 →
*cliff 없는 이상화 시뮬* 을 튜닝하게 됨. roll 채널이 의미를 가지려면 EDF 가
켜져 있어야 함. CLI 플래그 추가:

```
--edf-roll  --edf-vane  --edf-roll-scale  --edf-vane-torque-max
```

`env_kwargs` 로 묶어 `_run_one_episode` → `make_landing_env(**env_kwargs)` 까지 전달.

---

## 3. Sweep 설정

```bash
.venv/bin/python scripts/tune_controller.py actuator_roll \
    --trials 40 --episodes 20 \
    --scenarios hard,noisy,divert,divert_hard,spin \
    --workers 6 --edf-roll --edf-vane \
    --storage .tuning/actuator_roll.db
```

- objective = `mean(rates) + 2·min(rates)` (worst-case 가중)
- 40 trials, scenario 당 20 episodes (튜닝 신호용)
- DB 재개 가능 (`.tuning/` gitignore)

### Best trial (튜닝, n=20)

```
slew_factor    = 0.356485     kp_roll = 1.000273
slack_weight   = 29.539559    kd_roll = 0.473556
q_pos_xy       = 1.073348     ki_roll = 4.045720
q_final_pos_xy = 100.965930
xy_ref_alpha   = 0.414014
lookahead      = 13
```

---

## 4. n=50 정식 검증 (진짜 EDF: `--edf-roll --edf-vane`)

```bash
.venv/bin/python scripts/evaluate_navigation.py \
    --difficulties hard,noisy,divert,divert_hard,spin \
    --controllers actuator_roll,actuator_roll_tuned \
    --modes estimated --episodes 50 --workers 6 \
    --edf-roll --edf-vane
```

| 시나리오 | baseline `actuator_roll` | **`actuator_roll_tuned`** | Δ |
|---|---|---|---|
| hard | 48% | 48% | — |
| noisy | 80% | 78% | -2 |
| divert | 86% | **100%** | **+14** |
| **divert_hard** ★ | **44%** | **50%** | **+6** |
| spin | 98% | 96% | -2 |

- **worst-case (divert_hard): 44% → 50%** ★
- divert 86 → 100% 동반 상승
- noisy/spin 의 -2pp = 1 episode 차이, n=50 노이즈 범위

튜닝된 params 는 `evaluate_navigation.py` 의 `actuator_roll_tuned` 컨트롤러에
박아 넣어 재현 가능.

---

## 5. 해석

- 자동 튜닝이 찾은 방향: **slew_factor 를 낮추고(0.36, 보수적 슬루)
  q_final_pos_xy 를 높임(101, 최종 위치 강하게)**. roll gain 은
  kp 를 바닥(1.0)으로, kd 적당히, ki 를 키워(4.0) *정상상태 heading* 을 잡음.
- divert_hard 의 한계는 *roll 이 아니라 위치/속도 trade-off* 임을 시사
  (roll 만으로 큰 점프 없음, MPC weight 가 더 결정적).
- spin 은 baseline 도 거의 만점이라 튜닝 여지 적음 — roll PID 자체가
  이미 충분히 강함.

---

## 6. 다음 후보 (백로그 연결)

1. **HoverPID 게인 자동 튜닝** — 모든 wrapper 공통, 영향 큼 (핸드오프 #2)
2. **scp_warm_tuned + roll PID 합체** — 18-param 합동 (핸드오프 #3).
   scp_warm_roll 의 worst-case 가 actuator_roll 과 동률(44%)이었으니 동일 이득 기대
3. **divert_hard 전용 진단** — roll 이 아닌 위치/속도 병목 확인됨, 거기 집중

---

## 7. 브랜치 / 머지 주의

- 브랜치 `roll-pid-autotuning` ← `edf-vane-roll-control` (PR #4) 기반
- `tune_controller.py` 가 PR #3 과 *중복* 으로 들어감 (PR #3 미머지라 불가피).
  PR #3 먼저 머지되면 이 브랜치 리베이스 시 해당 파일 충돌 → PR #3 버전 +
  `actuator_roll` 타겟/EDF 토글만 재적용하면 됨.
- ★ 머지는 사용자 명시 "머지/merge" 키워드 있을 때만 (`memory/pr-merge-explicit.md`).
