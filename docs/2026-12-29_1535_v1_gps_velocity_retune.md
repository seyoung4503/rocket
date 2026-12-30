# GPS 속도 측정 추가 + actuator_rcs 재튜닝 — 2026-12-29 15:35 KST

**날짜**: 2026-12-29 15:35 KST / **버전**: v1

MuJoCo 쌍둥이 시뮬(`docs/2026-12-28_1646_v1_mujoco_twin.md`)의 합격률을 올리는 첫 작업.
워크트리 `~/workspace/rocket-mujoco`, 브랜치 `mujoco-twin`. 커밋하지 않은 상태.

## 1. 결론

- 합격률(6종 × 300회, 시드 0~299): **82.2% → 96.1%** (1480 → 1729 / 1800).
  속도 측정 추가로 +6.1%p, 제어 재튜닝으로 +7.8%p.
- 추정기(MEKF) 재튜닝은 하지 않음. 튜닝한 제어기에 참값을 넣어도 96.7%(+0.6%p, 오차 범위 안).
- 남은 실패 71건 중 46건은 "접지 숫자는 통과, 그 뒤 넘어짐". 다음에 볼 곳은 접지 뒤 거동(엔진 끄는 로직, 다리 폭).

## 2. 결과

합격 = 접지 순간 숫자 4개 통과 + 엔진을 끈 뒤 네 발로 멈춰 섬. 시나리오당 300회(±5.5%p).

| 시나리오 | 위치만 · 기본 | 위치+속도 · 기본 | 참값 · 기본 | **위치+속도 · 튜닝** | 참값 · 튜닝 |
|---|---:|---:|---:|---:|---:|
| calm | 300 | 300 | 300 | **300** | 300 |
| moderate | 289 | 298 | 300 | **300** | 300 |
| hard | 175 (58%) | 202 (67%) | 225 (75%) | **263 (88%)** | 279 (93%) |
| divert | 251 (84%) | 295 (98%) | 298 (99%) | **294 (98%)** | 298 (99%) |
| divert_hard | 176 (59%) | 197 (66%) | 228 (76%) | **272 (91%)** | 263 (88%) |
| spin | 289 | 297 | 300 | **300** | 300 |
| 합계 | 1480 (82.2%) | 1589 (88.3%) | 1651 (91.7%) | **1729 (96.1%)** | 1740 (96.7%)|

- 기본 = `actuator_rcs`, 튜닝 = `actuator_rcs_tuned`. 참값 = `--estimator lowpass`(관측 잡음 0, 제어기가 실제 상태를 받음).
- 원자료: `out/eval_n300_posonly.md`, `out/eval_n300_gpsvel.md`, `out/eval_n300_ideal.md`,
  `out/eval_n300_actuator_rcs_t17.md`(= 튜닝), `out/eval_n300_tuned_ideal.md`.

접지 순간 평균값과 실패 내역(위치+속도):

| | hard · 기본 | hard · 튜닝 | divert_hard · 기본 | divert_hard · 튜닝 |
|---|---:|---:|---:|---:|
| 접지 숫자 통과 | 220 | 288 | 224 | 293 |
| 통과 후 넘어짐 | 18 | 25 | 27 | 21 |
| 평균 중심 오차 | 0.29 m | 0.18 m | 0.29 m | 0.17 m |
| 평균 수평 속도 | 0.30 m/s | 0.20 m/s | 0.31 m/s | 0.21 m/s |
| 평균 기울기 | 4.7° | 3.2° | 4.9° | 3.2° |

접지 숫자 실패는 80건 → 12건(hard), 76건 → 7건(divert_hard)으로 줄었고, 넘어짐은 줄지 않았다.

## 3. 바꾼 것

### 3.1 GPS 속도 측정 (기본 꺼짐)

- `navigation/sensors.py`: `ImuGpsBaroConfig.gps_velocity`, `gps_vel_noise = 0.10 m/s`(축당).
  위치 fix 와 같은 5 Hz 로 `SensorReading.gps_vel` 을 낸다. 난수는 `rng.spawn(1)` 로 따로 뽑아
  같은 시드에서 다른 센서 잡음이 변하지 않는다(켜고 끈 실행이 짝이 맞음).
- `navigation/mekf.py`: 속도 갱신 추가(믿음 0.30 m/s). `reset` 때 속도 초기값으로도 사용.
- `envs/landing_env.py`: `gps_velocity` 옵션. `evaluate_navigation.py --gps-velocity`(`--estimator mekf` 필요).
- 실물 근거: GPS 수신기는 도플러로 속도를 직접 내므로 부품이 더 필요하지 않다.
- 추정 오차(hard, 마지막 2초 RMS 중앙값): 수평 속도 0.118 → 0.072 m/s, 수평 위치 0.091 → 0.055 m.

### 3.2 actuator_rcs 재튜닝

- `scripts/tune_controller.py actuator_rcs`: Optuna 28회(30회 중 2회는 전원이 빠져 중단),
  hard / divert_hard / divert × 100회, 튜닝 시드 1000~1099, 점수 = 평균 + 2 × 최저.
  DB `.tuning/actuator_rcs_mujoco.db`, 로그 `out/tune_actuator_rcs.log`.
- 평가 시드(0~299)는 튜닝에 쓰지 않았다. 상위 2개(17번·23번)를 평가 시드로 재서 1729 / 1727 로 동률,
  튜닝 점수가 높은 17번을 `actuator_rcs_tuned` 로 등록. 기본 `actuator_rcs` 는 그대로.

| 파라미터 | 기본 | 튜닝 | 탐색 범위 |
|---|---:|---:|---|
| `kp_pos` (옆 팬 위치 게인) | 0.6 | 3.95 | 0.2~4 |
| `kd_pos` (옆 팬 속도 게인) | 1.6 | 5.30 | 0.5~8 |
| `force_clamp` (옆 팬 힘 상한, N) | 6.0 | 4.90 | 3~10 |
| `creep` | 0.35 | 0.088 | 0.03~0.5 |
| `tight_frac` | 0.5 | 0.41 | 0.25~0.8 |
| `gate_tilt_deg` | 8.0 | 9.92 | 3~10 |
| `gate_speed` | 0.7 | 1.00 | 0.3~1.0 |
| `v_min` (최소 하강 속도, m/s) | 0.25 | 0.40 | 0.1~0.4 |

`kp_pos`, `gate_tilt_deg`, `gate_speed`, `v_min` 이 범위 끝에 붙어 있다. 범위를 넓힌 2차 튜닝 여지가 있다.

## 4. 측정하며 알게 된 것

- **hard 계열은 50회로 재면 안 된다.** 제어기 입력만 바꿔도 100건 중 23건의 합격·불합격이 뒤집힌다.
  50회의 오차는 ±13~14%p. 표준을 시나리오당 300회로 바꿨고, 5%p 미만 차이는 1000회가 필요하다.
  50회 한 번으로 "센서 오차 없는 상한 hard 80%"라고 했던 것은 300회에서 75%였다.
- **센서 격차는 제어기에 따라 달라진다.** 기본 제어기에서는 참값을 넣으면 hard 계열이 8~10%p 오르지만,
  튜닝 제어기에서는 차이가 오차 범위 안이다(hard +5%p, divert_hard −3%p, 합계 +0.6%p).
- **"더 기다렸다 내려가기"는 실패.** creep 0.12 · tight_frac 0.35 · gate_tilt 5° 는 시간 초과로 6% / 1% / 0%.
- **무거운 실행은 충전기 연결 상태에서만.** 16코어 실행은 배터리를 분당 약 2% 쓴다.
  `out/diag/run_*.sh` 는 충전기 + 배터리 30% 이상에서 시작하고, 전원이 빠지면 전부 멈추고 끝난다.

## 5. 다음 후보

1. 접지 뒤 넘어짐(남은 실패의 2/3): 엔진 끄는 로직(짐벌 가운데로, 무게가 실릴 때까지 자세 유지), 다리 폭 스윕.
2. 범위를 넓힌 2차 제어 튜닝(경계에 붙은 4개 파라미터).
3. divert 시간 초과 6건(튜닝 제어기에서 1건 → 6건).

## 6. 재현

```bash
cd ~/workspace/rocket-mujoco
PY=../rocket/.venv/bin/python

# 평가 (약 6분, 16 워커 — 충전기 연결 상태에서)
PYTHONPATH=src $PY scripts/evaluate_navigation.py \
  --difficulties calm,moderate,hard,divert,divert_hard,spin \
  --controllers actuator_rcs_tuned --modes estimated --episodes 300 --workers 16 \
  --edf-roll --edf-rcs --physics mujoco --estimator mekf --gps-velocity

# 튜닝 이어 돌리기
PYTHONPATH=src $PY scripts/tune_controller.py actuator_rcs --trials 30 --episodes 100 \
  --scenarios hard,divert_hard,divert --workers 16 --edf-roll \
  --physics mujoco --gps-velocity --seed-start 1000 \
  --storage .tuning/actuator_rcs_mujoco.db

PYTHONPATH=src $PY tests/test_ekf.py   # GPS 속도 테스트 3개 포함
```
