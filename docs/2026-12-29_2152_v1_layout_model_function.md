# 배치 → 기체 모델 함수, 배치별 합격률, 축 회전 각도 수정 — 2026-12-29 21:52 KST

Ryan 질문: "부품 위치가 바뀌면 모델도 튜닝도 전부 틀어질 것 같다. 함수 형태로 만들 수 있나."

## 1. 한 줄 결과

> 부품 배치를 넣으면 기체 모델이 나오는 함수를 만들었고(`cad/layout_model.py`), 그 모델을 시뮬레이터가 그대로 받는다.
> **같은 튜닝 제어기로 배치만 바꿨을 때 합격률은 93.6% ~ 99.1%.** 키가 큰 배치는 비행 중 자세를 잃고, 낮은 배치는 접지 뒤 넘어짐이 사라진다.

부품 치수·무게는 여전히 급별 대표값(실물 아님)이다.

## 2. 배치 → 모델 함수

```python
import sys; sys.path.insert(0, "cad")
import layout_model as lm
m = lm.vehicle_model(battery_z0=240.0)     # build_vehicle.py 의 P 에 있는 어떤 값이든 (mm, kg)
m["mass"], m["cg_height"], m["inertia"], m["tilt_accel_max"], m["static_tip_angle"], m["fits"]
lm.sim_overrides(m)                        # 시뮬레이터에 넘길 값
```

- **계산 경로는 하나**: 그림을 그리는 `cad/build_vehicle.py` 를 FreeCAD 로 창 없이 돌린다. 값은 환경변수 `LAYOUT_OVERRIDES` 로 바꿔치기.
  새 배치는 약 13초, 이후는 캐시(`cad/model/layouts/`, 스크립트가 바뀌면 자동 무효).
- 배터리 판·전자부품 판·BEC·배선 길이는 얹힌 부품을 따라간다. 기본 배치 숫자는 이 변경 전과 완전히 같다.
- 간섭 검사(정지 + 짐벌 ±12° 9자세)도 같이 돈다 → `fits`, `overlaps`.
- 명령줄: `python cad/layout_model.py battery_z0=240 --sim-json out/layouts/battery_low.json`
- 시뮬 쪽: `make_landing_env(vehicle_overrides=dict(mass=, inertia=, engine_offset=), rcs_array_mass=0)`,
  `evaluate_navigation.py --vehicle-json <파일>`. MuJoCo 쌍둥이는 무게중심 높이가 바뀌면 형상(발 포함)을 그만큼 옮겨 다시 만든다.
  제어기는 같은 모델을 읽는다. 기본 기체는 변화 없음(hard 258/300 재현).

### 한계

- 바꿀 수 있는 것은 `P` 에 있는 값(배터리·보드·변속기 높이, 튜브 길이, 무게, 다리, 보조 팬)뿐. 부품을 새로 넣으려면 `build_vehicle.py` 를 고쳐야 한다.
- 시뮬레이터는 무게중심이 축 위에 있고 관성이 대각이라고 본다(축 이탈 1.9 mm, 관성곱은 넘기지 않음).
- 바람이 미는 힘은 배치와 무관하게 같은 옆면적(0.045 m²)으로 무게중심에 작용한다. 키 큰 배치가 실제로 받는 더 큰 바람과 돌림힘은 빠져 있다.
- MuJoCo 의 몸통 충돌 형상은 원래 긴 튜브 그대로(넘어진 뒤에만 관여). 발 위치는 모든 배치에서 축에서 0.25 m, 짐벌 축 아래 0.10 m.

## 3. 배치별 모델 값

| | 시뮬 가정 | 그린 그대로 | 위쪽 묶음 50 mm 아래 | 배터리 아래 | 짧은 배치 |
|---|---:|---:|---:|---:|---:|
| 바꾼 값 | - | - | `battery_z0=617.5, fc_z0=485` | `battery_z0=240` | `battery_z0=240, fc_z0=410, tube_len=400, tube_mass=0.1944` |
| 질량 kg | 2.900 | 3.090 | 3.090 | 3.090 | 2.934 |
| 무게중심 높이(짐벌 축 위) m | 0.450 | 0.382 | 0.365 | 0.253 | 0.201 |
| 기울임 관성 kg·m² | 0.1229 | 0.3179 | 0.2881 | 0.1714 | 0.0867 |
| 축 회전 관성 kg·m² | 0.00976 | 0.01355 | 0.01355 | 0.01355 | 0.01316 |
| 짐벌 최대 각가속도 rad/s² | 21.65 | 7.57 | 7.97 | 9.27 | 13.80 |
| 추력/무게 | 1.41 | 1.32 | 1.32 | 1.32 | 1.39 |
| 정적 전복각 ° | 17.8 | 20.1 | 20.8 | 26.6 | 30.4 |
| 전체 높이 m | - | 1.065 | 1.065 | 1.065 | 0.745 |
| 간섭 | - | 없음 | 없음 | 없음 | 없음 |

시뮬 가정(팔 0.45 m 에 관성 0.12)은 어떤 배치로도 안 나온다 — 0.8 kg 쯤 되는 팬·짐벌이 무게중심 0.45 m 아래에 있으면 그것만으로 0.16 이다.

## 4. 배치별 합격률 (같은 `actuator_rcs_tuned`, 게인 그대로)

MuJoCo, 위치+속도 센서, 시드 0–299, 시나리오당 300회. 합격 = 접지 숫자 OK 이고 서서 정지.

| 시나리오 | 시뮬 가정 기체 | 그린 그대로 | 배터리 아래 | 짧은 배치 |
|---|---:|---:|---:|---:|
| calm | 300 | 300 | 300 | 300 |
| moderate | 300 | 296 | 299 | 300 |
| hard | 258 | 231 | 268 | 291 |
| divert | 296 | 295 | 296 | 297 |
| divert_hard | 268 | 267 | 286 | 295 |
| spin | 300 | 296 | 300 | 300 |
| **합계 /1800** | **1722 (95.7%)** | **1685 (93.6%)** | **1749 (97.2%)** | **1783 (99.1%)** |

실패 유형:

| | 시뮬 가정 기체 | 그린 그대로 | 배터리 아래 | 짧은 배치 |
|---|---:|---:|---:|---:|
| 비행 중 자세 잃음 (기울기 45° 초과) | 0 | 70 | 27 | 0 |
| 접지 숫자 OK 뒤 넘어짐 | 55 | 14 | 1 | 0 |
| 접지 숫자 미달 | 19 | 27 | 20 | 13 |
| 시간 초과 등 | 4 | 4 | 3 | 4 |

- 키 큰 배치(그린 그대로)는 짐벌이 기체를 돌리는 가속이 가정의 35%라 센 바람에서 자세를 잃는다(hard 에서 48회).
- 무게중심이 낮아질수록 접지 뒤 넘어짐이 55 → 14 → 1 → 0 으로 줄어든다. 게인 튜닝으로는 줄지 않던 실패다.
- 짧은 배치는 두 실패가 모두 없어 시뮬 가정 기체보다 높다.

### 이 숫자가 말하지 않는 것

- 제어기가 **바뀐 모델을 아는** 경우다. 배치는 바뀌었는데 제어기가 옛 모델을 쓰는 경우는 재지 않았다.
- 배치별로 게인을 다시 튜닝하면 얼마나 더 오르는지 재지 않았다. `RcsWrapper` 게인(N, N·m 절대값)은 모델을 따라가지 않는다.
- 바람 모델이 배치와 무관해서(위 한계), 키 큰 배치와 짧은 배치의 실제 차이는 이보다 클 수 있다.

## 5. 축 회전 각도 버그 수정

- 축 회전(롤) 제어가 `quat_to_euler(q)[0]`(x축 기울기)을 긴 축 회전각으로 썼다(`rcs_wrapper.py`, `roll_wrapper.py`).
  정지 자세 확인: 긴 축 30° 회전 → 돌림힘 0, x축 5° 기울기 → −0.524 N·m.
- 수정: `quaternion.twist_about_z(q)`(쿼터니언에서 바로 구한 긴 축 회전각) + `wrap_pi`. 테스트 2개 추가.
- 한 에피소드 비교: 하강 중 기수 회전 −260°, −60° → −0.1°, +2.7°.
- 합격률(같은 조건): 튜닝 제어기 1729 → 1722/1800, 기본 제어기 1589 → 1599/1800. 오차 범위 안.

## 6. 다음 후보

1. 실제 부품 목록으로 `P` 의 대표값 교체 → 함수 다시 실행.
2. 배치를 흔들며 튜닝(배치 여러 개에서 동시에 잘 되는 게인), 또는 `RcsWrapper` 게인을 질량·관성에 비례하게 표현.
3. 옆면적·바람 돌림힘을 배치에서 계산해 시뮬에 넘기기.
4. 평가의 기체 흔들기에 관성 추가(지금은 질량·팔 길이 ±15%만).

## 7. 재현

```bash
cd ~/workspace/rocket-mujoco
PY=../rocket/.venv/bin/python

# 배치 → 모델 (FreeCAD 필요), 시뮬 입력 파일 쓰기
$PY cad/layout_model.py --sim-json out/layouts/as_drawn.json
$PY cad/layout_model.py battery_z0=240 --sim-json out/layouts/battery_low.json
$PY cad/layout_model.py battery_z0=240 fc_z0=410 tube_len=400 tube_mass=0.1944 --sim-json out/layouts/compact.json

# 배치 하나 평가 (약 6분, 16 워커 — 충전기 연결 상태에서). 셋을 차례로: out/diag/run_layouts.sh
PYTHONPATH=src $PY scripts/evaluate_navigation.py \
  --difficulties calm,moderate,hard,divert,divert_hard,spin \
  --controllers actuator_rcs_tuned --modes estimated --episodes 300 --workers 16 \
  --edf-roll --edf-rcs --physics mujoco --estimator mekf --gps-velocity \
  --vehicle-json out/layouts/compact.json

PYTHONPATH=src $PY tests/test_dynamics.py     # 축 회전 각도 테스트 포함
PYTHONPATH=src $PY tests/test_mujoco_env.py   # 배치 모델로 형상이 옮겨지는지 포함
```

결과 파일: `out/eval_n300_layout_{as_drawn,battery_low,compact}.md`, `out/eval_n300_rollfix_{tuned,default}.md`.
