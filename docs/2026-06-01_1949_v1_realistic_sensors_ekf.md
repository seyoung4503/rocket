# 현실적 센서 + EKF 재측정 — 2026-06-01 19:49 KST

GNC 갭 문서(`2026-06-01_1709_v1_flight_computer_gaps.md`) 1순위 "현실적 Sensor +
EKF" 를 구현하고 재측정. **결과는 충격적이고 가장 중요한 발견** — 그동안의
90% 가 *완벽한 상태 지식* 가정 덕이었음을 드러냄.

---

## 1. 한 줄 결과

> **현실 센서(IMU+GPS+baro) + v1 EKF 로 worst-case 90% → 0% 붕괴
> (전 시나리오 0-3%). 추정오차가 빡빡한 soft-landing 허용오차와 맞먹고,
> TVC 기체에선 가속도계 자세 추정이 짐벌에 오염됨.**

---

## 2. 무엇을 바꿨나

### 이전 (비현실)
센서가 pos/vel/attitude/omega 를 *직접* 측정 + EMA 저역통과. 컨트롤러가
사실상 *참값에 가까운* 상태를 봄.

### 이번 (현실)
- **RealisticSensorSuite**: body IMU(specific force + gyro, 에피소드당 bias +
  random walk + noise), 간헐 위치 fix(GPS/mocap 5Hz), 고도계(10Hz).
  **velocity·attitude 는 직접 측정 안 됨** — 추정기가 복원해야 함.
- **EkfStateEstimator** (cascaded, 실제 드론 펌웨어 방식):
  - 자세 AHRS: Mahony 보완필터(자이로 적분 + 가속도 leveling + 자이로 bias 추정,
    |f|≈g 일 때만 가속도 신뢰)
  - 위치/속도 KF: IMU predict + GPS/baro update
  - thrust: body-z specific force × mass
- env `realistic_sensors=True`, eval `--estimator ekf`.
- 가속도계는 속도 유한차분 + 중력으로 계산(힘코드 중복 없음).

---

## 3. n=30 재측정 (`--edf-roll --edf-rcs`, actuator_rcs)

| 시나리오 | lowpass (이상화 full-state) | **ekf (현실 센서)** |
|---|---|---|
| calm | 100% | **3%** |
| moderate | 100% | **3%** |
| hard | 87% | **0%** |
| divert | 100% | **0%** |
| divert_hard | 87% | **0%** |
| spin | 100% | **3%** |

**90-100% → 0-3% 전면 붕괴.**

---

## 4. 왜 — 정직한 진단

### 4.1 추정오차 ≈ 착륙 허용오차 (calm/moderate)

soft-landing 스펙은 매우 빡빡: **hspeed <0.5 m/s, offset <0.5 m, tilt <8°,
vspeed <1.0 m/s**.

calm EKF touchdown 평균: offset **1.22 m**, hspeed **0.82 m/s**, tilt 3.0°.
→ **tilt 은 OK(3°)지만 위치/속도가 스펙 초과.** EKF 의 pos(~0.3-1.2m)·vel(~0.4-0.8m/s)
추정오차가 허용오차(0.5)와 맞먹음. 컨트롤러가 *완벽한 상태*면 0 잔차로 착륙하지만,
*현실 추정*이면 추정오차만큼의 잔차가 남아 스펙을 살짝 넘김. (게다가 calm 도
13/30 만 지면 도달 — 나머지는 드리프트/timeout.)

### 4.2 + 자세 발산 (hard/divert_hard)

divert_hard EKF touchdown 평균: offset **3.18 m**, hspeed **2.91 m/s**,
tilt **13.7°** — 전부 대폭 초과. 자세 추정이 발산.

**근본 원인 (TVC 특유)**: 컨트롤러가 짐벌로 추력을 꺾으면 body-frame specific
force *방향*이 기울지만 *크기*는 hover 수준 유지. 가속도계 leveling 은
"body 가 기울었다"와 "추력이 짐벌됐다"를 **구분 불가** → 짐벌 방향으로 자세
추정이 끌려감. 크기 기반 trust gating 으로도 못 막음(방향 오염이므로).
공격적 기동에서 폐루프 발산: 나쁜 자세추정 → 잘못된 짐벌 → 실제 기울어짐 →
악화. (Kp 스윕 0.05~0.6 전부 일부 에피소드 자세 50°까지 발산.)

### 4.3 heading(roll-about-z) 미관측

가속도계는 **수직축 회전을 전혀 못 봄**. roll heading 은 자이로 적분만 의존 →
bias 로 드리프트. magnetometer 없이는 RCS/vane roll 제어의 기준이 부정확.

---

## 5. 의미 — 갭 문서 입증

- 그동안 18% → 90% 의 *모든* 진전은 **완벽한 상태 지식 가정**(full-state 측정)
  하에 측정됨. 현실 navigation 을 넣으니 **거의 전부 무너짐.**
- 즉 **Navigation 이 진짜 병목**이라는 갭 문서 주장이 강하게 입증됨. 액추에이터
  (EDF roll/vane/RCS) 보다 *추정* 이 비행 컴퓨터 완성의 핵심.
- v1 EKF 가 조잡한 것도 사실이나, *완벽 추정 vs 현실 추정* 의 간극 자체가 큼.

---

## 6. 다음 (Navigation 본격화)

추정오차를 착륙 허용오차 아래로 줄여야 함:

1. **결합 EKF (MEKF, 15-state)** — 자이로 bias 를 *위치 잔차*로 관측(현재
   cascaded 가 아닌 완전결합). TVC 짐벌 오염 문제의 정통 해법.
2. **Magnetometer** — heading(roll-about-z) 관측. RCS/vane roll 제어 전제.
3. **속도 센서** (optical flow / GPS 도플러) — vel 추정오차 직접 감소.
4. **추정오차에 강건한 컨트롤러** — 또는 soft-landing 스펙 재검토.
5. v1 EKF 튜닝 (process/measurement noise, AHRS) — 부분 회복.

→ 이것이 "Navigation-first" 로드맵의 본체. 멀티데이 작업.

---

## 7. 코드

```
src/rocketsim/navigation/sensors.py   RealisticSensorSuite, ImuGpsBaroConfig, SensorReading
src/rocketsim/navigation/ekf.py        EkfStateEstimator (cascaded AHRS + pos/vel KF)
src/rocketsim/envs/landing_env.py      realistic_sensors=True, 매스텝 SensorReading
scripts/evaluate_navigation.py         --estimator {lowpass,ekf}
tests/test_ekf.py                      4 단위테스트
```

재현:
```bash
.venv/bin/python scripts/evaluate_navigation.py \
  --difficulties calm,moderate,hard,divert,divert_hard,spin \
  --controllers actuator_rcs --modes estimated --episodes 30 --workers 6 \
  --edf-roll --edf-rcs --estimator ekf       # vs --estimator lowpass
```
