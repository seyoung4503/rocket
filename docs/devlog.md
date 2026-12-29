# 개발 로그 (Devlog)

> 작업할 때마다 **날짜·시간 + 무엇을 했는지**를 위에서부터 최신순으로 기록합니다.
> 형식: `## YYYY-MM-DD HH:MM (KST) — 한 줄 요약` + 상세 내용.

---

## 2026-05-29 17:04 (KST) — 음속 돌파/형상/EDF 한계 추가 반영

**문서 반영**
- [docs/2026-05-29_0248_v1_formulas_and_algorithms.md](2026-05-29_0248_v1_formulas_and_algorithms.md)에 추가사항 섹션 작성.
  - 마하 1 근처 동압/항력 식.
  - 천음속 drag rise, 충격파, CP-CG, 노즈콘, 핀, flutter, inlet 문제.
  - EDF가 저속 GNC 연습용이고 마하 1 추진체로는 부적합하다는 분리 원칙.
- [docs/hardware.md](hardware.md)에 Phase 3 추가사항 작성.
  - 음속 돌파용 형상 체크리스트.
  - EDF 한계 표.
  - `EDF = 저속 TVC/GNC/착륙 연습용`, `마하 1 = 별도 고속 비행체 설계 문제`로 명시.

**의사결정**
- 현재 EDF 착륙 시뮬레이션은 유지한다. 이 실험은 저속 GNC/착륙 제어 검증용으로 유효하다.
- 마하 1 목표는 같은 기체/같은 EDF 추진체의 자연 확장이 아니라, 별도 공력·구조·추진 트랙으로 분리한다.

---

## 2026-05-27 11:55 (KST) — 프로젝트 킥오프 & 6-DOF 시뮬레이터 + PID 호버 베이스라인

**목표 정리 / 의사결정**
- 6개월 후 마하 1, 발사~역추진 착륙, EDF로 시작, PID↔RL 비교 후 최종 RL.
- 물리 검토 결론: **EDF로는 마하 1 불가**(공기 흡입식, 최고 ~200–400 km/h). 마하 1은 고체 로켓 모터 영역.
  → 프로젝트를 **제어 개발(EDF 호버 테스트베드)** 과 **마하 1 비행**으로 분리. 초음속 동력 역추진은 6개월 범위 밖으로 명시.
- 결정: **시뮬레이션 우선**, **6-DOF 시뮬레이터부터** 시작. 하드웨어는 설계 문서로 병행([docs/hardware.md](hardware.md)).

**구현한 것**
- 가상환경 `.venv` + numpy 2.4.6 설치 (Python 3.14.4, arm64).
- `src/rocketsim/quaternion.py` — 쿼터니언 회전/미분/오일러/틸트 유틸.
- `src/rocketsim/vehicle.py` — 차량·환경 파라미터 (EDF 테스트베드 기본값: 2.5 kg, 추력 40 N, 김벌 ±12°).
- `src/rocketsim/dynamics.py` — 14차원 상태 6-DOF 강체 동역학 + RK4. 추력 스풀업 1차 지연, 김벌 추력편향 토크, 2차 항력 모델 포함.
- `src/rocketsim/simulator.py` — 고정 스텝 폐루프 시뮬레이터 + 김벌 레이트 제한 + 궤적 기록.
- `src/rocketsim/controllers/pid.py` — 캐스케이드 PID(위치/고도 PD → 목표 추력벡터 → 자세 PD → 김벌 역산).
- `scripts/run_hover.py` — 호버 데모 (CSV 출력 + 요약).
- `tests/test_dynamics.py` — 자유낙하/호버/김벌 토크/쿼터니언 단위노름 검증.
- `pyproject.toml`, `README.md`, `docs/` (roadmap, hardware, devlog).

**결과 (검증됨)**
- 단위 테스트 5개 전부 통과.
- 호버 데모: 시작 틸트 12.8°·위치 오차 1.8 m → **3.12 s 만에 오차 0.9 cm, 틸트 0.00°** 로 안정화. 평균 스로틀 0.62.

**다음 작업 후보**
- [ ] Gymnasium 환경(`envs/hover_env.py`) 작성 → RL 학습 인터페이스.
- [ ] 착륙(역추진) 시나리오 추가: 하강 후 지면 근처 0 속도 터치다운.
- [ ] PID vs RL 평가 지표 정의(정착 시간, 연료/에너지, 강건성).
- [ ] 시각화(matplotlib 또는 간단한 3D 플롯).
- [ ] EDF 추력 곡선/지연을 실측 데이터로 교정.

---

## 2026-05-27 12:06 (KST) — 착륙(역추진) 시나리오 + PID 착륙 베이스라인

**개념 정리 (왜 시나리오 먼저인가)**
- 착륙 **시나리오 = 과제(task) 정의** (시작 조건·성공/실패 기준·보상·평가지표). PID와 RL이 **공유**하는 공통 기반.
- RL은 환경(Gym)이 필요하고 그 **보상 함수 = 시나리오** → 시나리오 없이는 RL 정의 불가. 그래서 시나리오 + PID 베이스라인 먼저, 그 위에 RL.

**구현한 것**
- `src/rocketsim/scenarios/landing.py` — `LandingScenario`: 초기조건 샘플링(8–12 m 상공, 하강 중, 약간의 오프셋/틸트), 종료(접지/추락/이탈/타임아웃), 연착륙 성공 기준(접지 수직속도<1, 수평속도<0.5, 오프셋<0.5 m, 틸트<8°), RL용 보상함수, 궤적 평가(`TouchdownResult`).
- `src/rocketsim/controllers/landing.py` — `LandingPID`: HoverPID 재사용 + 하강 유도(고도 setpoint를 점차 낮추고 지면 근처에서 감속하는 flare).
- `src/rocketsim/simulator.py` — `run()`에 조기 종료 콜백 `terminate(t,state)` 추가(접지 시 정지, RL 롤아웃에도 활용).
- `scripts/run_landing.py` — 상세 1회(out/landing.csv) + 랜덤 50회 배치 성공률.

**결과 (검증됨)**
- seed=0: 8.52 s에 연착륙, 접지 수직속도 0.21 m/s, 오프셋 0 cm, 틸트 0°. ✅
- 랜덤 50회: **연착륙 50/50 (100%)**, 평균 접지 수직속도 0.21 m/s. 기존 단위 테스트 5개 유지.

**메모 / 다음**
- 현재 시나리오는 PID가 100% 성공 → **베이스라인은 확보**됐지만 난이도가 낮음. RL 비교가 의미 있으려면 난이도 상향 필요: 바람/외란, 센서 노이즈, 부분 관측, 연료/에너지 최소화, 추력 한계 빡빡하게.
- [ ] Gymnasium 환경(`envs/landing_env.py`)으로 시나리오 래핑 → RL 학습.
- [ ] PID vs RL 공정 비교표(성공률·접지속도·에너지·강건성).

## 2026-05-27 13:19 (KST) — GitHub 저장소 연동

- `git init` 후 원격 `https://github.com/seyoung4503/rocket.git`(기존 README만 있던 빈 저장소)에 연결.
- 원격 Initial commit 위에 로컬 작업을 얹어 히스토리 선형 유지. 프로젝트 README로 대체.
- `main` 브랜치 푸시 완료(커밋 `08aabb6`). `.venv/`, `out/`, `__pycache__/`는 `.gitignore`로 제외.

## 2026-05-27 14:03 (KST) — 난이도 상향(외란·도메인 랜덤화) + PID 난이도 곡선

**개념 (사용자 Q&A)**
- "헬리콥터 세우기"는 **고전 제어 벤치마크**지 RL 전용 문제가 아님. 호버/착륙=평형 근처 (준)선형 문제라 PID/LQR이 보통 RL과 대등하거나 우위. RL이 빛난 건 호버가 아니라 곡예기동/시연학습.
- RL은 아직 **미착수**. 단 `reward()`/`check_done()`/`DisturbanceModel`/`Randomization`은 RL 환경의 재료로 이미 작성됨.

**구현한 것**
- `vehicle.py` — `side_area`(크로스윈드 면적), `thrust_misalign`(상수 추력/CG 오정렬=상시 토크 외란) 추가.
- `dynamics.py` — 항력을 **대기 상대속도**(v-wind) 기준으로, `external_force`(돌풍 하중) 주입, 오정렬 반영.
- `scenarios/disturbances.py` — `DisturbanceModel`(평균풍+OU 돌풍+랜덤력), `Randomization`(질량/추력/오정렬/CG 에피소드별 랜덤). 프리셋 `calm/moderate/hard`.
- `simulator.py` — 외란 주입(에피소드마다 reset, 스텝마다 wind/force 적용).
- `controllers/pid.py` — **수평 위치·자세 적분항** 추가(정상 바람·오정렬 제거), 게인 상향, anti-windup.
- `controllers/landing.py` — **착륙 게이트**: 중심·수직·저속이 아니면 하강을 늦추고, **고도가 낮을수록 더 빡세게**(gust-pushed 접지 방지). creep로 최소 하강 보장.
- `scripts/compare_difficulty.py` — calm/moderate/hard 성공률 + 실패원인 분해. 컨트롤러엔 **공칭 모델만** 주고 시뮬엔 **랜덤화 기체**(모델 불일치).

**결과 (검증됨, n=50)**
| 난이도 | 성공률 | 접지 vspeed | 비고 |
|---|---|---|---|
| CALM | 100% | 0.17 | 크래시 0 |
| MODERATE | **98%** | 0.11 | PID가 현실 외란을 설득력 있게 처리 |
| HARD | 58% | 0.09 | 실패=접지순간 돌풍(offset 14·tilt 12·hspeed 6), 타임아웃/수직속도 0 |

- 튜닝 교훈: hard에서 게이트 과도하게 빡세면 타임아웃(8%), 느슨하면 off-nominal 접지(45%) → 균형점 58%. 자세 강성 추가로는 한계 → **고정 게인 PID의 본질적 한계(접지 순간 무작위 돌풍 예측 불가)**. 여기가 RL 동기.

**다음**
- [ ] Gymnasium 환경(`envs/landing_env.py`)으로 시나리오 래핑 → RL(hard에서 PID 58% 돌파 목표).
- [ ] PID vs RL 공정 비교(동일 시나리오·외란·랜덤화).

## 2026-05-27 14:23 (KST) — RL 진입: Gymnasium 환경 + PPO 학습 파이프라인

**환경 설치 (Python 3.14, arm64)**
- gymnasium 1.3.0 / torch 2.12.0 / stable-baselines3 2.8.0 설치 성공. `pip install -e .` (editable, SubprocVecEnv 워커 import용).

**구현한 것**
- `src/rocketsim/envs/landing_env.py` — `LandingEnv`(Gymnasium). 관측 13차원(pos/vel/**body-z**(자세, 쿼터니언 double-cover 회피)/omega/thrust), 행동 3차원(throttle+gimbal, [-1,1]). 50Hz 제어 + 500Hz 서브스텝(김벌 레이트제한·외란 적용). SB3 `check_env` 통과.
  - `command_to_action()` 제공 → **PID도 동일 env에서 평가**(공정 비교).
- `scripts/evaluate.py` — PID 또는 SB3 모델을 동일 env에서 평가(성공률/접지속도).
- `scripts/train.py` — PPO(MlpPolicy 256x256, 8 env SubprocVecEnv) / SAC 옵션, 체크포인트(100k마다).

**보상 설계 (중요)**
- 1차 시도(per-step 음수 페널티 + sparse +100): **die-fast 함정** — 빨리 추락해 페널티 누적을 끝내는 게 이득이 됨. ep_rew -130대 정체(150k 후 -92로 겨우 상승). 폐기.
- 교체: **포텐셜 기반 shaping** `r = γΦ(s')−Φ(s) + terminal`. `Φ=-(1.0·dist+0.4·speed+2.0·tilt)` → 패드로 다가가고 감속·직립할 때만 보상(hover-farming/die-fast 모두 차단). terminal: soft +100, hard −(10~60), crash −100, timeout −20.

**기준선 (동일 env @ 50Hz)**
- **PID hard = 60%** (29~30/50). 500Hz의 58%와 일치 → RL이 넘어야 할 목표.

**진행 중 / 디버깅**
- PPO hard 1차 학습: ep_rew −130 → +158로 상승했으나 **평가 0/50 착지** — 진단 결과 **공중 호버 farming** 학습(z≈8~10m에서 vz≈0으로 영원히 호버→타임아웃).
- 원인: 포텐셜 shaping `r=γΦ'−Φ`에서 γ=0.99, Φ 상시 음수(~−9) → **고정점 per-step 보너스 `(γ−1)·Φ=+0.09/스텝`**. 1750스텝 호버=+157 > 착지(+100). 내가 만든 함정.

## 2026-05-27 14:36 (KST) — 보상 재설계 #2 (호버 farming 제거) + RL 재학습

- shaping을 **`Φ'−Φ`(γ=1, 포텐셜 차분)** 로 변경 → 고정점 shaping=0(호버 보너스 소멸) + 작은 step 페널티(0.05)로 dithering 억제.
- 검증(새 보상): 호버 모델 return **−104.6**, PID(착지) **+7.6**(5/10 soft) → 착지가 명확히 최적. 보상 수정 확인.
- PPO hard 3M 재학습 시작. ep_len이 1750→300~500으로 떨어지면 착지 학습 신호. 목표: hard에서 PID 60% 돌파.

## 2026-05-27 15:03 (KST) — RL 학습 난항 4종 + 커리큘럼 도입

PPO가 hard 착륙을 못 배우고 막힌 지점들(전부 고전적 RL 실패):
1. **die-fast** (per-step 음수 페널티) → 포텐셜 shaping.
2. **hover-farming** (γ<1 고정점 보너스 `(γ−1)Φ>0`) → `Φ'−Φ`(γ=1)+step penalty.
3. **위험회피 호버** (이진 종단보상 → 그래디언트 없음) → **등급제 종단보상**(착지 품질에 단조, 어떤 착지든 호버보다 우위). 검증: PID +26 vs 호버 −154.
4. **종단 기술 미발견** (12m에서 정밀 연착륙을 무작위로 못 밟음 → calm조차 호버) → **역+난이도 커리큘럼**.

핵심 통찰: 진짜 병목은 알고리즘이 아니라 **soft-touchdown의 발견**. 12m 시작에선 거의 못 밟아봐서 calm에서도 호버 끌개에 빠짐.

**대응 (`scripts/train_curriculum.py`)**: `init_scale`(시작 고도/외란 스케일) 추가. 4단계로 **쉬움→어려움** 웜스타트: ①calm scale 0.12(패드 2m 위) ②calm 0.45 ③moderate 0.75 ④hard 1.0. 결과는 다음 항목에.

## 2026-05-27 15:19 (KST) — 첫 PID vs RL 결과: PID 우세 (hard)

커리큘럼(calm→hard, 2.5M 스텝) 학습 성공 — 호버 끌개 탈출, ep_rew Stage1 +32 → Stage4 +29로 수렴.
최종 평가(hard, n=100, 동일 env @ 50Hz):

| 지표 | PID | RL(PPO, 커리큘럼) |
|---|---|---|
| **soft landing** | **60%** | **10%** |
| 접지 도달 | 100% | 100% (호버/크래시 0) |
| 접지 수직속도(평균) | ~0.09 m/s | 0.84 m/s |

RL 실패 원인(분해, n=80): **offset 61 / hspeed 55** / tilt 19 / vspeed 13.
- RL은 "부드럽게·직립으로 내려 닿기"는 학습했으나 **패드 정밀 중심정렬 실패**(평균 오차 0.88m, 횡속도 0.67).
- PID는 **착륙 게이트(중심·직립 잡힐 때까지 호버 후 하강) + 적분항** 이라는 구조적 사전지식으로 정밀 착지를 공짜로 얻음. RL은 그 "인내" 전략을 발견 못 함 + graded 보상이 near-miss에도 +를 줘서 정밀도 인센티브가 약함.

**결론(잠정):** 이 hard 과제에서 **PID(60%) > RL(10%)**. 평형 근처 + 강한 사전지식이 통하는 영역에서 고전 제어가 더 설득력 있다는 처음 가설을 실증. RL을 더 끌어올리려면 정밀도 보상 강화(offset/hspeed 계수↑, soft 보너스↑) + 재학습 필요.

## 2026-05-27 16:34 (KST) — RL 정밀도 강화 + 안정화: 10% → 27%

정밀도 보상으로 RL을 끌어올리는 과정에서 추가 난항·해결:
- **정밀도 보상 과다** (offset/hspeed 계수 55, soft +80): calm 단계조차 ep_rew −114로 발산 → 계수 30·soft +50로 완화.
- **파국적 붕괴(catastrophic collapse)**: calm에서 ep_rew +4까지 학습 후 −157로 폭락. PPO의 과도한 정책 업데이트. → **target_kl(신뢰영역)** 도입. 0.03은 붕괴는 막았으나 학습 과도 억제(−30 정체) → **0.06 + LR 3e-4**로 균형.

안정화된 커리큘럼(calm→hard, 2.6M, target_kl=0.06) 진행: ep_rew Stage1 −40 → Stage3(moderate) **+62** → Stage4(hard) +30~47 수렴. **붕괴 없이 완주.**

**최종 평가 (hard, n=100, 동일 env):**

| 지표 | PID | RL v1 | **RL v2(정밀도+안정화)** |
|---|---|---|---|
| soft landing | **60%** | 10% | **27%** |
| 접지 도달 | 100% | 100% | 100% |
| 접지 수직속도(평균) | ~0.09 | 0.84 | 0.63 |

**결론:** 정밀도 보상 + 안정화로 RL **10%→27% (2.7배)**. 그러나 여전히 **PID(60%) > RL(27%)**.
- 평형 근처 + 강한 물리 사전지식이 통하는 이 과제에선 고전 제어가 우세 — 처음 가설 재확인.
- RL은 보상설계·탐험·학습안정성을 하나하나 잡아야 했고(난항 6종), PID는 그게 전부 불필요했음.
- 추가 향상 여지: SAC(표본효율), 더 긴 학습, 잔차(residual) RL(PID 위에 RL 보정), 정밀도 보상 추가 튜닝.

RL 트랙 1차 마무리. RL이 *이기는* 영역(모델 미지·곡예기동)은 별도 실험 필요.

## 2026-05-27 18:46 (KST) — 실험 (A) 기억(frame stack) 추가: 가설 검증됨, 성공률은 소폭

"RL이 PID보다 *더 잘* 날 수 있나?"를 정직하게 시험하기 위해 **frame stacking(n_stack=4)** 추가 — 정책이 최근 4관측의 변화로 **보이지 않는 바람을 추론**해 선제 대응 가능. (잔차 RL은 PID보다 낮게 정체해 폐기, 모방학습은 보류.)

`LandingEnv(n_stack=K)` 내장(train/eval 공통). 같은 커리큘럼+target_kl로 학습 → `ppo_mem_hard.zip`.

**평가 (hard, n=100):** soft landing **31%** (기억없는 RL 27% → 시드 변동 범위 내 소폭). 그러나 **실패 양상이 가설대로 변함:**

| 접지 평균 | 기억✗ | 기억✓ |
|---|---|---|
| offset | 0.88 m | **0.60** (−32%) |
| hspeed | 0.67 | **0.53** (−21%) |
| tilt | 5.4° | 6.3° |
| vspeed | 0.85 | 1.12 (한계 초과) |

**결론:** 기억은 **예측한 차원(바람성 수평 드리프트)에서 측정 가능하게 더 잘 날게 했음**(offset −32%, hspeed −21%). 단 RL이 보상 총합을 최적화하며 **수직속도를 희생** → 엄격 4기준 성공률은 소폭(27→31%). 종합으로는 여전히 **PID 60% > RL 31%**.
- "RL이 더 잘 나는가?" → *특정 능력(외란 대응)*은 yes, *종합 성공률*은 아직 no.
- PID 60% 천장의 상당 부분은 작동기 한계(김벌 ±12°·추력지연)상 **누구도 못 막는 접지순간 돌풍**일 가능성 — 기억으로도 안 메워짐.
- 전환 가능성: vspeed 보상 가중↑로 재균형하면 기억의 수평 이득을 성공률로 환산 가능(미시도).

**PID vs RL 최종 비교 (hard):** PID 60% / RL(scratch) 10% / RL(정밀+안정) 27% / RL(+기억) 31%.

## 2026-05-27 20:01 (KST) — 천장 진단: 작동기 아님 = 전략 한계 (RL 여지 있음)

"왜 60%를 못 넘나"를 측정으로 확정 (`scripts/ceiling_test.py`, PID @ hard, n=100):

| 작동기 설정 | PID 성공 |
|---|---|
| stock (김벌12°/rate200/tau0.08) | 53% |
| 김벌 30° | 53% |
| 김벌 rate 2000°/s | 53% |
| 추력지연 tau 0.02 | 53% |
| 전부 이상화 | 52% |

작동기를 **풀어도 변화 없음** → 검증(반대로 조이면 급락: 김벌2°=10%, tau0.3=32%, stock=57%)으로 오버라이드 정상 확인.

**결론: 60% 천장은 작동기 힘 부족이 아니라 *전략/관측* 한계.** 무한 권한을 줘도 고정 게이트는 53% — 접지 순간 돌풍을 *예측·타이밍*하지 못해서. → **더 똑똑한 정책(RL+기억)이면 위로 갈 여지 존재.**

**대응:** 기억 모델이 수평은 개선했으나 vspeed를 희생(1.12)한 걸 막도록 종단보상 재균형(vspeed 25→40, offset 30→40, soft +50→+60). target_kl로 안정성 유지하며 기억+커리큘럼 재학습 중.

## 2026-05-27 20:19 (KST) — VecNormalize로 스케일 붕괴 해결 → RL 50% (PID에 근접!)

**핵심:** 정밀도 보상의 반복 발산은 *보상 공식*이 아니라 *스케일* 문제였음(큰 보상 → critic 목표 폭증 → 붕괴). `VecNormalize(norm_reward=True)`로 PPO를 스케일 무관하게 만들자, 정밀도 보상이 **발산 없이** 학습됨(Stage1 +20 → Stage3 +54 → Stage4 +50 수렴).

**평가 (hard, n=100, 동일 시드):** soft landing **50%** (이전 31% → 50%!), 접지 vspeed 0.44(이전 1.12에서 개선).

**RL 진행: 10% → 27% → 31% → 50%.** 동일 시드 PID는 53% → **거의 동률.**

남은 실패(50% 모델): offset 35(평균 0.44, 한계 0.5 *바로 밑* 꼬리), tilt 19, hspeed 13, vspeed 3, 크래시 3. vspeed·hspeed는 사실상 해결, **남은 병목은 바람성 수평 드리프트.**

50% 모델 백업: `models/ppo_mem50.zip`. 최종 푸시(기억 4→6프레임 + offset 가중 소폭↑ + hard 단계 연장)로 PID 53% 돌파 시도.

## 2026-05-27 20:24 (KST) — 최종 푸시는 역효과 → 50% 모델을 확정 결과로 고정

최종 푸시(n_stack 6 + offset 48/tilt 70 + hard 1.8M)는 **오히려 나빠짐**: stage1이 −40(착지)까지 갔다가 **호버로 서서히 드리프트**(ep_len 44→1000). 더 가혹한 가중치 + 더 큰 관측이 50% 균형을 깨고 호버 끌개로 미끄러짐. (target_kl이 *붕괴*는 막았지만 *드리프트*는 못 막음.)

→ 마진 튜닝이 역효과 구간. **50% 모델(n_stack=4)을 확정**: `ppo_mem50.zip` → `ppo_mem_hard.zip`. 스크립트도 50% 설정으로 되돌림.

### RL 트랙 최종 결론 (hard, 동일 시드 n=100)

| 컨트롤러 | soft landing |
|---|---|
| **PID** (물리 사전지식) | **53%** |
| RL 맨바닥 | 10% |
| RL +정밀보상+안정화 | 27% |
| RL +기억(4) | 31% |
| **RL +기억+VecNormalize+재균형** | **50%** |

- **RL이 10% → 50%로 PID(53%)에 거의 동률까지 따라붙음.** 단, *맨바닥에서* 그 구조를 재발견하느라 보상 6종 디버깅 + 커리큘럼 + 안정화(target_kl, VecNormalize) + 250만 스텝이 들었음.
- 천장 진단: 60%대 천장은 **작동기 아닌 전략/관측 한계**(기억이 offset −32%로 일부 메움).
- **종합 메시지:** 잘 모델링된 평형 문제에서 (a) 고전 제어(PID)는 즉시·견고·해석가능하게 ~53%, (b) RL은 막대한 공을 들여 *비슷한 수준*에 도달 — "도구는 문제에 맞게." RL의 진짜 우위는 모델 미지·곡예 등 미탐색 영역.

## 2026-05-27 21:39 (KST) — 실험 (B) 모델 미지: 가설 반전 — PID가 *더 강함* (97%)

"모델을 모르면 PID가 무너지고 RL이 이긴다"를 시험하려 `model_unknown` 프리셋 추가: 질량 ×0.6~1.8, **관성 ×0.5~2.0**(고정 자세게인 어긋남), TWR 1.4~2.6(호버 스로틀 미지), CG/오정렬 큼, 외란은 약하게(모델 불확실성만 격리). (`Randomization.twr_range`로 TWR 실현가능 보장.)

**측정: PID @ unknown = 97%** (hard의 53%보다 *높음*). 가설 완전 반전.

**왜:** **적분 제어(integral action)가 모델 불확실성을 자동 흡수.** 질량/추력 몰라도 적분이 호버 스로틀을 찾고, 관성 4배여도 게인여유로 수렴. 게이트는 모델 무관. → **"모델 몰라도 견고"는 피드백 제어의 존재 이유.** 모델 불확실성은 PID가 *가장 잘하는* 영역.

**3개 영역 종합:** calm 100% / hard(난기류) 53% / unknown 97%. → PID를 무너뜨리는 건 **모델 불확실성이 아니라 예측 불가 외란**(접지 돌풍). RL도 그건 못 막음.

**결론 갱신 — RL이 PID를 *이기는* 영역은 모델 미지가 아니라:** 좋은 제어구조를 못 쓰는 강한 비선형/대각도, 곡예 회복(거꾸로→복구, 헬리콥터 RL 본무대), 복잡한 목적, raw 센서 end-to-end. (미탐색)

## 2026-05-27 21:47 (KST) — 실험 (C) 곡예 회복: 또 반전 — PID 96%

`recovery` 시나리오 추가(시작 기울기 70~140°=옆~거꾸로, 고도 12~16m, 약한 외란). 버그 1건 수정(시작 틸트>45° 크래시 임계에 즉시 걸림 → 회복 중 틸트-크래시 비활성화, `crash_tilt_deg=200`, 착륙 자세로만 판정).

**측정: PID @ recovery = 96%** (착륙 시 평균 기울기 2.9°). 거꾸로에서 시작해도 복구해 똑바로 착륙.

**왜:** HoverPID의 자세 제어는 소각도가 아니라 **기하학적 대각도 컨트롤러**(err=body_z×z_des)이고, 각가속 여유 α≈L·T/I≈90 rad/s²로 거꾸로→직립 전환이 충분히 빠름 + 12~16m 여유. → 대각도 회복도 피드백이 잘 처리.

**4영역 종합 (PID):** calm 100% / 모델미지 97% / 곡예회복 96% / **난기류(외란) 53%**. → PID(피드백)를 무너뜨리는 유일한 요인은 **예측 불가 외란**뿐. 모델·비선형·대각도는 전부 강함. 이 문제군 자체가 피드백 제어에 매우 적합 → RL이 *전략적으로 파고들 틈이 없음*(그래서 잘해야 동률).

## 2026-05-27 22:07 (KST) — 실험 (D) 센서 노이즈/부분관측: PID가 드디어 무너짐

컨트롤러가 *참값* 대신 **노이즈 측정값**만 보게 함(`LandingEnv.obs_noise`): 위치±5cm·속도±0.2m/s·각속도±0.08rad/s·자세±1.5° ×배율. PID·RL 모두 측정값 사용, 성공 판정은 참값으로.

**PID 노이즈 스윕 (@moderate):** 노이즈 0배 100% / 1배 99% / **2배 21%**.
- 적분 구조는 *적당한* 노이즈는 흡수(1배 99%)하지만, **2배에선 미분(감쇠)항 `kd·vel`,`kd_att·omega`이 노이즈를 증폭 → 떨림 → 21% 붕괴.** PID엔 추정기(필터)가 없음.
- → **드디어 PID가 *전략적으로* 무너지는 영역.** RL은 기억(프레임 스택)으로 노이즈를 시간평균해 추정 가능 = 내장 추정기.

**대응:** `noisy` 난이도(moderate 외란 + 노이즈 2배). 커리큘럼을 init+노이즈 동시 램프(0→2배)로 재구성, 기억 6프레임(노이즈 평균화). RL 학습 중 → PID 21% 돌파가 목표. (연료/에너지 최적도 후속 후보 — RL은 복합목적 직접 최적화 가능.)

## 2026-05-27 22:21 (KST) — 🎯 RL이 드디어 PID를 이김: 노이즈 2배에서 67% vs 21%

노이즈 커리큘럼(init+노이즈 0→2배 램프, 기억 6프레임, VecNormalize+target_kl) 학습 완료. ep_rew: stage3(노이즈1.3) +88 → stage4(노이즈2.0) +74~88 유지(붕괴 없음).

**평가 (noisy = moderate 외란 + 센서노이즈 2배, n=100):**

| | soft landing |
|---|---|
| PID (필터 없음) | **21%** |
| **RL (기억 6프레임)** | **67%** |

**RL 3.2배 승리.** 기억이 **학습된 추정기(필터)** 역할 → 노이즈를 시간평균해 참상태 추정. PID는 미분(감쇠)항이 노이즈 증폭 → 떨림.

**전체 PID vs RL 지형 (확정):**
| 영역 | PID | RL | 승자 |
|---|---|---|---|
| calm | 100% | ~100% | 동률 |
| 모델 미지 | 97% | — | PID(적분) |
| 곡예 회복 | 96% | — | PID(기하 제어) |
| 강한 외란 | 53% | 50% | 동률(물리 천장) |
| **노이즈 센서(부분관측)** | **21%** | **67%** | **RL** ✅ |

**결론:** RL이 고전 제어를 이기는 곳은 **부분관측/나쁜 센서** — 추정+제어를 end-to-end로 학습(기억=내장 필터). 공정성: PID+EKF(추정기)도 회복 가능하나 *우리가 설계*해야 함; RL은 기억에서 공짜로 얻음.
**실세계 연결:** 실제 센서는 노이즈투성이 → 이게 RL의 실질적 가치(벤치마크 승리가 아니라 "실센서에서 도는 것"). 다음: sim 충실도↑(지연·실추력곡선) + 상태추정기, 실기 배포.

## 2026-05-28 00:58 (KST) — MPC 1차 (수직 throttle): calm 연료 −34%, hard 붕괴

샘플링 슈팅 MPC(`controllers/mpc.py`, 솔버 불필요): `SampledVerticalMPC`가 **수직 throttle만** 짧은 수평선으로 최적화, 자세/수평은 HoverPID. `LandingVerticalMPC`로 결합. `scripts/evaluate_mpc.py`로 PID vs PID+MPC 비교.

| 환경 | | 성공 | 에너지 | offset |
|---|---|---|---|---|
| calm | PID | 100% | 5.49 | 0.02 |
| | +수직MPC | 87% | **3.62(−34%)** | 0.27 |
| hard | PID | 60% | 12.79 | 0.33 |
| | +수직MPC | **0%**(17 타임아웃) | 10.29 | 0.91 |

- **calm: MPC 연료 −34%** — 제어비용 직접 최적화(연료최적 강하)의 강점 확인. 단 빠른 강하 → 수평 정렬 시간 부족(offset↑).
- **hard: 0% 붕괴** — 수직 throttle만 보고 수평/외란 무시 → 바람에 횡으로 밀려 offset 0.91·hspeed 0.77, 게이트로 17 타임아웃.
- **결론:** 수직 전용 MPC는 잔잔할 때만 유효. 실제(외란/divert)엔 **추력 벡터(수평+수직 결합) 3-DOF MPC 필요.** → 다음: cvxpy로 SpaceX식 3-DOF convex powered-descent.

## 2026-05-28 17:44 (KST) — 적응형 EKF: hard 회귀 해소 (34→55) + noisy 85 유지

**검증:** 리팩토링은 결백(PID hard true state n=100 = 55%, 이전 53%와 동일). hard 34% 원인은 **EKF의 *고정* 필터 lag**(vel_tau=0.12s)이 노이즈 없는 입력에도 항상 적용되어 PID 미분항을 둔하게 만든 것.

**개선:** `LowPassEstimatorConfig.for_obs_noise(obs_noise)` 추가 — 필터 시간상수를 입력 노이즈에 비례 스케일. obs_noise=0 → scale=0 → passthrough; obs_noise=2 → scale=1 → 기존 필터.

**검증 결과 (n=100):**

| 영역 | 적응 전 | 적응 후 |
|---|---|---|
| PID + EKF @ hard (clean) | 34% | **55%** (PID 단독과 동률) |
| PID + EKF @ noisy (2× noise) | 85% | **85%** (유지) |

→ 비대칭 손실 없이 GNC 스택이 모든 영역에서 PID 단독을 *능가하거나 동률*. 노이즈에선 RL(67%)도 명확히 능가(85%). **미니 SpaceX 1차 베이스라인 확정.**

## 2026-05-29 14:26 (KST) — Actuator-aware MPC A/B 가중치 sweep: 가설 반증

**가설**: actuator-aware MPC가 짐벌 96% 포화시키는 원인이 `q_pos[xy]=1.2` / `q_final_pos[xy]=45` 가중치가 너무 공격적이라서다. 완화하면 짐벌 포화 줄고 성공률 오를 것.

**검정**: `q_pos[xy]`를 0.3 (A), 0.15 (B)로 4×/8× 완화. n=50 estimated 병렬(`--workers 6`), hard·noisy 모두 측정.

| controller   | hard | noisy | noisy timeout |
|--------------|------|-------|---------------|
| pid          | 58%  | 84%   | 0             |
| waypoint     | 52%  | 76%   | 3             |
| actuator     | 46%  | 74%   | 8             |
| actuator_a   | 46%  | 64%   | 10            |
| actuator_b   | 44%  | 58%   | 12            |

**결과**: 가중치 완화 방향으로 **단조 악화**. noisy 성공률 74→64→58%, timeout 8→10→12. 가설 반증.

**재해석**: 짐벌 포화는 비용 가중치 탓이 아니라 **점질량 모델 자체의 한계**. 점질량은 짐벌 회전 lag을 모르고 "즉시 횡가속"을 자유롭게 가정 → 외란이 들어오면 항상 강한 횡가속 명령 → 실제 자세 동역학은 한 박자 늦음 → 짐벌 풀로 일해도 못 따라감. 가중치를 낮추면 MPC가 덜 공격적으로 짜는 만큼 패드 도달 자체에 실패 (timeout↑).

**다음**: 다음 변형을 더 굴리는 것보다 **Step 2 (1차 자세 lag을 MPC 모델에 추가)** 로 가는 ROI가 크다는 결론. 자료: `docs/2026-05-29_1422_v1_actuator_ab_sweep.md` (raw), `docs/2026-05-29_1426_v1_actuator_ab_analysis.md` (분석·가설 위조 노트).

## 2026-05-29 15:30 (KST) — Step 2 (추력 크기 1차 지연) 추가: 개선됐지만 부족

**변경**: `CvxpyActuatorAwareMagLagMPC` + 래퍼 `LandingActuatorAwareMagLagWaypointPID` 추가. Step 1 (슬루 제약) 위에 ① 추력 크기 1차 지연 (`T[k+1] = a·T[k] + (1−a)·T_cmd[k]`, `a = exp(−dt/τ_spool) ≈ 0.082`, τ는 `vehicle.thrust_time_constant`=0.08s 와 매칭), ② 무손실 볼록 완화 `||u||₂ ≤ T[k]` (Açıkmeşe G-FOLD), ③ 비용 `r_Tcmd·(T_cmd−g)²` 로 hover 근처로 끌어당김. **여전히 점질량**. Step 3 이 점질량을 떠나는 첫 단계.

**결과 (n=50, estimated)**:

| controller | hard | noisy |
|---|---|---|
| pid | 58% | **84%** |
| waypoint | 52% | 76% |
| actuator (S1) | 46% | 74% |
| **actuator2 (S2)** | **54%** | **80%** |

Step 1 → Step 2 **hard +8pp, noisy +6pp**. 모든 landed_fail 카테고리에서 호전.

**오픈루프 진단 (`diagnose_mpc_model_mismatch.py`, n=20)**: 짐벌 포화 88~96% — *전혀 변동 없음*. 즉 Step 2 의 개선은 *계획이 더 실현 가능해졌기 때문이 아니라* `r_Tcmd` + lag 가 *참조 신호를 부드럽게* 만들어 PID 가 더 잘 따라간 효과로 해석.

**계획 §8 결정 기준**:
- 짐벌 포화 ≤ 30% ❌ (88~96%)
- PID 능가 ❌ (-4pp)
→ **Step 3 (SCP 6-DOF) 로 진행이 정답.**

자료: `docs/2026-05-29_1514_v1_step2_maglag_results.md` (raw), `docs/2026-05-29_1530_v1_step2_maglag_analysis.md` (분석).

## 2026-05-29 15:50 (KST) — divert 시나리오 추가 + baseline: PID/MPC 가 시나리오마다 *반대* 로 실패

**동기**: Step 1·2 가 hard/noisy 에서 PID 못 이긴 게 *MPC 가 못 한다* 인지 *시나리오가 PID-favorable* 인지 불분명. 저고도 유지 + 실제 hop 시나리오 가까이 + 위 두 변형 (Step 1 vs Step 2 vs Step 3) 의 차이를 부각시키기 위해 **`divert`** (moderate IC + t=2s 에 패드 +10m 이동) 와 **`divert_hard`** (hard IC + 같은 이동) 추가. 구현: `LandingScenario.pad_shift_time/pad_shift_delta_xy`, env step 안에서 *POS 좌표 원점 평행이동* (inertial frame 보존). 자세 설계: `docs/2026-05-29_1531_v1_divert_scenario_plan.md`.

**Baseline 결과 (n=50, estimated)**:

| controller | divert | divert_hard | hard | noisy |
|---|---|---|---|---|
| pid | **78%** | **18%** ⚠️ | 58% | 84% |
| waypoint | 42% | 58% | 52% | 76% |
| actuator (S1) | 16% | 56% | 46% | 74% |
| actuator2 (S2) | 20% | **54%** | 54% | 80% |

**핵심 발견 — 정반대 실패 모드**:
- **divert (mild)**: PID 압도 (78% vs MPC 16–20%). MPC 변형들은 *호버링→타임아웃* (29–42 timeout/50). H1 반증.
- **divert_hard**: PID 가 **37/50 too_high** (위로 박살남, windup) ↔ MPC 변형들 50/50 모두 착륙 (54–58% 성공). H1 *조건부* 검증.

**해석**: "PID 가 hard/noisy 에서 잘하는 것" 은 *외란 약함 + 단거리* 의 PID-favorable 환경이었기 때문. 큰 갑작스러운 오차 (divert + hard 외란) 가 들어가면 PID 의 windup 안전장치 부재가 catastrophic. MPC plan-기반은 *훨씬* 견고. 단 mild divert 의 hover-and-timeout 은 MPC wrapper 의 commit-to-descent 부재 문제로 추정 — Step 3 만으로 안 풀릴 수 있음.

**Step 1 vs Step 2**: divert 16 vs 20%, divert_hard 56 vs 54% — 또 노이즈 안 (McNemar p > 0.3). S1/S2 사실상 구분 불가 결론 유지.

자료: `docs/2026-05-29_1545_v1_divert_baseline_results.md` (raw), `docs/2026-05-29_1550_v1_divert_baseline_analysis.md` (분석·H1 부분 검증/반증).

**다음**: Step 3 (SCP 6-DOF) 구현 → 4 시나리오 × 5 컨트롤러 비교 → H2 평가.

## 2026-05-29 16:34 (KST) — MPC hover 버그 1줄 fix: `lookahead 4 → 10` → MPC 가 *처음으로* PID 능가

**진단** (`scripts/diagnose_hover_bug.py`): mild divert seed=0 의 시계열을 찍어 보니 — t=2.66s (패드 점프 직후), MPC plan **종착점**(`pend`)은 0.93m (≈ 패드, 정확함) 인데 wrapper 가 PID 에 전달한 xy 목표는 **9.12m** (= MPC plan 의 0.8s 시점). 즉 *MPC plan 자체는 멀쩡* — wrapper 가 plan 의 *너무 초반* 만 보고 PID 에 약한 신호 줘서 PID 가 살살 가다가 timeout.

**Fix**: `LandingCvxpyWaypointPID` (+ Step 1/2 wrapper) 의 `lookahead` 기본값 **4 → 10** (= 0.8s → 2s 앞 점). 한 줄.

**Sweep 결과**:

| lookahead | divert | divert_hard | hard | noisy |
|---|---|---|---|---|
| 4 | 16% | 56% | 46% | 74% |
| **10** | **90%** | 52% | **68%** | 78% |
| 19 | 88% | **32%** ⚠️ | 58% | 82% |

→ `10` 이 sweet spot. `19` 는 PID 단독처럼 즉시 패드 노림 → divert_hard 에서 too_high windup 재현 (22/50).

**전체 fix 후 (n=50, estimated)**:

| | PID | waypoint | actuator (S1) | actuator2 (S2) |
|---|---|---|---|---|
| hard | 58% | 54% | **68%** (+10pp) | 64% |
| noisy | **84%** | 72% | 78% | 72% |
| divert | 78% | 94% | 90% | **96%** ✨ |
| divert_hard | 18% ⚠️ | **64%** (+46pp) | 52% | 52% |

→ **MPC 가 3/4 시나리오에서 PID 능가** (divert +18pp, divert_hard +46pp, hard +10pp). noisy 만 PID 가 -6pp 우위 (외란 약함 → reactive PID 의 자연스러운 홈그라운드).

**의미**:
- 이전 "MPC 가 PID 못 이긴다" 결론은 *wrapper 버그* 때문이었음 — MPC 알고리즘이 아니라 통합 layer 의 문제.
- 이제 Step 3 (SCP 6-DOF) 의 *진짜* 효과를 측정할 strong baseline 확보.

**부수 토론** — `docs/2026-05-29_1653_v1_lookahead_vs_spacex_design.md`: 우리 `lookahead` 트릭과 SpaceX 식 *전체 trajectory time-indexed tracking* 의 차이. 우리가 `lookahead` 식으로 간 이유 = *검증된 PID 인터페이스 재사용* (한 점 setpoint 만 받음). 정통 trajectory tracking 은 1~2시간 작업으로 가능 — Step 3 의 plan 정확도 향상이 wrapper 한계에 막히는지 측정 후 결정.

자료: `docs/2026-05-29_1634_v1_hover_bug_fix.md` (진단+fix), `docs/2026-05-29_1634_v1_hover_bug_fix_results.md` (raw), `docs/2026-05-29_1653_v1_lookahead_vs_spacex_design.md` (architecture 비교).

## 2026-05-29 18:45 (KST) — 정통 SpaceX-식 stack 처음부터 구현 → 음의 결과 + 원인 정리

**작업**: `src/rocketsim/spacex/` 새 폴더로 *처음부터* G-FOLD-식 stack 구현. 5 파일 (convex_landing_mpc, trajectory_tracker, attitude_controller, landing_controller, __init__). 기존 PID/MPC 의존성 없음. 알고리즘:

1. **Convex MPC (G-FOLD)**: min-fuel `∑‖u‖` + running z + terminal landing. 제약: 글라이드슬로프 30° (★ 새로 추가), 틸트 콘, 추력 magmin/max, 강하속도 한계. **Shrinking horizon** — `N = ⌊(T_final − sim_t)/dt⌋`, T_final 고정.
2. **Trajectory tracker**: time-indexed `tau = t − plan.start_t`, (p_ref, v_ref, u_ff) 보간, PD+I (HoverPID 게인 재사용). 적분기 anti-windup. **No lookahead, no anticipation, no setpoint hack.**
3. **Attitude controller**: 분리된 클래스. 쿼터니언 PD on body-z alignment → 짐벌 inverse.

자세 알고리즘 + 수식: `docs/2026-05-29_1830_v1_spacex_formulas_and_algorithms.md`.

**결과 (n=50, estimated)**:

| | PID | actuator (la=10) | spacex (default) | spacex (튜닝) |
|---|---|---|---|---|
| hard | 58% | **68%** | 6% | **0%** ⚠️ |
| noisy | **84%** | 78% | 22% | 12% |
| divert | 78% | **90%** | 4% | 16% |
| divert_hard | 18% | **52%** | 6% | 0% |

→ **모든 시나리오에서 *훨씬* 못 함**. 가설 반증.

**원인**:
1. **Hoverslam 패턴 + actuator lag**: MPC 가 coast-then-burn plan 짜지만 EDF thrust τ=0.08s + 짐벌 200°/s 한계로 마지막 burst 가 *늦게* 도달 → touchdown vspeed 3~5 m/s (한계 1.0 의 5배 충돌).
2. **단거리에서 long-horizon advantage 부재**: 5-15m 강하에선 MPC 의 *long look-ahead* 효과 미미. PID 의 reactive 가 충분.
3. **글라이드슬로프 vs divert 충돌**: 패드 +10m 점프 시 글라이드슬로프 30° 안으로 끌어오려고 *위로* 끌어올림 → too_high / out_of_bounds.
4. **PID integrator + landing gate 의 *bundled* 디자인 강점**: 기존 wrapper 의 `HoverPID._z_int`, `LandingGuidance.touchdown_ready` 같은 게이트들이 *우리 EDF + 단거리* 환경에 *극도로 최적화* 되어 있었음.

**교훈**:
- "알고리즘 정통성 ≠ 우리 환경에서 성능". SpaceX 정통은 *그들* 시나리오 (Falcon 9, km 단위, 연료 결정적) 에 맞춤화. 우리 EDF testbed (단거리, TWR>1, hover 가능) 는 *PID+lookahead* 의 홈그라운드.
- **lookahead=10 트릭은 hack 이 아니라 *우리 use case 에 잘 튜닝된* 디자인**.
- 그래도 `src/rocketsim/spacex/` 는 *교과서 reference 구현* 으로 보존. Step 3 (SCP 6-DOF) 의 시작점으로 가치 있음.

자료: `docs/2026-05-29_1753_v1_spacex_style_design.md` (사전 설계), `docs/2026-05-29_1830_v1_spacex_formulas_and_algorithms.md` (수식·알고리즘 통합), `docs/2026-05-29_1830_v1_spacex_results.md` (raw), `docs/2026-05-29_1845_v1_spacex_negative_result.md` (음의 결과 + 원인).

**다음**: Step 3 (점질량 떠난 SCP 6-DOF) 또는 SpaceX-식 stack 에 actuator-aware constraint 포팅. 사용자 결정 대기.

## 2026-05-29 20:45 (KST) — SpaceX MPC + actuator-aware (Step 1·2) 포팅: 두 가지 의외 결과

**작업**: `ConvexLandingMPC` 에 옵션 파라미터 `slew_factor`, `tau_spool` 추가. 설정 시 `u` 를 state 로 승격 + `du` control + 슬루 SOC, T·T_cmd 추가 + 1차 지연 + `||u|| ≤ T` lossless conv. 편의 subclass `ActuatorAwareLandingMPC` / `ActuatorMagLagLandingMPC`. `LandingControllerSpaceX` 에 `planner_cls` 매개변수. eval 에 `spacex_actuator`, `spacex_actuator2` 추가. 부수 fix: descent-rate 제약을 k=0 에서 제외 + soft slack (hard IC 의 -3~-5 m/s 시작 vz 가 v_max_desc=2 와 strict infeasible 였음).

**결과 (n=50, estimated)**:

| | PID | actuator(la=10) | spacex(이전) | **spacex(now)** | spacex_actuator | spacex_actuator2 |
|---|---|---|---|---|---|---|
| hard | 58% | **68%** | 6% | **14%** | 10% | 8% |
| noisy | **84%** | 78% | 22% | **28%** | 10% | 14% |
| divert | 78% | **90%** | 4% | **32%** | 12% | 8% |
| divert_hard | 18% | **52%** | 6% | **24%** | 10% | 10% |

**의외 결과 1**: base spacex 가 descent slack fix 만으로 *부수적* 4-5배 개선. 이전 평가의 *대부분 실패* 가 *알고리즘 한계* 가 아니라 *제약 strict infeasibility* + fallback hover 였음. *진짜* SpaceX 식 성능은 *14-32%* 수준.

**의외 결과 2**: Step 1/2 actuator-aware 가 base 보다 *모든 시나리오에서 나빠짐*. Touchdown 분해 결정적 — Step 1/2 가 *지면 도달율* 은 올렸지만 (14→29 in hard) *soft 비율* 폭락 (50% → 14%). 부드러운 plan + 약한 inner-loop (PID integrator/gate 부재) = 둔한 거동 + 정밀 commit 실패.

**진짜 메커니즘**: plan 정확도 향상의 *방향성* 이 *inner-loop 강도* 에 따라 반대. PID-bundled (la=10) 위에선 약간 + 효과 (+6-8pp), spacex stack 위에선 - 효과 (-4-20pp). `actuator(la=10)` 의 wrapper 가 *우리 EDF + 단거리* 에 *극도로 최적화*.

**최종 평가**: SpaceX 식 stack 은 *구조적으로 깔끔* 한 reference 로 보존. 실용 baseline 은 여전히 `actuator (la=10)`. Step 3 (SCP 6-DOF) 진행 시 *이미 강한* lookahead+PID wrapper 위에서 모델 정확도 효과 측정 권장.

자료: `docs/2026-05-29_1903_v1_spacex_actuator_results.md` (raw), `docs/2026-05-29_2045_v1_spacex_actuator_analysis.md` (분석).

## 2026-05-29 21:10 (KST) — Step 3 (linearized 6-DOF MPC): divert_hard 에서 최고 (+4pp)

**작업**: `src/rocketsim/controllers/scp_6dof_mpc.py` 새 파일 — 자세 φ (3, body 소각도 회전벡터) + 각속도 ω (3) 를 MPC *상태* 로 추가. 12-D state + 3-D control (T, gx, gy). 호버·수직 주변 single-shot linearization (`R(q)e_z ≈ e_z + (φ_y, −φ_x, 0)`, `τ_body ≈ m·g·L·(−gy, gx, 0)`) → fully convex SOCP, SCP iteration *없이* 단일 솔브. 점질량 떠나는 첫 단계. 래퍼 `LandingScp6DofWaypointPID` 는 기존 `LandingCvxpyWaypointPID` 의 lookahead=10 + HoverPID gate 머신을 그대로 재사용 (Step 1/2 와 *공정 비교*).

**결과 (n=50, estimated)**:

| | PID | actuator(la=10) | actuator2(la=10) | **scp (la=10)** |
|---|---|---|---|---|
| hard | 58% | **68%** | 64% | 58% |
| noisy | **84%** | 78% | 72% | 74% |
| divert | 78% | **90%** | **96%** | 84% |
| divert_hard | 18% | 52% | 52% | **56%** ✨ |

**의미**: Step 3 의 *자세 직접 모델링* 효과가 *극한 시나리오 (divert_hard)* 에서만 두드러짐. 평이한 시나리오는 Step 1 의 슬루 abstraction 으로 *이미 충분*. 가설 부분 검증 — "점질량 한계가 진짜로 풀리는 건 *큰 자세 거동 영역*". divert_hard 의 PID 18% / actuator 52% / scp 56% 격차는 *3배 → +4pp* 의 진행. McNemar 로는 50 ep 에서 statistically marginal 이지만 trend 일관.

**한계**: 호버 주변 fixed linearization. tilt 30° 에서 R(q)e_z 의 sin θ 와 θ 차이 ~5%. Full SCP (매 replan iterative + trust region) 가면 추가 개선 가능성 — 단 single-shot 이 *이미* divert_hard 의 격차 회복 → 추가 효과 marginal 예상.

**최종 baseline 현황**:
- `actuator (la=10)` — hard/divert 의 best
- `actuator2 (la=10)` — divert 의 best (96%)
- `scp (la=10)` — divert_hard 의 best (56%)
- `PID` — noisy 의 best (84%)

→ 단일 우승자 없음. 시나리오별 적합 알고리즘 다름. 시뮬 baseline 형성 완료.

자료: `docs/2026-05-29_2057_v1_step3_results.md` (raw), `docs/2026-05-29_2110_v1_step3_analysis.md` (분석).

## 2026-05-29 21:08 (KST) — 시뮬에 roll 구동 물리 부재 발견 → EDF 물리는 별도 "세계"로 (설계만)

**발견**: 현재 시뮬(`dynamics.py`)이 엔진을 *순수 짐벌 추력 벡터*로 모델링해서 **roll(z축) 구동 항이 없다**. 토크 = `cross(r_engine, f_thrust_body)` 라 z성분 항상 0, `disturbances.py`도 z축 외란 0 처리. 시뮬은 *완전한 3D/6-DOF* 이고 roll 동역학도 적분되지만(omega_z 주면 돔), roll을 *구동하는 힘* 이 없어 0에 고정. 이름은 "EDF testbed"인데 동역학은 *로켓엔진(짐벌 노즐)* 처럼 짜여 EDF 팬 회전 물리가 빠짐.

**실세계 EDF roll 물리 (1차)**: 팬을 회전 로터로 보면 — ① 반작용 토크(지배적, `Q = thrust·D·C_Q/C_T`, 추력 비례, 측정 불가 외란) ② 자이로 세차(`-ω×H_fan`, 축간 커플링). hover 추력 24.5N → Q≈0.29 N·m, roll 관성 0.004 → ~70 rad/s² 로 *roll 제어 없이는 발산* (실물이 카운터-로테이팅/RCS 쓰는 이유).

**결정**: EDF roll 물리를 *지금 코드에 박지 않는다.* 현재 SpaceX/actuator-MPC 실험 마무리 후, **별도 새 "세계"** 에 넣는다. 이유: 나중에 로켓엔진으로 전환 예정(팬 반작용 없음) → 공용 모델 오염 방지 + "엔진 물리 갈아끼우기" 실험 노하우 축적.

**설계 (pluggable propulsion)**: 6-DOF 강체 적분기는 범용 유지(`(state,cmd)→force,torque,내부상태미분`), 추진 모델 분리 — `EdfPropulsion`(반작용+자이로+스풀lag) / `RocketPropulsion`(순수 짐벌+TVC서보+터보펌프/슬로싱, 나중). TVC = **유닛 전체 짐벌** 로 결정(소형 EDF 표준, 기존 모델과 일관).

**구현 시 정할 것**: 분리 단위(`propulsion/` 모듈 vs 새 world 클래스), 범위((a)반작용만/(b)+자이로/(c)+roll 제어채널), 계수는 추정치→EDF 벤치 캘리브레이션.

자료: `docs/2026-05-29_2108_v1_edf_roll_physics_design.md`. (코드 변경 없음 — 설계 결정만.)

## 2026-05-29 21:55 (KST) — Robust controller: warm-SCP + trust region + xy_ref smoothing

**작업**:

1. **Warm-start SCP MPC** (`CvxpyScpWarm6DofMPC`): single-shot Step 3 가 호버 주변 *고정* linearization 인 한계 (divert_hard 의 19% 시간 tilt > 10°) 를 극복. 매 replan 마다 *이전 plan 의 자세 trajectory* 를 reference 로 시간-변동 linearize. cvxpy parameter (n̂_bar[k], M_φ_bar[k]) 만 업데이트, 컴파일 한 번.

2. **Trust region 한 줄 fix**: 첫 시도에서 divert/divert_hard 가 -14pp/-38pp 회귀. 진단 — divert 점프 후 q̄ 이 *event 전* 의 plan 이라 φ[0] = rotation from q̄ to actual q 가 *큼* → linearization 신뢰 영역 벗어남. `if ||φ[0]|| > 0.30 rad: ref_q[:] = q_actual` 추가 → 모두 회복 + Step 3 single-shot 보다 +4pp 추가 우위.

3. **xy_ref EMA smoothing** (`xy_ref_alpha` 파라미터): noisy 약점 가설 — MPC plan jitter. EMA 평활화로 검증. *noisy 에는 효과 없음 (가설 위조)*. 그러나 divert_hard 에서 actuator 의 +8pp 부수 효과 (52→60%).

**결과 (n=50, estimated)**:

| controller | hard | noisy | divert | divert_hard | **worst-case** |
|---|---|---|---|---|---|
| PID | 58% | **84%** | 78% | 18% ⚠️ | **18%** |
| actuator | **68%** | 78% | 90% | 52% | 52% |
| scp (단발) | 58% | 74% | 84% | 56% | 56% |
| **scp_warm (TR)** | **70%** | 74% | 84% | **60%** | **60%** ✨ |
| actuator_smooth_05 | 60% | 76% | **92%** | **60%** | **60%** ✨ |

**진짜 발전**: worst-case 18% (PID) → 60% (scp_warm 또는 actuator_smooth_05) = **3.33× robust**. 어떤 시나리오든 *최소 60%* 보장.

**알고리즘 의미**:
- Trust region 이 SCP 의 *수학적 필수 안전장치* 임을 데이터로 확인 (없으면 -38pp 붕괴, 추가하면 +4pp 우위)
- noisy 의 PID 우위는 *MPC plan 노이즈* 가 아닌 다른 원인 (다음 작업 후보)
- scp_warm (TR) 이 *균형형 robust* 후보 — 4 시나리오 모두 ≥ 60%, 3개 ≥ 70%

**계속 갈 길**: multi-iteration full SCP (정통 완성도), EDF roll 물리 추가 (시뮬-현실 갭), noisy 의 estimator 자동 조정.

자료: `docs/2026-05-29_2126_v1_scp_warm_results.md` (raw without TR), `docs/2026-05-29_2155_v1_robust_controller_analysis.md` (분석 + TR 추가).

## 2026-05-29 22:22 (KST) — Full SCP marginal + EDF roll cliff edge

**Full SCP (multi-iteration)**: `CvxpyScpFull6DofMPC` 추가 — 매 replan 마다 *수렴할 때까지* SCP 반복 (최대 3 iter, ||φ|| < 0.02 rad). 결과 — 진단 (`docs/2026-05-29_2110_v1_*`) 의 예측대로 *거의 효과 없음*: scp_warm 70/74/84/60 vs scp_full 64/74/86/60. worst-case 동일 60%. **이유**: vehicle 의 대부분 시간 < 10° tilt → linearization 오차 < 1% → 수렴 반복해도 *수렴할 곳이 없음*. 학습/완성도 가치 있고 시뮬-real 갭이 커진 향후 단계에서 의미 있을 가능성.

**EDF roll 물리 구현** (`docs/2026-05-29_2108_v1_*` 의 설계 실현): `Vehicle.edf_roll_coeff/edf_fan_inertia/edf_fan_omega_max` opt-in 파라미터. `dynamics.py` 에 *반작용 토크* + *자이로 세차* 추가. 단위 테스트 3개 (모두 통과). `make_landing_env(edf_roll=True, edf_roll_scale=...)` + `evaluate_navigation.py --edf-roll --edf-roll-scale ...`.

**Cliff-edge 결과**:

| edf_roll_scale | actuator | scp_warm |
|---|---|---|
| 0.00 (없음) | 70% | 70% |
| **0.05** (95% 상쇄) | **5%** ⚠️ | **0%** ⚠️ |
| 0.10 | 0% | 0% |
| 0.50 | 0% | 0% |
| 1.00 (싱글 팬) | 0% | 0% |

→ **scale 0.00 → 0.05 의 *cliff edge*** — 70% 에서 0% 로 *떨어짐*. 실패 모드 거의 다 `crash_tilt` 또는 `out_of_bounds`. 자세 PID 가 *roll 토크 채널* 접근 권한 *없음* (gimbal × thrust 의 z 성분 = 0).

**의미** — *전체 baseline 의 의미를 바꿈*:
- worst-case 60% 는 *roll 물리 *없는* 가정* 하에. 실제 EDF 단일 팬은 **0%** 박살.
- 시뮬 알고리즘 마이크로-튜닝의 *한계* 명확. 진짜 robust system → **카운터-rotation 만으로는 부족** (95% 상쇄도 cliff). **Active roll control 채널 필수** (RCS, 반작용 휠, blade 가변 피치) — 또는 로켓 엔진으로 전환.

자료: `docs/2026-05-29_2203_v1_scp_full_results.md` (raw), `docs/2026-05-29_2212_v1_scp_full_analysis.md`, `docs/2026-05-29_2222_v1_edf_roll_implementation.md`.

## 2026-06-01 14:38 (KST) — Roll-PID 자동 튜닝: worst-case 44% → 50%

핸드오프 백로그 #1 quick win 실행. `actuator` MPC 6 knobs + `RollPIDWrapper` 3 gains (kp/kd/ki_roll) 를 *합동* Optuna 탐색 (`actuator_roll` 타겟 신규). 핵심 인프라 추가: `tune_controller.py` 의 episode 러너에 **EDF 물리 토글** (`--edf-roll --edf-vane ...`) — 안 켜면 cliff 없는 *이상화 시뮬* 을 튜닝하게 되어 roll 채널이 무의미. `tune_controller.py` 는 미머지 PR #3(`automated-tuning`) 에서 가져옴 (roll wrapper 가 있는 PR #4 기반 브랜치 `roll-pid-autotuning` 에서 작업 → 두 인프라 합류 필요).

**Sweep**: 40 trials × 20 ep × {hard,noisy,divert,divert_hard,spin}, `--edf-roll --edf-vane`. objective = mean + 2·min.

**n=50 검증** (진짜 EDF, baseline `actuator_roll` vs `actuator_roll_tuned`):

| | hard | noisy | divert | divert_hard ★ | spin |
|---|---|---|---|---|---|
| baseline | 48% | 80% | 86% | **44%** | 98% |
| tuned | 48% | 78% | **100%** | **50%** | 96% |

worst-case **44 → 50%** (+6pp), divert **86 → 100%** 동반 상승. noisy/spin -2pp 는 n=50 노이즈 (±1 ep). 튜닝 방향: slew_factor↓(0.36, 보수적) + q_final_pos_xy↑(101) + roll ki↑(4.0). divert_hard 병목이 *roll 이 아니라 위치/속도 trade-off* 임을 시사.

**계속 갈 길**: HoverPID 게인 튜닝 (모든 wrapper 공통), scp_warm_tuned + roll 18-param 합체, divert_hard 위치/속도 병목 전용 진단.

자료: `docs/2026-06-01_1438_v1_roll_pid_autotuning.md`.

## 2026-06-01 16:35 (KST) — 캔트 RCS 팬 어레이: worst-case 44% → 72%

**하드웨어 설계 논의 → 구현.** "roll 용 옆면 미니팬이 RCS·자세제어도 겸하면?" 발상에서 출발. 분석: 팬 4개 = wrench 4 DOF 라 Fx,Fy,Mz,Mx,My 전부 독립은 불가. 캔트 쿼드가 {Fx,Fy,Mz} 강하게 + {Mx,My} 약하게 도달 — 사용자 우선순위와 일치. 진짜 가치는 **roll 권한을 메인추력에서 분리 + 기울이지 않는 직접 측방향 병진** (vane 은 권한∝추력 + 측방향은 tilt 경유).

**모델**: `make_canted_quad()` 로 붐 4개(접선+축캔트) → 배분행렬 B(6×4) 사전계산. `state_derivative` 가 desired wrench 를 pinv 분배 + 팬당 clamp → 권한한계/커플링이 물리적으로 emerge. 스로틀 독립. 기본 권한: 측방향 5.6N(0.23g), roll 1.35N·m, Fx 누출 거의 0. `RcsWrapper`: roll PID→mz + 수평 PD→fx/fy(body 회전) + 자세보조(옵션, 기본 OFF). env `edf_rcs=True`→9-dim action. 단위테스트 7개 추가(총 18 통과).

**n=50 검증** (같은 edf_roll 외란, `--edf-roll --edf-vane --edf-rcs`):

| | hard | noisy | divert | divert_hard ★ | spin | worst |
|---|---|---|---|---|---|---|
| vane (actuator_roll) | 48 | 80 | 86 | 44 | 98 | **44** |
| vane tuned | 48 | 78 | 100 | 50 | 96 | 50 |
| **RCS (actuator_rcs)** | **78** | 84 | 98 | **72** | 100 | **72** |

worst-case **44 → 72% (+28pp)**, *튜닝 없이 / 자세보조 OFF*. hard·divert_hard 폭증 = **위치 스트레스 시나리오** → "직접 측방향 병진이 진짜 병목(위치/속도)을 정조준"한 가설 입증. divert_hard 에서 crash 0 (50/50 지면도달, vane 은 crash_tilt 4).

**Caveat**: 팬 어레이의 *권한* 만 모델, *질량/관성 페널티* 미반영(어레이가 "공짜 질량" 가정). RCS 도 아직 튜닝 전 → 헤드룸 있음.

**계속 갈 길**: RCS 게인 자동튜닝(72→80%+ 예상), 자세보조 ON 실험, 질량 페널티 모델, scp_warm_rcs.

자료: `docs/2026-06-01_1635_v1_rcs_fan_array.md`.

### (17:04 추가) 질량 페널티 반영 + 귀인

`make_landing_env(rcs_array_mass=0.4)`: 붐+팬을 반경 0.12m 점질량 4개로 모델 → mass 2.5→2.9kg, **I_zz 0.004→0.00976 (2.4배)**, T/W 1.63→1.41. 페널티가 *오히려* worst 72→90% 로 올림(직관 반대). 이유: edf_roll 외란 토크는 메인 팬발 *고정 크기* → I_zz 2.4배면 각가속도 절반 → 무거운 기체가 roll 외란에 강함.

**통제 실험으로 귀인** (3-way n=50, worst-case): vane 가벼움 **44** → vane 무거움 **64**(+20, 질량/관성 효과) → RCS 무거움 **90**(+26, 순수 RCS 측방향). 두 요인 반반, RCS 가 더 큼. confound 안 잡았으면 RCS 과대평가할 뻔 — 통제 실험 필수였음. **부수 인사이트**: roll 관성 키우는 것만으로 cliff 완화(플라이휠 설계 방향).

자료 갱신: `docs/2026-06-01_1635_v1_rcs_fan_array.md` §6.

## 2026-06-01 19:49 (KST) — 현실적 센서 + EKF: 90% → 0% (Navigation 이 진짜 병목)

GNC 갭 1순위 구현. full-state 직접측정 → **현실 센서**(body IMU specific force+gyro, bias+walk+noise / GPS 5Hz / baro 10Hz; velocity·attitude 직접측정 안 함) + **EkfStateEstimator**(cascaded: Mahony AHRS + 자이로bias추정 + pos/vel KF + thrust from accel_z). env `realistic_sensors=True`, eval `--estimator ekf`. 가속도계는 속도 유한차분+중력으로 계산. 단위테스트 4개.

**n=30 재측정** (actuator_rcs, `--edf-roll --edf-rcs`): lowpass(이상화) vs ekf(현실) — calm 100→3, moderate 100→3, hard 87→0, divert 100→0, divert_hard 87→0, spin 100→3. **전면 붕괴.**

**진단**: (1) soft-landing 스펙(hspeed<0.5, offset<0.5, tilt<8°)이 EKF 추정오차(vel~0.4-0.8, pos~0.3-1.2m)와 맞먹음 → calm 도 위치/속도 스펙 초과(tilt 은 OK). (2) hard 는 자세 발산까지: **TVC 짐벌이 specific force 방향을 기울여 가속도계 leveling 오염**(크기 gating 으론 못 막음), 폐루프 발산. (3) heading(roll-about-z) 가속도계로 미관측 → magnetometer 필요.

**의미**: 18→90% *모든* 진전이 **완벽한 상태 지식 가정** 하였음 입증. Navigation 이 비행컴퓨터 완성의 진짜 병목. **다음**: 결합 MEKF(자이로bias를 위치잔차로 관측) + magnetometer + 속도센서. 멀티데이 Navigation 본체.

자료: `docs/2026-06-01_1949_v1_realistic_sensors_ekf.md`.

## 2026-06-01 21:09 (KST) — 결합 EKF(MEKF) + 자력계: 0% 붕괴 회복

cascaded EKF 의 짐벌-자세-오염을 **15-state 결합 error-state EKF**[δp,δv,δθ,δbg,δba]로 해결. 가속도계는 propagate 만, **자세는 GPS·자력계 잔차로 보정**(공분산 cross-term) → 짐벌이 가속도계 속여도 자세 안 끌림. **자력계** 추가로 heading(roll-about-z) 관측. eval `--estimator mekf`. 단위테스트 3개.

**n=30** (actuator_rcs, 이상화→cascaded→**결합**): calm 100→3→**97**, moderate 100→3→**87**, hard 87→0→**43**, spin 100→3→**93**, divert 100→0→**0**, divert_hard 87→0→**10**. 추적: att 6-18°→**1.5°**, pos 0.3-0.8→**0.1m**.

**divert 만 0% 잔존**: crash_tilt 25/30. 원인 = divert 가 *pad-relative POS 를 10m 순간이동*으로 구현 → GPS 한 샘플 10m 점프 → 결합 MEKF 가 위치잔차를 자세오차로 일부 귀속 → 오염. **EKF 실패 아니라 시나리오 artifact** (현실 divert 는 타겟이 옮겨지지 vehicle 텔레포트 아님). 수정=divert 를 타겟 shift 로 재모델링(env, 후속).

**의미**: "Navigation 병목" 유지하되, **정통 추정기면 현실 센서서도 대부분 회복**(0→43-97%) 입증. 다음: divert 재모델링, MEKF 튜닝/속도센서. 이제부터 성능은 mekf 와 함께 측정.

자료: `docs/2026-06-01_2109_v1_coupled_mekf.md`.

## 2026-06-02 — divert 를 target-shift 로 수정: MEKF divert 회복

이전 세션 MEKF 의 divert 0%/divert_hard 10% 잔존 문제 해결. 원인은 divert 가 pad-relative 위치를 텔레포트하는 구현 → GPS 한 샘플 10m 점프 → 결합 EKF 가 자세오차로 오해. **수정**: 텔레포트 누적량 `_pad_shift_accum` 추적 → GPS 엔 연속 위치(state+accum), EKF 추정치는 컨트롤러로 줄 때 pad-relative(POS−accum) 변환. 즉 점프를 센서경로에서 컨트롤러 setpoint(목표 이동)로 이전. lowpass/true/measured 경로 불변(회귀 0).

**n=30 결과**: divert **0→67%**, divert_hard **10→47%**. 최종 MEKF(현실 센서) 성적: calm 97 / moderate 87 / hard 43 / divert 67 / divert_hard 47 / spin 93. (이상화 lowpass 87-100 대비 hard·divert_hard 가 갭 — 추정 정밀도 한계, 튜닝/속도센서 여지.)

자료: `docs/2026-06-01_2109_v1_coupled_mekf.md` §4 갱신.

## 2026-06-06 23:13 (KST) — EKF Q/R Optuna 튜닝: worst-case 43% → 60%

결합 MEKF 의 Q/R(신뢰 다이얼: Q=모델 신뢰 sigma_acc/gyro/bg/ba, R=센서 신뢰)을 손으로 찍은 추측값 → Optuna 자동 튜닝. `tune_controller.py` 에 `mekf` 타겟(kind="estimator") 추가 — 고정 actuator_rcs 로 realistic+mekf 경로 80ep 돌려 mean+2×min 점수, TPE 40 trial. best: sigma_acc 0.68 / sigma_gyro 0.013 / sigma_ba 0.18 / **r_scale 2.99(센서를 ~3배 덜 믿음)**. EKF 기본값에 baked-in.

**n=50**: calm 97→100, moderate 87→92, **hard 43→60**, divert 67→82, **divert_hard 47→72**, spin 93→98. worst-case **43→60**. 이상화 상한(87-100)과의 갭 절반으로 축소(hard 44→27pp). 교훈: 자동 튜닝이 비직관적 최적("센서 덜 믿어라") 발견 — 컨트롤러 튜닝 때와 동일.

**다음**: 속도센서(optical flow)로 추가 회복, 컨트롤러를 추정오차에 robust 하게, RCS 게인을 추정기와 함께 재튜닝, STM32 하드웨어.

자료: `docs/2026-06-06_2313_v1_mekf_qr_tuning.md`.

## 2026-12-28 16:46 (KST) — MuJoCo 쌍둥이 시뮬: 6월 수치 검산 + 접지 이후가 처음 보임

6/7 이후 첫 세션. 워크트리 `rocket-mujoco`(브랜치 `mujoco-twin`). 같은 기체를 MuJoCo 에 한 번 더 만들었다. **힘·토크는 `state_derivative` 그대로**(되짚어 `xfrc_applied` 로 주입, 중점법), **운동·접촉·적분만 MuJoCo**. 다리 4개·딱딱한 바닥 추가. `make_landing_env(physics="mujoco")`, eval `--physics mujoco`. `landing_env.py` 는 훅 3개만 추가(동작 불변 — rocketsim 물리로 6월 100/92/60/82/72/98 그대로 재현).

**검산**: 짐벌 5° 0.1초 → 2.3°(손계산 일치), 1 m 낙하 0.452 s, 1초 자유비행에서 두 시뮬 차이 위치 0.004 mm·자세 0.0004°(dt 반 → 차이 1/4).

**n=50** (수식 시뮬 → MuJoCo 같은 판정 / 서 있음까지): calm 100→100/**100**, moderate 92→98/**96**, hard 60→58/**50**, divert 82→80/**80**, divert_hard 72→68/**62**, spin 98→96/**96**. 같은 판정 차이(±3건)는 발이 먼저 닿아 판정 시점이 0.05~0.09초 빠른 탓(경계 건만 뒤집힘).

**새로 보인 것**: 착지 판정 통과 후 넘어지는 건(hard 4/50). 한 건 추적 — 접지 때 추력이 무게만큼 남은 채 엔진 컷, 줄어드는 0.2초 동안 기울어진 짐벌이 기체를 돌림(0.16→0.76 rad/s), 한 발로 선 채 옆 힘 5 N 에 넘어감. 엔진 컷 로직·다리 폭이 설계 변수로 등장.

**주의**: '서 있음' 판정은 멈출 때까지(최대 6초) 본다. 2초로 끊으면 흔들리다 서는 건이 실패로 세어짐.

자료: `docs/2026-12-28_1646_v1_mujoco_twin.md`.

## 2026-12-28 20:59 (KST) — MuJoCo 합격 기준 변경: 접지 판정 통과 + 완전히 섬

Ryan 결정: 접지 판정을 통과하고 넘어진 건은 오탐 → 실패. MuJoCo 물리에서 `info["success"]` = `touchdown_ok`(6월과 같은 접지 숫자 4개) AND `stands`(엔진 끄고 멈춘 뒤 서 있음). 수식 시뮬의 success 와 보상은 그대로. eval 출력은 `success / touchdown ok / fell after ok / standing`.

**n=50 재실행** (수식 시뮬 6월 → MuJoCo 합격, 괄호는 통과 후 넘어진 건): calm 100→**100**(0), moderate 92→**96**(1), hard 60→**50**(4), divert 82→**80**(0), divert_hard 72→**62**(3), spin 98→**96**(0). 오탐 8/300.

**넘어진 8건**: 전부 접지 기울기 4° 이상(접지 판정 통과 250건 기준: 4° 미만 181건 중 0건, 4~8° 69건 중 8건). 7건이 hard 계열. 접지 순간 추력이 무게만큼 남아 있는 것은 전체 공통(중앙값 0.97배)이라 넘어진 건만의 특징이 아님 — 16:46 항목의 한 건 추적은 한 가지 경로일 뿐.

**판정 점검**: 가만히 있는 시간을 0.2초 → 3초로 늘려도 300회 판정 변화 0건. 합격 건의 멈춘 기울기 ≤ 0.03°.

자료: `docs/2026-12-28_1646_v1_mujoco_twin.md` 5절, `out/diag/verdict_breakdown.py`.

## 2026-12-28 21:18 (KST) — 착륙 영상 300개 모음

`scripts/render_mujoco_gallery.py` 추가: 평가와 같은 시드로 6종×50회를 전부 MP4 로(480px, 접지 5초 전~멈춤+1초, 건당 약 50 KB, 합계 15 MB, 16 워커 약 1분). `render_mujoco.py` 는 `render_episode()` 로 나누고 출력 확장자로 GIF/MP4 선택. 영상별 판정은 `out/gallery/clips.json`(합격 242, 실패 58, 그중 통과 후 넘어짐 8 — 평가 수치와 일치). 모음 페이지 원본은 `out/gallery/index.html`(git 밖).

## 2026-12-28 22:31 (KST) — 실패 58건 원인 집계 + 센서 오차 없는 상한 측정

"합격률을 더 올리려면 무엇을 할 수 있나"에 답하기 위한 측정. 로직 변경 없음.

- 실패 58건(현실 센서 + MEKF, `out/gallery/clips.json` 집계): 위치만 초과 13, 옆 속도만 초과 12, 기울기만 초과 12, 둘 이상 초과 9, 통과 후 넘어짐 8, 시간 초과 4. 기준 초과분은 대부분 기준의 1.5배 안(위치 15/20, 옆 속도 16/18, 기울기 15/19).
- 같은 시드·같은 MuJoCo 로 추정기만 이상화(`--estimator lowpass`, 6월 핸드오프의 "이상화 상한"): 합격 calm 100 / moderate 100 / hard 80 / divert 100 / divert_hard 84 / spin 100 = 282/300. 현실 센서는 242/300(100/96/50/80/62/96).
- 읽는 법: 실패 58건 중 40건은 센서·추정 오차가 없으면 사라짐(divert 시간 초과 4건 포함). 남는 18건(hard 10, divert_hard 8)은 제어·기체 쪽 한계이고 그중 6건이 통과 후 넘어짐.
- 결과: `out/eval_mujoco_lowpass.md`, `out/eval_mujoco_lowpass.log`(git 밖).

## 2026-12-29 10:10 (KST) — GPS 속도 측정 추가, 300회 기준으로 전후 측정

Ryan 승인("응") 후 진행. 속도 수단은 GPS 수신기가 위치와 함께 내보내는 도플러 속도로 정함(추가 부품 없음).

**변경**
- `navigation/sensors.py`: `ImuGpsBaroConfig.gps_velocity`(기본 꺼짐), `gps_vel_noise` 0.10 m/s(축당). 위치 수신과 같은 5 Hz 에 `SensorReading.gps_vel` 로 나감. 속도 잡음은 에피소드 난수에서 갈라 낸 별도 흐름을 써서, 같은 시드면 바람·IMU·위치·기압·자기 잡음이 켜든 끄든 똑같음(짝 비교 가능).
- `navigation/mekf.py`: `gps_vel` 이 있으면 속도 갱신(필터가 믿는 잡음 0.30, 다른 측정과 같은 약 3배). 첫 수신으로 속도 초기화.
- `envs/landing_env.py`: `gps_velocity` 옵션. `scripts/evaluate_navigation.py`: `--gps-velocity`.
- `tests/test_ekf.py`: 3건 추가(기본 꺼짐·수신과 함께 나감 / 다른 잡음 불변 / 속도 오차 감소). 세 테스트 파일 모두 통과.
- 끈 상태에서 6종×50회 재실행 → 242/300, 이전과 줄 단위로 동일.

**결과 (MuJoCo, actuator_rcs + mekf, 시나리오당 300회 = 시드 0~299, 튜닝 없음)**

| 시나리오 | 위치만 | 위치 + 속도 |
|---|---:|---:|
| calm | 300 (100%) | 300 (100%) |
| moderate | 289 (96%) | 298 (99%) |
| hard | 175 (58%) | 202 (67%) |
| divert | 251 (84%) | 295 (98%) |
| divert_hard | 176 (59%) | 197 (66%) |
| spin | 289 (96%) | 297 (99%) |
| 합계 | 1480/1800 (82.2%) | 1589/1800 (88.3%) |

divert 의 시간 초과 30 → 1. 속도 켠 뒤 hard: 접지 판정 통과 220, 그중 넘어짐 18. divert_hard: 224, 27.

**50회 측정은 hard 계열에서 못 믿는다**
- 같은 시드·같은 바람·같은 센서 잡음에서 제어기 입력만 추정값 ↔ 정답으로 바꿔도 hard 100건 중 23건, divert_hard 25건의 판정이 뒤집힘(`out/diag/ablate_state.py`, n=100).
- 그 실험에서 정답 상태를 통째로 준 경우 hard 65/100, divert_hard 70/100. 추정값(속도 포함) 60, 67 과 차이가 흔들림 안.
- 따라서 전날 22:31 항목의 "센서 오차 없을 때 hard 80%, divert_hard 84%"(50회)는 운 좋은 쪽 표본이었음. 실패 58건 중 40건이 센서 탓이라는 읽기는 hard 계열에 대해 과대. 300회 이상화 측정은 대기 중.
- 접지 전 2초 추정 오차 중앙값(hard, 50회): 옆 속도 0.118 → 0.072 m/s, 수평 위치 0.091 → 0.055 m, 기울기 0.58 → 0.49°. 합격·실패 건의 추정 오차가 같음(0.069 / 0.074 m/s).

**재튜닝**
- 추정기(Q/R)는 생략: 정답 상태를 줘도 유의한 차이가 없어 얻을 것이 없음.
- 제어: `scripts/tune_controller.py` 에 `actuator_rcs` 타깃(RCS 옆 방향 PD 3개 + 착륙 게이트 5개), `--physics`, `--gps-velocity`, `--seed-start` 추가. 평가와 겹치지 않는 시드 1000~1099 로 튜닝.
- 배터리 방전이 빨라(분당 약 2%) 무거운 실험 중단. `out/diag/run_tune.sh` 가 전원 연결을 기다렸다가 튜닝 30회 + 이상화 300회를 돌림.

## 2026-12-29 11:05 (KST) — 이상화 300회 결과, 튜닝 첫 3회, 배터리 사고

**이상화 추정기 300회 (센서 오차 없음, MuJoCo, 시드 0~299)**: calm 300 / moderate 300 / hard 225 (75%) / divert 298 (99%) / divert_hard 228 (76%) / spin 300 = 1651/1800 (91.7%).
- 위치만 82.2% → 위치+속도 88.3% → 이상화 91.7%.
- hard 계열에서 속도 측정 뒤에도 이상화와 8~10%p 차이가 남음(hard 67 vs 75, divert_hard 66 vs 76). 10:10 항목의 "정답을 줘도 차이 없음"(100회 짝 비교, +5/+3)보다 큼. 300회 쪽을 기준으로 삼고, 추정기 재튜닝은 "생략"에서 "제어 재튜닝 다음 순서"로 바꿈.
- 이상화에서도 hard 실패 75건(접지 숫자 초과 51 + 통과 후 넘어짐 24), divert_hard 72건(52 + 20). 남은 실패의 약 3/4 은 센서와 무관.

**제어 튜닝 첫 3회 (튜닝 시드 1000~1099, 시나리오당 100회, 속도 측정 켬)**

| 설정 | hard | divert_hard | divert |
|---|---:|---:|---:|
| 기본값 | 56% | 66% | 97% |
| 더 기다렸다 내려가기 (creep 0.12, tight_frac 0.35, gate_tilt 5°) | 6% | 1% | 0% |
| 옆 보조 팬 세게 (kp_pos 1.5, kd_pos 3.5, force_clamp 9) | 78% | 78% | 99% |

손으로 고른 후보 2개와 기본값이고 탐색 결과는 아님. 평가 시드 300회 검증 전.

**배터리 사고**: `run_tune.sh` 첫 판은 전원이 빠지고 25% 아래가 되면 튜닝만 죽이고 다음 단계(이상화 300회)를 그대로 시작했음 → 배터리로 6분 돌아 7%까지 내려감. 고친 판은 전원이 빠지거나 20% 아래면 전부 멈추고 스크립트가 끝나며, 전원 + 30% 이상에서만 시작. 튜닝 남은 27회만 대기 중.

## 2026-12-29 15:13 (KST) — 제어 튜닝 28회 완료, 후보 2개 등록, 검증 시작

- **튜닝**: `tune_controller.py actuator_rcs` 가 11:36~12:14 충전기 연결 상태에서 돌아 30회 중 28회 완료
  (3번·29번은 전원이 빠져 중단). 12:14 충전기가 빠지자 감시 스크립트가 전부 멈추고 종료함(배터리 64%) — 고친 전원 규칙이 의도대로 동작.
- **튜닝 시드(1000~1099, 100회씩) 상위** — hard / divert_hard / divert:
  - 기본값 56 / 66 / 97 %
  - 17번 90 / 88 / 98 % (kp_pos 3.95, kd_pos 5.30, force_clamp 4.90, creep 0.088, tight_frac 0.41, gate_tilt_deg 9.92, gate_speed 1.00, v_min 0.40)
  - 23번 87 / 91 / 100 % (kp_pos 3.06, kd_pos 6.17, force_clamp 4.30, creep 0.189, tight_frac 0.43, gate_tilt_deg 9.99, gate_speed 0.98, v_min 0.37)
- **주의**: 28개 중 최고를 같은 시드로 고른 숫자라 낙관적. kp_pos·gate_tilt_deg·gate_speed·v_min 이 탐색 범위 끝에 붙어 있음 → 검증 뒤 범위를 넓힌 2차 튜닝 후보.
- **등록**: `scripts/evaluate_navigation.py` 에 `actuator_rcs_t17`, `actuator_rcs_t23` 추가(`_ACTUATOR_RCS_CANDIDATES`). 기본 `actuator_rcs` 는 그대로. 검증에서 버티는 쪽을 `actuator_rcs_tuned` 로 남기고 나머지는 삭제 예정.
- **실행 중(15:12 시작)**: `out/diag/run_validate.sh` — 두 후보를 평가 시드 0~299, 6종 × 300회로 측정(`out/eval_n300_actuator_rcs_t17.md`, `..._t23.md`). 충전기 연결 + 배터리 30% 이상에서만 시작.
- **남은 순서**: 후보 검증 → 추정기(MEKF) 재튜닝 → 문서 정리.

## 2026-12-29 15:35 (KST) — 튜닝 제어기 검증(96.1%), 추정기 재튜닝 생략 결정

- **검증(평가 시드 0~299, 6종 × 300회, 위치+속도)**: 17번 1729/1800, 23번 1727/1800 (기본 1589).
  hard 67 → 88%, divert_hard 66 → 91%(17번). 동률이라 튜닝 점수가 높은 17번을 `actuator_rcs_tuned` 로 등록하고
  `actuator_rcs_t17`·`_t23` 임시 이름은 삭제. 기본 `actuator_rcs` 는 그대로.
- **참값 + 튜닝 제어기**: 1740/1800 (96.7%). hard 93%, divert_hard 88%. 위치+속도와 11건 차이(오차 범위 안)
  → 추정기 재튜닝은 얻을 것이 없어 생략.
- **남은 실패 71건**: 통과 후 넘어짐 46(hard 25, divert_hard 21), 접지 숫자 초과 19, divert 시간 초과 6.
  넘어짐은 튜닝 전(18, 27)과 비슷 → 다음 후보는 접지 뒤 거동(엔진 끄는 로직, 다리 폭).
- **테스트**: `tests/test_ekf.py`, `test_dynamics.py`, `test_mujoco_env.py` 모두 통과.
- **문서**: `docs/2026-12-29_1535_v1_gps_velocity_retune.md`.
- 원자료: `out/eval_n300_actuator_rcs_t17.md`, `out/eval_n300_actuator_rcs_t23.md`, `out/eval_n300_tuned_ideal.md`.

## 2026-12-29 18:57 (KST) — FreeCAD 설치, 기체 첫 CAD 모델

- **설치**: `brew install --cask freecad` (FreeCAD 26.3). Ryan 요청("cad 프로그램을 깔고 조작해서 모델링을 올려줘"). Fusion·Onshape 는 계정 로그인이 필요해 FreeCAD 로 함.
- **모델**: `cad/build_vehicle.py` 가 FreeCAD 안에서 부품 29개를 만든다(`freecadcmd` 로 계산만, `FreeCAD` 로 실행하면 창에 띄우고 그림 저장).
  산출물 `cad/model/`: `edf_testbed.FCStd`, `edf_testbed.step`, `mass_properties.json`, `mesh/*.stl`, `views/*.png`.
  좌표: +z 가 노즈, z=0 이 짐벌 축. **부품 치수·무게는 `docs/hardware.md` 의 급별 대표값(실물 아님).**
  시뮬과 맞춘 것: 발끝 축에서 0.25 m·짐벌 축 아래 0.10 m, 옆 보조 팬 축에서 0.12 m·20° 기울임·무게중심 높이, 짐벌 ±12°.
- **CAD 계산 vs 시뮬 가정(옆 보조 팬 포함)**:
  - 질량 3.09 kg vs 2.90 kg
  - 무게중심 높이(짐벌 축 위) 0.382 m vs 0.450 m — 배터리를 튜브 맨 위에 둬도 0.45 m 에 못 미침
  - 관성 Ixx/Iyy 0.318 vs 0.123 kg·m² (2.6배), Izz 0.0136 vs 0.0098 (1.4배)
  - 추력/무게 1.32 vs 1.41. 짐벌 12° 때 각가속도 7.6 vs 21.7 rad/s² (35%)
- **확인**: 정지 간섭 0건(406쌍). 다리를 짐벌 지지대와 같은 방향(0°)에 두면 다리 2개가 지지대와 겹침(각 154 mm³) → 45° 로 배치.
  짐벌 ±12° 9자세 접촉 0건, 최소 틈 10 mm, 최저점 지면 위 41.6 mm. 흡기 틈 74 mm(옆 유입 면적 = 팬 면적의 4.3배).
  무게중심 축 이탈 1.9 mm(추력선 0.28°). 정적 전복각 20.1°.
- **관성 계산 검산**: FreeCAD `MatrixOfInertia` 가 자기 중심 기준·밀도 1 임을 상자와 누운 원기둥으로 확인.
- **페이지**: `cad/make_page.py` → `cad/page/`(3D 보기 + 그림 + 표). artifact "로켓 CAD 모델" https://claude.ai/artifact/NZfg1HqHbMn43GGRQyjsoX
- **하지 않은 것**: CAD 값을 시뮬에 넣어 합격률 재측정(`vehicle.py` 기본값은 그대로). 배터리를 낮춘 짧은 배치 비교.

## 2026-12-29 21:33 (KST) — 축 회전 각도 버그 수정, 배치 → 기체 모델 함수

- **버그**: 축 회전(롤) 제어가 `quat_to_euler(q)[0]` 을 "긴 축으로 돈 각도"로 썼는데, 이 값은 x축 기울기다.
  (`controllers/rcs_wrapper.py`, `controllers/roll_wrapper.py`, 6월부터.) 정지 자세로 확인:
  긴 축 30° 회전 → 돌림힘 0, x축 5° 기울기 → −0.524 N·m, y축 5° 기울기 → 0.
  속도 항(`omega_z`)은 맞아서 스핀은 멈췄고, 기수 방향은 합격 기준에 없어 드러나지 않았다.
- **수정**(Ryan 승인 "응 고치고"): `quaternion.twist_about_z(q)` — 쿼터니언에서 긴 축 회전각을 바로 구함(오일러각 안 씀) — 과 `wrap_pi` 추가, 두 래퍼가 같이 사용.
  테스트 2개 추가(`tests/test_dynamics.py`). 한 에피소드 비교: 수정 전 하강 중 기수가 −260°, −60° 돌아감 → 수정 후 −0.1°, +2.7°.
- **전후 합격률**(MuJoCo, 위치+속도 센서, 시드 0–299, 6 시나리오 × 300):
  - `actuator_rcs_tuned`: 1729 → **1722**/1800 (96.1 → 95.7%). hard 263→258, divert 294→296, divert_hard 272→268, 나머지 300 그대로.
  - `actuator_rcs`(기본 게인): 1589 → **1599**/1800 (88.3 → 88.8%).
  - 둘 다 오차 범위 안. 합격률은 사실상 그대로이고 기수 방향만 잡힌다. 결과 `out/eval_n300_rollfix_{tuned,default}.md`.
- **배치 → 모델 함수**(Ryan: "부품 위치가 바뀌면 모델도 튜닝도 틀어질 것 같다, 함수 형태로"):
  - `cad/layout_model.py`: `vehicle_model(battery_z0=240, ...)` → 질량, 무게중심 높이, 관성, 추력/무게, 짐벌 최대 각가속도, 전복각, 간섭 여부.
    계산 경로는 하나 — 그림을 그리는 `cad/build_vehicle.py` 를 FreeCAD 로 창 없이 돌린다(값 바꿔치기 `LAYOUT_OVERRIDES`, 첫 호출 약 13초, 이후 캐시 `cad/model/layouts/`).
  - `build_vehicle.py`: 배터리 판·전자부품 판·BEC·배선 길이가 각자 얹힌 부품을 따라가게 함(기본 배치 숫자는 수정 전과 완전히 같음을 확인).
  - 시뮬 연결: `make_landing_env(vehicle_overrides=...)`, `evaluate_navigation.py --vehicle-json`. MuJoCo 쌍둥이는 무게중심 높이가 바뀌면 기체 형상(발 포함)을 그만큼 옮겨 다시 만든다(`sync_model`). 기본 기체는 변화 없음(hard 258/300 재현).
    제어기는 같은 모델을 읽는다(`plant_model=nominal`).
- **배치 4개 비교**(자리 표시 부품):

  | | 시뮬 가정 | 그린 그대로 | 위쪽 묶음 50 mm 아래 | 배터리 아래 | 짧은 배치 |
  |---|---:|---:|---:|---:|---:|
  | 질량 kg | 2.900 | 3.090 | 3.090 | 3.090 | 2.934 |
  | 무게중심 높이 m | 0.450 | 0.382 | 0.365 | 0.253 | 0.201 |
  | 기울임 관성 kg·m² | 0.1229 | 0.3179 | 0.2881 | 0.1714 | 0.0867 |
  | 짐벌 최대 각가속도 rad/s² | 21.65 | 7.57 | 7.97 | 9.27 | 13.80 |
  | 추력/무게 | 1.41 | 1.32 | 1.32 | 1.32 | 1.39 |
  | 정적 전복각 ° | 17.8 | 20.1 | 20.8 | 26.6 | 30.4 |

  시뮬 가정(팔 0.45 m 에 관성 0.12)은 어떤 배치로도 안 나옴 — 0.8 kg 쯤 되는 팬·짐벌이 0.45 m 아래 있으면 그것만으로 0.16.
- **모델을 따라가는 것 / 안 따라가는 것**(코드 확인): 기울기 루프와 추력은 `v.mass`, `v.inertia`, `v.engine_offset` 을 곱해 쓰므로 모델이 바뀌면 같이 바뀐다(`pid.py`, `mpc.py`).
  `RcsWrapper`·`RollPIDWrapper` 의 게인은 N, N·m 절대값이라 따라가지 않는다. 평가의 기체 흔들기는 hard 에서 질량·팔 길이 ±15%, 관성은 안 흔든다.
- 배치 3개 × `actuator_rcs_tuned` × 300회는 다음 항목(21:52).

## 2026-12-29 21:52 (KST) — 배치별 합격률(같은 튜닝 제어기)

- 조건: MuJoCo, 위치+속도 센서, 시드 0–299, 6 시나리오 × 300, `actuator_rcs_tuned` 게인 그대로, 제어기는 바뀐 모델을 읽음. 21:33–21:52 충전기 연결 상태.
- **합계 /1800**: 시뮬 가정 기체 1722 (95.7%) · 그린 그대로 **1685 (93.6%)** · 배터리 아래 **1749 (97.2%)** · 짧은 배치 **1783 (99.1%)**.
  - hard: 258 · 231 · 268 · 291. divert_hard: 268 · 267 · 286 · 295.
- **실패 유형**: 비행 중 자세 잃음(45° 초과) 0 · 70 · 27 · 0. 접지 OK 뒤 넘어짐 55 · 14 · 1 · 0.
  키 큰 배치는 짐벌 각가속도가 가정의 35%라 센 바람에서 자세를 잃고, 무게중심이 낮을수록 접지 뒤 넘어짐이 사라진다.
- **한계**: 제어기가 옛 모델을 쓰는 경우와 배치별 재튜닝은 재지 않음. 바람 힘은 배치와 무관(옆면적 0.045 m² 고정, 무게중심에 작용)이라 키 큰 배치에 유리하게 잡혀 있음. 부품은 대표값.
- 문서: `docs/2026-12-29_2152_v1_layout_model_function.md`. 결과 `out/eval_n300_layout_*.md`. 커밋 안 함.

<!-- 새 항목은 이 줄 위에 추가 -->
