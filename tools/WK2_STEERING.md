# Jeep Grand Cherokee WK2 (2020) — 스티어링 개선 정리

**Branch:** `wk2-fixes-release-mici` (krvista/openpilot)
**Head:** `9ab671e`. 기반은 sunnypilot `v2026.002.004` (`802cfde`)
**Fingerprint:** `JEEP_GRAND_CHEROKEE_2019` (flag `HIGHER_MIN_STEERING_SPEED`)
**주행 로그:** `krvista/drivelog` 브랜치 `wk2-drivelog` (루트 `…0081`~`…00b5`, 빌드별 매핑은 [부록 A](#부록-a-루트--빌드-매핑))
**작성일:** 2026-12-13

---

## 대상 플랫폼

* 2020 Jeep Grand Cherokee WK2 한 대가 대상입니다. 모든 튜닝과 근거는 이 차의 주행 로그에서 나왔습니다.
* 차량 측(opendbc) 변경은 대부분 `carFingerprint == JEEP_GRAND_CHEROKEE_2019`이거나 `HIGHER_MIN_STEERING_SPEED` 플래그일 때만 동작합니다.
  * 예외: `steeringPressed` 5-frame debounce(7083767)는 Chrysler 전체에 적용됩니다.
  * 예외: no-override wind-down(`wind_down()`, 7083767 / 8b5f644)은 Chrysler 전체 플랫폼에 적용됩니다. 47.6 km/h 미만 즉시 cut(7fecd66)만 `HIGHER_MIN_STEERING_SPEED` 한정입니다.
* controls/modeld 측: 손 처리(`'chrysler'` brand 상수)와 저속 lateral(`chrysler`이고 `minSteerSpeed > 10`)은 brand로, 모델 look-ahead는 fingerprint 테이블로 제한됩니다. curve centering, curve exit lead, 적응형 CameraOffset은 brand 조건이 없고 `wk2_toggles` 파일로만 끕니다([토글](#토글-wk2_toggles) 참조). NNLC 전용 PID(1860cbf)와 LagdToggle 수정(80d37ac)은 모든 차량에 적용됩니다.
* Chrysler 조향 한계(바꿀 수 없는 조건):
  * STEER_MAX 261, 50 Hz(STEER_STEP 2), panda `max_rate_up/down 3`, `max_torque_error 80`, `max_rt_delta 112`.
  * EPS의 기본 조향 진입 속도는 `minSteerSpeed` 17.5 m/s(63 km/h)입니다. 그 아래는 `LowSpeedReengage`가 hold/entry 속도를 탐색해 조향을 유지합니다(D.2 참조).
  * 약 47.4 km/h 아래에서 torque가 약 0.7 s 이상 남아 있으면 EPS가 **영구** LKAS fault를 띄웁니다.

## 배경

이 차는 커브에서 횡가속 요구가 크고 EPS 반응이 둔합니다. stock sunnypilot(802cfde)으로 탔을 때 운전자가 지적한 문제는 다음과 같습니다.

| 시점 | 운전자 피드백 |
|---|---|
| 초기 | 커브에서 안쪽으로 파고듦. 손을 얹어도 저항함. 저속(63 km/h 미만)에서 조향이 끊김. 저속 알림 chime이 반복됨 |
| 47aaed7 / f829f23 주행 후 | "오버슈팅 했다가 핸들을 풀었다가 반복", "핸들 푸는 타이밍이 살짝 늦음", "오른쪽 차선에 너무 붙음(터널 같은 거의 직선)" |
| 이번 세션 | 흔들림을 줄이면서 꺾고 푸는 속도 최적화, 센터가 계속 안 맞으면 적응형으로 조정 |

개선 방향은 세 가지였습니다.

1. **차량 한계 안에서 응답을 빠르게** (토크 해제 속도, wind-down)
2. **모델이 낸 경로를 운전자 습관에 맞게 다듬기** (curve centering, exit lead, CameraOffset)
3. **운전자 개입을 존중** (손 처리, 양보)

모델 자체의 입력(look-ahead)을 건드리는 방식은 실주행에서 흔들림을 키워서 끔.

---

## 측정된 현재 상태 (주행 로그 a6–b3, 이번 세션 분석)

**대상 루트:** 47aaed7 `a6 a7 a8 aa ab ac ad`, f829f23 `ae af b0 b1 b2 b3` (13 루트, 350 세그먼트). 전부 기본 모델, `CameraOffset 0.07`, NNLC 1, LagdToggle 1.

### 안정성
* 영구 LKAS fault: **0건**. 7fecd66의 47.6 km/h cut이 효과를 냈습니다.
* 일시 fault: 1건(a7 seg 11, lateral off 상태).

### 커브 탈출 (핸들 푸는 타이밍)
| 지표 | 값 | 비고 |
|---|---|---|
| 탈출 시 유지 토크 | full scale의 0.49 (중앙값) | 3 units / 20 ms 해제 속도가 병목 |
| 요청 대비 적용 토크 지연 | 0.22 s (로그), 0.28 s (replay) | down rate 6/8/12에서 replay 지연 0.06/0.02/0.01 s |
| 모델 대비 차량 횡가속 지연 (ae-b3 커브 탈출 25건) | op **0.31 s**, 수동 0.12 s | 4232f50 근거. 아래 피팅 값과는 측정 방법이 다름 |
| EPS 단일 frame cut | 256 → 0 허용 | fault 없음 |
| 실차 전이 지연 (모델 요청 대비, 피팅) | 진입 0.48 s, 탈출 0.24 s | 시뮬(진입 0.66 s, 탈출 0.06 s)보다 탈출이 느림 |

### 오버슈트 / 출렁임
* 원인은 계단형 stick-slip과, 상승·하강 모두 rate 제한에 걸리는 토크입니다.
* 컨트롤러 gain은 1 미만이라, 요청 대비 진짜 오버슈트는 아닙니다.
* f829f23이 63–80 km/h에서 추종이 더 좋습니다.

### 오른쪽 차선 쏠림
* 전체적으로 op는 수동 운전보다 오른쪽 선에 덜 붙습니다. 오른쪽 선까지 1.1 m 미만인 시간이 op 2%, 수동 6–10%.
* 다만 **특정 터널에서 빌드와 상관없이 반복**됩니다.

| 위치 | 루트 | 모델 프레임 오른쪽 치우침 | 오른쪽 선까지 |
|---|---|---|---|
| 37.36N 127.063E 북행 터널 | a4 seg 18 / a8 seg 3 | +0.25 / +0.29 m | 1.28–1.30 m |
| 37.33N 127.104E 터널 | b3 seg 3 | +0.18–0.21 m | 1.19 m |

### 2d37b43 실차 확인 (루트 b4·b5, 1.44 h / 80.9 km, 조향 0.93 h)
| 항목 | 2d37b43 | f829f23 | 47aaed7 |
|---|---|---|---|
| EPS 일시/영구 fault | 0 / 0 | | |
| 토크 떨림 hf_run (0.4-3 Hz, 활성 구간) | **2.97** | 4.25 | 4.30 |
| 커브 중 토크 떨림 | **3.10** | 4.98 | 3.87 |
| 추종 오차 rms, \|모델 횡가속\| ≥ 0.15 m/s² | 0.082 | 0.102 | 0.084 |
| 커브 탈출 지연 (손 뗀 상태, 모델 대비 차량) | **0.11 s** (n=8) | 0.31 s | 0.32 s |
| 운전자 토크 ≥120 시작 / 조향 시간 | **596/h** | 768/h | 1634/h |
| 토크 포화 시간 | 0.33% | 0.18% | 0.14% |

* 포화 증가는 52-70 km/h에서 2-3 m/s²를 요구한 급커브(EPS 토크 한계)입니다.
* 47.6 km/h 미만 lateral 0회, 저속 해제는 감속에 따라 49-56 km/h. 프로세스 사망·locationd 오류 0건, modeld 프레임 드롭은 시동 직후만.
* 적응형 CameraOffset 결과는 C.6을 보십시오.

### 오피셜 릴리즈(802cfde) vs 현재 (같은 로그, 같은 plant, f829f23 32 세그먼트 폐루프 시뮬)
| 지표 | official | 현재 (down 3) | 현재 (down 8) |
|---|---|---|---|
| 모델 대비 오차 (m/s²) | 0.199 | 0.195 | 0.192 |
| 탈출 과회전 (모델 대비) | 0.144 | 0.131 | 0.128 |
| 토크 포화 | 1.2% | 0.2% | 0.2% |
| 고주파 토크 (0.4–3 Hz) | 9.36 | 7.99 | 8.24 |
| 커브 조향 속도 p50 / p95 (deg/s) | 0.66 / 4.93 | 0.72 / 4.96 | 0.73 / 4.96 |

* official은 직선에서 0.07 m 더 오른쪽에 섭니다. stock 모델 경로에 CameraOffset이 적용되지 않기 때문입니다.
* official에는 curve centering이 없습니다. 예전 no-centering 로그에서 커브 안쪽 0.20–0.32 m였고, 지금은 0.09–0.13 m입니다.
* 최근 빌드에서 "늦게 푼다"고 느낀 주된 이유는 look-ahead를 끈 것(cc723c8)으로 봅니다.
  * 탈출 hold가 0.5를 넘는 경우의 지연: d2ed7f5 0.0 s, 47aaed7 0.65 s.

---

## 문제 → 대응 요약

| # | 문제 | 근거 | 대응 | 커밋 | 상태 |
|---|---|---|---|---|---|
| P1 | 커브에서 plan이 안쪽으로 파고듦 | 3a–4d: 0.6–1.0 m/s²에서 0.17 m, 1.0–1.5에서 0.21–0.32 m 안쪽 | curve centering (GAIN 2.0) | 015df45 | ✅ 51–5b: 0.29 → 0.12 m |
| P2 | 손만 얹어도 컨트롤러가 버팀 / 반대로 힘을 뺌 | 5f–69: 시간당 onset 1,780회, 81%가 0.1 s 미만 | steeringPressed debounce, 손 토크 integrator hold, 눌림 시 error 90% | 7083767, 015df45 | ✅ |
| P3 | 커브 중 운전자가 안쪽으로 꺾을 때 centering이 반대로 밈 | 125회 press, 중앙값 0.09 m/s² | centering 운전자 양보 | f829f23 | ✅ replay 0.109 → 0.025 |
| P4 | 63 km/h 미만에서 조향 끊김 | minSteerSpeed 17.5 m/s | 저속 hold / 재진입 | 7083767, 015df45 | ✅ |
| P5 | 저속에서 lateral 종료 후 영구 LKAS fault | a4 seg 37: 41.8 km/h에서 114 units 남음 | 47.6 km/h 미만 즉시 cut, hold 하한 상향 | 7fecd66 | ✅ 이후 0건 |
| P6 | 저속 알림 chime 반복 | 2.6 h에 219회 | 한 번만 울림, 실제 하강 후에만 | d9edd63, 47aaed7 | ✅ |
| P7 | NNLC가 sunnypilot dev와 다른 PID, v0 컨트롤러 | 커밋 근거 | NNLC 전용 PID, v1 torque 위에서 실행 | 1860cbf, 9fd4179 | ✅ |
| P8 | Live Learning Steer Delay OFF가 실제로는 학습값 사용 | 코드 | OFF = 고정 지연 | 80d37ac | ✅ |
| P9 | 핸들 푸는 타이밍 늦음 | 0.22 s 토크 지연, 차량 0.31 s vs 수동 0.12 s | down rate 3 → 8 | 4232f50 | 🔄 실차 검증 대기 |
| P10 | 핸들 푸는 타이밍 (경로 측) | 시뮬 탈출 안쪽 0.051 m | exit lead 0.1 → 0.2 s | 9ab671e | 🔄 실차 검증 대기 |
| P11 | 모델 look-ahead가 흔들림을 키움 | d2ed7f5 커브 weave 0.25 vs 0.08–0.15 | look-ahead 끔 | cc723c8 (9ab671e에서 유지 결정) | ✅ |
| P12 | 터널 등 특정 구간에서 오른쪽 쏠림 | +0.18–0.29 m, 오른쪽 선까지 1.19–1.30 m | 적응형 CameraOffset, 상한 0.28 · 학습 폭 2.5 m | 86a0dc5, 후속 | 🔄 b4·b5에서 작동 확인(직선 중앙값 CameraOffset 선과 일치), 37.37N 터널은 상한에 걸려 −0.14 m |

---

## A. 차량 / CAN (opendbc chrysler · panda · car_specific)

대상: 2020 Jeep Grand Cherokee WK2, fingerprint `JEEP_GRAND_CHEROKEE_2019`, flag `HIGHER_MIN_STEERING_SPEED`. 범위는 `802cfde..9ab671e`의 차량/CAN 측 변경입니다. 이 영역에는 토글이 없습니다. 아래 변경은 fingerprint나 flag 조건으로 항상 적용됩니다. 저역 hold 자체(`LowSpeedReengage`)는 controls 쪽 토글이라 다른 섹션에서 다룹니다.

### A.1 현재 상수값 (HEAD 기준)

| 항목 | 값 | 위치 | 변경 여부 |
|---|---|---|---|
| `STEER_STEP` | 2 (50 Hz) | `opendbc_repo/opendbc/car/chrysler/values.py` `CarControllerParams` | 기존 |
| `STEER_MAX` | 261 ("higher than this faults the EPS") | 동 | 기존 |
| `STEER_DELTA_UP` | 3 / 20 ms | 동 | 기존 |
| `STEER_DELTA_DOWN` | WK2: **8** / 20 ms. 그 외 non-RAM/non-CUSW: 3 | 동 | **4232f50에서 3에서 8로** |
| `STEER_ERROR_MAX` | 80 | 동 | 기존 |
| `STEER_THRESHOLD` | 120 | `values.py` | 기존 |
| steeringPressed debounce | 5 frames (`update_steering_pressed(..., 5)`) | `carstate.py` | **7083767 신규** |
| `minSteerSpeed` | 17.5 m/s (63 km/h) | `interface.py` | 기존 |
| `steerActuatorDelay` (WK2) | 0.2 | `interface.py` | 기존 |
| LKAS bit 하강 조건 | minSteerSpeed 이하에서 `CC.latActive`이면 올림. 아니면 `vEgo < minSteerSpeed - 3.5` 이고 `apply_torque_last == 0`일 때만 내림 (이전에는 `- 3.0`, torque 조건 없음) | `carcontroller.py` | **7083767** |
| LKAS 재상승 lockout | `frame - last_lkas_falling_edge > 200` (2 s) | `carcontroller.py` | 기존 |
| `LOW_SPEED_TORQUE_CUT` | 47.6 / 3.6 m/s | `carcontroller.py` | **7fecd66 신규** |
| torque params `JEEP_GRAND_CHEROKEE_2019` | `[1.95, 1.289689569171081, 0.175]` (이전 `[2.30972, 1.289689569171081, 0.117048]`) | `opendbc_repo/opendbc/car/torque_data/params.toml` | **7083767** |
| panda `CHRYSLER_STEERING_LIMITS` | `max_torque 261`, `max_rt_delta 112`, `max_rate_up 3`, `max_rate_down 3`, `max_torque_error 80`, `TorqueMotorLimited` | `opendbc_repo/opendbc/safety/modes/chrysler.h` | **변경 없음** |
| panda `MAX_RT_INTERVAL` | 250000 us | `safety/declarations.h` | 기존 |

### A.2 변경별 상세

| # | 변경 | 문제(증상) | 근거(측정치, 루트) | 변경 내용 | 파일 | 커밋 | 테스트 | 상태·남은 검증 |
|---|---|---|---|---|---|---|---|---|
| A | steeringPressed debounce | 손이 핸들에 놓여 있기만 해도 column torque가 임계값 120 바로 아래를 오갑니다. 짧은 steeringPressed가 반복될 때마다 integrator가 멈추고 torque controller의 release blend가 다시 시작됐습니다. | drivelog 5f-69: 시간당 onset 1,780회, 그중 81%가 0.1 s 미만, peak 약 131(임계 120 대비). curve 시간의 26% 동안 error term이 약해짐. 적용 후 약 480회/h(-77%). 0.5 s를 넘는 press는 모두 유지됨. | 변경 전 `abs(steeringTorque) > 120`, 변경 후 `update_steering_pressed(..., 5)` (Hyundai 방식 카운터, 0..11로 clip, 5 초과일 때 True). 주석 기준 양방향 5 frames(50 ms)를 걸러내며, 실제 press는 50 ms 늦게 잡힘. | `opendbc_repo/opendbc/car/chrysler/carstate.py` | 7083767 | 전용 테스트 없음 | 적용됨. 모든 Chrysler 플랫폼에 적용됩니다(WK2 한정 아님). override 판정이 50 ms 늦어지는 것의 체감 영향은 따로 검증하지 않았습니다(추정: 무시 가능 수준). |
| B | LKAS control bit: 저속 lateral용 | controls(`low_speed_reengage`)가 minSteerSpeed 아래에서 lateral을 유지하거나 재진입시키는데, 기존 bit 로직(`vEgo < minSteerSpeed - 3.0`이면 내림)이 이와 맞지 않았습니다. | 코드 주석(`carcontroller.py`): 50-63 km/h에서 bit가 올라가 있고 torque가 없는 상태는 기존부터 있던 동작(long-standing behaviour)입니다. | `HIGHER_MIN_STEERING_SPEED`이면서 `vEgo`가 minSteerSpeed 이하일 때(`NO_MIN_STEERING_SPEED`/RAM_DT 분기가 우선), `CC.latActive`이면 bit를 올립니다. 그렇지 않으면 `vEgo < minSteerSpeed - 3.5` **이고** `apply_torque_last == 0`일 때만 내립니다. 하강 후 200 frame lockout은 그대로입니다. | `carcontroller.py` | 7083767 | 전용 테스트 없음. `test_chrysler_wind_down.py`의 `ramp_up` 헬퍼가 2 s lockout을 지난 뒤 torque > 100 도달을 assert | 적용됨 |
| C | no-override wind-down | lateral이 override 없이 끝날 때(예: 저속 hold 하한 아래로 떨어짐) torque가 한 번에 0으로 잘렸습니다. | 측정치 없음. 코드 주석: temporary LKAS fault 중에는 ramp가 fault를 연장시킬 뿐이라 wind-down 제외(WK2의 override로 유발된 fault에서 관찰). | `lkas_active`/`lkas_control_bit`이 꺼질 때 다음 조건을 모두 만족하면 `STEER_DELTA_DOWN` 단위로 0까지 줄입니다(`wind_down()`): `lateral_allowed` = `CC.enabled or CC_SP.mads.enabled`, `lkas_control_bit`, `not steeringPressed`, `not steerFaultTemporary`, `apply_torque_last != 0`. 운전자 press나 temporary EPS fault가 있으면 즉시 0입니다. | `carcontroller.py` | 7083767, 8b5f644(`lateral_allowed` 조건) | `test_chrysler_wind_down.py::test_winds_down_while_mads_still_engaged` | 적용됨 |
| C' | 완전 disengage 시 즉시 cut | 완전 disengage 뒤에는 panda가 controls를 허용하지 않아 0이 아닌 torque frame을 모두 차단합니다(`!(controls_allowed \|\| controls_allowed_lateral) && desired_torque != 0` → violation). 이 상태에서 wind-down을 하면 차단된 frame이 나옵니다. | non-lateral audit에서 발견(8b5f644, 측정치 없음) | wind-down은 openpilot이나 MADS가 아직 engaged일 때만 실행합니다. 그 외에는 0. | `carcontroller.py` | 8b5f644 | `test_chrysler_wind_down.py::test_cuts_at_once_after_a_full_disengage` | 적용됨 |
| D | 47.6 km/h 아래 torque 즉시 cut | 약 47.4 km/h 아래에서 torque가 오래 남아 있으면 EPS가 **영구** LKAS fault를 띄웁니다. | drivelog a4 (d2ed7f5c5) seg 37: 55 km/h 우측 커브에서 full torque(-261), ACC off, 제동 -1.5..-2 m/s^2. 47.9 km/h 하한에서 lateral 종료 후 3 units / 20 ms로 wind-down(full scale에서 1.74 s), LKAS bit 상승 상태. 0.96 s 뒤 41.8 km/h, 114 units가 남은 상태에서 permanent fault(lateral 14.6분 상실). EPS 한계는 약 47.4 km/h 아래에서 torque 약 0.7 s (drivelog 95-97). | wind-down 중 `vEgo < LOW_SPEED_TORQUE_CUT`(47.6 km/h)이면 0으로 즉시 cut. `HIGHER_MIN_STEERING_SPEED`일 때만 적용(그 외 `cut_speed = 0.`). controls 쪽에서도 hold 중 하한을 `max(hold_floor, min(WIND_DOWN_DONE_SPEED + max(-aEgo, 0) * abs(applied_torque) / WIND_DOWN_RATE, minSteerSpeed), 0.3)`로 올려 47.6 km/h 위에서 wind-down이 끝나게 했습니다(감속 시에만 반영; 커밋 메시지 표기는 `\|aEgo\|`). `WIND_DOWN_DONE_SPEED = 47.6 / 3.6`, `WIND_DOWN_RATE = 150. / 261.`(full scale/s). 진입(entry)은 변경 없음. | `carcontroller.py`, `selfdrive/controls/lib/low_speed_reengage.py`, `selfdrive/controls/controlsd.py` | 7fecd66 | `selfdrive/controls/tests/test_low_speed_reengage.py`(controls 쪽, +21줄). carcontroller 쪽 cut 전용 테스트 없음 | 적용됨. I-M 구간 replay(minSteerSpeed 아래에서 lateral이 끝난 209건): 기존 로직은 15건에서 47.4 km/h 아래 torque가 0.5 s 넘게 남음(최대 1.59 s), 새 로직은 전부 0 s. 76건은 lateral이 더 일찍 끝남. 47.6 km/h에서 남는 cut은 보통 4-8 units, 최대 49. 실차에서 재발 여부를 계속 모니터링해야 합니다. |
| E | WK2 unwind 3에서 8 / 20 ms | curve exit에서 커브 중 유지하던 torque(f829f23 기준 full scale의 중앙값 0.49)가 3 units/frame으로 빠지는 데 1-2 s가 걸렸습니다. | drivelog ae-b3, curve exit 25건: 요청 후 0.22 s에 적용 torque가 hold의 절반에 도달. 차량 횡가속이 model보다 0.31 s 늦음(수동 운전 시 0.12 s). 기록된 요청을 replay하면 지연이 3 units에서 0.28 s, 8 units에서 0.02 s. ae-b3에서 EPS가 256 → 0 단일 frame cut을 fault 없이 받아냄. Down jerk = 0.77 * MAX_LAT_ACCEL_MEASURED(1.95) / 0.5 s = 3.0 m/s^3 (ISO 한계 5.0). | WK2만 `STEER_DELTA_DOWN = 8`. 0을 넘어 부호가 바뀌는 구간은 `apply_dist_to_meas_limits`가 `STEER_DELTA_UP`(3)으로 계속 제한합니다. 다른 Chrysler 플랫폼은 그대로입니다. full scale 261 기준 wind-down은 1.74 s에서 약 0.65 s(400 units/s)로 줄어듭니다(계산값). 저속 hold 하한 계산은 의도적으로 예전 rate(`WIND_DOWN_RATE = 150. / 261.`, 7fecd66에서 도입)를 그대로 써서, 코드 주석 기준 "~2.7x the time to spare" 여유를 둡니다. | `values.py`, `low_speed_reengage.py`(4232f50에서는 주석만 수정, 상수 변경 없음) | 4232f50 | `selfdrive/car/tests/test_chrysler_unwind.py`: (3, 8, 261) 확인, 타 차종(`JEEP_GRAND_CHEROKEE`, `CHRYSLER_PACIFICA_2020`, `CHRYSLER_PACIFICA_2018`)은 (3, 3) 유지. `apply_meas_steer_torque_limits(0,200,200)=192`, `(0,-200,-200)=-192`, `(-100,5,5)=-3`, `(261,100,100)=103`. carcontroller에서 2 frame에 -8 확인. | 적용됨. 실차에서 8 units 연속 unwind 중 EPS fault가 없는지 장기 로그로 확인해야 합니다. curve exit lag 개선(0.31 s 대비)의 실주행 측정도 아직 남아 있습니다. |
| F | torque seed | 기존 seed `[2.30972, 1.289689569171081, 0.117048]` | 주석: "provisional seed from live convergence; UNVERIFIED vs co-steer bias" | `[1.95, 1.289689569171081, 0.175]` (LAT_ACCEL_FACTOR, MAX_LAT_ACCEL_MEASURED, FRICTION) | `opendbc_repo/opendbc/car/torque_data/params.toml` | 7083767 | 없음 | 커밋 메시지: live torque params를 쓸 때만 사용되며 WK2는 이를 쓰지 않고 NNLC로 동작합니다. NNLC/v1 경로가 이 값을 참조하는지는 controls 섹션에서 확인이 필요합니다(추정: 영향 제한적). 주석이 UNVERIFIED이므로 검증이 남아 있습니다. 4232f50의 jerk 계산에 쓰인 "MAX_LAT_ACCEL_MEASURED (1.95)"는 이 파일의 2번째 값(1.2897)이 아니라 1번째 값(LAT_ACCEL_FACTOR)과 같은 수치입니다. 문서화할 때 표기를 확인해야 합니다. |
| G | belowSteerSpeed 알림(car_specific) | 업스트림은 선점된 알림이 끝날 때마다 chime과 함께 알림을 다시 띄웠습니다. | drivelog 5df4f4a: 주행 2.6 h 동안 chime 219회, 63 km/h에 한 번도 도달하지 않은 43분 시내 주행에서 64회. drivelog 8f-9b: 주행 1시간당 16회, 40-65 km/h 구간에서는 시간당 56-60회. 120 s cooldown으로 약 45% 억제. drivelog a4 (d2ed7f5c5): 20 km/h에서 5 s 동안 3회, 44 km/h에서 1.2 s 동안 2회. | `BELOW_STEER_SPEED_ALERT_DELAY = 1.`, `BELOW_STEER_SPEED_CHIME_COOLDOWN = 120.`, `BELOW_STEER_SPEED_CHIME_SECONDS = 0.5`, `BELOW_STEER_SPEED_DROP_SECONDS = 3.`. 조건이 1 s 지속된 뒤 표시. `latActive` 중이거나 main cruise가 켜지는 순간 re-arm. standstill은 카운트하지 않음. chime은 직전 3 s 안에 lateral이 활성이었고(실제 drop) 마지막 chime 후 120 s가 지났을 때만, episode 첫 0.5 s에만 울림. 나머지는 `belowSteerSpeedSilent`(RAM_DT 제외, 8b5f644). 텍스트는 steering이 가능해질 때까지 유지(8b5f644, 이전에는 5 s). | `selfdrive/car/car_specific.py` | d9edd63, 47aaed7, 8b5f644 | `selfdrive/car/tests/test_chrysler_low_speed_alert.py` (`test_waits_then_shows_once_per_episode`, `test_chime_cooldown`, `test_no_chime_without_a_real_drop`, `test_standstill_does_not_count`, `test_alert_text_names_the_resume_speed`) | 적용됨. 조향 동작 자체에는 영향이 없고 HMI만 바뀝니다. |

### A.3 panda safety 확인: "0 쪽으로 줄이는 건 rate 제한이 없다"

panda safety 코드는 변경하지 않았습니다. `chrysler.h`의 `CHRYSLER_STEERING_LIMITS`는 `max_rate_down 3` 그대로이고 WK2 전용 분기도 없습니다. 그래도 `STEER_DELTA_DOWN = 8`이 허용되는 이유를 `safety/lateral.h`의 `dist_to_meas_check`(TorqueMotorLimited)에서 확인했습니다.

```c
int highest_allowed_rl = SAFETY_MAX(val_last, 0) + MAX_RATE_UP;
int lowest_allowed_rl  = SAFETY_MIN(val_last, 0) - MAX_RATE_UP;
int highest_allowed = SAFETY_MIN(highest_allowed_rl, SAFETY_MAX(val_last - MAX_RATE_DOWN, SAFETY_MAX(val_meas->max, 0) + MAX_ERROR));
int lowest_allowed  = SAFETY_MAX(lowest_allowed_rl,  SAFETY_MIN(val_last + MAX_RATE_DOWN, SAFETY_MIN(val_meas->min, 0) - MAX_ERROR));
```

- `val_last > 0`이면 `lowest_allowed = max(-MAX_RATE_UP, …) = -3`입니다. 즉 양의 torque에서 0까지는 한 frame에 얼마든지 줄일 수 있습니다. 0을 넘어 음수로 가는 것만 `max_rate_up`(3)으로 제한됩니다.
- `MAX_RATE_DOWN`은 상한 쪽에만 들어갑니다. 명령이 측정값 + `MAX_ERROR`(80)를 넘었을 때 "최소 3씩은 0 쪽으로 내려가라"는 강제 조건이고, 감소 속도의 상한은 아닙니다.
- `rt_torque_rate_limit_check`도 `SAFETY_MIN(val_last,0) - 112` 형태라서 0 쪽 감소는 제한하지 않습니다.
- 커밋 4232f50 기록: 255 → 247 허용, 255 → 0 허용, 3 → -5 차단. Python 측 `apply_dist_to_meas_limits`(`max(val_last - STEER_DELTA_DOWN, -STEER_DELTA_UP)`)와 일치합니다.
- 같은 원리로 D의 47.6 km/h 즉시 cut과 운전자 override 시 즉시 cut도 panda와 충돌하지 않습니다.
- 예외는 C'입니다. `controls_allowed`와 `controls_allowed_lateral`이 둘 다 false이면 0이 아닌 torque가 모두 violation이므로 즉시 cut이 필수입니다.

### A.4 남은 검증 / 주의

- 테스트는 아래 '테스트' 절의 명령으로 전부 통과(9ab671e, 96개).
- E(8 units)는 실차에서 EPS fault 발생 여부와 curve exit lag(0.31 s에서 수동 운전 수준 0.12 s 근처)를 실주행 로그로 재측정해야 합니다.
- D는 permanent LKAS fault가 재발하지 않는지 장기 모니터링이 필요합니다. replay 기준 잔여 cut은 최대 49 units입니다.
- F(torque seed)는 UNVERIFIED 상태이고, NNLC 경로에서 실제로 쓰이는지 확인이 필요합니다.
- A(debounce)는 모든 Chrysler 차종에 적용되는 변경입니다.

커밋: 7083767, 7fecd66, 4232f50, 8b5f644 (+ 알림 d9edd63, 47aaed7)
파일: /home/user/openpilot/opendbc_repo/opendbc/car/chrysler/carcontroller.py, /home/user/openpilot/opendbc_repo/opendbc/car/chrysler/carstate.py, /home/user/openpilot/opendbc_repo/opendbc/car/chrysler/values.py, /home/user/openpilot/opendbc_repo/opendbc/car/chrysler/interface.py, /home/user/openpilot/opendbc_repo/opendbc/car/torque_data/params.toml, /home/user/openpilot/opendbc_repo/opendbc/safety/modes/chrysler.h, /home/user/openpilot/opendbc_repo/opendbc/safety/lateral.h, /home/user/openpilot/selfdrive/car/car_specific.py, /home/user/openpilot/selfdrive/controls/lib/low_speed_reengage.py, /home/user/openpilot/selfdrive/controls/tests/test_low_speed_reengage.py, /home/user/openpilot/selfdrive/car/tests/test_chrysler_unwind.py, /home/user/openpilot/selfdrive/car/tests/test_chrysler_wind_down.py, /home/user/openpilot/selfdrive/car/tests/test_chrysler_low_speed_alert.py

---

## B. 횡제어기 (손 처리 · NNLC · torque · lat delay)

대상: `selfdrive/controls/lib/latcontrol.py`, `latcontrol_torque.py`(v1), `sunnypilot/selfdrive/controls/lib/{latcontrol_torque_v0.py, latcontrol_torque_ext.py, latcontrol_torque_ext_base.py, nnlc/nnlc.py}`, `sunnypilot/selfdrive/controls/controlsd_ext.py`, `selfdrive/locationd/torqued.py`, `sunnypilot/livedelay/helpers.py`, `opendbc_repo/opendbc/car/chrysler/carstate.py`, `opendbc_repo/opendbc/car/torque_data/params.toml`
범위: `802cfde..9ab671e`, 차량 `JEEP_GRAND_CHEROKEE_2019`(WK2). 이 영역의 핵심 커밋은 `015df45`(squash), `1860cbf`, `9fd4179`, `80d37ac`, `8b5f644`(torqued 부분), `7083767`(opendbc 쪽: steeringPressed debounce와 torque seed)이다.

> 테스트는 아래 '테스트' 절의 명령으로 전부 통과(9ab671e, 96개).

### B.0 현재 동작 요약 (HEAD 기준, WK2 + NNLC ON)

| 항목 | 값 |
|---|---|
| 베이스 torque 컨트롤러 | NNLC ON이면 **v1** (upstream `LatControlTorque`). `EnforceTorqueControl`/`TorqueControlTune` 값과 관계없음 (`NNLC_TORQUE_V1`) |
| NNLC PID | NNLC 전용 torque-space PID: `KI = 0.3`, P는 베이스의 speed schedule(v1: `KP_INTERP = [250,120,65,30,11.5,5.5,3.5,2.0,0.8]` @ `INTERP_SPEEDS = [1,1.5,2.0,3.0,5,7.5,10,15,30]` m/s), 출력 한계 ±`steer_max`(1.0) |
| NNLC integrator 초기값 | `NNLC_INTEGRATOR_SEED['JEEP_GRAND_CHEROKEE_2019'] = 0.12` (controlsd 프로세스당 1회) |
| 손 토크 integrator hold | `DRIVER_TORQUE_INTEGRATOR_HOLD = {'chrysler': 40.}` (`steeringPressed` 임계 120보다 낮음) |
| 눌림 중 error term | `PRESS_YIELD_BRANDS = ('chrysler',)`, `PRESS_BLEND_SECONDS = 0.3`, `PRESS_YIELD_FLOOR = {'chrysler': 0.9}` |
| 놓은 뒤 복귀 | `RELEASE_BLEND_SECONDS = 0.4` (복귀 속도 초당 1/0.4) |
| 손 얹음(120 미만)에 따른 yield | `HAND_YIELD = {}` (메커니즘만 남기고 WK2는 사용 안 함), `HAND_TORQUE_TAU = 0.05` s |
| feedforward | 양보하지 않음. friction FF와 NN 입력 중 **tracking-error 부분만** error term과 같은 비율로 양보 |
| torqued 학습 제외 | `DRIVER_TORQUE_LEARN_MAX = 40.` (Chrysler만) |
| lat delay | `LagdToggle` ON이면 lagd 실시간 값(`liveDelay.lateralDelay`), OFF이면 `LagdValueCache` = `steerActuatorDelay + LagdToggleDelay` |
| torque params (params.toml) | `[1.95, 1.289689569171081, 0.175]` (공식값 `[2.30972, 1.289689569171081, 0.117048]`). Chrysler는 torqued `ALLOWED_CARS`에 없어 `useParams = False`이므로 이 값이 그대로 controls의 `torque_params`가 됨 |

### B.1 운전자 손 처리 (Driver hand handling) — 커밋 `015df45` (1-6은 `7083767`)

| # | 문제(증상) | 근거(측정치, 루트) | 변경 내용(상수·동작) | 파일 | 테스트 |
|---|---|---|---|---|---|
| 1-1 | 손을 핸들에 **얹기만 해도**(120 미만) integrator가 운전자 반대 방향으로 누적되고, 손을 떼면 차가 반대로 흔들림 | drivelog **5f-69**: 얹은 손 20-50, `steeringPressed`는 120에서야 켜짐. 손 토크가 integrator보다 1-2 s 앞섬, **corr 0.49**. 4.5 s hold마다 +4 units. 손을 떼면 반대로 **5-7 cm** 흔들림. 적용 후 corr **0.35 -> 0.06** (커밋 메시지) | `\|steeringTorque\| > 40`이면 `driver_steering(CS)`가 True가 되어 integrator를 freeze. v0, v1, NNLC 세 경로 모두 `freeze_integrator`에 `or driver_steering(CS)`를 추가. 40은 torqued가 이미 운전자 조향으로 보는 수준(코드 주석) | `latcontrol.py` (`DRIVER_TORQUE_INTEGRATOR_HOLD`, `driver_steering`), `latcontrol_torque.py`, `latcontrol_torque_v0.py`, `nnlc.py` (`update_output_torque`) | `test_driver_torque_holds_integrator` |
| 1-2 | 운전자가 **확실히 누르는 동안**(>120) P가 운전자에 맞서 토크를 키움 | drivelog **5f-7c** (23cf66e): 0.5 s 이상 누른 경우 integrator는 멈췄지만 P만으로 0.5 s 안에 반대 토크가 full scale의 **0.11-0.12**만큼 올라감(평균 **0.27-0.35**까지, 커브 눌림 9%는 끝에서 **> 0.8**). 포화 명령 시간의 **50-72%**가 "운전자가 커브 밖으로 빼는데 op가 full torque로 커브 안쪽" 상황 | `update_release_blend()`: 누르는 동안 error term weight를 초당 1/`PRESS_BLEND_SECONDS`(0.3 s) 속도로 `PRESS_YIELD_FLOOR`까지 낮춤. **WK2 = 0.9 (90%)** → 1에서 0.9까지 약 0.03 s(계산). 놓으면 그 값에서 초당 1/`RELEASE_BLEND_SECONDS`(0.4 s) 속도로 1로 복귀 → 0.9에서 약 0.04 s(계산). P 입력 = `error * release_blend`. FF는 모델 커브를 그대로 유지 | `latcontrol.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py`, `nnlc.py` | `test_press_yield_blend` |
| 1-2a | (이력) floor 0 → 0.9 | 0까지 양보(aa4fd98)했을 때 커브 눌림 1 s 시점 반대 토크 **0.30 -> 0.07** (full scale 대비). EPS가 약해서(최대 261) 소유자 판단으로 10%만 줄이기로 함. 그 감소분 대부분이 다시 돌아올 것으로 예상된다고 코드 주석에 적혀 있음("most of that is expected back") | `PRESS_YIELD_FLOOR = {'chrysler': 0.9}` (소유자 설정) | `latcontrol.py` | 위와 같음 |
| 1-3 | 놓는 순간 보정이 한 번에 full로 돌아와 토크가 튐 | WK2 drivelog: 놓은 뒤 300 ms 안의 요청 토크 step **p50 0.16, p90 0.52** (full scale 대비) | 놓은 뒤 weight를 초당 1/0.4로 복귀(0에서 시작하면 0.4 s ramp). Chrysler는 눌림 중 내려간 값(0.9)에서 복귀. **그 외 브랜드**는 누르는 동안 full(1)을 유지하고 놓는 순간 0에서 다시 시작해 0.4 s에 걸쳐 복귀 — 이 release ramp는 `802cfde`에 없던 것으로 이 fork에서 추가되었고, `update_release_blend()`가 v0/v1에서 브랜드 조건 없이 호출되므로 모든 브랜드에 적용됨(커밋 메시지의 "other brands keep sunnypilot behaviour"와 다름) | `latcontrol.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py` | `test_press_yield_blend` |
| 1-4 | P를 양보해도 **friction FF/NN의 error 입력**이 계속 운전자에 맞섬 | drivelog **8f-94** (1af62ef, NNLC): P를 완전히 양보해도 눌린 프레임의 **95-97%**에서 NN error 입력이 운전자 반대 방향으로 밀었음. 평균 full scale의 **0.134**(~35 units)로, 남은 반대 토크의 ~90% | `error_ff_blend()` = `release_blend`(Chrysler), 그 외 브랜드는 1. v1: `get_friction(error * error_ff_blend() + JERK_GAIN * desired_lateral_jerk, ...)`, v0: `get_friction(error * error_ff_blend(), ...)`. NNLC: `ff_friction_input = update_friction_input(setpoint, measurement, error_ff_blend())`를 NN에 넣음(jerk 항은 그대로) | `latcontrol.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py`, `latcontrol_torque_ext_base.py` (`update_friction_input(..., error_blend=1.0)`), `nnlc.py` | `test_friction_ff_error_yields_while_pressed`, `test_nnlc_ff_error_yields_while_pressed` |
| 1-5 | 손 얹음(120 미만)에 비례한 yield (검토 후 **사용 안 함**) | replay **8f-9b**, 60-120 band: 손에 맞서는 P **11.9 -> 8.3** units (100% off), **11.9 -> 11.2** (20% off). ACC off일 때 손은 \|drv\| **48-55**(median)에 머묾. press onset은 ACC off **35/min**, ACC on **4/min** | `HAND_YIELD: dict = {}` (WK2 없음, 소유자 판단). 메커니즘(`HAND_TORQUE_TAU = 0.05` s low-pass, 손 토크가 줄어들 때만 weight가 올라감)은 코드에 남아 있음 | `latcontrol.py` | `test_hand_torque_yield` |
| 1-6 (연관) | 120 근처 blip마다 integrator가 freeze되고 release blend가 재시작됨 | drivelog **5f-69**: onset **1,780/h**, 그중 **81%**가 0.1 s 미만, peak ~131 (임계 120). 커브 시간의 **26%** 동안 error term이 약해졌음. 적용 후 blip **-77%**, ~**480/h**(커밋 메시지), 0.5 s 이상 눌림은 모두 유지, 지연 50 ms | `steeringPressed = update_steering_pressed(\|steeringTorque\| > STEER_THRESHOLD(120), 5)` (5 frames = 50 ms 양방향 debounce) | `opendbc_repo/opendbc/car/chrysler/carstate.py` (커밋 `7083767`) | — |

토글: 없음(Chrysler 브랜드 상수로 동작). 상태: 적용 완료. 남은 검증: floor 0.9에서 실제로 반대 토크가 얼마나 다시 늘어나는지 실차 drivelog로 확인해야 함(주석에는 "most of that is expected back"이라는 예상만 있음). 비-Chrysler 브랜드에도 release ramp가 걸린다는 점은 의도 여부 확인 필요.

### B.2 NNLC 수정

| # | 문제(증상) | 근거 | 변경 내용 | 파일 | 커밋 | 테스트 |
|---|---|---|---|---|---|---|
| 2-1 | 시동 후 직진에서 처음 ~2분 동안 integrator가 우측 offset을 아직 갖고 있지 않아 운전자가 자주 개입 | drivelog **7e-9b**: 손을 뗀 warm 직진에서 필요한 토크는 roll을 NN과 같은 기울기로 따라감(필요 **0.048-0.066** vs NN f **0.059-0.065** per deg roll). 다만 NN보다 roll과 무관하게 **0.13-0.14** 오른쪽에 있었고 integrator가 그만큼 부담(i **+0.11..+0.16**, slope **-0.01/deg**). i가 0에서 시작해 ~2 min 걸림, 처음 60 s 눌림 비율 **15-18%** vs 이후 **5-8%** (G, I). 첫 engage 시 roll은 이미 수렴(1.5-3.5 deg). 0.12는 모든 그룹의 warm median보다 낮음 | `NNLC_INTEGRATOR_SEED = {'JEEP_GRAND_CHEROKEE_2019': 0.12}`. controlsd 프로세스에서 NNLC가 처음 돌 때 NNLC PID의 `i`에 한 번만 넣고 이후에는 reset하지 않음(`LatControl.reset`은 i를 건드리지 않음) | `nnlc.py` | `015df45` | `test_nnlc_integrator_seed` |
| 2-2 | NNLC가 손 hold, 눌림 양보, error FF 양보를 받지 않음 | 1-1 ~ 1-4와 같음 | `update_output_torque`: `freeze_integrator`에 `self.lac_torque.driver_steering(CS)` 추가, PID 입력 `error * lac_torque.release_blend`, NN 입력에 `error_ff_blend()` 적용 | `nnlc.py` | `015df45` | `test_nnlc_ff_error_yields_while_pressed` |
| 2-3 | **NNLC가 베이스 PID를 공유하는 버그**: integrator가 한 프레임에 두 번, 서로 다른 단위로 움직이고 출력이 ±latAccelFactor(**1.95**)로 잘림(±steer_max가 아니라) | 코드 분석(커밋 `1860cbf`) | 아래 3장 참고 | | `1860cbf` | |

### B.3 NNLC 전용 PID — 커밋 `1860cbf` (+ `cb9c24d` 주석 줄바꿈)

| 항목 | 내용 |
|---|---|
| 문제 | `LatControlTorqueExt.update()`가 `self._pid = pid`로 베이스 컨트롤러의 PID를 받아 썼다. 그 PID는 같은 프레임에 이미 lat-accel error로 업데이트된 상태라서 integrator가 **한 프레임에 두 번, 서로 다른 단위**로 움직였고, 출력 한계가 베이스 PID의 `set_limits(lateral_accel_from_torque(±steer_max))` = ±latAccelFactor(1.95)였다 |
| 변경 | `LatControlTorqueExtBase.__init__`: `PIDController(base_kp if base_kp is not None else KP, KI, pos_limit=steer_max, neg_limit=-steer_max, rate=1/dt)` (`KP = 1.0`, `KI = 0.3`; `base_kp` = 베이스 `pid._k_p`). 베이스 `pid`는 더 이상 건드리지 않음(`latcontrol_torque_ext.py`에서 `self._pid = pid` 제거). P는 베이스의 speed schedule을 그대로 씀(sunnypilot dev는 flat `KP 1.0`) |
| 로깅 | `logged_pid()`: NNLC가 출력을 낼 때 `controlsState` torqueState `p/i/d/f`는 NNLC PID 값. v0/v1 모두 `self.extension.logged_pid(self.pid)` 사용 |
| 근거 (WK2 closed-loop replay: 실제 컨트롤러 코드, drivelog **a2/a4**에서 fit한 plant, **24 segments**, plant gain ×0.7/1.0/1.3, +0.1 s delay) | 기존: tracking error **0.115 m/s²**, 0.4-3 Hz torque **6.39** / 전용 PID + flat P 1.0: **0.118**(+3%, 63-79 km/h에서 +7%), **5.78**(-10%) / **전용 PID + scheduled P(채택)**: **0.115**, **6.22**(-3%), torque rms **-9%**. 모든 plant 변형에서 순위가 같음. 적용 코드는 시뮬레이션 변형을 그대로 재현 |
| seed 재확인 | 전용 PID에서 직진 i median **0.121**이므로 0.12 유지 |
| 파일 | `latcontrol_torque_ext_base.py`, `latcontrol_torque_ext.py`, `nnlc.py`, `latcontrol_torque.py`, `latcontrol_torque_v0.py` |
| 테스트 | `selfdrive/controls/tests/test_latcontrol.py` 수정 (+15/-2) |
| 상태 | 적용 완료. replay 기반이며 실차 장기 검증 기록은 커밋에 없음 (추정) |

### B.4 WK2 NNLC를 v1 torque 컨트롤러 위에서 실행 — 커밋 `9fd4179`

| 항목 | 내용 |
|---|---|
| 변경 | `controlsd_ext.NNLC_TORQUE_V1 = {'JEEP_GRAND_CHEROKEE_2019'}`. `lateralTuning == 'torque'`이고 `NeuralNetworkLateralControl` ON이면 `initialize_lateral_control`이 upstream `lac`(v1)을 그대로 반환. `EnforceTorqueControl`/`TorqueControlTune`은 무시(UI에서 NNLC와 상호 배타). NN 모델이 아직 유효하지 않으면 v0가 아니라 upstream v1로 동작 |
| 이유 | NNLC 아래에서 베이스 컨트롤러는 NN 입력(future desired lat accel, measurement, lag)과 NNLC PID의 P schedule만 제공한다. drivelog replay에서 같은 P를 주면 v0와 **bit-exact** |
| 차이 | v1 P는 15 m/s 이상에서 **0.8**에서 끝남(v0는 1.0). v1 `KP = 0.8`, `KI = 0.15`(베이스 PID, NNLC 출력에는 쓰이지 않음), v0 `KP = 1.0`, `KI = 0.3` |
| 근거 | closed-loop replay (a2/a4, 24 segments, plant gain ×0.7-1.3, +0.1 s delay): tracking error **+0.3%**, 0.4-3 Hz torque **-1%**. integrator seed 0.12는 그대로(두 경우 모두 직진 i median **0.121**) |
| 토글 | `NeuralNetworkLateralControl` (ON일 때만). OFF이면 기존 선택 로직 그대로 |
| 파일 | `sunnypilot/selfdrive/controls/controlsd_ext.py`, `latcontrol_torque_ext_base.py` (주석) |
| 테스트 | `selfdrive/controls/tests/test_nnlc_torque_v1.py`: `test_wk2_nnlc_runs_on_v1`, `test_wk2_without_nnlc_unchanged`, `test_other_cars_unchanged` |
| 연관 | `d9edd63` (UI): NNLC나 EnforceTorqueControl을 켤 때 방금 켠 쪽을 유지함. 기존에는 둘 다 꺼져 WK2가 PID로 떨어졌음 |
| 상태 | 적용 완료. 남은 검증: 15 m/s 이상에서 P 0.8이 실차에서 체감 차이 없는지 확인 (replay상 tracking error +0.3%) |

### B.5 Torque params (latAccelFactor / maxLatAccel / friction) — 커밋 `7083767`

| 구분 | LAT_ACCEL_FACTOR | MAX_LAT_ACCEL_MEASURED | FRICTION |
|---|---|---|---|
| 공식 (802cfde) | 2.30972 | 1.289689569171081 | 0.117048 |
| fork (HEAD) | **1.95** | 1.289689569171081 | **0.175** |

- 파일: `opendbc_repo/opendbc/car/torque_data/params.toml`. 줄 주석: `provisional seed from live convergence; UNVERIFIED vs co-steer bias, see commit`.
- 커밋 설명: "only used with live torque params, which the WK2 does not use; NNLC runs".
- 코드상 사실: Chrysler는 `torqued.ALLOWED_CARS`에 없고 NNLC ON이면 `EnforceTorqueControl`이 꺼져 있으므로 `liveTorqueParameters.useParams = False`이다. 따라서 live 값이 덮어쓰지 않고 **이 params.toml 값(1.95 / 0.175)이 controls의 `torque_params`로 그대로 쓰인다**(CarParams `lateralTuning.torque`). 1860cbf의 "±latAccelFactor (1.95) 클램프"는 베이스 PID 한계 `lateral_accel_from_torque(±steer_max)`에 이 값이 들어간 결과다. 커밋 메시지의 "live torque params를 쓸 때만 사용" 표현은 이와 맞지 않음.
- 주의: 이 값이 학습 바이어스(아래 6장의 운전자 co-steer)의 영향을 받았을 가능성이 있어 "UNVERIFIED"로 표시되어 있다.
- 상태: provisional. 남은 검증: 6장의 학습 제외를 적용한 뒤 다시 수렴시킨 값과 비교해야 함.

### B.6 torqued 변경 — 커밋 `015df45`, `8b5f644`

| 항목 | 내용 |
|---|---|
| 문제 | 120 미만의 운전자 보조 토크가 EPS 명령의 효과로 학습되어 latAccelFactor가 낮게 편향됨 |
| 근거 | WK2: active이면서 not-pressed인 프레임의 **49%**에 **40-120** units의 운전자 토크가 있었음 |
| 변경 | `DRIVER_TORQUE_LEARN_MAX = 40.` (120 임계의 1/3). `steer_override = steeringPressed or (brand == 'chrysler' and \|steeringTorque\| > 40)` → 해당 샘플은 학습에서 제외 |
| `8b5f644` | 원래는 모든 브랜드에 적용되던 것을 **Chrysler 전용**으로 제한(steeringTorque 단위와 임계가 브랜드마다 다름: Honda 1200, Toyota 100, ...) |
| lag | torqued도 `get_lat_delay(self.params, msg.lateralDelay)`를 씀 → 7장 수정의 영향을 받음 |
| 파일 | `selfdrive/locationd/torqued.py` |
| 테스트 | 전용 테스트 없음 |
| 상태 | 적용 완료. Chrysler는 `useParams = False`(5장)라 torqued 결과가 제어에 쓰이지 않으므로 영향은 로깅/향후 seed 재산출 쪽에 한정 |

### B.7 Lat delay / LagdToggle 수정 — 커밋 `80d37ac`

| 항목 | 내용 |
|---|---|
| 문제 | `get_lat_delay`에서 토글이 반대로 동작: "Live Learning Steer Delay" **OFF**에서도 modeld/controls/torqued가 lagd의 학습값을 사용(cache에는 고정값만 들어 있었음), **ON**에서는 3 s마다 cache된 학습값의 사본을 사용 |
| 변경 | ON: `liveDelay.lateralDelay`를 그대로 사용(lagd 첫 메시지 전, 즉 0일 때는 `LagdValueCache`). OFF: `LagdValueCache` = `steerActuatorDelay + LagdToggleDelay`(`LagdToggle.update`가 기록). sunnypilot master의 수정과 같은 방향 |
| 영향 | 기본값(ON)에서는 실제 값 변화 없음: WK2 **a2/a4** 주행에서 lagd 변화는 3 s 동안 최대 **3 ms**(**0.306-0.322 s**) |
| 호출부 | `selfdrive/modeld/modeld.py`, `sunnypilot/modeld_v2/modeld.py`, `sunnypilot/selfdrive/controls/controlsd_ext.py`, `selfdrive/locationd/torqued.py` |
| 토글 | `LagdToggle` ("Live Learning Steer Delay"), `LagdToggleDelay` |
| 파일 | `sunnypilot/livedelay/helpers.py` |
| 테스트 | `sunnypilot/livedelay/tests/test_lat_delay.py`: `test_live_learning_on_uses_lagd`, `test_live_learning_on_before_first_lagd_message_uses_cache`, `test_live_learning_off_uses_fixed_delay` |
| 참고 | 같은 파일의 `MODEL_LAT_LEAD = {}` (모델 look-ahead, WK2 OFF)는 modeld 영역이라 여기서 다루지 않음 |
| 상태 | 적용 완료. 남은 검증: OFF로 놓고 고정 delay에서 주행 비교(수행 기록 없음) |

### B.8 커밋 색인 (이 영역)

| 커밋 | 내용 |
|---|---|
| `015df45` | 손 처리(integrator hold 40, press yield floor 0.9, release ramp 0.4 s, error FF yield), NNLC seed 0.12, torqued 40 제외 (squash, 44 commits; 커밋 메시지 예: 2932746, 9ac0678, aa4fd98, 5d88c20 등) |
| `7083767` | steeringPressed 5-frame debounce, params.toml seed [1.95, -, 0.175] |
| `d9edd63` | NNLC/EnforceTorqueControl UI 전환 수정 |
| `1860cbf` | NNLC 전용 PID (KI 0.3, ±steer_max, 베이스 P schedule), logged_pid |
| `9fd4179` | WK2 NNLC → v1 베이스 컨트롤러 |
| `cb9c24d` | 주석 줄바꿈만 |
| `80d37ac` | LagdToggle 반전 수정 |
| `8b5f644` | torqued 손 토크 학습 제외를 Chrysler 전용으로 |

---

## C. 경로 / 차선 위치 (curve centering · exit lead · look-ahead · CameraOffset)

범위: 모델 경로(plan)가 차선 안 어디에 차를 두는지에 관한 변경들. 대상은 curve centering, curve exit lead, 모델 look-ahead(modeld action time), CameraOffset(고정값, 그리고 adaptive), controlsd 연결부.
기준: `802cfde..9ab671e`, fingerprint `JEEP_GRAND_CHEROKEE_2019`. 상수는 HEAD(9ab671e) 기준 값입니다. 수치는 코드 주석과 커밋 메시지에 적힌 그대로 옮겼습니다. 제가 직접 계산했거나 유추한 부분에는 (계산) 또는 (추정)을 붙였습니다.

### C.0 한눈에 보기

| # | 항목 | 현재 상태(HEAD) | 커밋 | 토글 |
|---|---|---|---|---|
| 1 | CameraOffset 기본값 0.0 m, stock 모델 경로에도 적용 | 켜짐 | 413b31c(modeld), 353fb08(기본값), d9edd63(UI) | Settings `CameraOffset` |
| 2 | Curve centering(곡선에서 plan이 안쪽으로 파고들면 바깥으로 보정) GAIN 2.0 | 켜짐 | 015df45 (이후 f829f23, 86a0dc5에서 수정) | `wk2_toggles/CurveLaneCentering` |
| 3 | Curve centering이 운전자 조향에 양보 | 켜짐 | f829f23 | (2와 같음) |
| 4 | Curve exit lead(곡선 출구에서 일찍 풀기) 0.1 → 0.2 s | 켜짐, 0.2 s | 015df45 → 9ab671e | `wk2_toggles/CurveExitLead` |
| 5 | 모델 look-ahead(`MODEL_LAT_LEAD`) | **꺼짐**(빈 dict, 동작 코드는 남겨 둠) | 413b31c → d2ed7f5 → cc723c8 (9ab671e에서 꺼진 상태 유지) | 없음(코드 테이블) |
| 6 | Adaptive CameraOffset(직선에서 학습) | 켜짐 | 86a0dc5 | `wk2_toggles/AdaptiveCameraOffset` |

---

### C.1 CameraOffset: 기본값 0.0 m, stock 모델 경로 적용

| 항목 | 내용 |
|---|---|
| 문제(증상) | openpilot은 차를 모델의 차선 중앙에 두었습니다. 운전자는 그보다 왼쪽 선을 따라 직접 운전했고, 그 차이만큼 계속 왼쪽 토크로 버텼습니다. 그리고 CameraOffset은 원래 tinygrad(modeld_v2) 경로에만 적용되어서 stock 모델(`selfdrive/modeld`)에서는 설정해도 아무 효과가 없었습니다. |
| 근거 | 루트 3a-69: 34개 루트, 수동 73분. 운전자 선은 모델 중앙보다 **0.08 m 왼쪽**이었고 차선 폭이나 차선 위치와 관계없이 같았습니다. openpilot이 중앙을 잡는 동안 운전자는 **20개 루트 중 19개에서 +12의 왼쪽 토크**를 걸었습니다. 출처는 `curve_centering.py` 헤더입니다. |
| 변경 내용 | `CameraOffset` 기본값은 0.0 m이며 sunnylink를 포함해 기기에 저장된 값을 우선합니다. 설정이 없으면 0.0 m를 사용하되 복원 중인 설정을 덮어쓰지 않도록 기본값을 기록하지 않습니다. 유한하지 않거나 ±0.35 m를 벗어난 설정은 0으로 초기화합니다. 두 모델 경로에서 60프레임마다 설정을 읽으며 설정 변경 또는 적응 기능 해제 시 이전 추가 보정 목표를 즉시 비웁니다. 실제 영상에는 기존 평활 필터를 적용합니다. |
| 파일 | `common/params_keys.h`, `selfdrive/modeld/modeld.py`, `sunnypilot/modeld_v2/modeld.py`, `sunnypilot/modeld_v2/camera_offset_helper.py`, `selfdrive/ui/onroad/model_renderer.py` |
| 커밋 | 413b31c(stock 경로 적용), 015df45(기존 기본값 0.07, 커브 보정 연동), d9edd63(UI 렌더러), 353fb08(기본값 0.0, 학습값 저장) |
| 테스트 | `test_curve_centering.py::test_read_camera_offset`, `test_inside_allowance_does_not_follow_camera_offset`, `test_camera_offset_keeps_bsm_margin_in_road_frame` |
| 토글 | Settings의 `CameraOffset`(m, +면 모델 프레임이 왼쪽으로 이동). controlsd는 500프레임마다 다시 읽습니다. |
| 상태·남은 검증 | 루트 7e-87(77a1df4, 0.07 적용): 직선에서 운전자 선에 도달했습니다(-0.084 m, 수동 운전은 -0.091). 곡선은 #2 참고. |

---

### C.2 Curve centering: 곡선에서 plan이 안쪽으로 파고들 때 바깥으로 보정

| 항목 | 내용 |
|---|---|
| 문제(증상) | 곡선에서 모델 plan이 안쪽 선을 잡고 그대로 유지합니다. 컨트롤러 문제는 아닙니다(curvature tracking 1.00). |
| 근거 | 루트 3a-4d(54 km/h 이상 active 3.1 h), 1 s 앞 plan의 차선 중앙 대비 offset: lat accel 0.3-0.6 m/s²에서 **0.10 m 안쪽**, 0.6-1.0에서 **0.17 m**, 1.0-1.5에서 **0.21-0.32 m**(0.3 m 초과 시간 47-64%). 직선 평균은 -0.03 m. 안쪽에 BSM 차량이 있어도 선이 바뀌지 않았습니다(있을 때나 없을 때나 0.19 m). |
| 효과(적용 후) | 루트 51-5b(1df7448): 0.6-1.0 m/s²에서 안쪽 0.20 → 0.12 m, 1.0-1.5에서 0.29 → 0.12 m. 0.3 m 넘게 안쪽에 있던 시간 26-48% → 2-4%. 0.3 m 넘게 바깥에 있던 시간은 곡선 시간의 0.3%. tracking error는 0.074로 그대로입니다. |
| GAIN 1.2 → 2.0 근거 | 루트 7e-87(77a1df4, CameraOffset 0.07): 우곡선이 운전자 선까지 오지 못했습니다. 0.5-0.8 / 0.8-1.2 / 1.2+ m/s²에서 안쪽 +0.003 / +0.049 / +0.107 m, 운전자는 -0.066 / -0.051 / +0.050. 운전자가 개입(pressed)한 시간 24-30%, 바깥쪽 토크 10-25. 보정이 켜져 있던 시간 72-86%, 두 상한(cap) 모두 걸린 시간 0-1%. A→B, B→G 비교에서 보정 1 m/s²당 차가 약 1 m 움직였으므로(0.4-1.8) 0.07-0.10 m를 메우려면 약 2배가 필요했고, 2.0은 1 s lookahead 기준 pure pursuit 값입니다. 좌곡선(0.13-0.17 m 안쪽, 운전자는 0.10-0.21, pressed 5-9%)도 바깥쪽 보정이 조금 늘어납니다. |
| 동작 | `LOOKAHEAD_T` 지점에서 plan의 차선 중앙 대비 안쪽 offset을 구하고 `min(plan_inside, now_inside)`를 씁니다(현재 차도 안쪽에 있을 때만 보정). 오차 = inside − deadband. 출력 = `min(GAIN*err*curve, MAX_LAT_ACCEL, MAX_FRACTION*|model lat accel|)`이고 **바깥쪽으로만** 작동합니다. 1차 필터 `TAU`를 거친 뒤 curvature로 바꿔(`/ max(v, MIN_SPEED)^2`) 모델 desired curvature에 더합니다. |
| 차단 조건(gate) | 토글 꺼짐 또는 latActive 아님(상태 reset), v < 12 m/s, 깜빡이, laneChangeState≠off, 차선 prob < 0.7, 차선 폭이 (2.7, 4.3) m 밖, 곡선 fade가 0 이하(\|model lat accel\| ≤ 0.25 m/s²). **바깥쪽 BSM 차량이 있으면 0**(51-5b에서 그 시간의 52%를 바깥으로 밀었고 평균 0.07 m/s²). 안쪽 BSM 차량이 있으면 도로 중앙에서 바깥쪽으로 `BSM_MARGIN`만큼을 목표로 합니다. |
| 곡선 진입 보정 | 진입 때는 plan만 안쪽이고 차는 아직 중앙입니다. 이때 보정하면 turn-in이 늦어져서 51-5b(1df7448)가 진입에서 모델 lat accel보다 0.23 m/s² 모자랐습니다(centering 없는 43-4d는 0.15). 그래서 `now_inside`와의 min을 씁니다. |
| CameraOffset 처리 | 모델 프레임의 중앙은 도로 중앙보다 CameraOffset만큼 왼쪽입니다. deadband는 원래 모델 프레임에서 `max(0.08 − CameraOffset, 0)`이었지만, 지금은 CameraOffset과 상관없이 모델 프레임 **`DEADBAND`=0.01 m**로 고정했습니다(아래 "허용폭 고정" 참고). BSM margin은 도로 프레임에서 유지합니다(`BSM_MARGIN − direction*CameraOffset`, HEAD에서는 adaptive shift도 포함, #6). 운전자 측정치: 우곡선은 운전자가 중앙에서 0.05-0.08 m 왼쪽 선을 유지했습니다(안쪽으로 간 적 없음, openpilot은 0.06-0.14 m 안쪽에 있다가 바깥으로 밀림). 좌곡선은 운전자가 0.11-0.18 m 안쪽으로 붙였습니다(23cf66e는 0.08-0.14 m, 운전자 토크 중립). 0.07을 넣으면 모델 프레임 deadband는 0.01 m였습니다(계산). |
| 허용폭 고정 (0.08 − CameraOffset → 0.01 m) | 허용폭이 CameraOffset을 따라가서, 직진 위치를 바꾸면 커브 보정도 같이 바뀌었습니다. 사용자가 직진용으로 CameraOffset을 0.07에서 0.00으로 바꾸자 허용폭이 0.01 m에서 0.08 m로 커졌습니다. 2d37b43(0.07) → 5928801(0.01/0.00), 손 뗀 상태: 안쪽 위치 0.3-0.8 m/s² +0.047 → +0.090 m, 0.8 이상 +0.112 → +0.163 m. 급한 커브 바깥 보정 중앙값 0.069 → 0.047 m/s². 급한 커브에서 운전자 누름 18% → 39%, 바깥쪽 토크 +17 → +44(b6/b9는 시내 위주라 일부 과대). 모델 plan 자체가 0.6 s 앞에서 +0.08 / +0.13 m 안쪽이었습니다. 2d37b43과 같은 0.01 m로 고정해서 CameraOffset은 직진 위치만 바꿉니다. replay(b6-b9 차선 데이터, 차가 보정 1 m/s²당 1 m, 1.5 s 1차 응답으로 움직인다고 가정): 안쪽 +0.087 → +0.062 m(0.3-0.8), +0.166 → +0.119 m(0.8 이상), 0.25 m 넘게 안쪽 15.8 → 10.2%(0.8 이상), 0.25 m 넘게 바깥 0% 유지, 직진 변화 없음. CameraOffset 0.07이던 2d37b43은 결과가 완전히 같습니다. 남은 검증: 다음 로그에서 같은 지표와 급한 커브 누름 비율. |
| 현재 상수 | `LOOKAHEAD_T=1.0 s`, `MIN_SPEED=12 m/s`, `CURVE_BP=[0.25, 0.6] m/s²`, **`DEADBAND=0.01 m`**(모델 프레임, 이전 0.08 − CameraOffset), `BSM_MARGIN=0.10 m`, **`GAIN=2.0`**(이전 1.2), `MAX_LAT_ACCEL=0.4 m/s²`, `MAX_FRACTION=0.5`, `MIN_LANE_PROB=0.7`, `LANE_WIDTH=(2.7, 4.3) m`, `TAU=0.5 s` |
| 파일 | `selfdrive/controls/lib/curve_centering.py`, `selfdrive/controls/controlsd.py`, `common/params_keys.h`(`CurveLaneCentering` BOOL 기본 1 추가) |
| 커밋 | 015df45(44개 커밋 squash, GAIN 2.0 포함). 1df7448, 77a1df4, 23cf66e는 주석에서 측정 루트의 빌드로 인용된 해시입니다. |
| 테스트 | `selfdrive/controls/tests/test_curve_centering.py`: `test_straight_untouched`, `test_right_curve_inside_pushes_left`, `test_left_curve_inside_pushes_right`, `test_outside_or_centred_untouched`, `test_bsm_on_inside_aims_outward_of_centre`, `test_bsm_on_outside_no_push`, `test_gates`, `test_bounded_by_model_lat_accel`, `test_smooth`, `test_malformed_model_returns_zero`, `test_curve_entry_plan_inside_car_centred`, `test_toggle_read_without_params_key`, `test_toggle_survives_params_clear` 등 |
| 토글 | `/data/params/wk2_toggles/CurveLaneCentering`(`echo 0 >`로 끔, 파일이 없거나 읽을 수 없으면 켜짐). params 디렉터리 파일로도 fallback합니다. release 빌드의 prebuilt params 라이브러리는 새 key를 모릅니다. `get_bool`을 쓰면 `UnknownKeyName`으로 controlsd 시작이 실패해 LKAS 명령이 나가지 않았고 차에 lane-sense fault가 떴기 때문에 파일로 읽습니다. 또 `clearAll`이 params 디렉터리의 모르는 파일을 지우므로 그 옆 `wk2_toggles`에 둡니다. controlsd 시작 때 한 번만 읽습니다. |
| 상태·남은 검증 | 사용 중입니다. GAIN 2.0을 넣은 뒤 우곡선이 운전자 선에 얼마나 다가갔는지는 커밋과 주석에 측정치가 없어 따로 확인이 필요합니다. |

---

### C.3 Curve centering의 운전자 양보

| 항목 | 내용 |
|---|---|
| 문제(증상) | 곡선에서 운전자가 안쪽으로 조향하는 동안에도 보정이 계속 바깥으로 밀었습니다. 손을 놓은 직후에는 차를 다시 바깥으로 끌어냈습니다. |
| 근거 | WK2 35개 루트 전체(81-a4, lateral 6.6 h): 운전자가 안쪽으로 조향한 곡선 개입 125회에서 바깥쪽 push가 median 0.09, p75 0.26 m/s². 손을 놓은 뒤 보정이 2.5 s 안에 차를 0.20 m 안쪽에서 0.05 m 안쪽으로 끌어냈습니다. 깜빡이 없는 강한 override 262회 중 `curve_more_entry`가 57회로 가장 많았습니다. |
| 변경 내용 | `steeringPressed`이고 운전자 토크가 보정(바깥쪽)과 반대 방향, 즉 안쪽(곡선 방향)으로 조향 중이면 gate를 `YIELD_TAU`로 0까지 줄입니다(판정: `torque*lat_accel > 0` 또는 `torque*target > 0` 또는 `torque*direction < 0`, steeringTorque 부호는 curvature와 반대). 손을 놓으면 `YIELD_RAMP` 동안 선형으로 1까지 올립니다. 출력은 `gate * lat_accel / max(v, MIN_SPEED)²`입니다. 바깥으로 조향할 때(보정과 같은 방향)는 그대로 둡니다. |
| 효과(replay) | 안쪽 개입 중 바깥 push 0.109 → 0.025 m/s². 손 뗀 상태 centering 0.073 → 0.070. 바깥쪽 개입(보정 ~0, 같은 방향)은 변화 없음. |
| 현재 상수 | `YIELD_TAU=0.3 s`, `YIELD_RAMP=2.0 s` |
| 파일 / 커밋 | `selfdrive/controls/lib/curve_centering.py` / **f829f23** |
| 테스트 | `test_yields_to_driver_steering_inward`, `test_driver_steering_outward_keeps_correction`, `test_inward_press_before_correction_builds` |
| 토글 | 따로 없습니다(CurveLaneCentering을 따름). |
| 상태·남은 검증 | 검증은 replay로만 했습니다. 실제 도로에서 개입 빈도가 줄었는지는 확인하지 않았습니다. |
| 실차 결과 (2d37b43, 루트 b4·b5) | 조향 중 약 47/56분 동안 작동(이벤트 565건). 손 뗀 직선 위치는 학습분까지 보정하면 중앙값 **+0.075 m**(왼쪽)로 CameraOffset 선 0.07 m와 일치하고, 오른쪽으로 0.15 m 넘게 치우친 시간 2.5%, 오른쪽 선 여유 0.3 m 미만 0.9%입니다. 오른쪽으로 옮겼을 때 운전자 개입은 0.3회/분. 주의: modelV2 차선은 CameraOffset + **적용 학습분**만큼 옮겨진 좌표계라, 위치 분석 시 `applied`(로그 이벤트, 5 s 간격)를 더해야 합니다. 37.37N 북행 터널: −0.20 → −0.14 m, 학습값이 터널 내내 상한 0.25에 걸림, 운전자가 왼쪽으로 118-174 보정. 좁은 차로(37.53N, 2.54 m)에서는 넓은 구간에서 학습한 값이 유지(gate)되어 왼쪽 선까지 0.21 m. |
| 후속 수정 (이번 커밋) | ① `ADAPT_MAX` 0.25 → 0.28(CameraOffset 0.07과 합쳐 정확히 0.35). replay: b5 37.37N 터널 +0.07 → +0.04 m 오른쪽, p1 여유 0.15 → 0.18 m, 다른 빌드·구간 악화 없음. ② 학습 하한 폭 2.7 → 2.5 m. 전 빌드 replay(차로 < 2.9 m에서 선 여유 0.20 m 미만 시간): 터널 13.8 → 11.5%, 일반 도로 16.5 → 16.0%, 곡선 변화 없음(2d37b43: 14.7 → 10.7% / 17.0 → 16.2%). 위치별로는 섞여 있습니다(b5 seg 30 57 → 53%, b4 seg 8 58 → 51%, b3 seg 27 56 → 65%). **기각한 안**: 차로 폭으로 적용 shift를 잘라 선 여유 0.20 m를 남기는 클램프. 좁은 차로에서도 모델이 0.1-0.2 m 오른쪽으로 치우쳐 있어, 유지되던 shift가 그것을 상쇄하고 있었습니다. 자르면 차가 오른쪽 선으로 밀렸습니다(b5 seg 30: −0.02 → +0.17 m, 2d37b43 일반 도로 차로 < 2.9 m 여유 < 0.20 m 17.0 → 20.7%). |

---

### C.4 Curve exit lead: 곡선 출구에서 일찍 풀기 (0.1 → 0.2 s)

| 항목 | 내용 |
|---|---|
| 문제(증상) | 곡선 출구에서 차가 안쪽에 남았습니다. |
| 근거 | 모델 curvature는 lat_delay + 1.5프레임(0.355 s)만큼 앞을 보고, 이는 WK2 yaw 응답 평균과 맞습니다(진입/출구/정상 구간 best-fit 0.34-0.36 s, 루트 51-5b). 그래도 루트 43-4d(centering 없음)에서 출구 0.32 m 안쪽, 곡선 중간 0.20 m였습니다. 출구의 목표 curvature는 차선 곡률보다 0.07-0.10 m/s² 높게 남았습니다. |
| 변경 내용 | plan이 풀리는 중일 때 plan에서 `EXIT_LEAD_T` 더 앞의 curvature를 사용합니다. 현재 요청과 같은 부호만 허용하고 크기를 줄이기만 하며 직선을 넘지 않습니다. 진입, 정상 곡선, 직선은 건드리지 않습니다. 감소량 상한은 `MAX_REDUCTION`(÷v²)이고 `CURVE_BP`로 fade합니다. plan으로 다시 계산한 curvature와 `model.action.desiredCurvature`의 차(×v²)가 `MAX_MISMATCH`를 넘으면 손대지 않습니다. action_t(`lat_delay + 1.5*DT_MDL`)에는 controlsd가 modeld와 같은 look-ahead(`get_model_lat_lead`)를 더해 넘깁니다. |
| 0.1 → 0.2 s 근거 (9ab671e) | f829f23/47aaed7의 곡선이 많은 48개 세그먼트로 closed loop를 돌렸습니다. plan을 다른 action time으로 다시 만들었고, acceleration.y plan이 로그 curvature를 재현합니다(r 0.989, gain 1.00). 출구 안쪽 offset 0.051 → 0.047 m, 곡선 0.072 → 0.066 m, exit weave 변화 없음, torque 0.4-3 Hz +0.5%. 0.3/0.4 s는 0.044/0.042 m로 더 내려갑니다. 실제 차는 sim보다 늦게 풉니다(출구에서 car lat accel이 요청보다 로그 0.24 s 늦음, sim 0.06 s). 그래서 도로에서는 lead의 효과가 더 큽니다. 4232f50(8-unit torque wind-down)도 풀기를 빠르게 하므로 값을 적당한 수준에서 멈췄습니다. **entry lead는 하지 않았습니다.** 차가 이미 turn-in에서 0.05-0.09 m 안쪽이라 더 안쪽으로 들어가기 때문입니다. |
| 현재 상수 | **`EXIT_LEAD_T=0.2 s`**(이전 0.1), `MIN_SPEED=12 m/s`, `CURVE_BP=[0.2, 0.5] m/s²`(\|desired lat accel\|), `MAX_MISMATCH=0.15 m/s²`, `MAX_REDUCTION=0.25 m/s²`(51-5b replay: 출구 평균 0.06, p90 0.13, clip 전 최대 0.49) |
| 파일 | `selfdrive/controls/lib/curve_exit_lead.py`, `selfdrive/controls/controlsd.py` |
| 커밋 | 015df45(도입, 0.1 s), **9ab671e**(0.2 s) |
| 테스트 | `test_curve_exit_lead.py`: `test_exit_unwinds_earlier`, `test_exit_with_model_lead`(9ab671e에서 lead를 0.12 → `EXIT_LEAD_T + 0.04`로 변경), `test_entry_and_steady_untouched`, `test_left_curve_exit`, `test_never_past_straight`, `test_bounded`, `test_gates` |
| 토글 | `wk2_toggles/CurveExitLead`(controlsd에서 `read_enabled(params, "CurveExitLead")`, 없으면 켜짐) |
| 상태·남은 검증 | 0.2 s 근거는 closed-loop sim뿐입니다. 도로 로그로 출구 안쪽 offset과 weave를 확인해야 합니다. |

---

### C.5 모델 look-ahead (`MODEL_LAT_LEAD`): 도입, 축소, 끔

모델의 lateral action time(`lat_delay` + `LAT_SMOOTH_SECONDS` + lead)에만 더하는 값입니다. controls는 lagd delay를 그대로 씁니다. modeld 두 경로(`selfdrive/modeld`, `sunnypilot/modeld_v2`)와 controlsd의 exit lead가 같은 `get_model_lat_lead(fingerprint, vEgo)`를 씁니다.

| 단계 | 커밋 | 테이블 (km/h → s, 사이는 선형) | 근거 / 이유 |
|---|---|---|---|
| 도입 | 413b31c (7a8596fb7·b07c9b4 일부, 4945b97, 2004f4b squash) | 56 → 0.24, 66 → 0.12, 80 → 0.12, 95 → 0 | 루트 8f-94(1af62ef): 직선에서 ~0.18 Hz weave(±0.2 deg, ±3-4 cm). 그 주파수에서 루프 이득 0.65-0.9, 실효 lag 0.37-0.73 s(lagd는 0.27-0.31 s). 루트 98-9b(2bc0b86) 대 8f-94, 65-85 km/h: lane offset 2.06 → 1.66 cm, angle 0.23 → 0.165 deg, 도로 곡률 응답 80-140 ms 빨라짐(85 km/h 미만). 85 km/h 넘으면 응답 580 ms로 같았고 weave 이득은 작았으며(-10%) 요청 노이즈만 늘어서(0.4-1 Hz +21%, 1-3 Hz +32%) 80-95 km/h에서 fade. 56 km/h 미만 0.24 s는 replay만 근거(루트 7e-94 replay, curve error -3..-4%, 48-56 km/h rms 0.149/0.141/0.135/0.130 @ lead 0/0.12/0.24/0.40 s). |
| 축소 | d2ed7f5 | 80 → 0.12, 95 → 0 (80 km/h까지 0.12, 4945b97 테이블) | 루트 9c-a1(0ad57fed3): lead 0.24에서 55 km/h 자려 0.5 Hz weave. 루트 9c ~16.7분 지점에서 모델 요청 0.084 m/s², 차선 곡률 0.013, 핸들 1.4 deg, 차량 응답 gain ~1.1, lag 0.6-0.7 s. |
| **끔** | **cc723c8** | `{}`(빈 dict, 모든 속도에서 0) | 오너: "코너에서 핸들이 감겼다 풀렸다 한다". 같은 곡선 비교(GPS 30 m 셀, 손 뗀 상태, \|lat accel\| ≥ 0.4, 0.1-0.6 Hz): lead 있음(K, L, M) 1.39 deg, 없음(H, I) 0.89 deg로 +52%. 86개 셀 중 69%에서 더 컸습니다. 모델 요청 swing 0.130 vs 0.089 m/s²(+46%). 직선 개선은 같은 도로에서 재현되지 않았습니다(L vs I, 66-80 km/h, 24셀 비율 1.00). K의 낮은 수치는 조용한 루트 하나 때문이었습니다. |
| 꺼진 상태 유지 | 9ab671e (helpers.py 변경 없음) | `{}` | closed-loop 실험: modeld action_t 0.1/0.2 s에서 torque 0.4-3 Hz +12/+19%. 66-80 km/h에 lead가 있던 빌드가 도로에서 곡선 weave가 가장 컸습니다(car lat accel 0.15-0.6 Hz 0.25 vs 0.08-0.15 m/s²). |

| 항목 | 내용 |
|---|---|
| 파일 | `sunnypilot/livedelay/helpers.py`(`MODEL_LAT_LEAD`, `get_model_lat_lead`), `selfdrive/modeld/modeld.py`, `sunnypilot/modeld_v2/modeld.py`, `selfdrive/controls/controlsd.py` |
| 테스트 | `sunnypilot/livedelay/tests/test_model_lat_lead.py`: `test_model_lat_lead_off`, `test_model_lat_lead_table`(monkeypatch로 동작 코드 확인) |
| 토글 | 없습니다. 다시 켜려면 코드 테이블을 수정해야 합니다. |
| 상태 | 꺼져 있고 동작 코드는 남겨 두었습니다. 다시 켤 때는 같은 곡선 비교와 곡선 weave 지표를 다시 확인해야 합니다. |

---

### C.6 Adaptive CameraOffset: 직선에서 학습

WK2에서는 기본 모델과 sunnypilot 모델이 같은 `/data/wk2_adaptive_camera_offset.json`을 사용합니다. 사용자가 설정한 `CameraOffset`과 학습한 추가 보정량은 분리됩니다. 조향 중단이나 주차로 보정량이 줄어드는 동안에는 저장하지 않습니다.

* 저장과 복원에는 직선 학습 조건 외에 유효한 모델 출력, 최신 차량·제어·캘리브레이션 신호, 정상 CAN, 카메라 보정 완료가 필요합니다. 양쪽 사각지대가 비어 있고 컬럼 토크 절댓값이 40 이하여야 합니다.
* 적분이 멈추고 필터 오차가 5 cm 이하, 순간 오차가 10 cm 이하, 실제 적용량과 목표의 차이가 1 cm 미만인 상태가 20프레임(약 1초) 유지되면 즉시 저장을 요청합니다. 이전 저장값과 차이가 5 mm 미만이면 생략합니다. 백그라운드에서 파일을 교체하고 동기화하며 실패 시 다음 수렴 구간에서 재시도합니다.
* 다음 실행 시 첫 유효 직선 프레임에서 저장값과 관측 편향의 방향이 같고 차이가 10 cm 이내이며 저장값 크기가 관측 크기보다 3 cm 넘게 크지 않으면 곧바로 목표에 반영합니다. 영상 평활과 적응 학습은 그대로 이어집니다.
* 복원 직후 20프레임의 평균 편향이 0이거나 방향이 반대인 경우, 또는 저장값 크기가 평균 편향 크기보다 3 cm 넘게 큰 경우 복원 목표를 해제합니다. 확인 도중 조건이 끊겨도 해제합니다. 같은 실행 중에는 다시 복원하지 않고 현재 도로에서 학습합니다.
* 사용자 설정이 다르거나 파일이 손상됐거나 보정 한계를 넘으면 저장값을 무시합니다. PC, 데모, 시뮬레이션과 리플레이에서는 실차 파일을 사용하지 않습니다.

| 항목 | 내용 |
|---|---|
| 문제(증상) | 일부 터널에서 차가 CameraOffset 선보다 계속 오른쪽에 있었습니다. 커밋 기준으로 37.36N 127.063E와 37.33N 127.104E 부근 터널에서 +0.18..0.29 m 오른쪽입니다. |
| 근거 | 일반 도로 직선(루트 a2-b3, 손 뗀 상태)에서 차는 모델 프레임 중앙 0.04 m 왼쪽 ~ 0.03 m 오른쪽에 있었습니다. 같은 북행 터널에서 a4와 a8(빌드 2개)은 0.25-0.29 m 오른쪽, 오른쪽 선까지 1.28-1.30 m였고, 다른 터널(b3)에서는 0.21 m / 1.19 m였습니다. controls 쪽에서 보정하면 모델이 다시 반대로 끌어서 효과가 거의 없었습니다(a4 터널 replay 0.25 → 0.22 m). |
| 변경 내용 | 학습한 shift를 CameraOffset에 더해서 image shear로 **모델 plan 자체**를 옮깁니다. 도로 프레임 오차는 "모델 프레임 offset − 실제 적용된 shift"이고, 이를 `ADAPT_TAU`로 필터합니다. `ADAPT_DEADBAND`를 넘으면 적분을 시작하고 예측 오차가 `ADAPT_RELEASE` 이내로 들어오면 멈춥니다(hysteresis). 적분은 Ti=`ADAPT_TI`이고, Smith predictor(차 응답 `ADAPT_CAR_TAU` 가정)로 overshoot를 막습니다. 상한은 ±`ADAPT_MAX`이고 CameraOffset과 합쳐 ±0.35 m 안에 둡니다. |
| 학습 조건 | lat active, v ≥ 12 m/s, 깜빡이 없음, `steeringPressed` 아님, lane change 없음, 차선 prob ≥ 0.7, 폭 (2.5, 4.3) m, \|model lat accel\| ≤ 0.25 m/s². 조건이 끊기면 학습값을 **유지**하고(적분은 멈추고 다음에 deadband부터 다시 시작), bias는 사라져 가는 shift를 따라가므로 곡선 출구에서 학습값을 잃지 않습니다. lane change나 lat off이면 `ADAPT_DECAY_TAU`로 0까지 줄입니다. 한 모델 프레임에 raw offset이 0.5 m 넘게 바뀌면 차선이 다시 잡힌 것으로 보고 bias를 새로 시작합니다. BSM 차량 쪽으로는 키우지 않고, 이미 그쪽으로 shift가 있으면 `ADAPT_BSM_TAU`로 되돌립니다. |
| 곡선 처리 | 적용 shift는 `CURVE_FADE_BP` 구간에서 1 → 0으로 fade합니다(curve centering이 켜지는 구간과 같음). 그래서 곡선 주행은 기존과 같고, 곡선이 끝나면 다시 학습하지 않고 shift가 돌아옵니다. |
| 프로세스 간 공유 | modeld가 실제 적용 shift(`CameraOffsetHelper.applied_adaptive()` = smoothed total − smoothed base)를 `/dev/shm/wk2_adaptive_camera_offset`에 씁니다. tmp 파일에 쓴 뒤 `os.replace`로 바꾸고, 0.002 m 넘게 바뀔 때만 쓰며, 쓰기에 실패하면 다음에 다시 시도합니다. controlsd는 10프레임마다 `read_adaptive_shift()`로 읽습니다(없거나 ±`ADAPT_MAX` 밖이면 0). curve centering은 이 값을 도로 프레임으로 바꿉니다: `deadband = DEADBAND + direction*adaptive_shift`, `bsm_margin = BSM_MARGIN − direction*(CameraOffset + adaptive_shift)`. |
| 효과(replay) | 커밋 메시지: CameraOffset 선에서 0.15 m 넘게 벗어난 시간이 터널 36 → 8%(47aaed7), 16 → 11%(f829f23), 일반 도로 25 → 16% / 17 → 13%, 곡선 +1-3 포인트. **코드 주석은 수치가 다릅니다**(47aaed7/f829f23 replay, d2ed7f5는 변화 없음): 터널 36 → 9% / 16 → 13%, 일반 도로 25 → 16% / 17 → 15%. 두 수치가 일치하지 않으며, 어느 쪽이 최종 버전인지는 확인되지 않았습니다. |
| 현재 상수 | `ADAPT_TAU=2.0 s`, `ADAPT_DEADBAND=0.10 m`, `ADAPT_RELEASE=0.03 m`, `ADAPT_TI=2.0 s`, `ADAPT_CAR_TAU=2.5 s`, **`ADAPT_MAX=0.28 m`**(이전 0.25), `ADAPT_DECAY_TAU=3.0 s`, `ADAPT_BSM_TAU=1.0 s`, `ADAPT_MIN_SPEED=12 m/s`, `ADAPT_MAX_LAT_ACCEL=0.25 m/s²`, `CURVE_FADE_BP=[0.25, 0.6] m/s²`, `ADAPT_MIN_LANE_PROB=0.7`, **`ADAPT_LANE_WIDTH=(2.5, 4.3) m`**(이전 2.7), `ADAPT_JUMP=0.5 m`, `MAX_CAMERA_OFFSET=0.35 m`, `DT_MODEL=0.05 s`. `CameraOffsetHelper` smoothing은 0.9/0.1입니다. |
| 로그 | shift가 0.01 m 넘게 들어가 있으면 100프레임(5 s)마다 `cloudlog.event("adaptive_camera_offset", offset, applied, bias)`를 남깁니다. |
| 파일 | `sunnypilot/modeld_v2/camera_offset_helper.py`, `selfdrive/modeld/modeld.py`, `sunnypilot/modeld_v2/modeld.py`, `selfdrive/controls/lib/curve_centering.py`, `selfdrive/controls/controlsd.py` |
| 커밋 | **86a0dc5** |
| 테스트 | `selfdrive/controls/tests/test_adaptive_camera_offset.py`: `test_centred_learns_nothing`, `test_car_right_ends_on_the_camera_offset_line`, `test_no_overshoot`, `test_car_left_shifts_right_and_is_capped`, `test_needs_persistence`, `test_held_through_gates_and_faded_in_curves`, `test_dropped_after_lane_change_or_lateral_off`, `test_never_toward_a_car_alongside`, `test_lane_reassociation_starts_over`, `test_bad_lanes`, `test_disabled`, `test_helper_splits_the_applied_shift`, `test_shared_shift`, `test_no_unlearning_after_curves`, `test_stays_within_the_total_clip`, `test_publish_retries_after_a_failed_write`, `test_learns_in_narrow_lanes`, `test_cap_fits_the_total_clip_with_seven_cm_base`. 그리고 `test_curve_centering.py::test_adaptive_shift_is_a_frame_conversion` |
| 토글 | `/data/params/wk2_toggles/AdaptiveCameraOffset`(없으면 켜짐). modeld가 60프레임마다 CameraOffset과 함께 다시 읽습니다. |
| 상태·남은 검증 | 검증은 replay로만 했습니다. 실제 터널 주행 로그가 필요하고, 학습 속도(차 응답 2.5 s 가정)가 실제 차와 맞는지도 확인해야 합니다. 주석에 따르면 실제 차가 가정보다 느리면 overshoot할 수 있습니다. |

---

### C.7 controlsd 연결 (`selfdrive/controls/controlsd.py`)

| 항목 | 내용 |
|---|---|
| desired curvature | `lateralManeuverPlan`이 없을 때 `new = curve_exit_lead.update(model, vEgo, model.action.desiredCurvature, self.lat_delay + get_model_lat_lead(fp, vEgo)) + curve_centering.update(latActive, model, modelV2 updated, CS)`(latActive일 때). 그다음 `clip_curvature`를 거칩니다. |
| 초기화 | `CurveCentering(read_enabled(params), read_camera_offset(params))`, `CurveExitLead(read_enabled(params, "CurveExitLead"))` |
| 주기적 갱신 | 500프레임마다 `set_camera_offset(read_camera_offset())`로 Settings 변경을 따라갑니다. 10프레임마다 `set_adaptive_shift(read_adaptive_shift())`로 `/dev/shm`을 읽습니다. |
| 안전장치 | `_target`에서 예외가 나면 `cloudlog.exception` 후 0을 돌려줍니다(보정이 controlsd를 죽이지 않도록). AdaptiveOffset(modeld)도 예외를 잡습니다. |
| 커밋 | 015df45(centering, exit lead 연결), 86a0dc5(adaptive shift 읽기 3줄) |

---

### C.8 남은 검증 요약
1. Curve exit lead 0.2 s: 도로 로그에서 출구 안쪽 offset, exit weave, torque를 확인(근거는 sim뿐).
2. Adaptive CameraOffset: b4·b5에서 작동 확인. 다음 로그에서 상한 0.28로 37.37N 터널 위치(목표 ≥ −0.10 m), 2.5-2.7 m 차로 학습 후 선 여유, 37.33N 좁은 터널을 확인. 커밋과 코드 주석 replay 수치 불일치(8/11/13% vs 9/13/15%)는 미정리.
3. Curve centering 운전자 양보: 도로에서 곡선 개입(`curve_more_entry`) 빈도가 줄었는지 확인.
4. Curve centering GAIN 2.0: 적용 후 우곡선이 운전자 선에 얼마나 다가갔는지 도로 측정.
5. 모델 look-ahead: 꺼진 상태 유지. 다시 켤 경우 같은 곡선 GPS 셀 비교를 다시 해야 함.

---

## D. 저속 조향 및 조향 관련 알림 · UX

대상 차량은 WK2 (`JEEP_GRAND_CHEROKEE_2019`, `HIGHER_MIN_STEERING_SPEED`)이고 `minSteerSpeed = 17.5 m/s` (63 km/h)입니다. opendbc 주석은 "17 on the way up, 13 on the way down once engaged"입니다.
관련 커밋은 `7083767`, `015df45`, `d9edd63`, `7fecd66`, `47aaed7`, `8b5f644`, `4232f50`입니다.

### D.1 개요: 동작 흐름

| 단계 | 담당 | 동작 |
|---|---|---|
| 1 | `controlsd` → `LowSpeedReengage.min_lat_speed()` | 이번 프레임에 lateral을 허용할 최저 속도를 정합니다. 비활성 상태에서는 entry 속도, 활성 상태에서는 hold 속도와 감속 중 wind-down 여유 속도 중 큰 값입니다. |
| 2 | `controlsd` → `LowSpeedReengage.update()` | 스티어 폴트, 운전자 토크, 적용 토크, EPS 모터 토크로 trial 속도의 성공·실패를 판정하고 `/data/low_speed_lateral.json`에 저장합니다. |
| 3 | `controlsd` | `actuators.torque *= torque_scale`을 적용합니다. 저속 entry 직후 `torque_scale`은 1 s에 걸쳐 0에서 1로 ramp되고, 그 외에는 1입니다. |
| 4 | chrysler `carcontroller` | LKAS bit는 `CC.latActive`를 따릅니다. lateral이 끝나면 토크를 `STEER_DELTA_DOWN`씩 wind-down하고, wind-down 중 47.6 km/h 미만에서는 즉시 0으로 cut합니다. |
| 5 | `car_specific` → `selfdrived` → `events` | `belowSteerSpeed` 알림을 1 s 지연 후 표시하고, 차임은 에피소드당 최대 1회입니다. 문구에는 실제 재개 속도가 들어갑니다. |

---

### D.2 저속 lateral 탐색: `LowSpeedReengage` (`selfdrive/controls/lib/low_speed_reengage.py`)

| 항목 | 내용 |
|---|---|
| 문제(증상) | 업스트림은 `minSteerSpeed`(63 km/h) 미만에서 `latActive`를 한 스텝에 끊었습니다. 코너 도중 토크가 순간 0이 되었습니다. controlsd 주석: "drivelog: 32/32 cuts at exactly minSteerSpeed, up to saturated torque". 63 km/h 미만 시내·정체 구간에서는 조향 보조가 없었습니다. |
| 근거 | **hold 근거**: EPS는 한 번 engage되면 `minSteerSpeed` 미만에서도 토크를 추종합니다(hold, dbb1463). 21개 WK2 루트를 -2.5 빌드로 주행한 결과 [-2.5, 0) 구간 12,121 assisted frames에서 corr 0.82, gain 80%(≥ `minSteerSpeed` 대비)였고, [-3.0, -2.5) 구간 89 frames에서 corr 0.93, gain 100%였습니다. **entry 근거**: 루트 7e-8e에서 54.5 km/h entry 103회 중 폴트 0회, 루트 8f(1af62ef)에서 51 km/h entry 10회와 49 km/h drop 3회 중 폴트 0회였습니다. **영구 폴트 하한**: 루트 95-97(b07c9b4)에서 ~47.3-47.4 km/h 미만에 0.7-0.9 s 연속 활성 후 PERMANENT LKAS 폴트가 2회 났습니다(trial 47.0/46.0 km/h, 폴트 47.4/46.7 km/h). 0.35 s 이내로 끝난 dip 20회와 47.3-48.0 km/h에서의 15 s는 폴트가 없었습니다. **torque ramp 근거**: 루트 7e-87(77a1df4, entry 59회, 폴트 0회)에서 entry 후 0.5 s 내 요청 토크는 0.39 FS(p90 0.76)였고, 76%는 2 s 내에 pressed 상태였습니다. **evidence 임계 근거**: drivelog G/H/I에서 driver 임계 40일 때 low entry의 38-49%만 판정되었고 hold 하강 속도는 ~1.8 km/h/주행시간이었습니다. 80일 때는 70-79%, ~3.5 km/h/h였고 gain은 243-257로 유지되었습니다. |
| 변경 내용 | 고정 속도 대신 **hold**(engage 후 유지되는 최저 속도)와 **entry**(새 engage 최저 속도, 항상 ≥ hold + GAP)를 1 km/h씩 내려가며 탐색하고 드라이브 간에 기억합니다. 각 값마다 confirmed 값이 있고, 한 STEP 아래가 trial입니다. trial이 `CONFIRMS`회 깨끗하게 사용되고 모터 gain(`Σ applied·motor / Σ applied²`, WK2는 모든 속도에서 ~255)이 `MIN_GAIN` 이상이면 그 trial이 confirmed가 됩니다. trial에서 폴트가 나거나 gain이 부족하면 그 드라이브 동안 confirmed 값으로 돌아가고, `MAX_FAILS`회 실패하면 탐색을 영구 중단합니다. confirmed 값에서 폴트가 나면(override 중이 아니고 STEP 이내일 때만) 한 STEP 올리고 탐색을 중단합니다. trial 폴트는 운전자 override 중이어도 계산합니다. 대부분의 low entry가 손을 얹은 상태에서 일어나기 때문입니다. |
| 파일 | `selfdrive/controls/lib/low_speed_reengage.py`, `selfdrive/controls/controlsd.py` |
| 커밋 | `015df45` (squash: b07c9b4, 603cfed, 6af141f 등), 이후 `7fecd66`, `4232f50`, `8b5f644`에서 수정 |
| 테스트 | `selfdrive/controls/tests/test_low_speed_reengage.py` (21개 케이스: `test_off_is_the_old_fixed_window`, `test_hold_lowers_after_clean_dips_with_evidence`, `test_hold_needs_torque_evidence`, `test_hold_fault_on_trial_returns_to_confirmed_then_stops`, `test_silent_refusal_fails_the_trial`, `test_fault_on_confirmed_hold_steps_back_up`, `test_entry_lowers_and_fails_like_the_hold`, `test_trial_faults_count_even_with_the_driver_on_the_wheel`, `test_entry_counts_from_the_first_applied_torque`, `test_never_below_abs_floor`, `test_state_persists`, `test_state_below_the_floor_is_clamped`, `test_torque_ramp_after_low_entry`, `test_other_brands_untouched`, `test_toggle_file` 등) |
| 토글 | `wk2_toggles/LowSpeedReengage`, 기본 ON. 자세한 내용은 D.6을 보십시오. |
| 상태 | 커밋 메시지(`015df45`) 기준 "Now 48 km/h hold / 50 km/h entry on the WK2"입니다. `selfdrive/car/tests/test_chrysler_low_speed_alert.py`의 fixture에 기록된 차량 상태(603cfed 이후)는 hold 47.96 / entry 50.1 km/h confirmed, `hold_fails = entry_fails = 2`(탐색 종료)입니다. |

#### HEAD 기준 상수 값

| 상수 | 값 | WK2 환산·의미 |
|---|---|---|
| `STEP` | `1/3.6` m/s | 1 km/h |
| `GAP` | `2/3.6` m/s | entry는 confirmed hold보다 2 km/h 이상 높게 유지 |
| `ABS_FLOOR` | `47.9/3.6` m/s | hold 탐색 하한 47.9 km/h. 탐색 그리드의 47.96 km/h는 EPS 한계보다 ~0.6 km/h 높습니다. |
| `START_HOLD_MARGIN` | 3.9 m/s | 초기 confirmed hold = 17.5 − 3.9 = 13.6 m/s (주석: "WK2 49 km/h") |
| `START_ENTRY_MARGIN` | 3.3 m/s | 초기 confirmed entry = 14.2 m/s (주석: "WK2 51 km/h") |
| `OFF_HOLD_MARGIN` | 3.0 m/s | 토글 OFF일 때 hold = 14.5 m/s (52.2 km/h, 계산값), entry = `minSteerSpeed` (63 km/h) |
| `CONFIRMS` / `MAX_FAILS` | 2 / 2 | |
| `HOLD_EVIDENCE_FRAMES` / `ENTRY_EVIDENCE_FRAMES` | 100 (1 s) / 50 | |
| `MIN_VISIT_FRAMES` | 10 | hold 아래에서 이 프레임 수 이상 머물러야 1회 사용으로 인정 |
| `MIN_GAIN` | 100 | gain이 이보다 낮으면 "EPS가 무시함"(폴트 없는 거부)으로 봅니다. |
| `EVIDENCE_MIN_TORQUE` | 0.05 | |
| `EVIDENCE_QUIET_DRIVER` / `EVIDENCE_MAX_DRIVER` | 40 / 80 | 40-80 사이에서는 요청과 반대 방향의 손 토크만 evidence로 씁니다. 같은 방향 손 토크는 모터 +4..+9를 만들어 gain을 위조할 수 있습니다. |
| `FAULT_WINDOW` | 3.0 s | entry 후 이 시간 안의 폴트는 entry 거부로 판정 |
| `HOLD_FAULT_WINDOW` | 1.0 s | lateral 종료(wind-down) 후 이 시간 안의 폴트도 hold 실패로 계산 |
| `PRESSED_WINDOW` | 2.0 s | pressed 후 이 시간 안의 폴트는 운전자 탓으로 보고 confirmed 값을 올리지 않습니다. |
| `ENTRY_LOCKOUT_WAIT` | 2.5 s | LKAS bit 재활성 lockout(2 s) 동안 entry는 첫 적용 토크 시점부터 계산 |
| `RAMP_SECONDS` | 1.0 s | 저속 entry 후 `torque_scale`을 0에서 1로 ramp |
| `WIND_DOWN_RATE` | `150/261` FS/s | 예전 3 units/20 ms 기준을 margin으로 유지합니다. D.3을 보십시오. |
| `WIND_DOWN_DONE_SPEED` | `47.6/3.6` m/s | carcontroller의 `LOW_SPEED_TORQUE_CUT`과 같은 값 |
| `STATE_FILE` | `low_speed_lateral.json` | `/data/` 아래(PC에서는 comma_home)에 둡니다. params 디렉터리는 `clearAll`이 삭제하므로 피했습니다. `STATE_VERSION = 1`이고 `min_steer_speed`가 바뀌면 파일을 무시합니다. |

#### 재진입(re-engage) 및 유지 조건 (`min_lat_speed`)

| 상태 | 반환 최저 속도 |
|---|---|
| 비대상 차량 | `max(minSteerSpeed, 0.3)` (업스트림과 동일) |
| 토글 OFF | 활성 중이면 `minSteerSpeed − 3.0`, 비활성이면 `minSteerSpeed` |
| 비활성 → 새 engage | `entry_floor()`: trial이 가능하면 `entry − STEP`, 단 `hold + GAP` 이상 |
| 활성 유지 | `max(hold_floor(), braking_floor, 0.3)`. `hold_floor()`는 trial이 가능하면 `hold − STEP`, 단 `ABS_FLOOR` 이상입니다. |
| `braking_floor` | `min(47.6 km/h + max(−aEgo, 0) × |applied_torque| / WIND_DOWN_RATE, minSteerSpeed)` (`7fecd66`) |

- 상태 파일의 hold가 `ABS_FLOOR` 미만이면(예전 빌드가 학습한 값) 그리드 위에서 floor까지 올리고 hold 탐색을 종료합니다(`hold_fails = MAX_FAILS`). 테스트는 `test_state_below_the_floor_is_clamped`입니다.
- 계산 예시(추정, 코드 상수로 직접 계산): 풀 토크(1.0 FS)로 −2 m/s²로 감속하면 `braking_floor`는 47.6 + 2 × 1.74 s × 3.6 ≈ 60.1 km/h입니다. 토크가 0이면 47.6 km/h이고, 이 경우 hold floor(≈47.96)가 우선합니다.

---

### D.3 저속 wind-down과 47.6 km/h 토크 cut (`carcontroller.py`, `values.py`)

| 항목 | 내용 |
|---|---|
| 문제(증상) | 업스트림은 lateral이 꺼지면 토크를 한 프레임에 0으로 만들었습니다. 저속 lateral 도입(`7083767`) 후에는 wind-down이 47.4 km/h 아래까지 이어져 EPS 영구 폴트가 났습니다. |
| 근거 | drivelog a4(d2ed7f5c5) seg 37: 55 km/h 우커브에서 풀 토크(−261), ACC off, 감속 −1.5..−2 m/s² 상황이었습니다. 47.9 km/h floor에서 lateral이 종료되었고, 3 units/20 ms로 wind-down(풀스케일에서 1.74 s)하던 중 0.96 s 후 41.8 km/h에서 114 units가 남은 상태로 PERMANENT LKAS 폴트가 났습니다(lateral 14.6분 상실). EPS 한계는 47.4 km/h 미만 ~0.7 s(95-97)입니다. |
| 변경 ① (`7083767`) | `HIGHER_MIN_STEERING_SPEED`에서 `minSteerSpeed` 미만일 때 LKAS bit는 `CC.latActive`면 True입니다. lateral이 아니게 되면 `vEgo < minSteerSpeed − 3.5`(50.4 km/h, 계산값)이고 `apply_torque_last == 0`일 때만 bit를 내립니다. override가 없는 종료에서는 `STEER_DELTA_DOWN` 단위로 wind-down합니다. pressed 또는 `steerFaultTemporary`이면 즉시 0입니다. |
| 변경 ② (`7fecd66`) | `LOW_SPEED_TORQUE_CUT = 47.6/3.6` m/s를 추가했습니다. wind-down 중 이 속도 미만이면 즉시 0으로 만듭니다(`wind_down()` helper). panda는 0으로 향하는 변화는 속도 제한 없이 허용합니다. `low_speed_reengage`에는 `braking_floor`를 추가했습니다(D.2). |
| 변경 ③ (`8b5f644`, 안전 감사) | wind-down은 `CC.enabled or CC_SP.mads.enabled`일 때만 합니다. 완전 disengage 후에는 panda가 0이 아닌 토크 프레임을 차단하므로 즉시 cut합니다. |
| 변경 ④ (`4232f50`) | WK2만 `STEER_DELTA_DOWN = 8`로 바꿨습니다(이전 3). 다른 Chrysler 플랫폼 값은 바뀌지 않았습니다(같은 분기의 Pacifica 등은 3, RAM·CUSW는 각자 기존 값). 근거는 ae-b3 커브 탈출 25회입니다. half-hold 도달 0.22 s(replay 0.28 s), 8 units에서는 0.02 s였고, 차량 lat accel 지연은 0.31 s(손 조향 0.12 s)였습니다. 256 → 0 단일 프레임 cut도 폴트가 없었습니다. down jerk는 3.0 m/s³(ISO 5.0)입니다. `WIND_DOWN_RATE`는 의도적으로 예전 150 units/s를 유지해 시간 여유가 ~2.7배입니다. |
| 현재 값 | `STEER_MAX = 261`, `STEER_DELTA_UP = 3`, `STEER_DELTA_DOWN = 8`(WK2), `STEER_THRESHOLD = 120`, `LOW_SPEED_TORQUE_CUT = 47.6 km/h` |
| 검증 | I-M replay에서 `minSteerSpeed` 미만 lateral 종료 209건을 다시 돌렸습니다. 기존 로직은 15건에서 47.4 km/h 미만 토크가 0.5 s를 넘었습니다(최대 1.59 s). 새 로직은 전부 0 s입니다. 76건은 lateral이 더 일찍 끝났습니다. 47.6 km/h에서 남는 cut은 보통 4-8 units, 최대 49입니다. |
| 테스트 | `selfdrive/car/tests/test_chrysler_wind_down.py` (`test_winds_down_while_mads_still_engaged`, `test_cuts_at_once_after_a_full_disengage`), `selfdrive/car/tests/test_chrysler_unwind.py` (`test_wk2_unwinds_faster_others_unchanged`, `test_wk2_limits_toward_zero_and_across_it`, `test_wk2_carcontroller_unwinds_8_per_frame`), `test_low_speed_reengage.py::test_braking_with_torque_ends_lateral_early_enough_to_wind_down` |
| 토글 | 없습니다. 항상 적용됩니다. |
| 남은 검증 | 8 units/20 ms로 바뀐 뒤 저속 영역 실차 폴트 여부를 확인해야 합니다. floor는 예전 rate를 가정하므로 보수적이지만(추정), 실차 로그가 아직 없습니다. |

관련 항목인 steeringPressed debounce(`7083767`, `carstate.py`)도 함께 적었습니다. `|steeringTorque| > 120`을 5 frames(50 ms) debounce합니다. 근거는 drivelog 5f-69에서 onset이 1,780회/h였고, 그중 81%가 0.1 s 미만이었으며 피크가 ~131이었다는 점입니다. 변경 후 ~480회/h(-77%)입니다. 저속 판정의 `steering_pressed` 입력이 이 값을 씁니다.

---

### D.4 저속 알림 `belowSteerSpeed` (`car_specific.py`, `events.py`)

| 항목 | 내용 |
|---|---|
| 문제(증상) | ① 업스트림은 다른 알림이 끼어들 때마다 알림을 다시 띄우고 차임도 다시 울렸습니다. drivelog 5df4f4a에서 2.6 h onroad 동안 차임 219회였고, 63 km/h를 넘지 않은 시내 43분 동안 64회였습니다. ② 문구 "Steer Assist Unavailable Below 63 km/h"는 hold 중 실제로 조향이 되고 있어도 표시되었습니다(52-63 km/h에서 36,445 assisted frames). ③ 8f-9b에서는 floor(~48 km/h)에서 drop마다 알림이 떠서 주행 시간당 16회, 40-65 km/h 체류 시간당 56-60회였습니다. ④ a4(d2ed7f5c5) 20 km/h 구간에서는 MADS override로 알림이 숨었다가 돌아올 때마다 차임이 울려 5 s에 3회, 44 km/h에서 1.2 s에 2회였습니다. |
| 변경 (`d9edd63`) | 조건이 `BELOW_STEER_SPEED_ALERT_DELAY`(1 s) 지속되어야 표시합니다. standstill 중에는 표시하지 않고 대기 시간에도 넣지 않습니다. `CC.latActive`이거나 main cruise가 켜지는 순간 re-arm합니다. 차임은 마지막 차임 후 120 s가 지나야 울리고, 그 외에는 `EventNameSP.belowSteerSpeedSilent`(같은 문구, 무음)를 씁니다. 문구는 `"Steer Assist Paused, Resumes at {entry} km/h"`로, 탐색이 현재 쓰는 entry 속도입니다. `Priority.LOWEST`, `AlertSize.small`, `AudibleAlert.prompt`, duration 0.4입니다. 이 시점에는 에피소드당 5 s만 표시했습니다. |
| 변경 (`47aaed7`) | 차임은 에피소드의 첫 `BELOW_STEER_SPEED_CHIME_SECONDS`(0.5 s) 동안만 울립니다(이후 다시 표시되어도 무음). 그리고 직전 `BELOW_STEER_SPEED_DROP_SECONDS`(3 s) 안에 lateral이 활성이었을 때(실제 drop)에만 울립니다. 쿨다운 120 s는 유지합니다. |
| 변경 (`8b5f644`, 안전 감사) | 5 s 제한(`BELOW_STEER_SPEED_ALERT_SECONDS`)을 삭제했습니다. 문구는 조향이 다시 가능해질 때까지 계속 표시하고, 차임은 에피소드당 최대 1회입니다. `RAM_DT`는 자체 gear 기반 로직이 있어 silent 이벤트를 내지 않습니다. |
| 히스테리시스 | `vEgo < minSteerSpeed + 0.5`이면 low_speed_alert를 켜고, `vEgo > minSteerSpeed + 1.0`이면 끕니다(업스트림과 동일). |
| 현재 상수 | `BELOW_STEER_SPEED_ALERT_DELAY = 1.`, `BELOW_STEER_SPEED_CHIME_COOLDOWN = 120.`, `BELOW_STEER_SPEED_CHIME_SECONDS = 0.5`, `BELOW_STEER_SPEED_DROP_SECONDS = 3.` |
| 연동 | `car_specific.below_steer_speed_silent`가 켜지면 `selfdrived.py`가 `events_sp.add(belowSteerSpeedSilent)`를 호출합니다. cereal `custom.capnp`에 `belowSteerSpeedSilent @25`가 추가되었습니다. silent 문구가 None이면 `"Steer Assist Paused (Low Speed)"`로 대체합니다. 표시 속도(`display_speeds`)는 `read_only=True`로 상태 파일을 최대 `DISPLAY_REFRESH_S = 10` s마다 다시 읽고, 파일에 쓰지 않습니다. 토글 OFF이면 entry는 `minSteerSpeed`(63 km/h)입니다. |
| 효과 근거 | 120 s 쿨다운으로 8f-9b의 차임이 ~45% 줄어듭니다(주석 수치). |
| 파일 | `selfdrive/car/car_specific.py`, `selfdrive/selfdrived/events.py`, `sunnypilot/selfdrive/selfdrived/events.py`, `selfdrive/selfdrived/selfdrived.py`, `cereal/custom.capnp`, `low_speed_reengage.py`(`low_speed_alert_text`) |
| 테스트 | `selfdrive/car/tests/test_chrysler_low_speed_alert.py`: `test_waits_then_shows_once_per_episode`, `test_chime_cooldown`, `test_no_chime_without_a_real_drop`, `test_standstill_does_not_count`, `test_alert_text_names_the_resume_speed` (상태 47.96/50.1 km/h이면 "Resumes at 50 km/h"; 토글 OFF이면 63; Toyota는 stock 문구) |
| 토글 | 별도 토글은 없습니다. 문구의 속도는 `LowSpeedReengage` 토글을 따릅니다. |
| 남은 검증 | 5 s 제한 삭제 후 실차 주행 중 표시가 계속 남아 있는 체감을 확인해야 합니다(추정: 시내 MADS 주행 중 작은 알림이 상시 표시됨). |

#### soundd (조향 알림 관련만, `d9edd63`·`8b5f644`)

| 변경 | 내용 |
|---|---|
| 스트림 복구 루프 | 오디오 장치 오류가 나도 종료하지 않고 5 s backoff 후 재시도합니다. 이유는 soundd가 죽으면 저속 차임을 포함한 모든 경고음이 사라지기 때문입니다. |
| 실패 카운트 (`8b5f644`) | `STREAM_HEALTHY_SECONDS = 30` 이상 돈 스트림만 카운트를 리셋합니다. `MAX_STREAM_FAILURES = 3`에 도달하면 exit하고 `processNotRunning`으로 화면 알림을 띄웁니다. 이전에는 열리자마자 죽는 스트림이 무한 무음 재시도를 했습니다. |
| 음량 | `SOUND_PRESSURE_TIMEOUT = 5` s 동안 `soundPressure`가 없으면(micd 다운, selfdrived가 `micd` exit을 무시함) `MAX_VOLUME`을 씁니다. `belowSteerSpeed`의 `AudibleAlert.prompt`가 최소 음량으로 묻히지 않게 하려는 것입니다. 근거는 micd PortAudio 오류로 인한 disengage 37/128건(5 루트, 431 이벤트)입니다. |

---

### D.5 조향 관련 기타 이벤트·UX (`d9edd63`, `8b5f644`)

| 항목 | 내용 |
|---|---|
| `controlsMismatchBootGrace` (`@24`) | 부팅 후 10 s 이내에 `mismatch_counter ≥ 20`이면(openpilot은 engaged인데 panda `controlsAllowed`는 false) "Steering assist initializing / Waiting for panda controls handshake"를 표시합니다(무음, `Priority.LOW`). 10 s 이후에는 업스트림과 같은 조건(`safety_mismatch` 또는 `mismatch_counter ≥ 200`)으로 `controlsMismatch`가 납니다. 업스트림에서는 `mismatch_counter` 경로에 boot grace가 없었습니다. MADS `lateral_mismatch_counter`에는 grace가 없습니다. |
| `safetyRxChecksInvalid` | 1.5 s debounce를 둡니다(부팅 직후 <0.5 s 펄스, 첫 부팅은 최대 ~1 s). 지속되면 언제든 `controlsMismatch`가 납니다. |
| 부팅 warmup (`PUBLISHER_WARMUP_GRACE = 20` s) | 근거는 4개 루트 / 126 세그먼트 / 37 hr에서 상승 edge 105/105가 t < 19.5 s였다는 점입니다. `8b5f644` 안전 감사에서 고친 점: dead service가 모두 unseen이면서 non-critical일 때만 `commIssue`를 숨깁니다. 이전에는 model이나 controls가 죽어도 20 s 동안 숨겼습니다. `liveParameters`(steer ratio), `livePose`, `liveCalibration`, `deviceState`, `managerState`, 카메라, `modelV2`, `controlsState`, `carControl`, `carOutput` 등은 critical입니다. `posenetInvalid`, `locationdTemporaryError`, `paramsdTemporaryError`는 한 번 OK가 된 후 또는 20 s 이후에만 발생합니다. |
| ACC cancel 억제 (`controlsd`) | 부팅 10 s 이내이고 `engageable`이 false일 때만 cancel을 억제합니다. Jeep ACC ECU가 hard fault 나는 것을 방지하기 위함입니다. |

---

### D.6 `wk2_toggles` 메커니즘과 params 키

| 항목 | 내용 |
|---|---|
| 문제 | release 브랜치는 prebuilt params 라이브러리를 씁니다. `params_keys.h`에 새로 추가한 키를 `Params.get_bool()`로 읽으면 `UnknownKeyName`으로 controlsd 시작이 실패했고, LKAS 명령 미송신으로 차량에 lane-sense 폴트가 났습니다. 또 `Params.clearAll`(manager 시작, onroad/offroad 전환)은 params 디렉터리에서 모르는 파일을 지우므로, 거기에 쓴 스위치는 다음 주행 때 사라집니다. |
| 변경 | `curve_centering.read_enabled(params, key)`가 1순위로 `<params_dir의 부모>/wk2_toggles/<key>`(장치에서는 `/data/params/wk2_toggles/<key>`)를 읽고, 2순위로 기존 params 경로를 읽습니다. 내용이 `0`, `false`, `False`이면 OFF이고, 파일이 없거나 읽을 수 없으면 ON입니다. `low_speed_reengage.read_toggle()`은 이 함수를 재사용합니다. |
| 커밋 | `015df45`(params 경로 파일 직접 읽기), `8b5f644`(`wk2_toggles` 디렉터리 추가), `86a0dc5`(AdaptiveCameraOffset) |
| 사용법 | 예: `echo 0 > /data/params/wk2_toggles/LowSpeedReengage` |

| 토글 키 | 기본값(파일 없음) | 읽는 곳 / 주기 | `params_keys.h` 등록 | 효과 |
|---|---|---|---|---|
| `LowSpeedReengage` | ON | controlsd 시작 시, 이후 500 frames(5 s)마다 다시 읽음. selfdrived 표시용은 10 s 캐시 | 없음 | OFF이면 hold `minSteerSpeed − 3.0`, entry `minSteerSpeed`로 고정하고 탐색·저장하지 않음 |
| `CurveLaneCentering` | ON | controlsd 시작 시(`read_enabled`) | `{PERSISTENT \| BACKUP, BOOL, "1"}` | 커브 중앙 유지(다른 섹션) |
| `CurveExitLead` | ON | controlsd 시작 시(`read_enabled(params, "CurveExitLead")`) | 없음 | 커브 탈출 lead(다른 섹션) |
| `AdaptiveCameraOffset` | ON | modeld가 60 frames마다 읽음(`camera_offset_helper.read_adaptive_enabled`, 같은 디렉터리 규칙이지만 params 경로 fallback은 없음) | 없음 | 적응형 CameraOffset(다른 섹션) |

`params_keys.h` 변경(`015df45`, 조향 관련):

| 키 | 변경 |
|---|---|
| `CameraOffset` | 기본값 `"0.0"` (이전 WK2 빌드의 기본값은 `"0.07"`) |
| `CurveLaneCentering` | 신규, `"1"` |
| `CarParamsPrevRoute`, `LiveParametersV2`, `LiveTorqueParameters` | `BACKUP` 플래그 추가 (torqued/paramsd 캐시 검증용) |

- 테스트: `wk2_toggles` 경로 자체는 `selfdrive/controls/tests/test_curve_centering.py`가 `TOGGLE_DIR` 파일로 `read_enabled`를 검증합니다. `test_low_speed_reengage.py::test_toggle_file`은 params 경로 fallback만 검사합니다.
- 남은 검증: `CurveLaneCentering`과 `CurveExitLead`는 controlsd 재시작 시에만 반영됩니다(코드상 주기적으로 다시 읽지 않음).

---

### D.7 상태와 남은 검증 요약

| 항목 | 상태 |
|---|---|
| 저속 hold/entry 탐색 | 차량 상태 47.96 / 50.1 km/h confirmed, 탐색 종료(fails 2/2, `test_chrysler_low_speed_alert.py` fixture 기준). 영구 폴트 하한 47.9 km/h는 고정입니다. |
| 47.6 km/h cut + braking floor | replay 209건에서 47.4 km/h 미만 토크 0 s. 8 units wind-down 적용 후 실차 저속 폴트 재확인이 필요합니다. |
| 저속 알림 | 지연 1 s, 차임 1회/에피소드(실제 drop + 120 s 쿨다운), 문구 상시 표시(`8b5f644`). 차임 빈도 감소의 실측(8f-9b 대비)은 아직 없습니다. |
| 테스트 실행 | 테스트는 아래 '테스트' 절의 명령으로 전부 통과(9ab671e, 96개). |

---

## E. 실험 기록 (이번 세션)

### E.1 토크 해제 속도 (STEER_DELTA_DOWN) → 8 채택 (4232f50)
* 탈출 시 유지 토크가 3 units / 20 ms로만 빠져서 1–2 s가 걸렸습니다.
* replay 결과, 적용 토크 지연은 down rate에 따라 3: 0.28 s, 6: 0.06 s, 8: 0.02 s, 12: 0.01 s였습니다.
* panda는 0 쪽으로 줄이는 건 속도 제한 없이 허용합니다(A.3 참조). 0을 넘어 부호가 바뀌는 구간은 계속 3으로 제한됩니다.
* 시뮬은 plant에 stiction이 없어서 이득이 작게 나왔습니다(exit_err 0.3549 → 0.3508, 고주파 토크 +3%). 실차 이득은 더 클 것으로 봅니다.

### E.2 적응형 센터링: A(controls 보정) vs B(학습된 CameraOffset) → B 채택 (86a0dc5)
| | A: controlsd 곡률 보정 | B: CameraOffset 학습(이미지 shear) |
|---|---|---|
| 원리 | 직선에서 치우침만큼 곡률 추가 | 모델이 보는 화면을 밀어서 **plan 자체**가 이동 |
| 한계 | 모델이 원래 라인으로 되돌리려 버팀 | 모델이 shift를 얼마나 따라가는지에 의존 (폐루프로 해결) |
| a4 터널 replay | 0.251 → 0.221 m | 0.240 → 0.137 m |

B 구현은 독립 리뷰를 두 번 거쳤습니다. 1차 리뷰에서 나온 중요 결함과 수정:
1. 학습기가 이미 밀린 화면(모델 프레임)에서 측정해서 0.10 m가 남음 → **도로 기준 오차**(모델 프레임 치우침 − 실제 적용된 shift)를 적분.
2. 지연(helper 2.4 s + 차 반응)으로 오버슈트 → Smith predictor(차 지연 2.5 s 가정, Ti 2 s).
3. 커브에서 학습값이 감쇠했다가 다시 학습됨 → 학습값은 유지하고, 적용값만 커브(0.25–0.6 m/s²)에서 fade.
4. curve centering이 CameraOffset만 알아서 기준이 어긋남 → `/dev/shm/wk2_adaptive_camera_offset`로 적용값을 공유하고, 2차 리뷰를 반영해 **frame 변환으로만** 반영(`deadband + dir·a`, `bsm_margin − dir·(c+a)`).
5. 커브 탈출 때 일부를 잊어버림, ±0.35 m 총합 clip에서 wind-up, 쓰기 실패 처리 → 모두 수정, 회귀 테스트 추가.

replay 결과(0.15 m 넘게 벗어난 시간):

| 빌드 | 터널 | 일반 도로 | 커브 |
|---|---|---|---|
| 47aaed7 | 36% → 8% | 25% → 16% | 41.6 → 42.4% |
| f829f23 | 16% → 11% | 17% → 13% | 33.3 → 36.0% |
| d2ed7f5 | 17% → 18% | 18% → 14% | 39.1 → 40.0% |

폐루프 안정성 시뮬(모델 bias 0.18 m, 실제 차 지연을 바꿔 가며):

| 실제 차 지연 | 1.0 s | 1.5 s | 2 s + 1 s 지연 | 4 s + 1 s | 4 s + 2 s |
|---|---|---|---|---|---|
| 최종 오차 | +0.029 | +0.022 | −0.003 | −0.027 | −0.046 m |

### E.3 look-ahead 최적화 → 모델 look-ahead 끔 유지, exit lead 0.2 s (9ab671e)
**방법**
* 저장된 모델 plan(`acceleration.y`)으로 다른 action time의 desiredCurvature를 다시 만들었습니다. 로그 값과 상관 0.989, gain 1.00으로 일치합니다.
* 커브가 많은 f829f23/47aaed7 48 세그먼트에서 폐루프 시뮬을 돌렸습니다(현 컨트롤러, down 8, 피팅된 plant).
* 실주행 비교: look-ahead 설정이 다른 빌드(A: 0.24 s <56 km/h · 0.12 s 66–80 km/h, B: 0.12 s <80 km/h, 0: 없음)를 같은 지표로 비교했습니다.

**시뮬 결과** (안쪽 = 차선 중심에서 커브 안쪽 m, 기준 = 현재 설정)
| 변형 | 탈출 안쪽 | 커브 안쪽 | 탈출 weave | 고주파 토크 | 포화 % |
|---|---|---|---|---|---|
| 현재 (exit lead 0.1) | 0.0512 | 0.0717 | 0.2141 | 7.71 | 0.094 |
| 모델 look-ahead 0.1 s | 0.0499 | 0.0692 | 0.2136 | 8.66 (+12%) | 0.135 |
| 모델 look-ahead 0.2 s | 0.0477 | 0.0673 | 0.2129 | 9.18 (+19%) | 0.164 |
| 진입만 0.2 s | 0.0588 | 0.0815 | 0.2133 | 8.08 | 0.150 |
| 진입+탈출 0.2 s | 0.0485 | 0.0681 | 0.2130 | 8.17 | 0.161 |
| **exit lead 0.2 s** | **0.0474** | **0.0664** | 0.2139 | 7.75 (+0.5%) | 0.097 |
| exit lead 0.3 s | 0.0444 | 0.0624 | 0.2135 | 7.78 | 0.102 |
| exit lead 0.4 s | 0.0419 | 0.0593 | 0.2132 | 7.79 | 0.105 |

**실주행 비교** (커브 중 차량 횡가속 0.15–0.6 Hz weave, m/s²)
| 속도 | look-ahead A 빌드 | B (d2ed7f5) | 없음 (47aaed7 / f829f23) |
|---|---|---|---|
| 66–80 km/h | 0.134–0.152 | **0.253** | 0.081 / 0.147 |
| 80+ km/h | 0.082–0.144 | 0.141 | 0.089 |

* 진입·탈출 때 차선 위치는 빌드 간 차이가 ±2 cm 안이라, look-ahead가 위치를 개선했다는 근거는 없습니다.
* 모든 빌드에서 진입·커브·탈출 모두 0.05–0.09 m 안쪽이라, 진입이 늦은 게 아닙니다.

**결론과 한계**
* 모델 look-ahead는 모델 입력을 바꿔서 모델↔차 루프가 생기고, 그 때문에 흔들림이 커집니다 → 끔 유지.
* 진입 lead는 차를 더 안쪽으로 밀어 넣음 → 쓰지 않음.
* exit lead는 시뮬 범위 안(0.4 s까지)에서 길수록 계속 좋아졌고 최적점이 나오지 않았습니다. 0.2 s는 **최적값이 아니라 보수적인 출발점**입니다. 이유:
  1. 실차는 시뮬보다 탈출이 느립니다(0.24 vs 0.06 s). 같은 lead라도 효과가 더 큽니다.
  2. 모델의 재계획 반응이 시뮬에 없습니다.
  3. down rate 8과 같은 방향의 변경이라 겹치면 구분이 안 됩니다.
* 다음 로그 판단 기준: 탈출 때 아직 안쪽에 남고 늦으면 0.3 s, 바깥으로 흐르거나 다시 꺾으면 0.15 s.

### E.4 채택하지 않은 것
| 항목 | 이유 |
|---|---|
| 차선 변경 동작 수정 | 운전자 습관이라 손대지 않음 |
| 손을 얹었을 때(120 미만) 양보 | 운전자 요청으로 안 함(`HAND_YIELD = {}`). 세게 누를 때만 error 90% |
| 코어 재할당, lagd 범위 변경 | 근거 부족, 현 상태 유지 |
| flat P (jitter 대책) | 속도별 P schedule 유지 |
| 이벤트 ordinal 충돌 | 다음 upstream rebase 때 정리 |

### E.5 openpilot v1.0에서 가져온 작은 수정
openpilot v1.0(2026-12-15)과 포크 기준점(master 2026-06-20, opendbc `75889fd`)을 비교했습니다. 횡제어 스택, Chrysler 차량 코드, panda 토크 한계는 v1.0에서 동작 변화가 없습니다. Autospeed와 주행 성향은 openpilot 종방향 차량 전용이라 WK2와 무관합니다. 그래서 아래 7개만 손으로 가져왔습니다.

| 업스트림 | 내용 | 포크 적용 |
|---|---|---|
| `41cae16` #39601 (+ `a3cfccf` 테스트) | locationd 입력 오류 허용 0.1 s → 0.5 s (`INPUT_INVALID_LIMIT` 2 → 10) | 그대로 |
| `9ada6b9` #39384 | 과도 조향 검사: yaw rate와 조향각이 같은 방향으로 ISO 한계를 넘고 paramsd가 valid일 때만 판정. 종방향도 1 s 버퍼 | `vehicleParameters` 대신 `liveParameters` 사용 |
| `612d97c` #38573 | 후진 중 paramsd 학습 금지 | 그대로 |
| `d3058de` #38501 | LDW 깜빡이 쿨다운이 20 Hz 루프에서 DT_CTRL을 써서 0.5 s였음 → 5 s | 그대로 |
| `8201ea4` #39549 | 인게이지 전부터 누르던 핸들은 차선변경 넛지로 안 셈(새로 누른 힘만 인정) | sunnypilot desire_helper에 수동 적용 |
| `4532320` #38276 | 인게이지 전에 켠 깜빡이도 인게이지 후 preLaneChange 진입 | 위와 같음 |
| `89e7e0a` #39244 | 부팅 시 /dev/snd 권한을 micd/soundd 시작 전에 설정(PortAudio 오류 원인) | AGNOS 18.4라 필요. v1.0은 AGNOS 20.8이 처리 |

차선변경 두 건은 넛지로 차선을 바꾸는 습관 자체는 바꾸지 않습니다. 인게이지 순간의 경계 상황만 고칩니다.

### E.6 20% 개선 탐색 → NNLC 오차 입력에 지연된 요청 사용 (v1sp) 채택
다섯 갈래(실제 로그 오차 분해, 기준 신호, 피드백, 피드포워드, 액추에이터)를 탐색하고 반박 검증했습니다. 스크립트와 결과는 장치 밖 작업 디렉터리(`/home/user/wk/x/`)에 있습니다.

| 항목 | 내용 |
|---|---|
| 평가기 | 기존 폐루프 시뮬(plant2)은 실제 차보다 느림: 오차 0.158 vs 실제 로그 0.121. 로그의 실제 차 움직임에 바뀐 토크의 응답만 더하는 residual(delta) 평가기를 추가했고, 실제 로그를 0.3% 이내로 재현 |
| 실제 오차 예산 | 운전자 누름이 시간 8%, 제곱오차 62%(누름 시작 시간당 362회, 0.3 s 미만 139회). 손 뗀 오차의 65–71%는 차 반응 지연(0.1 s + 0.3 s), 커브 진입·탈출이 시간 9%에 오차 54%. 요청 떨림 13% |
| 결론 | 공식 지표에서 20% 이상 좋아지는 변경은 없음. 변화율 제한을 아예 없애도 추종 오차는 -3.6%뿐이라 지연 보상, pre-ramp, PID/KI/D, FF 보정은 모두 5% 이내. NN FF는 실제 필요 토크의 0.91–1.11배로 이미 맞음 |
| 채택 | NNLC 오차 입력(`nnff_setpoint_input`)의 목표값만 v1 베이스가 넘겨준 lat_delay 지연 요청으로 바꿈. FF, 마찰 입력, 고횡가속도 error blend는 지연 없는 요청 유지. 파라미터 없음 |
| 효과 (47 세그먼트) | 활성 구간별 0.4–3 Hz 토크 명령 떨림 -30%(게인 0.7/1.0/1.3, 지연 +0.1 s, 홀드아웃 양쪽, 마찰 플랜트), residual 평가기 -28%. 공식 hf_rms는 -10%(그 값의 63%가 인게이지·해제 경계 잡음). 비용: 오차 +0.6..+1.9%, 탈출 과회전 ≤ +2.6%, 포화 감소 |
| 저장소 구현 재확인 | closedloop4 v1, DOWN 8: err +1.7%, hf_rms -9.9%, err_vs_model +1.4%, exit_overturn +1.1% (검증 단계 수치와 동일) |
| 탈락 | 마찰 입력 줄이기/FF 절반(선형 플랜트 산물 위험, 실제 로그와 불일치, 오차 가드레일 초과), one-euro 필터(효과 비슷, v1sp와 합치면 오차 +5% 초과), 탈출 리드 0.4 s(과회전 -2~3%뿐), deadband, 2-DOF, jerk FF |
| 한계 | 줄어드는 것은 명령 토크의 떨림. 핸들·차체가 덜 흔들리는지는 도로에서 확인 필요 |
| 코드 | `nnlc.py` `NNLC_DELAYED_ERROR_SETPOINT`, 토글 `NnlcDelayedErrorSetpoint`. v0 베이스에서는 넘겨받는 setpoint가 미래 요청 자체라 효과 없음 |
| 테스트 | `test_latcontrol.py::test_nnlc_delayed_error_setpoint` |

### E.7 커브에서 운전자 조향 의도와 충돌 → 센터링에 운전자 라인 기억 채택
목표: NNLC는 유지하고, 695de15의 커브 안쪽 쏠림 개선은 그대로 두면서 b9_7 등에서 운전자와 부딪히는 원인을 없앰. 스크립트는 장치 밖 작업 디렉터리(scratchpad `cf/`)에 있습니다.

**Phase 1: 충돌 분류** (b4–b9, 651회 누름; 이 중 커브 안 103회)
| 항목 | 결과 |
|---|---|
| 방향 | 급커브에서 운전자는 안쪽으로 누름(51회 중 41회). 이전 보고의 "바깥쪽" 표현은 부호 오류였음 |
| 상황 | 안쪽 누름 진입 59 / 정상 104 / 탈출 61. 차가 덜 도는 것이 아님(원하는 값보다 -0.03..-0.04 부족) → 운전자는 더 깊은 라인, 늦은 풀림을 원함 |
| 원인 | (1) 커브 센터링: 누르는 동안만 양보하고 놓으면 2 s 만에 다시 바깥으로 밀어냄. 695de15에서 놓은 뒤 3 s간 바깥 보정 0.064→0.082 m/s²·s로 커짐. (2) exit lead: 운전자 입력을 보지 않아, 운전자가 커브를 잡고 있는 동안에도 일찍 풀어줌 |
| b9_7 | 36.5 s 차가 왼쪽 커브 바깥 0.07–0.11 m인데 exit lead가 풀고 운전자는 +147로 버팀. 41–43 s 차가 안쪽 0.14–0.46 m인데 센터링이 바깥으로 밀어 운전자가 3–4회 다시 누름 |
| 영상 | b9_7 영상 없음. b7_19(39–45 s, 터널 커브)에서 운전자 안쪽 누름 중 차는 차선 안 → 더 깊은 라인 선호로 판단 |

**Phase 2: 수정안 (채택)**
커브 센터링에서 안쪽 누름 후 놓은 위치를 그 커브가 끝날 때까지 운전자 라인으로 허용폭에 더함(최대 `DRIVER_LINE_MAX` 0.30 m, Phase 4에서 0.10 m로 축소). 그 라인을 넘어서면 다시 보정. 커브 끝(직선 또는 반대 방향이 `CURVE_END_S` 0.5 s), 횡제어 꺼짐, 바깥쪽 누름이면 즉시 해제하고, 바깥쪽 누름으로 해제될 때는 보정이 TAU 대신 다음 모델 프레임에 바로 돌아옴. 손 뗀 커브는 동일. exit lead는 그대로.

**Phase 3: 검증** (5928801/2d37b43 로그 229 세그먼트, 누름 221회; 실제 컨트롤러는 Chrysler 토크 제한, CAN 단위·s 합)
| 평가 | 원래(0.08-CO) | 695de15 | 채택안 |
|---|---|---|---|
| 손 뗀 커브 안쪽 위치, 5928801 | +0.101 m | +0.060 | +0.060 (개선 유지) |
| 안쪽 누름 중 / 놓은 뒤 3 s 바깥 보정 (센터링, m/s², m/s²·s) | 0.013 / 0.064 | 0.018 / 0.082 | 0.008 / 0.017 |
| 실제 컨트롤러 안쪽 누름 반대 토크 / 놓은 뒤 복귀 | 726 / 2487 | 837 / 3081 | 798 / 2666 (나빠진 회 0 / 1회 +0.5) |
| 실제 컨트롤러 바깥쪽 누름 반대 토크 / 복귀 | 3922 / 5966 | 3748 / 5578 | 3749 / 5572 (+0.03% / -0.1%) |
| 실제 컨트롤러 직선 누름 반대 토크 / 복귀 | 2853 / 6545 | 2843 / 6533 | 2850 / 6537 (+0.26% / +0.06%) |
| 폐루프(plant2) 안쪽 누름 놓은 뒤 3 s 누름 반대쪽 최대 이동 / 반대 토크 | 0.700 m / 82.3 | 0.715 / 88.4 | 0.704 / 84.3 (1% 넘게 나빠진 회 0 / 1) |
| 폐루프 바깥쪽·직선 | | | 695de15와 같음(평균 차 ≤ 0.03%) |

직선 +0.26%의 가장 큰 회(b4_5 40.6 s, +5.7)는 그 앞뒤 3 s 동안 센터링 출력이 695de15와 똑같음. 17 s 앞의 차이가 컨트롤러 상태로 이어진 리플레이 잡음.

**탈락한 시행**
| 시행 | 결과 |
|---|---|
| 라인 기억 + exit lead 끄기, 바깥쪽 누름 해제 없음 | 바깥쪽 누름 반대 토크 +5.8%, 복귀 +19% |
| + 바깥쪽 누름 해제 | +2.0% / +0.8% |
| + exit lead 위치 게이트(안쪽 0.15 m 넘으면 끄지 않음) | +1.7% |
| 분리: exit lead 끄기만 | 바깥쪽 +1.6%(대부분의 원인), 안쪽 이득은 작음 → exit lead 변경 전부 제외 |
| 센터링만, 즉시 복귀 없음 | 바깥쪽 +0.1% / +0.3% → 즉시 복귀 추가로 해소 |

**Phase 4: 외부 재검증 자료 검토와 라인 축소 (채택, 위 Phase 2의 0.30 m를 대체)**
| 항목 | 내용 |
|---|---|
| 정정 1 | c4cb803의 "개선 유지"는 누르지 않은 커브에서만 맞음. 누른 커브까지 넣으면 30 cm 넘게 안쪽에 있는 시간이 695de15보다 늘고 원래 코드와 비슷해짐. b8_2에서는 운전자와 openpilot이 같은 방향으로 조향했는데도 라인을 기억해 차가 안쪽에 남음 |
| 정정 2 | b9_7은 c4cb803으로 해결되지 않음(놓은 뒤 복귀 203 → 201). 이번 수정으로도 그대로(203) |
| 정정 3 | Phase 3 표의 실제 컨트롤러·폐루프 값은 "원래" 기준에 라인 기억이 섞여 계산됨(기준 클래스가 저장소 코드를 상속). 방향은 같지만 크기는 아래 표가 맞음 |
| 변경 | `DRIVER_LINE_MAX` 0.30 → 0.10 m. 누르는 동안 openpilot 토크(carOutput)가 운전자와 반대로 `DRIVER_LINE_MIN_TORQUE`(최대의 2%) 넘게 작용했을 때만 라인을 기억 |

**정정: Phase 3과 아래 표의 커브 센터링 재생은 자동 옵셋을 0으로 놓고 계산된 값입니다. 바로잡은 값은 [E.9](#e9-고정-평가-스크립트-toolswk2_eval)에 있고, 채택 결론은 같습니다.**

229 세그먼트, 누름 221회. 위치는 단순화한 1차 모형, 토크는 CAN·s 합
| 평가 | 원래 | 695de15 | c4cb803 | 채택안 |
|---|---:|---:|---:|---:|
| 커브에서 30 cm 초과(b6–b9) | 13.79 s | 10.48 | 14.22 | 10.76 |
| 그중 b8_2 | 1.95 s | 1.00 | 3.30 | 1.00 |
| 안쪽 누름 반대 토크 / 놓은 뒤 3 s 복귀 | 726 / 2486 | 790 / 2695 | 761 / 2436 | 773 / 2528 |
| 바깥쪽 누름 반대 토크 / 복귀 | 3922 / 5966 | 3800 / 5652 | 3802 / 5638 | 3800 / 5653 |
| 폐루프 안쪽 누름 반대 토크 평균, 이득 1 / 2.4 | 87.1 / 75.1 | 89.1 / 76.1 | 85.8 / 74.3 | 87.3 / 75.0 |
| 폐루프에서 695de15보다 1 CAN·s 넘게 나빠진 회(221회), 이득 1 / 2.4 | 22 / 25 | - | 5 / 5 | 2 / 3 (최대 +4.1) |

악화가 0은 아님. 한 번의 1 CAN 변화만으로 생기는 차이는 최대 0.5 CAN·s. 같은 로그로 고르고 평가했으므로 새 주행 로그로 확인 필요.

남은 확인: 도로에서 커브 안쪽 누름 뒤 다시 누르는 횟수, 커브에서 0.30 m 넘게 안쪽에 있는 시간. b9_7형 충돌은 미해결이며 로그와 영상이 함께 있는 주행이 필요.

### E.8 d5c41f5 주행 확인, 자동 옵셋 변경안 검증, 영상 판독 → 코드 변경 없음

주행: ba(695de15, 조향 5.7분), be(c4cb803, 8.9분), bf(d5c41f5, 32.7분, 내부순환로·북부간선도로 야간). 영상: bf 15·22·23·36·38·39·42, be 16 구간의 전방 카메라.

| 확인 항목 | 결과 |
|---|---|
| 조향 고장 | ba·be·bf 모두 0건 |
| 52 km/h 이상에서 조향 유지 | 100%. 저속 진입 17 + 14 + 18회 중 3 s 안에 끊긴 것 0회(b9는 26회 중 14회, b105854 이전 빌드) |
| 커브에서 30 cm 넘게 안쪽(bf에 각 코드를 재생, 모델 프레임) | 원래 47.1 s, c4cb803 36.3 s, d5c41f5 31.3 s(정정: 처음 적은 51.0 / 37.4 / 31.6 s는 E.9의 재생 오류가 있는 값) |
| 운전자 개입(조향 1시간당) | b6–b9 490회 → bf 112회. 도로와 시간대가 달라 전부 코드 효과로 볼 수는 없음 |
| 직선 치우침(bf, 도로 기준) | 평균 7.7 cm, 15 cm 초과 11.1%. 옵셋이 상한 0.28 m에 닿은 119 s의 잔여 치우침은 평균 1.8 cm |

측정 기준 정정: 차선 위치 통계는 모델 프레임(자동 옵셋이 적용된 차선선) 값입니다. 횡가속 0.25–0.6 m/s²의 완만한 커브에서는 옵셋이 일부 남아 있어 실제보다 크게 나옵니다. bf의 완만한 커브에서 30 cm 넘게 안쪽에 있던 시간은 모델 프레임 19.3 s, 도로 기준 9.4 s입니다. 0.6 m/s² 이상은 차이가 없습니다(19.3 / 19.1 s). 빌드 간 비교는 같은 기준이라 결론은 같습니다.

자동 옵셋 변경안(b4–bf 재생, 직선 60분, 차는 옵셋을 1차 지연 1.5 s로 따라간다고 가정)

| 안 | 직선 15 cm 초과 | 그 밖의 결과 | 판정 |
|---|---:|---|---|
| 현재 | 14.7% | 커브 30 cm 초과 안쪽 31.2 s | 유지 |
| 커브에서도 옵셋 유지 | 14.8% | 커브 안쪽 42.8 s(bf만: 21.4 → 47.9 s) | 기각 |
| 차선 변경 뒤에도 학습값 유지 | 15.1% | 변경 뒤 10 s간 15 cm 초과 24.7 → 28.6% | 기각 |
| 주행 평균값으로 복귀 | 15.1% | 변경 뒤 27.2% | 기각 |
| 학습 빠르게(TI·TAU 2.0 → 1.2 s) | 13.0% | 평균 치우침 8.1 → 7.8 cm, 옵셋 방향 전환 188 → 237회 | 효과가 작아 적용 안 함 |
| 위 + 학습 시작 10 → 7 cm | 12.1% | 중앙에 있을 때도 약 1 cm 흔들림, 방향 전환 318회 | 기각 |

유지안이 나빠지는 이유: 모델의 치우침이 차량 고유값이 아니라 차선과 구간마다 달라집니다(b4에서 학습값 −0.27 ~ +0.15 m, b5에서 +0.22 ~ −0.23 m).

영상 판독(bf)

| 구간 | 장면 | 판정 |
|---|---|---|
| 23분 11–18 s | 트럭 뒤 S자 연결로 | 운전자가 안쪽으로 조향해 8 → 40 cm 안쪽. openpilot 토크는 대부분 커브 방향이었고 충돌 아님 |
| 42분 | 터널 안 완만한 왼쪽 커브 | 모델 프레임 24 cm, 도로 기준 약 6 cm. 쏠림 아님 |
| 36분 | 중앙분리대 옆 1차로, 오른쪽으로 버스 통과 | 모델이 오른쪽으로 약 30 cm 붙으려 했고 자동 옵셋이 3 cm로 되돌림 |
| 38분 5–7 s | 단일 차로 S자 연결로 | 61 cm 안쪽은 운전자 조향의 결과. 놓은 뒤 2 s에 24 cm |
| 39분 22–25 s | 방음벽 옆 오른쪽 급커브 | 바깥으로 32–41 cm. 아래 "급커브 진입" 참조 |
| 22분 17–29 s | 오른쪽으로 도는 연결로 | 토크 261, 바깥으로 25–29 cm 두 번 |
| 15분 16–18 s | 빗금 분기 구간, 차선 폭 4.5 m로 인식 | openpilot은 오른쪽 최대 토크, 운전자는 왼쪽. 판정 보류 |

급커브 진입(bf 39분, bf 22분, be 16분, 62–66 km/h, 요구 횡가속 2.4–3.0 m/s²)
* 모델 요청이 약 1.2 s 만에 0.2 → 2.8 m/s²로 오릅니다. 제어기 명령은 요청이 0.5–1.2 m/s²일 때 이미 포화하고, 실제 토크는 증가율 한계(20 ms에 3, 초당 150)로 1.4–1.6 s에 걸쳐 오릅니다.
* 1.65 s 앞 plan 위치에서 구한 횡가속도 같은 시각의 요청과 비슷해서(bf 39분 21.4 s: 1.0 대 0.75 m/s²), 앞당겨 쓸 정보가 plan에 없습니다. 급커브만 골라 앞당기는 조건을 걸면 그 시점에는 이미 증가율 한계에 걸려 있어 효과가 없고, 조건 없는 진입 lead는 일반 커브에서 차를 더 안쪽으로 보내 E.3에서 기각했습니다.
* 결론: 제어 변경으로 해결할 수 없음. 요구 횡가속 2.2 m/s² 이상인 연결로는 진입 전에 감속하거나 운전자가 조향해야 합니다.

### E.9 고정 평가 스크립트 (`tools/wk2_eval`)

조향 변경안을 매번 같은 로그, 같은 기준으로 채점합니다. 전에는 평가 스크립트를 그때그때 만들었고, 그 때문에 기준 코드가 섞이거나(E.7 정정 3) 입력이 빠지는(아래) 오류가 있었습니다.

```
python tools/wk2_eval/extract.py --data DIR b4 b5 b6 b7 b8 b9 ba be bf          # 로그 저장소에서 한 번만(gh 필요)
python tools/wk2_eval/evaluate.py --data DIR --baseline d5c41f5 --candidate WORKTREE
python tools/wk2_eval/evaluate.py --data DIR --baseline d5c41f5 --candidate HEAD --confirm --note "무엇을 왜"
```

| 항목 | 방식 |
|---|---|
| 기준 고정 | 커밋마다 소스를 따로 꺼내 별도 프로세스에서 실행. 다른 위치의 코드가 불려 오면 중단 |
| 비교 방식 | 로그를 만든 빌드를 먼저 재생하고, 후보가 그 빌드와 다르게 움직이는 만큼만 차 위치를 옮김(1차 지연 1.5 s) |
| 로그 구분 | 선정용 b4–b9, 확인용은 그 뒤의 모든 루트. 후보는 선정용으로 고르고, 고른 하나만 `--confirm`으로 확인 |
| 기록 | `--confirm` 결과는 `ledger.jsonl`에 쌓임. 확인용 로그를 볼 때마다 독립성이 줄어들므로 횟수도 표시 |
| 위치 기준 | 도로 기준(적용된 자동 옵셋을 뺀 값). E.7·E.8의 모델 프레임 값과 직접 비교하지 말 것 |

판정(결과를 보기 전에 정함. 기준값은 임의로 정한 것이라 바꾸려면 결과와 무관하게 바꿀 것)
* 항목: 커브 30 cm 초과 안쪽, 커브 20 cm 초과 바깥, 직선 15 cm 초과, 누름(커브 안쪽·바깥쪽·직선)별 반대 토크와 놓은 뒤 3 s 복귀 토크.
* 상대 5%(바깥은 10%)와 절대 0.3–0.5를 모두 넘어야 변화로 봅니다. 하나라도 나빠지면 FAIL, 나빠진 것 없이 하나 이상 좋아지고 루트 절반 이상에서 같은 방향이면 PASS, 나머지는 NO CHANGE입니다.

채점하지 못하는 것: curve exit lead, `controlsd.py`, 운전자 양보, 저속 재진입, carcontroller, modeld, 토크의 떨림. 두 커밋 사이에 이런 파일이 바뀌었으면 결과 아래에 목록이 나옵니다. 토크 제어기(NNLC)는 운전자가 누르는 동안의 토크로만 채점됩니다. 토크는 기록된 조향각으로 재생하므로 폐루프가 아닙니다.

스크립트 검증
* 새 추출기로 b8 14개 구간을 rlog에서 다시 뽑아 기존 데이터와 비교: 차이 0.
* 로그를 만든 빌드를 후보로 넣음(bf, d5c41f5): 차이 0.
* 재생한 자동 옵셋과 기록된 값(bf 266건): 평균 차이 0.003 m, 최대 0.055 m.
* 일부러 망가뜨린 코드(센터링 GAIN 0.5, 자동 옵셋 상한 0.05 m): 둘 다 FAIL. 그 상태에서 커밋끼리 비교한 값은 그대로.

**이전 재생 오류**: E.7과 E.8의 커브 센터링 재생은 루트 번호 표기가 달라(0xb4 / 0x4) 자동 옵셋 기록을 찾지 못했고, 옵셋을 0으로 놓고 계산했습니다. 이 스크립트로 다시 채점한 값(d5c41f5와 비교, 선정용: 커브 854 s, 누름 221회)

| 항목 | 5928801(원래) | 695de15 | c4cb803 | d5c41f5 |
|---|---:|---:|---:|---:|
| 커브 30 cm 초과 안쪽 | 2.57% | 2.35 | 2.80 | 2.38 |
| 안쪽 누름 반대 토크(회당 CAN·s) | 11.5 | 12.4 | 12.1 | 12.3 |
| 안쪽 누름 뒤 복귀 | 39.4 | 42.2 | 39.7 | 40.8 |
| 바깥쪽 누름 반대 토크 | 98.1 | 94.9 | 95.0 | 94.9 |
| 바깥쪽 누름 뒤 복귀 | 149.8 | 141.6 | 141.2 | 141.6 |
| d5c41f5의 판정 | **FAIL**(안쪽 누름 반대 토크 +6.8%) | NO CHANGE | PASS | - |

확인용(ba be bf, 커브 739 s)에서는 원래 → d5c41f5가 PASS입니다: 커브 30 cm 초과 안쪽 5.73 → 4.12%, 바깥쪽 누름 반대 토크 68.7 → 63.7, 복귀 340.9 → 319.9.
* 유지 결론은 같습니다. d5c41f5는 c4cb803보다 낫고 695de15와 비슷합니다.
* 선정용의 커브 쏠림 개선은 처음 보고한 것보다 작습니다(2.57 → 2.38%, 변화 기준 미만). 대가로 안쪽 누름 때 회당 0.8 CAN·s(최대 토크 261 대비 작음)를 더 버팁니다.
* 확인용 세 루트는 이전 분석에서 이미 본 로그라 완전히 독립적인 확인은 아닙니다. 다음 주행 로그부터가 새 확인입니다.

### E.10 i6nv3 대조와 차용 3건

i6nv3 `bb2c87e`의 변경 기록과 주요 코드를 WK2와 비교해 아래 세 가지만 가져왔습니다. 평소의 조향 출력은 바뀌지 않습니다.

| 차용 | 내용 | 확인 |
|---|---|---|
| 평가의 오차 범위 | `evaluate.py`가 변화율의 95% 범위를 함께 표시. 구간끼리는 독립이 아니므로 주행 단위로 4000번 다시 뽑음. **판정 규칙은 그대로**이고, 범위에 0이 들어가면 따로 표시 | 단위 시험, 같은 코드는 0.0 .. 0.0 |
| 차량 파라미터 방어(`FiniteParams`) | `liveParameters`의 강성·조향비·각도 오프셋·기울기가 NaN·무한대면 항목별 마지막 정상값 사용. 막지 않으면 NaN이 PID 적분기에 남아, 조향이 켜진 채 토크가 0이 됨 | bf 25 s 재생에 NaN을 한 프레임 넣음: 방어 없으면 제어기 출력이 NaN, 있으면 정상 재생과 토크 차이 0 |
| 버튼 재처리 방지(`without_button_events`) | selfdrived가 새 carState를 못 받은 프레임에 직전 상태를 다시 쓸 때 버튼 입력은 뺌. 전에는 LKAS 버튼 한 번이 MADS를 두 번 바꿀 수 있었음 | 실제 메시지 형식의 단위 시험 |

뒤의 두 가지는 예방 조치로, 로그에서 실제로 일어난 것을 확인한 고장은 아닙니다.

오차 범위를 붙여 다시 본 E.9 선정용 결과(5928801 → d5c41f5, 주행 6개)
* 커브 30 cm 초과 안쪽 −7.5% (−25.3 .. 0.0), 안쪽 누름 반대 토크 +6.8% (0.0 .. +19.9). 둘 다 범위 끝이 0에 닿아, 이 로그만으로는 개선도 악화도 확실하지 않습니다.
* 바깥쪽 누름 반대 토크 −3.3% (−9.9 .. −0.4)만 0을 벗어납니다. 판정 기준(5%)보다는 작습니다.
* 주행이 5개 미만이면(지금의 확인용 3개 포함) 범위가 실제보다 좁게 나올 수 있습니다.

가져오지 않은 것
* 계획 고르기(`PLAN_SMOOTH`): WK2 로그의 0.2–1 Hz 핸들 움직임에서 줄일 수 있는 양은 어림으로 약 4–5%이고, i6nv3에서는 차가 좌우로 오가는 횟수가 17% 늘었습니다.
* 손 양보·놓은 뒤 복귀·누름 바닥: 각도와 이득을 따로 보내는 차의 기능입니다. MDPS 영점·비 모드·0x1BA 사각지대는 현대차 신호 전용입니다.

### E.11 CameraOffset shear의 기준을 지평선으로 (2026-12-30, 써니파일럿 공식 #2016)

**문제:** `CameraOffsetHelper.apply_camera_offset`이 이미지 중앙(`cy`)을 기준으로 shear했습니다. 기기가 기울어져 있으면 지평선은 `cy`가 아니라 `cy - fy*tan(pitch)`에 있습니다. WK2 기기의 pitch는 로그 8개(b4, b9, be, bf)에서 2.10-2.21°입니다. 이때 왼쪽으로 0.25 m 옮기면 실제로 적용되는 양은 다음과 같습니다(투영 계산, 두 카메라 동일).

| 앞쪽 거리 | 이전 | 수정 후 |
|---|---|---|
| 8 m | 왼쪽 0.19 m | 왼쪽 0.25 m |
| 25 m | 왼쪽 0.08 m | 왼쪽 0.25 m |
| 40 m | 오른쪽 0.03 m | 왼쪽 0.25 m |
| 60 m | 오른쪽 0.17 m | 왼쪽 0.25 m |

**로그 확인:** 평가 데이터의 직선 7,559프레임에서 학습 shift 1 m당 모델이 본 차로 중앙이 0→18.75 m 사이에 0.24 m(95% 0.21-0.27) 비스듬해졌습니다. 이전 공식의 예측은 0.52 m, 올바른 공식이면 0입니다. 방향은 맞고 크기는 예측의 절반 정도입니다.

**수정:** `get_v_horizon()` 추가. 학습값 저장 파일은 버전을 2로 올려 이전 공식으로 학습한 값을 복원하지 않습니다(첫 주행에서 다시 학습). 사용자의 CameraOffset 값은 그대로입니다.

**확인:** 새 테스트 `test_ground_moves_by_the_offset_at_every_distance`(두 카메라, pitch 3종, yaw 2종, 8/25/60 m)는 통과하고 이전 공식으로는 실패합니다. 학습 루프는 모델이 shift를 plan에 0.4-1.4배로 반영한다고 가정해도 60초 뒤 진동이 없고, 1.4배에서 반대쪽으로 넘어가는 양은 2 cm 이내입니다.

**남은 검증:** 이 환경에서는 주행 모델을 실행할 수 없어 실제 plan이 얼마나 더 옮겨가는지는 확인하지 못했습니다. 다음 로그에서 학습값이 전보다 작아지는지, 직선·터널에서 차 위치와 커브 진입 때 fade가 자연스러운지 봅니다. 위 5장의 replay 수치와 `ADAPT_*` 상수는 이전 공식의 로그로 정한 것입니다.

### E.12 c0-d5 주행 분석, 자동 옵셋 학습 규칙 2건, 알림 깜빡임 (2026-12-31)

**로그:** 루트 14개, 635개 구간. 04a778d(E.11 수정 포함)는 d0-d5, 조향 223분. 전방 영상 10개로 대조.

**E.11 확인:** 차선이 비스듬해지는 양(shift 1 m당, 0→18.75 m)은 0.22 → 0.12 m. 보정량 대비 차의 이동은 0.80(95% 0.27-1.29, 21회) → 1.20배(0.99-1.44, 72회). 직선 평균 위치는 루트마다 중앙에서 2.5 cm 이내. 같은 도로(120 m 칸, 813 s)에서 15 cm 초과는 10.3 → 14.1%로 늘었지만, 늘어난 3.8%p는 shift가 0.08 m 이하인 구간의 몫이고 사실상 cb와 d5 두 주행의 비교라 결론을 내리지 않습니다.

**영상으로 본 누름:** 65 km/h 이하 직선에서 왼쪽 119회, 오른쪽 21회. 밤의 왕복 2차로에서 오른쪽 가드레일·둔덕이 가까울 때(d2 9·52·56분)와 오른쪽 트럭 옆(d5 37분)이 대표적입니다. 직접 운전할 때 위치는 오른쪽 구조물이 가까우면(차선 밖 1.2 m 미만) 왼쪽 0.20 m(529 s, 대부분 d2), 2.5 m 이상이면 0.06 m. 도로에 따른 습관이라 CameraOffset은 0.0을 유지합니다.

| 변경 | 이유 |
|---|---|
| `ADAPT_PAST_DEADBAND = 0.05`: shift 때문에 중앙을 지나친 쪽이면 0.10이 아니라 0.05 m부터 되돌림 | 터널이 끝나 치우침이 없어져도 10 cm까지는 그대로 둠 (d3 30분: 0.15 m 지나쳐 10초 넘게 걸려 복귀) |
| `ADAPT_PRESS_HOLD = 10 s`: 누른 뒤 10초 동안 반대쪽으로 새로 학습하지 않음. 누른 쪽 학습과 기존 반대 shift를 되돌리는 것은 가능 | 누름 사이에 운전자가 잡은 위치를 치우침으로 배워 반대로 밂 (d2 9분 0.14 m, d4 18분 0.21 m) |
| 내용·소리가 없는 알림은 우선순위가 같을 때 짐 (`alertmanager.py`) | 핸들을 누를 때마다 `steerOverride`의 빈 알림이 "Steer Assist Paused"를 가림 (d2에서 1000번) |

**재생:** 실제 `AdaptiveOffset`을 기록으로 재생. 바뀐 shift의 1.2배만큼 차가 1.5 s 지연으로 따라간다고 가정했습니다. 수정 전 코드의 재생은 기록된 shift와 평균 1.4 mm 이내로 같습니다. 후보는 d0·d2·d4로 고르고 d1·d3·d5로 한 번 확인했습니다.

| 항목 | 선정용 | 확인용 |
|---|---|---|
| 직선 15 cm 초과 | 12.25 → 12.00% | 8.82 → 8.02% |
| 〃 운전자가 누른 쪽에 있는 10초 제외 | 10.55 → 9.55% | 8.02 → 6.92% |
| 직선 25 cm 초과 | 1.99 → 2.32% | 1.17 → 1.10% |
| shift가 있는 동안 중앙을 10 cm 넘게 지나침 | 16.0 → 12.7% | 14.6 → 11.4% |
| 누를 때 shift가 5 cm 넘게 반대 | 37 → 8회 (166회 중) | 35 → 19회 (215회 중) |

* 이동 배율을 0.8, 1.4로 바꿔도 선정용의 방향은 같지만, 1.4에서는 15 cm 초과가 12.24 → 12.33%로 이득이 없습니다. 이전 빌드 로그(c0 c8 cb cc cd, 0.8배)는 11.74 → 12.07%로 차이가 거의 없습니다.
* 넣지 않은 것: 누르는 동안 반대 shift를 줄이기(추가 이득 작음), 옆 차가 있어도 shift 되돌리기(이득 0.1%p, 차 쪽으로 움직임), 유지 20초(배율 1.4에서 나빠짐).
* 해결하지 못한 것: d0 20분(왼쪽으로 0.45 m, 원인 미확정), d3 63분(갈라지는 램프에서 운전자와 다른 차로).
* 남은 검증: 실차. 다음 로그에서 위 표의 항목과 터널 안 위치를 봅니다.

### E.13 d6·d9·dc 주행: E.12 수정 확인 (2026-12-31)

**로그:** 04a5ad0으로 달린 루트 3개, 214개 구간, 빠진 구간 없음. 126 km, 조향 75분(d6 4분, d9 44분, dc 28분). 조향 고장 신호와 프레임 누락 없음. CameraOffset 0.0, NNLC 켜짐.

**같은 주행에서 규칙만 바꾼 재생** (이동 배율 1.2). 저장소 코드의 재생은 기록된 shift와 평균 0.7 mm 이내로 같아, 기기에서 의도한 대로 동작했습니다.

| 항목 | 04a778d 규칙 | 04a5ad0 규칙 |
|---|---|---|
| 직선 15 cm 초과 | 13.37% | 12.54% |
| 직선 25 cm 초과 | 2.53% | 2.40% |
| shift가 있는 동안 중앙을 10 cm 넘게 지나침 | 18.8% | 11.4% |
| 누를 때 shift가 5 cm 넘게 반대 | 301회 중 44회 | 33회 |

배율 0.8과 1.4에서도 방향이 같습니다(15 cm 초과 12.91 → 12.53%, 13.80 → 12.57%).

**같은 도로(d5와 dc, 120 m 칸 241개, 725 s):** 직선 15 cm 초과 12.6 → 8.0% (차이의 95% 구간 -8.6..-0.9%p). 평균 속도가 77 → 71 km/h로 다르고 주행이 하나씩이라 전부 수정의 효과라고 볼 수는 없습니다.

**루트별 15 cm 초과:** d6 8.6, d9 14.9, dc 10.0% (d0-d5는 6.2-20.5%). 직선 평균 위치는 1 cm 이내.

**알림:** 2초 안에 다시 뜬 "Steer Assist Paused"는 d2 832회, d5 300회 → d6 7, d9 9, dc 6회. 남은 22회 중 18회는 우선순위가 더 높은 크루즈 OFF 알림이 잠깐 덮은 것입니다.

**남은 문제**
* d9 16분: 곡선이 이어져 오른쪽 shift 0.23 m가 20초 넘게 유지된 채 직선이 되어 0.2 m 지나침. 운전자가 왼쪽으로 누를 때마다 학습이 멈춰 되돌리는 것도 늦어짐. 누르는 동안 반대 shift를 줄이는 안(E.12에서 제외)은 이 로그에서 33 → 24회, 15 cm 초과 12.54 → 12.45%. d1·d3·d5에서는 19 → 16회, 8.02 → 8.14%. 아직 넣지 않음.
* d9 17분: 직선에서 오른쪽으로 0.35 m. BSM이 왼쪽 학습을 막아 보정이 늦게 시작됨. 57분도 로그 모양이 같음(영상 없음).
* d9 58·59·56분: 아래 영상 판독.

**영상 판독 (전방 영상 8개)**

| 구간 | 도로 | 판단 |
|---|---|---|
| d9 58분 | 젖은 출구 램프, 제한 40, 53-59 km/h. 오른쪽(커브 안쪽)에 콘크리트 벽 | op는 중앙을 따라감. 운전자가 바깥쪽을 택함 |
| d9 59분 | 편도 2차로의 오른쪽 차로, 오른쪽 커브. 차선 바로 옆에 시선유도봉 | 〃 |
| d9 56분 | 왼쪽 커브 1차로. 처음에는 오른쪽 차를 추월 중, 3403 s 이후에는 오른쪽이 비어 있음 | op 토크는 평균 45 이하로 거의 다투지 않음 |
| d9 12분 | 톨게이트 하이패스 차로. 오른쪽에 방호벽 | 운전자가 벽에서 떨어지려 함 |
| d9 74분 | 폭 2.7 m 차로에서 오른쪽 차 두 대를 차례로 추월 | 누름이 추월 시점과 겹침 |
| d9 16분 | 터널 출구(962 s), 이후 오른쪽 가드레일 | 터널에서 배운 오른쪽 shift가 나온 뒤에도 남음. 자동 옵셋 문제 |
| d9 17분 | 다리 위 오른쪽 커브 출구. 왼쪽 차는 1033 s에야 앞으로 나옴 | 밀리는 동안 전방 영상에 왼쪽 차가 없어 차를 피한 것으로 볼 근거가 없음. 모델이 커브 출구에서 밀림 |
| dc 50분 | 도심, 폭 2.5 m 차로에서 오른쪽 택시를 추월 | 운전자가 왼쪽으로 피함 |

**오른쪽 도로 경계까지의 거리와 운전자** (직선, 차선 밖 거리)

| | 1.2 m 미만 | 2.5 m 이상 |
|---|---|---|
| 직접 운전 위치 d0-d5 / 이번 | 왼쪽 0.24 / 0.15 m (256 s / 25 s) | 왼쪽 0.06 / 0.04 m |
| op 위치 | 왼쪽 0.03 / 0.03 m | 중앙 |
| 왼쪽 누름(분당) | 4.9 / 2.3 | 0.8 / 1.6 |

방향은 두 묶음에서 같지만 이번 자료는 25 s뿐이고 d0-d5는 대부분 d2입니다. 오른쪽 경계가 가까울 때 목표를 왼쪽으로 옮기는 기능은 자료가 더 모일 때까지 넣지 않습니다. (E.14에서 이전 루트를 더해 다시 보고 넣음)

**누르는 동안 반대 shift 줄이기, 아홉 루트 합계:** 반대로 걸린 누름 682회 중 60 → 44회, 15 cm 초과 10.20 → 10.28%, 중앙을 10 cm 넘게 지나침 11.8 → 11.5%.

### E.14 누르는 동안 반대 shift 줄이기, 오른쪽 경계가 가까울 때 왼쪽으로 조금 (2026-12-31)

E.13에서 보류했던 두 가지를 사용자 결정으로 넣었습니다.

**1. 누르는 동안 반대 shift 줄이기** (`ADAPT_PRESS_TAU = 1.0 s`): 운전자가 학습된 shift의 반대쪽으로 누르는 동안 shift를 1초 시정수로 줄입니다. 누른 쪽 shift는 그대로입니다.

**2. 오른쪽 경계가 가까우면 왼쪽으로 최대 0.12 m** (`EDGE_*`): 이전 루트까지 더해 근거를 다시 봤습니다. 65 km/h 미만 직선에서 오른쪽 경계가 차선 밖 0.5-1.2 m일 때 직접 운전 위치(루트별 5 s 이상):

| c0 | cc | d0 | d2 | d6 | d9 | c8 | 경계가 2.5 m 이상(전체) | op |
|---|---|---|---|---|---|---|---|---|
| 0.12 | 0.16 | 0.17 | 0.24 | 0.14 | 0.13 | 0.00 | 0.04 | 0.02 |

(모두 왼쪽 m. c0은 0.5-0.8 m 구간 88 s, d2는 두 구간 합계 353 s.) 일곱 루트 중 여섯이 같은 방향이라 그중 가장 작은 값을 씁니다.

* 조건: 직선, 12 m/s 이상, 18 m/s부터 줄여 21 m/s에서 0. 오른쪽 경계 1.0 m 이하에서 전부, 1.4 m에서 0. 경계의 모델 표준편차 0.5 m 미만.
* 넣지 않는 경우: 왼쪽 경계도 1.2 m 미만(톨게이트, 좁은 터널), 왼쪽 BSM, 깜빡이·차선 변경, 최근 10초 안에 오른쪽으로 누름, 커브. 왼쪽 차선과 차체 사이는 0.30 m를 남기고, 차가 이미 왼쪽에 있으면 그만큼 뺍니다.
* 학습과 저장값에는 들어가지 않습니다(목표이지 오차가 아님). 둘을 합쳐도 `ADAPT_MAX`를 넘지 않습니다. `AdaptiveCameraOffset`을 끄면 함께 꺼집니다.

**재생** (c0 c8 cb cc cd d0-d6 d9 dc, 이동 배율 1.2):

| 항목 | 04a5ad0 규칙 | 1번만 | 1번 + 2번 |
|---|---|---|---|
| 누를 때 shift가 5 cm 넘게 반대 (948회 중) | 72 | 53 | 53 |
| 직선 15 cm 초과, d0 d2 d4 d6 d9 dc | 12.29% | 12.31% | 12.41% |
| 직선 15 cm 초과, c0 c8 cb cc cd d1 d3 d5 | 9.45% | 9.52% | 9.71% |

2번의 조건에 드는 직선 394 s(손 뗀 상태): 평균 위치 왼쪽 0.027 → 0.060 m, 중앙보다 5 cm 넘게 오른쪽 19.9 → 12.1%, 왼쪽 25 cm 초과 2.9 → 3.0%, 왼쪽 여유 20 cm 미만 2.2 → 2.4%. 배율 0.8과 1.4에서도 방향이 같습니다. 배율 1.4에서는 전체 15 cm 초과가 10.74 → 11.08%로 조금 늘어납니다.

**한계:** 중앙에서 벗어난 시간은 줄지 않습니다(2번은 일부러 왼쪽으로 가는 기능). 운전자가 덜 누르게 되는지는 재생으로 알 수 없습니다. 조건에 드는 시간의 절반 이상이 c0 한 루트입니다. 출구 램프(d9 58·59분)와 톨게이트에는 작동하지 않습니다. 로그의 `wk2_offset`에 `edge` 열을 추가했으니 다음 주행에서 작동 구간, 왼쪽 여유, 누름 횟수를 봅니다.

### E.15 검토 문서의 지적 확인, 왼쪽 여유 0.40 m (2027-01-01)

[WK2_STEERING_REVIEW.md](WK2_STEERING_REVIEW.md)의 지적을 로그로 확인했습니다.

**오프셋 방향은 실제 저항이 아님 (맞음).** 직선에서 0.2초 이상 누른 경우, 깜빡이·차선 변경 제외:

| | 04a778d (d0-d5, 187회) | 04a5ad0 (d6 d9 dc, 158회) |
|---|---|---|
| 누르기 1초 전~0.2초 전 평균 토크가 이미 20 넘게 반대 | 51% | 51% |
| 놓은 뒤 0-0.3 s / 0.3-1 s 토크 변화, 중앙값 | 24 / 45 | 26 / 40 |
| 2초 안에 다시 누름 | 55% | 59% |

도로가 다르지만 개선은 보이지 않습니다. E.12·E.14의 "반대로 걸린 누름" 감소를 저항 감소로 읽으면 안 됩니다. 앞으로 이 세 지표를 함께 봅니다.

**평균으로 구간의 악화를 덮지 말 것 (맞음).** E.14의 0.30 m는 목표 위치에만 적용돼, 차가 흔들리면 지켜지지 않았습니다. 변경: `EDGE_LEFT_MARGIN` 0.30 → 0.40 m. 차체와 왼쪽 차선 사이가 이보다 좁으면 목표를 0으로 하고 BSM과 같은 속도(1초)로 뺍니다.

재생, 85f1b09에서 보정이 작동한 51곳을 고정해 곳마다 왼쪽 여유의 5% 값을 비교(이동 배율 1.2):

| | 보정 없음 | 85f1b09 | 이번 |
|---|---|---|---|
| 0.30 m 미만인 곳 | 10 | 16 | 13 |
| 0.20 m 미만인 곳 | 3 | 4 | 3 |
| 가장 크게 줄어든 양 | | 0.108 m | 0.077 m |
| d9 59분 3595 s | 0.31 | 0.20 | 0.29 |
| 대상 직선 394 s의 평균 위치(왼쪽 m) | 0.027 | 0.060 | 0.051 |
| 〃 중앙보다 5 cm 넘게 오른쪽 | 19.9% | 12.1% | 14.9% |

배율 0.8에서는 0.30 m 미만이 11 / 14 / 13곳, 1.4에서는 10 / 15 / 14곳. 보정 때문에 새로 0.30 m 아래로 내려간 세 곳은 0.29-0.30 m입니다. 이미지에 넣는 필터(약 2.4 s) 때문에 보정을 빼는 데 시간이 걸려 0으로 만들지는 못합니다. 폭 2.74 m 이하 차로에서는 이제 작동하지 않습니다.

**램프와 톨게이트에서 꺼지는지:** d9 12·58분에서 0. 59분은 부딪힌 커브(3540-3564 s)가 아니라 그 뒤 직선(3595 s)에서 작동.

### E.16 82cbbfe 첫 주행(dd de df e0 e1 e2)과 영상 확인 (2027-01-01)

296개 세그먼트, 누락과 조향 오류 없음. 모두 82cbbfe. 이전 로그와 겹치는 도로가 없어 빌드 사이 비교는 참고용입니다.

**기능 작동(차량 기록, `edge` 열):** 오른쪽 경계 보정 57회. 왼쪽 여유의 5% 값이 0.20 m 미만인 곳은 4곳(보정 1-3 cm 또는 다른 원인이 겹침). 누르는 동안 해제: de 3378 s에서 2.95 s 동안 0.21 → 0.01 m.

| 직선에서 누를 때 | 04a5ad0 (158회) | 82cbbfe (390회) |
|---|---|---|
| 누르기 전 이미 20 넘게 반대 | 51% | 55% |
| 놓은 뒤 0-0.3 s 토크 변화, 중앙값 | 26 | 23 |
| 2초 안에 다시 누름 | 59% | 63% |

저항과 반동은 줄지 않았습니다. 직선 15 cm 초과는 18.7%이며 옛 규칙으로 재생해도 18.7%입니다. 적응형 보정을 끈 재생은 27.5%, 켠 재생은 18.4%(de df e0 e1, 배율 1.2).

**영상:**

| 구간 | 본 것 | 판단 |
|---|---|---|
| de 59 3549-3561 s, df 19 1168-1188 s | 왼쪽 중앙분리대 옆에서 모델이 오른쪽으로 비켜 감 → 보정이 왼쪽으로 쌓임 → 오른쪽 옹벽이 시작되거나(de) 분리대가 끝나면서(df) 모델이 중앙으로 돌아옴 | 쌓인 보정이 남아 반대쪽으로 넘어감. 터널 출구와 같은 원인 |
| de 72-73, de 76 | 교차로와 차로 수 변화, 마주 오는 차, 오른쪽 샛길 | 〃 |
| df 18 1093-1115 s | 오른쪽 차선이 없는 농로. 포장 끝을 차선으로 봄 | 왼쪽 여유가 0.3-0.4 m라 오른쪽으로 옮긴 것 자체는 맞음 |
| e0 6-7, de 65, de 74 | 오른쪽에 가드레일·경계석·시선유도봉이 바로 붙은 좁은 길, 일부 눈 | 운전자가 일부러 왼쪽을 탐 |
| e0 35, e0 44 | 고속도로 바깥 차로, 오른쪽 1.5-2.8 m에 난간·방음벽, 67-102 km/h | 〃. 경계 보정의 속도와 거리 범위 밖 |
| de 50 | 왼쪽은 중앙분리대, 오른쪽 차로의 차를 지나는 중 | 오른쪽 차와 간격을 둠 |

**시험했으나 넣지 않은 수정** (재생 배율 1.2, de df e0 e1):

| | 현재 | A: 오른쪽 경계 옆에서 오른쪽 학습을 0.12 m 덜 함 | B: 중앙을 넘으면 1초로 해제 |
|---|---|---|---|
| 직선 15 cm 초과 | 18.43% | 18.71% | 18.52% |
| 보정이 민 쪽으로 20 cm 초과 | 39 s | 40 s | 36 s |
| 경계 옆 오른쪽 보정 시간 | 76 s | 69 s | 74 s |
| 경계 옆 왼쪽 여유 0.30 m 미만 | 21.7% | 22.3% | 21.6% |

A는 왼쪽 여유가 모자란 차를 되돌리는 동작까지 줄이고, B는 이미지 필터와 차량 응답 지연이 대부분이라 효과가 작습니다.

**운전자 확인 경고(e0 33·34·37·38분):** 조향과 무관. 태양 고도 6-7°, 진행 방향 근처에서 얼굴 확률이 0.9 → 0.4-0.6(기준 0.7)으로 떨어져 핸들 입력 확인으로 바뀜. 기준은 바꾸지 않습니다.

**누른 위치 기억(시험했으나 넣지 않음):** 직선에서 왼쪽으로 2번 이상, 합계 1초 이상 누르면 그때의 위치(최대 0.15 m)를 30초 동안 목표로 삼음. 왼쪽 여유 0.40 m 유지, 반대로 누르거나 깜빡이를 켜거나 조향이 꺼지면 지움. 재생, 배율 1.2.

| | 끔 | 켬(0.15 m) |
|---|---|---|
| de df e0 e1: 반복 누름 94회 중 시작할 때 이전 위치보다 5 cm 넘게 오른쪽 | 21.3% | 19.1% |
| 〃 직선 15 cm 초과 | 18.43% | 18.55% |
| d0-d3 d5 d6 d9 dc c0 c8 cb cc: 반복 누름 111회, 〃 5 cm 넘게 오른쪽 | 27.0% | 25.2% |
| 〃 직선 15 cm 초과 | 10.37% | 10.37% |

효과가 작은 이유(de df e0 d1 d2 d3 d5 c0 c8 cb):

- 기억이 켜진 754초 중 258초는 왼쪽 여유가 0.40 m 미만이라 옮길 수 없음.
- 나머지 496초의 48%는 차가 이미 그 위치의 3 cm 안이거나 더 왼쪽. 평균 이동량은 2 cm.
- 반복 누름의 약 80%는 op가 차를 되돌려 놓아서 생긴 것이 아님. 완벽하게 작동해도 줄일 대상이 약 20%.
- 앞 3초 동안 누르지 않다가 시작한 왼쪽 누름 190회: 누르기 2초 전부터 0.25초 전까지 op 토크는 -14~-16으로 거의 그대로이고 손이 9 → 52로 먼저 커짐. 누르기 시작하면 op가 -35~-45로 따라 커짐. op가 먼저 밀어서 누르는 것이 아님.

재생은 기록된 손 입력을 그대로 쓰므로 운전자가 덜 누르게 되는지는 보여 주지 못합니다.

### E.17 82cbbfe 두 번째 주행(e3 e4 e5 e6) (2027-01-02)

137개 세그먼트, 누락과 조향 오류 없음. 모두 82cbbfe. 조향을 쓴 주행은 e3(42 km)와 e6(41 km), 야간. e4와 e5는 거의 쓰지 않음.

**같은 도로 비교**(GPS 칸마다 시간을 같게 맞춤, 괄호는 직선 시간):

| | 이전 빌드 | 82cbbfe |
|---|---|---|
| e3와 겹치는 도로(702 s, c8 cc d0 d4): 직선 15 cm 초과 | 11.9% | 13.7% |
| 〃 핸들을 누른 시간 | 6.3% | 3.1% |
| 〃 커브 안쪽 30 cm 초과(35 s) | 11.4% | 8.4% |
| e6와 겹치는 도로(983 s, cb cd d5 dc): 직선 15 cm 초과 | 10.6% | 11.7% |
| 〃 핸들을 누른 시간 | 3.8% | 1.7% |
| 〃 커브 안쪽 30 cm 초과(56 s) | 3.7% | 3.0% |

중앙 유지는 비슷하거나 1-2%p 나쁨. 누른 시간은 절반. 시간대와 교통이 달라 전부 빌드 효과라고 볼 수는 없음.

**직선에서 누를 때**(1초 이상 누름, 82cbbfe 첫 주행 390회 / 이번 36회): 누르기 전 이미 20 넘게 반대 55 / 33%, 놓은 뒤 0-0.3 s 변화 23 / 22, 2초 안에 다시 누름 63 / 50%.

**자동 옵셋과 느린 흔들림**(재생, 배율 1.2, e3 e6): 끔 / 켬에서 15 cm 초과 20.8 / 12.4%, 25 cm 초과 4.0 / 1.7%, 14-100 s 주기 흔들림 2.8 / 4.0 cm, 4-14 s 3.8 / 4.1 cm. e3의 80 km/h 이상에서 흔들림이 가장 큼(20초 창 표준편차 7 cm, 다른 주행 4-5 cm). 짧은 주기 성분은 옵셋을 꺼도 같음.

| 상수 | 15 cm 초과 | 25 cm 초과 | 느린 흔들림 |
|---|---|---|---|
| 현재 | 12.35% | 1.66% | 3.96 cm |
| `ADAPT_TI` 3 / 4 / 6 | 12.76 / 13.01 / 13.10% | 1.76 / 1.77 / 1.82% | 3.84 / 3.67 / 3.50 cm |
| `ADAPT_TI` 3, `ADAPT_CAR_TAU` 3.5 | 12.53% | 1.74% | 3.75 cm |
| `ADAPT_DEADBAND` 0.13 | 12.91% | 1.70% | 3.94 cm |

줄어드는 폭이 5 mm 이하라 바꾸지 않음.

**좁게 읽힌 차로:** e6 1847-1857 s, 읽은 폭 2.3-2.5 m. 학습 범위(2.5 m) 밖이라 오른쪽 0.10 m가 남고, 읽은 값으로는 차가 오른쪽 차선을 최대 0.15 m 넘음. 8개 주행에서 1초 이상은 이 1회. 하한을 2.3 m로 낮춰도 이 구간의 결과가 같아 바꾸지 않음.

**영상(5개):**

| 구간 | 본 것 | 판단 |
|---|---|---|
| e6 30 | 고가도로 정상을 넘는 1차로. 읽은 차선을 화면에 겹치면 오른쪽 선은 맞고, 왼쪽 선은 실제보다 안쪽. 차로는 눈에 띄게 좁아지지 않음 | 폭이 좁게 읽혀 학습이 멈춤. 차체 오른쪽이 점선에 닿을 정도로 붙은 것은 맞음(0.15 m까지 넘었는지는 확인 안 됨) |
| e6 4 | 왼쪽에 높은 옹벽이 바로 붙은 1차로, 이어서 지하차도 입구 | 모델이 옹벽을 피해 오른쪽으로 감. 운전자 입력과 차로 변경이 이어져 학습할 시간이 없었음 |
| e6 5 | 왼쪽 중앙 가드레일, 커브 뒤 직선 | 오른쪽 0.27 m → 자동 옵셋이 약 5초 만에 0.04 m로 되돌림 |
| e3 41 | 본선에서 오른쪽 진출 차로로 옮긴 뒤, 새로 생긴 오른쪽 차로로 깜빡이 없이 다시 이동 | op는 원래 차로를 유지하려 함. 정상 동작 |
| e3 35 | 곧은 고속도로 가운데 차로, 97 km/h. 일부 시점에 좌우로 차가 지나감 | 흔들림을 설명할 뚜렷한 원인은 안 보임 |

**운전자 주의 경고**(e6 25·26분 2회): 얼굴 인식 95%, 카메라 확인 상태. E.16의 얼굴 인식 저하와 다름.

### E.18 적응 오프셋 잔류 시험(외부 자료) 검증 (2027-01-02)

받은 `WK2-offset-replay`(82cbbfe, dd~e6 433개)의 시뮬레이터를 같은 로그로 다시 돌림. 여덟 조건(31, 135, 2055, 2183과 각 +512, 2.4배, 80 ms)에서 15 cm 초과, 반대 출력, 복귀, 커브 명령 합계가 제공된 표와 일치. 주행 코드는 바꾸지 않음.

**1. CAN 반올림 민감도: 맞음. 단, 악화 크기는 1 CAN 수준**

| 모드(2.4배) | 15 cm 초과(전체 932 s) | 반대 출력이 늘어난 구간, 가장 큰 증가 | 복귀가 나빠진 구간 |
|---|---|---|---|
| 31 정수 / 소수부(543) | -5.75 / -4.79 s | 0 / 2개, 0.051 CAN·s | 0 / 4개 |
| 31 무작위 소수부 6회 | -4.52 ~ -4.80 s | 3 ~ 4개, 0.020 ~ 0.070 | 0 ~ 5개 |
| 2055 정수 / 소수부(2567) | -3.21 / -2.99 s | 0 / 1개, 0.009 CAN·s | 0 / 2개 |
| 2055 무작위 소수부 6회 | -2.77 ~ -3.00 s | 0 ~ 3개, 0 ~ 0.031 | 0 ~ 1개 |

* 정수 출력만 쓰면 0.5 CAN보다 작은 변화가 반올림에서 사라져 "악화 없음"으로 보임. 소수부를 넣어야 하는 것은 맞음.
* 악화 판정 기준이 1e-7이라 한 번의 1 CAN 차이도 악화로 셈. 복귀 최대 변화도 1.0 CAN. 소수부를 무작위로 바꾸면 걸리는 구간이 달라지므로 특정 구간의 악화로 읽으면 안 됨.
* 기록된 요청을 반올림한 값이 실제 송신값과 같은 시간은 20~33%(변화율 제한과 표본 시각 차이). 나머지 시간에는 넣은 소수부가 실제 반올림 직전 값이 아님.
* 실제 리미터에 더 큰 변경 3종을 넣어 본 결과(752회 누름)에서는 반올림한 요청과 소수부 요청의 차이가 작음(반대 출력 -1.33/-1.33%, -5.55/-5.56%, +3.81/+3.81%). 송신된 정수 출력을 요청으로 쓰면 크게 다름(-2.79, -9.62, +0.11%).

**2. 오프셋 적용 지연: 맞음**

직선에서 커브로 들어간 210회 중 진입 때 shift 0.08 m 이상 33회(중앙값).

| 진입(0.6 m/s²) 뒤 | 0 s | 1 s | 2 s | 3 s | 4 s |
|---|---|---|---|---|---|
| 화면 shift 남은 비율 | 87% | 58% | 39% | 26% | 17% |
| 차 위치에 남은 비율(2.5 s 지연으로 추정) | 90% | 82% | 70% | 57% | 45% |

커브 안쪽으로 걸린 20회는 안쪽 위치가 1 s 뒤 0.02 → 0.12 m(추정). 30 cm 초과는 5%로 같음. 바깥쪽 13회는 오히려 안쪽 쏠림을 줄임. 진입 뒤 3 s 동안 누른 시간은 10%와 3%, shift가 작은 진입 14%. 표본이 적음.

**3. 위치 반전 판단: de_59는 맞음, e6_17의 "운전자 개입과 충돌"은 확인되지 않음**

* de_59: 왼쪽 shift 0.20 m가 남은 채 차가 왼쪽으로 최대 0.38 m 지나침(왼쪽 경계는 차선에서 약 0.7 m). 반전 판단 모드는 차를 최대 7 cm 되돌림. 이 구간에는 운전자 누름이 없어 운전자 의도는 알 수 없음.
* e6_17: 누르는 동안의 변화는 ±1 CAN이 0.17 s, 악화 0.06과 개선 0.05 CAN·s, 모의 위치 변화 1 mm. 첫 누름은 오른쪽 차로 변경이고 shift를 푸는 방향과 같음. 나중 악화 두 번은 shift가 0일 때라 반전 판단과 무관한 반올림 차이.
* d5~e6에서 shift 반대편으로 5 cm 넘게 지나친 355회(808 s): 차로 변경이 없는 339회 중 5초 안에 누르지 않음 309, 푸는 방향 16, 반대 방향 14. 10 cm 넘게 지나친 142회는 127, 11, 4. 운전자 입력만으로는 반전이 옳은지 가릴 수 없음.

**판정:** 보류 결론에 동의. 이유는 운전자와의 충돌이 아니라 효과가 작기 때문: 15 cm 초과 932 s 중 3~6 s(0.3~0.6%), 모드 2567은 네 구간(e3_24, de_59, e6_27, e3_36)이 거의 전부. 다음 시험은 1 CAN 이하를 악화로 세지 않고, 무작위 소수부를 여러 번 넣은 범위로 비교할 것.

---

### E.19 직선 중앙 복귀 보정 (`StraightCentering`) 채택 (2027-01-02)

목표: 직선에서 차로 중앙을 15 cm 넘게 벗어나는 시간 줄이기. 기준은 시험 전에 정함: 상대 10% 이상 감소, 커브 안쪽 쏠림·운전자 반대 출력·흔들림이 나빠지지 않음, 설계에 쓰지 않은 주행에서도 같은 결과.

**1. 원인** (82cbbfe dd~e6, 손을 뗀 직선)

| 확인한 것 | 결과 |
|---|---|
| 15 cm 초과 시간의 길이 | 3 s 미만이 70%, 12 s 초과는 0%. 수 초 단위로 배우는 자동 옵셋으로는 못 잡음 |
| 측정 잡음인가 | 아님. 차선 두 줄과 요레이트로 평활한 위치도 15.6%(원래 15.9%) |
| 모델의 복귀 요구 (15개 주행 15250 s) | 1 m당 0.16 m/s²로 약함. 0.05 m에서도 0.4 m에서도 같은 비율 |
| 조향 마찰 (토크→횡가속도 모델 맞춤) | 약 50 CAN. 선형 모델 오차 0.075, 마찰 포함 0.046 m/s² (맞춤에 쓰지 않은 주행) |
| 작은 요구에 대한 차의 반응 | 직선 0.5~0.8배, 커브(0.5~1.5 m/s²) 0.9~1.0배 |

**2. 시험 방법:** 실제 제어기(NNLC, v1 torque) + CAN 제한 + 마찰 모델 + 모델의 복귀 반응을 넣은 폐루프. 수정 전 상태는 로그 토크를 4~7 CAN rms로 재현. 빠른 탐색용 C++판은 파이썬 원본과 토크 약 1 CAN, 위치 5 mm 이내. 주행별 맞춤에서 조향 힘 0.83~1.26배, 마찰 0.73~1.34배였으므로 그 범위의 조건(약함, 마찰 큼, 강함, 지연 추가, 모델 반응 0.5~1.5배)을 함께 봄. 설계 de e3 df d9 d0, 검증 e0 e6 e1 d6 dc d1 d3 d4 d5 cb cd.

**3. 시도와 결과** (15 cm 초과 시간의 배율, 기본 조건)

| 방법 | 결과 | 판정 |
|---|---|---|
| NNLC 작은 오차의 마찰 입력 키우기 | 0.96배, 마찰 큰 조건 1.07배, 토크 떨림 1.3배 | 탈락 |
| NNLC P 1.5배 | 1.04배 | 탈락 |
| NNLC I 0.3배 | 설계 1.02, 검증 0.94배 | 탈락(NNLC 유지) |
| 위치만 되먹임 | 흔들림 증가 | 탈락 |
| 위치 + 옆속도, 강하게 (0.3 / 1.0) | 0.2~0.5배. 횡가속도 1.9배(0.023 → 0.044 m/s²), 마찰 큰 조건 흔들림 1.4배 | 탈락 |
| 같은 방식 중간 (0.25 / 0.75) | 0.62~0.68배, 횡가속도 1.1~1.2배, 마찰 큰 조건 흔들림 1.2~1.25배 | 보류(주행 확인 뒤 후보) |
| **같은 방식 약하게 (0.10 / 0.34) + 작은 벗어남은 그대로 둠** | 아래 | **채택** |

**4. 채택안:** `selfdrive/controls/lib/straight_centering.py`. 차선 위치, 차선에 대한 방향, 조향각 기반 횡가속도로 위치와 옆속도를 추정해 요청 곡률에 최대 0.05 m/s²를 더함. 가만히 15 cm 안이면 0, 벗어나는 중이면 더 일찍 작동.

* 꺼지는 때: 커브(0.25~0.6 m/s²에서 사라짐), 43 km/h 미만, 방향지시등, 차로 변경, 누르는 동안, 차선 불확실. 옆 차가 있는 쪽으로는 밀지 않음. 누른 뒤 10 s 동안 그 방향에 맞서지 않음.
* 오른쪽 경계가 가까울 때의 왼쪽 이동(E.14)은 목표로 인정. 이를 위해 `/dev/shm/wk2_adaptive_camera_offset`에 그 몫을 두 번째 값으로 추가.
* 로그: `wk2_control`의 마지막 열 `straightAy`(m/s², + = 오른쪽).

| | 직선 시간 | 15 cm 초과 | 마찰 큰 조건 | 흔들림(0.08~0.5 Hz) | 횡가속도 | 커브 안쪽 25 cm 초과 | 반대 출력 직선 / 커브 |
|---|---|---|---|---|---|---|---|
| 설계 | 2818 s | 11.1 → 9.1% | 11.6 → 10.4% | 1.01배 | 1.10배 | 4.5 → 4.0% | 27.4 → 27.0 / 52.2 → 52.1 |
| 검증 | 4843 s | 7.3 → 5.8% | 7.8 → 6.4% | 1.02배 | 1.06배 | 2.5 → 2.3% | 24.5 → 24.6 / 56.9 → 57.0 |

검증 주행의 감소 19.9%(95% 구간 15.6~24.2%). 11개 중 9개 감소, d6 변화 없음, e1은 4.2 → 4.5%. 실제 클래스를 같은 폐루프에 넣어도 비슷함: 직선 262 s에서 19.5 → 16.7%(탐색판 16.8%), 다른 177 s에서 14.9 → 12.0%(탐색판 11.5%).

센서 치우침으로 중앙이 밀리는지도 확인: 16개 주행에서 보정의 중립점은 차로 중앙에서 3 cm 이내.

**5. 한계:** 모두 시뮬레이션이고 실차 확인 전. 마찰이 1.3배인 조건에서는 흔들림이 9~11% 늘어남. 자동 옵셋의 학습은 로그 값으로 고정하고 계산함. 누르는 구간은 폐루프에 없고 단위 시험으로만 확인. 오른쪽 경계 목표는 차가 이미 왼쪽에 있으면 실제 목표(0.12 m)보다 작게 전달됨(차이 0.10 m, 0.01 m/s² 이하). 다음 주행에서 `straightAy`와 15 cm 초과, 0.1~0.5 Hz 흔들림을 볼 것.

---

## 토글 (`wk2_toggles`)

장치에서 `/data/params/wk2_toggles/<키>`에 `0`을 쓰면 꺼집니다. 파일이 없으면 켜진 상태입니다. 전체 표와 반영 주기는 [D.6](#d6-wk2_toggles-메커니즘과-params-키)에 있습니다.

| 키 | 기능 | 반영 시점 |
|---|---|---|
| `LowSpeedReengage` | 63 km/h 미만 조향 유지·재진입 | 5 s마다 |
| `CurveLaneCentering` | 커브 중앙 유지 | controlsd 재시작 |
| `CurveExitLead` | 커브 탈출 lead | controlsd 재시작 |
| `AdaptiveCameraOffset` | 적응형 CameraOffset | 3 s마다 (60 model frames) |
| `StraightCentering` | 직선 중앙 복귀 보정 (E.19) | controlsd 재시작 |
| `NnlcDelayedErrorSetpoint` | NNLC 오차 입력에 지연된 요청 사용 (E.6) | controlsd 재시작 |

`CameraOffset` 자체는 Settings 값입니다(기본 0.0 m, + = 왼쪽).

---

## 다음 주행 로그에서 확인할 것 (9ab671e)

| 항목 | 지표 | 판단 |
|---|---|---|
| 토크 해제 8 | 탈출 때 요청 대비 적용 토크 지연(기존 0.22 s), EPS fault 유무 | fault 없고 지연 0.05 s 미만이면 유지 |
| exit lead 0.2 | 탈출 안쪽 위치, 탈출 직후 재조향(0.15–0.6 Hz) | 늦으면 0.3, 출렁이면 0.15 |
| 적응형 오프셋 | `adaptive_camera_offset` 이벤트(offset/applied/bias), a4·a8·b3 터널 위치 | 0.15 m 넘게 벗어난 시간이 줄었는지, 커브 영향 없는지 |
| 운전자 양보 (f829f23) | 커브 중 안쪽 press 동안 바깥 보정량 | replay 0.025 m/s² 근처인지 |
| 영구 LKAS fault | 47.6 km/h 부근 종료 | 0건 유지 |
| 지연된 오차 입력 (E.6) | 커브 중 0.4–3 Hz 토크 명령·핸들 떨림, 직선·커브 press 빈도, 추종 오차 | 떨림이 줄고 오차 증가가 2% 안쪽이면 유지. 반응이 굼뜨게 느껴지면 토글 off |

---

## 테스트

이 환경에는 native 라이브러리가 없어서, 대체 stub 러너로 실행했습니다. 장치나 빌드된 환경에서는 그냥 `pytest`로 돌리면 됩니다.

```bash
pytest selfdrive/car/tests/test_chrysler_wind_down.py selfdrive/car/tests/test_chrysler_low_speed_alert.py selfdrive/car/tests/test_chrysler_unwind.py selfdrive/controls/tests/test_low_speed_reengage.py selfdrive/controls/tests/test_latcontrol.py selfdrive/controls/tests/test_curve_centering.py selfdrive/controls/tests/test_curve_exit_lead.py selfdrive/controls/tests/test_nnlc_torque_v1.py selfdrive/controls/tests/test_adaptive_camera_offset.py sunnypilot/livedelay/tests/test_model_lat_lead.py sunnypilot/livedelay/tests/test_lat_delay.py
```

9ab671e 기준 96개 전부 통과.

---

## 커밋 색인 (802cfde..9ab671e)

| 커밋 | 날짜 | 내용 |
|---|---|---|
| `413b31c` | 2026-12-05 | modeld: WK2 model look-ahead by speed, CameraOffset on the stock model path |
| `7083767` | 2026-12-05 | chrysler: steeringPressed debounce, LKAS bit and wind-down for low-speed lateral, WK2 torque seed |
| `015df45` | 2026-12-05 | controls: WK2 lateral — hand handling, NNLC fixes, curve centering, curve exit lead, low-speed lateral |
| `d9edd63` | 2026-12-05 | selfdrived/ui: WK2 low-speed alert, boot-time event graces, sound/mic robustness, NNLC/torque switch |
| `d2ed7f5` | 2026-12-05 | modeld: WK2 model look-ahead back to 0.12 s below 66 km/h |
| `7fecd66` | 2026-12-05 | chrysler/controls: WK2 never keeps torque on below 47.6 km/h after lateral ends |
| `cc723c8` | 2026-12-05 | modeld: turn the WK2 model look-ahead off |
| `47aaed7` | 2026-12-05 | selfdrived: WK2 low-speed alert chimes once, only after a real drop |
| `8b5f644` | 2026-12-09 | selfdrived/soundd/chrysler: fix safety gaps found in the non-lateral audit |
| `1860cbf` | 2026-12-09 | nnlc: run NNLC on its own PID, as sunnypilot dev does |
| `9fd4179` | 2026-12-10 | controls: run the WK2's NNLC on the v1 torque controller |
| `cb9c24d` | 2026-12-10 | nnlc: rewrap PID comment |
| `80d37ac` | 2026-12-10 | livedelay: "Live Learning Steer Delay" off now really uses the fixed delay |
| `f829f23` | 2026-12-10 | curve centering: yield while the driver steers against it |
| `4232f50` | 2026-12-12 | chrysler: WK2 unwinds torque at 8 units / 20 ms (was 3) |
| `86a0dc5` | 2026-12-12 | modeld: learn an adaptive CameraOffset on straights |
| `9ab671e` | 2026-12-12 | controls: WK2 curve exit lead 0.1 -> 0.2 s; model look-ahead stays off |

`413b31c`, `015df45`, `7083767`, `d9edd63`는 이전 작업 브랜치 이력을 squash한 커밋입니다. 코드 주석과 커밋 메시지에 나오는 다른 해시는 squash 전 커밋이라 이 브랜치에는 없습니다. 그중 `1df7448`, `23cf66e`, `77a1df4` 등은 측정에 쓴 루트의 빌드이기도 합니다(부록 A).

---

## 부록 A. 루트 → 빌드 매핑

| 빌드 | 루트 (`99b215d21bbf8735_000000xx`) |
|---|---|
| 77a1df4 | 81 82 83 84 85 86 87 |
| 2a9aafd | 88 89 8a 8d 8e |
| 1af62ef | 8f 90 91 92 93 94 |
| b07c9b4 | 95 96 97 |
| 2bc0b86 | 98 9a 9b |
| 0ad57fe | 9c 9d 9f a0 a1 |
| d2ed7f5 | a2 a4 |
| 47aaed7 | a6 a7 a8 aa ab ac ad |
| f829f23 | ae af b0 b1 b2 b3 |
| 2d37b43 | b4 b5 |
| 5928801 | b6 b7 b8 b9 |
| 695de15 | ba |
| c4cb803 | be |
| d5c41f5 | bf |
| a9476a1 (동작은 d5c41f5) | c0 c5 |
| 27609a7 (동작은 d5c41f5) | c6 c8 ca cb cc cd |
| 04a778d | d0 d1 d2 d3 d4 d5 |
| 04a5ad0 | d6 d9 dc |
| 82cbbfe | dd de df e0 e1 e2 e3 e4 e5 e6 |

그보다 앞선 루트(3a–80)는 코드 주석에서 근거로 인용되어 있습니다. 예: 51–5b는 1df7448, 5f–7c는 23cf66e, 7e–80도 77a1df4로 인용(`curve_centering.py`, `low_speed_reengage.py`).
