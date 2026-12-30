# i6nv3 구조와 조향 흐름

아이오닉 6 N의 CCNC 각도 조향과 순정 스마트 크루즈 컨트롤(SCC)을 쓰는 구성이다. **openpilot이 목표 조향각을 만들고 순정 SCC가 작동할 때 차량이 가감속을 담당한다.** 순정 차로 유지 보조(LFA)로의 저속 자동 전환은 꺼져 있다.

## 전체 구조

```mermaid
flowchart TD
  front["전방 카메라"] --> model["modeld · 20 Hz<br/>경로·차선·목표 곡률"]
  car["차량 CAN 수신<br/>pandad → card · 100 Hz"] --> model
  car --> pose["자세·조향비·지연 추정"]
  imu["관성 센서"] --> pose
  model -->|카메라 움직임| pose
  pose -->|지연 추정값| model
  model --> plan["radard · plannerd · 20 Hz<br/>선행차·종방향 계획·차선 이탈"]
  car --> plan
  cabin["실내 카메라"] --> dm["운전자 주의 감시 · 20 Hz"]
  dm --> state["selfdrived · 100 Hz<br/>조향 보조 상태·경고"]
  car --> state
  state --> ui["화면·경고음"]
  state -->|활성 상태| ctl["controlsd · 100 Hz<br/>곡률 보정 → 요청 조향각"]
  model -->|modelV2| ctl
  plan -->|driverAssistance| ctl
  pose --> ctl
  car -->|carState · carStateSP| ctl
  ctl -->|carControl · carControlSP| cc["card · 현대차 제어기<br/>각도·보조 강도·출력 허가"]
  cc -->|sendcan| safety["pandad → Panda 안전 검사"]
  safety -->|허용된 명령| mdps["전동식 조향장치 · MDPS"]
  mdps -.->|실제 각도·운전자 토크| car
```

[프로세스 관리자](../../openpilot/system/manager/process_config.py)가 차량과 모델 설정에 따라 서비스를 실행한다. 그림의 숫자는 [메시지 발행 주기](../../openpilot/cereal/services.py)다. 보통 모델 결과 한 번에 제어기가 다섯 번 동작한다.

## 조향 명령이 만들어지는 순서

| 단계 | 주요 기능 |
|---|---|
| 1. [인식](../../openpilot/sunnypilot/modeld_v2/modeld.py)과 [상태 추정](../../openpilot/selfdrive/locationd/) | 전방 영상에서 경로, 차선, 목표 곡률을 구한다. 지정된 OPM10V3 번들은 50 ms 평활과 25 ms 추가 지연 보상을 사용한다. [주행 계획](../../openpilot/selfdrive/controls/plannerd.py)에서 차선 이탈 정보도 받는다. |
| 2. [활성 판단](../../openpilot/sunnypilot/selfdrive/controls/controlsd_ext.py) | [운전자 감시](../../openpilot/selfdrive/monitoring/dmonitoringd.py)와 [selfdrived](../../openpilot/selfdrive/selfdrived/selfdrived.py)가 주의 상태와 경고를 관리한다. 조향 보조(MADS) 상태, 방향지시등 설정, 조향 고장과 정차 여부를 확인한다. |
| 3. [곡률 보정](../../openpilot/selfdrive/controls/controlsd.py) | 모델의 급커브 요청을 조건에 따라 최대 7% 줄인다. 차선 중심 보정은 30–45 km/h, 차선에 2차 곡선을 맞춘 보정은 40–55 km/h에서 점차 커진다. 차선 신뢰도·폭, 회피 동작, 커브 진입, 운전자 개입을 반영한다. |
| 4. [한계 적용](../../openpilot/selfdrive/controls/lib/drive_helpers.py)과 [각도 변환](../../openpilot/selfdrive/controls/lib/latcontrol_angle.py) | 차선 소실·이탈과 사각지대 신호를 확인한다. 횡가속도와 그 변화율, 최대 곡률을 제한한 뒤 차량 모델·노면 기울기·조향각 오프셋으로 요청 각도를 계산한다. |
| 5. [차량별 제어](../../opendbc_repo/opendbc/car/hyundai/carcontroller.py) | 저속·주차·후진·운전자 개입과 조향 허가를 다시 확인한다. [각도 변화 한계](../../opendbc_repo/opendbc/car/lateral.py), 보조 강도, 재활성 보호, 빗길·MDPS 영점 보정을 반영해 `LKAS_ALT`(0x110)를 만든다. |
| 6. [Panda 안전 검사](../../opendbc_repo/opendbc/safety/modes/hyundai_canfd.h) | 송신 허가, 차속별 각도 변화, 비활성 시 보조 강도, 토크 요청 필드를 검사해 위반 메시지를 차단한다. |

**메시지 직전의 후단 순서 (Phase 162)**: 5 단계의 제어 사슬이 송신 각도와 보조 강도(이득)를 정한 뒤, 메시지에만 손대는 단계가 정해진 순서로 돈다. (1) 빗길 출력 단계(Phase 151) → (2) MDPS 영점 보정 `_mdps_zero_comp`(Phase 155·156·158: 버스 각도 = 송신 각도 + 학습된 영점 차) → (3) 추세 따라잡기 `_cmd_catchup_bus`(Phase 162: 확인된 추세 방향으로 버스 각도 0.1° 한 칸), (4) 송신 창 대기 `_tx_envelope_passive`(Phase 172: 판다가 거부할 수밖에 없는 프레임만 대기 프레임으로). (3) 과 (4) 사이에는 메시지만 바꾸는 세 단계가 이 순서로 있다: `_ay_lift`(Phase 176, 이득만) → `_post_cut_rise`(Phase 184, 이득만: (2)·(3) 이 낮춘 이득의 빠른 복귀) → `_lane_avoid_bus`(Phase 183: 회피 시 보정 풀기가 요청에서 뺀 몫을 손이 없는 프레임의 버스 각도에). (4) 다음이 `_preturn_off_wire`(Phase 182: 코너 미리 돌기 추가분을 손이 없는 프레임의 버스 각도에서 뺌)이고, 판다 창은 이 단계가 실제로 마지막에 보낸 각도에서 다시 잰다. 그 뒤로 지금 빌드에서는 203 → 204 → 누름 바닥 217 → 회피 우선 221 → 손 간격 263 → 놓음 첫 단계 325 → 급개입 양보 319(326·330) → 출력 점검 327 이 이 순서로 더 이어진다. 전체 순서와 각 단계가 할 수 있는 일은 [STEERING_RULES 2-4 절의 표](STEERING_RULES.md)에 있다. 앞 단계의 "지난 버스 각도" 기록(`cc_bus_last_c`·`la_bus_last_c`·`txl_ref_c`)은 182 를 뺀 값이라 패커에 가는 각도와 다를 수 있다. 183·182 의 손 프레임 이득 컷은 마지막 단계에서 한 번, 실제로 보낼 각도를 두 단계 앞의 메시지와 견주어 한다(`pto_in`; 182 를 끄면 183 이 스스로). 컷 뒤에는 37a 상승 한도로 돌아오고, 손이 3 프레임 떠나 있으면 184 의 조건으로 바로 끝난다(`_post_cut_up`). 이 단계들의 상태는 앞 단계가 읽지 않으므로 (3) 앞까지의 계산이 스위치를 끈 빌드와 프레임마다 같고, (2) 의 상태도 읽기만 한다. 그래서 손이 강한 프레임(EPS 누름, driver_pressed, 원시 토크 115 Nm 이상)의 이득과 이득 × |버스 각도 − 조향각| 은 (3) 을 끈 빌드보다 클 수 없다. 영점 보정이 손으로 세는 프레임(원시 60 Nm 이상)에서는 한 칸이 보정된 버스 각도를 핸들 너머로 넘기지 않고 힘을 송신 각도 기준(영점 보정이 없을 때의 값) 이하로 내린다(영점 보정을 끈 빌드가 자기 이득 내림에서 돌아오는 중이면 그 빌드보다 최대 약 0.01° × 이득 클 수 있다 — STEERING_RULES §2-4). 원시 토크 90 Nm 미만의 얹은 손은 (3) 에게 손이 아니다: 한 칸이 버스에 있다. 추세가 이어지는 중에 빼야 할 한 칸(약한 손, 조용한 시간)은 송신 각도가 흡수하거나 돌 때까지 최대 0.3 초 기다린다(손(강) 프레임이 핸들 쪽 한 칸을 그대로 두면 셈이 처음부터 다시 시작되므로, 간헐적으로 누르는 동안에는 0.3 초를 넘어 남을 수 있다 — 그 한 칸은 핸들 쪽이라 힘은 끈 빌드 이하)(손이 강한 프레임과 요청이 돌아선 경우는 기다리지 않는다). 제어 사슬의 기록(`tx_angle_last`, `wire_sent_last`, 중계 판정용 이력)은 두 후단을 뺀 값 그대로이고, `carStateSP.mdpsZeroBusDeg` 는 버스 각도 − 송신 각도 전체((2) + (3) + 183 + 182)를 싣는다(이 값을 읽던 controlsd 의 학습 범위 넓힘은 Phase 170 에서 삭제되어 지금은 기록용이다). 중계 판정 비트(`GW_RELAY`)는 버스의 네 이동을 빼고 견주는 텔레메트리이고, 한 칸 없이 기록된 주행을 재생하면 끈 빌드와 이 비트가 다를 수 있다. 킬: `MDPS_ZERO_COMP = False`, `CMD_CATCHUP = False`, `ACCEL_YIELD_CURVE_KEEP = False`(176), `POST_STEP_CUT_RISE = 0.0`(184), `LANE_AVOID_RELEASE_OFF_WIRE = False`(183), `CORNER_PRETURN_OFF_WIRE = False`(182).

**저속 동작**은 [차종 설정](../../opendbc_repo/opendbc/car/hyundai/interface.py)과 [제어기 설정](../../opendbc_repo/opendbc/car/hyundai/values.py)을 함께 봐야 한다. 속도 조건은 5 km/h 초과 시 열리고 감속 시 4 km/h 이하에서 닫힌다. 20 km/h 미만에서는 선행차 추종 여부와 요청 각도를 확인한다. 10 km/h 미만에서는 선행차를 따라가며 방향지시등이 꺼져 있어야 한다. 두 저속 구간에서 벗어나는 기준은 각각 25 km/h와 12 km/h 초과다.

## 로그에서 요청과 실제 응답 구분하기

1. `modelV2.action.desiredCurvature`와 `controlsState.desiredCurvature`를 비교한다. `controlsState.steerFlags`는 적용한 보정을 보여 준다.
2. `carControl.latActive`와 `carControl.actuators.steeringAngleDeg`로 요청을 확인한다. [차량 상태](../../openpilot/selfdrive/car/card.py)의 `carStateSP.lateralPausedReason`, `handFlags`, `steerGuardFlags`는 일시정지·운전자 개입을 구별하는 단서다.
3. `sendcan`의 0x110은 송신 요청이다. 실제 응답은 CAN 송신 결과와 `carState.steeringAngleDeg`에서 확인한다. 순정 카메라의 차선 위치는 기본 보정에 사용하지 않는다. 0x1B5가 기록된 경우 [로그 추출기](route_extract.py)로 비교할 수 있다.

## Phase 159 대비 계산량

모델 한 프레임 안에서 경로 좌표, 차량 위치의 차선 중심·폭, 커브 진입 시점과 최대 곡률을 재사용한다. 전방을 보는 거리, 차속 가중치, 운전자 개입, 조향 한계는 100 Hz로 갱신한다. 일반 실수의 제한·보간에는 기존 스칼라 함수를 사용한다. 유효하지 않은 차선 좌표 쌍은 보정에서 제외한다.

| 측정 항목 | [Phase 159](https://github.com/krvista/openpilot/commit/4699b79dea8d43920eaeab3986ac7e5188b0bfd7) | 최적화 후 | 감소율 |
|---|---:|---:|---:|
| `state_control` 평균 | 186.7 µs | 147.3 µs | 21.1% |
| `state_control` 중앙값 | 129.8 µs | 99.4 µs | 23.4% |
| `state_control` 95백분위 | 404.8 µs | 327.7 µs | 19.1% |
| NumPy 보간 호출 | 87,208 | 49,524 | 43.2% |
| 최댓값 위치 탐색 호출 | 13,145 | 2,745 | 79.1% |
| NumPy 범위 제한 호출 | 71,104 | 0 | 100% |

클라우드 CPU에서 `e8_13`, `b6_46`, `c8_24`의 17,776주기를 사용했다. 시간은 예열 후 두 버전의 순서를 바꿔 가며 7회씩 측정한 스레드 CPU 시간이다. 호출 수는 별도 1회 프로파일 결과다. 범위 제한 71,104회는 스칼라 계산으로 대체해 모두 수행했다.

송신 단계는 별도로 `e8_13`, `e5_18`에서 각 2회 측정했다. 32주기씩 순서를 교대했을 때 `create_canfd_msgs`의 구간별 시간비 중앙값 기준으로 각각 8.7%, 9.2% 줄었다. 두 단계의 절감률은 합산할 수 없다.

## 시간 사슬과 증명 기준 (Phase 168)

원시 logMonoTime 으로 잰 조향 명령의 시간 사슬이다(마른 길 주행 39 구간; 비·복제본 주행 36 구간도 각 단계 1.5 ms 안에서 같다). [steer_latency.py](steer_latency.py) `--chain` 이 같은 표를 낸다.

| 단계 | 평균 | 꼬리 | 비고 |
|---|---|---|---|
| 카메라 EOF → modelV2 발행 | 49.1 ms | p99 51.5 | 모델 실행 약 24 ms |
| 계획 나이 @ controlsState | 78.0 ms | p99 101.9 | modeld 가정 50 + 25 = 75 ms 와 3 ms 차이. 이 뒤는 학습 지연에 들어간다 |
| can → 0x110 sendcan | 5.0 ms (비 5.9) | p90 5.8 (비 7.6) | card 의 송신 전 작업 |
| 계획 나이 @ 0x110 sendcan | 86.3 ms | p99 113.2, 최대 122.8 | 계획 하나에 제어 틱 4·5·6 개(13.5 / 78.3 / 8.0 %) |
| sendcan → 그 프레임의 첫 0xCB | 27.3–29.7 ms 또는 33.2–33.9 ms | 주행 안에서는 일정 | 아래 '중계 상태' |

- **주행 뒤 점검 한계**: 계획 나이 @ sendcan p99 ≤ 120 ms, EOF → modelV2 p99 ≤ 55 ms, 조향 중 100 ms 넘는 모델 공백 0. 탐색 때 본 모델 프레임 2,616,403 개와, 도구로 다시 본 현재 주행 기록 75 개의 2,539,300 개 모두 주행 중 공백은 0 이었다. 프레임 한 쌍이 빠지면 목표 곡률에 명령의 약 1/4 크기 과도가 200 ms 나오므로 [steering_events.py](steering_events.py) `--tripwire` 로 본다(로그 시간이 이어지고 조향이 켜져 있을 때만 셈: 모든 주행에 모델 시작 때 15–18 프레임 건너뜀이 있고, 구간이 빠진 주행도 있다).
- **중계 상태(약 5 ms)**: sendcan → 0xCB 는 주행마다 두 값 중 하나다(18 주행 27.3–29.7 ms, 10 주행 33.2–33.9 ms). 같은 빌드가 두 상태에 다 나오고 주행 안에서는 변하지 않는다 — ADAS 제어기의 전원 주기별 상태이며 빌드 탓이 아니다. 주행·빌드 사이에 지연이나 학습 지연을 비교할 때는 이 상태를 맞춘다.
- **제어기의 재표본**: 0xCB 프레임 전환의 16–21 % 는 op 프레임을 하나 이상 건너뛰고 약 27 % 는 앞 프레임의 반복이다. 한 프레임짜리 내용은 MDPS 에 닿지 않을 수 있다.
- **제어기의 이득 변화 한계**: 0xCB 의 ACI 이득은 10 ms 프레임당 0.1 넘게 변하지 않는다(양방향). 28 주행 625,460 프레임에서 0.1 을 넘는 변화 0 — 그동안 op 는 한 프레임에 0.1 넘게 내린 것이 647 회(최대 −1.00)였다. 최대 이득에서의 양보는 op 가 무엇을 보내든 MDPS 에 닿기까지 약 125 ms 걸린다(실측 21 ms + 107 ms × 직전 이득). 메시지 이득으로 만든 힘 추정은 양보가 듣는 속도를 과대평가한다. 엄격 프레임 규칙은 op 메시지 기준이라 그대로다.
- **늦은 프레임**: carState 간격이 15 ms 를 넘는 프레임 뒤의 추종 오차 변화는 대조군과 같다(−0.0008 ± 0.0009°). 꼬리를 줄이는 작업으로 얻을 것이 없다.

'비트 동일' 증명 기준(Phase 168 부터 모든 구조·효율 변경에 적용):

1. 보낸 메시지 전부의 프레임별 CRC **와** 프로세스 밖으로 나가는 제어기 상태(steer_debug_flags, guard_flags, hand_flags, gw_flags, 대기 사유·표시, 마지막 송신각)의 프레임별 해시. 메시지 CRC 만으로는 부족하다 — 후진 래치를 끈 변경이 540,933 프레임에서 CRC 0 차이였다.
2. 입력을 먹인 재생: 기록된 pressFadeDeg / cornerAhead / cornerAheadAddDeg 와 학습된 MDPS 영점 차(mdps_zero_fast).
3. 프레임별 비교. 합계·개수 비교는 인정하지 않는다.
4. 주행이 닿지 않는 경로(실주행은 carcontroller.py 줄의 82.7 %)는 대본 시나리오와 시드 고정 폐루프 퍼지의 상태 다이제스트로 본다.
5. 출력이 바뀔 수 있는 변경은 엄격 프레임(EPS 누름, 운전자 누름, 원시 120 Nm 이상 상승·유지)에서 메시지 이득과 이득 × \|송신각 − 핸들\| 이 기준 이하인지 프레임별로 본다. 킬 값은 기준 빌드와 다이제스트가 같아야 한다.
6. 지연 비교는 같은 입력의 짝 재생으로 한다(주행 간 ±15–25 ms).
7. 100 km/h 이상 지연·이득 변경의 관문은 보정 sim 프리셋과 lagged 모델이다(STEERING_RULES §10). 로그에서 추정한 루프 여유는 관문이 아니다.
8. 전체 phase_tests 는 변경 묶음마다 끝에 한 번 돌린다. 판다 안전 라이브러리를 쓰는 시험은 phase_tests/test_phase75.py 의 `panda` 픽스처(임시 폴더 빌드)를 쓰고, 트리 안에 빌드 파일을 쓰는 지연 import 는 쓰지 않는다.

## 검증 범위

- **제어기** · 기존 OPM10V3 로그 14회 주행 58개 구간에서 50 ms 평활·25 ms 추가 보상을 같은 방식으로 재구성했다. 제어 343,421회 중 조향 활성 294,670회, 운전자 개입 신호 24,178회였다. 요청 각도·곡률·활성·차선 소실·보정 플래그·진입 보정 2종·개입 감쇠·포화 여부와 시간·예측 횡가속도 비율의 차이는 모두 0이었다.
- **송신** · 15개 구간의 0x110 메시지 89,028개에서 32바이트가 모두 일치했다. 이 중 시작부 183회는 기록된 요청을 사용했다. 별도 [Panda 재생](../ccnc_analysis/preflight_replay.py)에서는 88,650건 중 두 버전 모두 `e5_05`와 `e5_18` 시작 직후 각 1건을 거부했다. 시각·메시지·판정이 일치했다.
- **한계** · 기록한 차량 상태와 활성 신호를 사용한 오프라인 비교다. 변경된 명령에 따른 실제 차량 응답과 장치 전체 CPU 사용률은 측정하지 않았다.

[제어 계산 회귀 테스트](../../phase_tests/test_control_compute.py) · [각도 제한 경계 테스트](../../phase_tests/test_lateral_scalar_limits.py) · [벤치 검증 가이드](README.md)
