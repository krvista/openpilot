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

## 검증 범위

- **제어기** · 기존 OPM10V3 로그 14회 주행 58개 구간에서 50 ms 평활·25 ms 추가 보상을 같은 방식으로 재구성했다. 제어 343,421회 중 조향 활성 294,670회, 운전자 개입 신호 24,178회였다. 요청 각도·곡률·활성·차선 소실·보정 플래그·진입 보정 2종·개입 감쇠·포화 여부와 시간·예측 횡가속도 비율의 차이는 모두 0이었다.
- **송신** · 15개 구간의 0x110 메시지 89,028개에서 32바이트가 모두 일치했다. 이 중 시작부 183회는 기록된 요청을 사용했다. 별도 [Panda 재생](../ccnc_analysis/preflight_replay.py)에서는 88,650건 중 두 버전 모두 `e5_05`와 `e5_18` 시작 직후 각 1건을 거부했다. 시각·메시지·판정이 일치했다.
- **한계** · 기록한 차량 상태와 활성 신호를 사용한 오프라인 비교다. 변경된 명령에 따른 실제 차량 응답과 장치 전체 CPU 사용률은 측정하지 않았다.

[제어 계산 회귀 테스트](../../phase_tests/test_control_compute.py) · [각도 제한 경계 테스트](../../phase_tests/test_lateral_scalar_limits.py) · [벤치 검증 가이드](README.md)
