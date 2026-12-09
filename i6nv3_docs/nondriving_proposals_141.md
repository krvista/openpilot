# 주행 외 기능 감사(t190) 제안 — 소유자 결정 필요 (B 등급 5 건 + 질문 1 건)

아래 항목은 주행이나 알림 정책을 바꾸거나, 기능을 켜고 끄는 선택이라서 적용하지 않았습니다. 중요도 순서입니다. 적용한 수정(A 20 건)은 CHANGELOG Phase 141 과 보고서 §166 에 있습니다.

## 1. 개발자 'joystick debug mode' 가 포크의 조향 로직을 전부 우회함 (settings-3, 중간)
- **상황**: i6nv3 는 release 브랜치가 아니라서 개발자 화면에 'joystick debug mode' 토글이 보이고, 오프로드에서는 켤 수 있음. 실수로 누른 뒤 주행할 수 있음.
- **증상**: 다음 onroad 에서 controlsd 대신 joystickd·joystick_control 이 돎. 조향이 조이스틱 축 × 최대 각도의 날 각도로 CCNC 각도 컨트롤러에 들어감.
- **원인**: process_config 가 JoystickDebugMode 이면 controlsd 를 joystickd 로 바꿈. joystickd 는 latActive 를 selfdriveState.active 에서 읽어 MADS 를 무시함. 포크의 controlsd 횡방향 로직(게이트, 양보·앵커 상태, 모델 고장 유지)이 하나도 돌지 않음. 이 경로는 이 포크에서 시험한 적이 없음.
- **제안**: developer.py 에 JOYSTICK_TOGGLE_HIDDEN 을 두고 joystick 토글을 숨기고 JoystickDebugMode 를 시작 때 삭제. op 종방향이 없어 이미 비활성인 longitudinal maneuver 토글도 함께 숨김. 끄면 지금과 같음. 테스트 포함.
- **영향**: 조향 제어 코드는 바뀌지 않음. 개발자 진단 모드 하나를 못 쓰게 됨.

## 2. 부팅 때 GNSS 에 시간을 주지 않아 첫 GPS 고정이 늦음 (log-8, 중간)
- **상황**: 시동과 함께 전원이 끊기고 기기에 RTC 백업이 없어, 매 부팅 시계가 OS 빌드 날짜(예: 2026-07-28)에서 시작함.
- **증상**: 첫 GPS 고정까지 100–330 s 걸림(b0 이후 29 개 route 중 25 개, 예: b0 약 155 s, b1 약 213 s, cd 약 187 s). 각 route 의 앞 몇 분 기록 시각이 약 4 개월 어긋났다가 timed 가 고정 뒤 바로잡음. Phase 65 의 almanac 복원만으로는 고정 시간이 줄지 않음.
- **원인**: pigeond 는 system_time_valid() 일 때만 UBX-MGA-INI-TIME 을 보냄. 로그에 'almanac backup restored' 는 있고 'Sending current time to ublox' 는 없음.
- **근거**: n3 npz 의 gps_fix 첫 시점과 c9 seg 0 logMessage. 시간 보조가 지연의 원인이라는 점은 그럴듯하지만 증명되지는 않음(출발 위치·하늘 가림도 영향).
- **제안**: GPS 고정 때 UTC 시각을 파라미터에 저장해 두고, 시계가 무효인 부팅에서는 그 시각을 넓은 정확도(몇 시간)로 UBX-MGA-INI-TIME 에 보냄. 킬 스위치. 적용 전에 주차 래치 타이밍을 재생으로 확인.
- **영향**: GPS 를 보는 신호(gps_seen, 주차 래치, gpsFixSeen)가 더 일찍 켜짐. 주차 모드 해제 시점이 달라질 수 있음.

## 3. 얼굴이 안 보일 때 가벼운 핸들 터치로 DM 경고를 끌 수 없음 (dm-6, 낮음)
- **상황**: 얼굴이 가려지거나 모델이 불확실해 wheeltouch 정책이 적용됨('Touch Steering Wheel: No Face Detected', driverUnresponsive1–3).
- **증상**: 손을 얹거나 가볍게 잡아도 경고가 꺼지지 않음. b5 에서 약 97 km/h 로 driverUnresponsive1 이 3 회 났고, 그때 핸들 토크는 최대 90–96 Nm 이었음. 경고는 얼굴이 다시 보여서 꺼졌음.
- **원인**: 응답으로 carState.steeringPressed 만 인정함. 이 차의 각도 제어 누름 문턱은 350 Nm(유지 280)이고, 그만큼 누르면 'Steering Paused: Driver Steering' 양보도 같이 걸림. 정전식 HOD(handFlags)는 DM 에서 쓰지 않음.
- **제안**: dmonitoringd 가 wheeltouch 정책에서만 handFlags 의 HOD 비트(새 값이고 유효할 때)를 운전자 응답으로 인정. 킬 DM_HOD_TOUCH, 테스트 포함. 아니면 상류 그대로 둠.
- **영향**: 알림 정책 변경. 조향은 그대로. 손을 얹으면 경고가 꺼짐.

## 4. 충돌 보고가 끌 수 없이 sunnypilot Sentry 로 감 (log-7, 낮음)
- **상황**: 매 부팅 manager 가 sentry.init 을 부르고, 데몬이 죽으면 예외를 보냄.
- **증상**: 개인 포크의 충돌 기록이 sunnypilot 의 Sentry 프로젝트로 전송됨. dongle id, sunnylink dongle id, GitHub 사용자명, 브랜치, 커밋, 기기 종류가 함께 감. 끄는 설정이 없음.
- **원인**: sentry.init 에 파라미터·등록 검사가 없음.
- **제안**: params_keys.h 에 SentryEnabled(PERSISTENT, BOOL, 기본 "0")를 추가하고, 꺼져 있으면 init·capture 를 하지 않음.
- **영향**: 주행 영향 없음. 데이터 공유 여부를 정하는 선택.

## 5. 비 모드 등 포크 상태가 화면에 보이지 않음 (ui-6, 낮음)
- **상황**: 와이퍼 비 모드(Phase 37a/133)는 이득과 상승 속도를 낮춤. 주차 래치는 상태줄로만 보이고, 저속 게이트·HOD/각도 대기는 흰 경로로만 보임.
- **증상**: 비 오는 날 op 의 유지력이 약해져도 화면에는 이유가 없음.
- **원인**: selfdrive/ui 와 이벤트에 비·와이퍼 표시가 없음. 새 기능이 빠진 것이지 결함은 아님.
- **제안**: carStateSP 로 비 모드 값을 내보내고, 값이 0 보다 크면 핸들 아이콘 옆에 작은 물방울을 그림. 표시만, 킬 스위치.
- **영향**: 표시만. 화면 요소가 하나 늘어남.

## 질문. 오프로드에서 순정 LFA 캡처를 미리 켤 수 있게 둘지 (settings-5 에서 갈라짐)
- **상황**: 지금은 오프로드에서도 'stock LFA capture' 를 켤 수 있고, 그러면 다음 주행이 passive('Dashcam Mode')로 시작함. 시동이 꺼질 때 해제됨.
- **이번 조치**: 문구만 고침('next drive only …'). 동작은 그대로.
- **선택**: (a) 그대로 둠, (b) 주행 중에만 켤 수 있게 막음(Phase 74 에서 없앤 '다음 시동' 경로를 다시 닫음).
- **영향**: (b) 를 고르면 캡처를 쓰려면 시동 뒤 정차 중에 켜야 함.
