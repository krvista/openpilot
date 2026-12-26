# Phase 246 아이오닉 5의 운전자 조향 후 복귀

## 공식 코드에서 확인한 동작

[release3 0.10.0](https://github.com/commaai/openpilot/tree/551d088497144425feb14299c6d725b63f1b942e)과 [release-mici 1.0](https://github.com/commaai/openpilot/tree/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7)의 HYUNDAI_IONIQ_5 CAN FD 토크 제어를 확인했다. 순정 LFA나 다른 연식·제어 방식까지 검증한 결과로 확대하지 않는다.

- [토크 제어기](https://github.com/commaai/openpilot/blob/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7/openpilot/selfdrive/controls/lib/latcontrol_torque.py#L92)는 누름 중 적분을 동결한다. 횡제어가 활성인 동안 [현대 제어기](https://github.com/commaai/openpilot/blob/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7/opendbc_repo/opendbc/car/hyundai/carcontroller.py#L71)는 직전 출력과 현재 운전자 토크를 매 주기 사용한다.
- [출력 제한 함수](https://github.com/commaai/openpilot/blob/4cbaf87aa42dba546c8b9cc019bf1a6a6733d2e7/opendbc_repo/opendbc/car/lateral.py#L70)는 방향별 허용 범위를 구하고 직전 명령에서 변화량을 제한한다. 이 함수에는 해제 후 고정 대기가 없다.
- 두 버전의 CarControllerParams(CANFD)와 제한 함수만 분리해 좌우 대칭 시험을 했다. 직전 출력 0, 요청 +100, 반대 입력 −400을 10주기 유지한 뒤 0으로 바꾸면 출력은 0에서 +2, +4, …, +20으로 진행했다. 반대 부호에서도 대칭이었다. 이는 함수 단위의 명령값이며 실제 핸들 복귀 시간이나 저항을 측정한 값이 아니다.
- i6nv3는 각도와 이득을 송신한다. angle_passive_active의 통상 해제는 50주기이고 조기 해제는 30 km/h 이상 등 조건이 있다. 공식 토크 상수와 각도 이득 사이에 직접 환산 관계가 없다. 일괄 속도 하향 실험은 Phase 243 개입 지표 증가로 보류한다.

## 9feedf9 주행 로그 재평가

phase246_release.py에 동기화 CSV, 구간명, 로그 기준 해제 시각을 전달한다. 활성 송신 이득이 양수인 첫 시점과 0.20 이상 10표본 연속의 시작을 구분한다. 2초 이내에 누름, 원시 입력 절댓값 180 이상, 방향지시등 또는 50 ms 초과 공백을 만나면 그 전에 집계를 끝낸다. 표본은 carState 시각에서 직전 송신을 조회한 값이다. 임계값은 비교용이며 체감이나 실차 목표로 환산하지 않는다.

| 구간과 시작 시각 | 첫 양수 | 지속 시작 | 0.20 미만 재하락 | 종료 |
|---|---:|---:|---:|---|
| 0ff_5 31.984초 | 486 ms | 579 ms | 1회 | 재입력 |
| 0ff_54 11.484초 | 254 ms | 미관측 | 1회 | 재입력 |
| 101_48 24.241초 | 제외 | 제외 | 제외 | 방향지시등 |

54번의 기존 1,004 ms는 12.338초의 +226 입력을 지나 집계한 값이다. 이 입력이 실제 재파지였는지는 확인할 수 없다. 5번은 첫 출력 지연, 54번은 회복 도중 재하락을 중점 검증한다. 48번은 차선 변경 회귀 시험에 남긴다. 동등한 체감과 차량 반응은 동일 조건의 실측과 폐쇄 시험장 평가가 필요하다.
