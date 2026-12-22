# i6nv3 벤치 검증 가이드 (0단계 산출물)

[전체 구조와 조향 흐름](ARCHITECTURE.md)에서 기본 설정, 저속 동작과 연산량 측정 결과를 확인할 수 있다.

i6nv3 = i6nv2(34페이즈, 도로 검증 완료)를 sunnypilot `hkg-angle-steering-2025`
(cfb38312, master 2026-08-27 동기) 위로 이식한 리베이스 트랙. 이식 정합성은
교차검증 3라운드(SHIP)로 마감. **실차 사용 전 이 문서의 1a → 1b → 2 → 3 관문을
순서대로 통과해야 한다.**

## 0. 수용 기준 3각 (개발기, 매 변경마다)
```
bash tools/i6nv3_bench/acceptance.sh
```
| 다리 | 대상 | 커버 |
|---|---|---|
| phase_tests 172 | CarController/controlsd 파이썬 거동 | 페이즈 상태기계 |
| 안전 스위트 1907 + i6n 파일 159 | opendbc C 안전층 | 한계/whitelist/rx, **CCNC 강제 각도집행, 모델 id 선택기(EV9 반증)** |
| test_dbc_frames + 중복 SG_ 스캔 | DBC 패킹 | 명령 프레임 바이트(i6nv2 동일 증명 시점 골든) |

세 결함 클래스가 각각 "당시 녹색이던 스위트에 안 보이던" 경험에서 온 구조 —
하나라도 빨간 상태로 장치에 올리지 않는다.

### 0-a. 로그 기반 다리 (4~7, 드라이브로그가 있을 때)
```
SEG=/path/…_00000004--…--8--rlog.zst
DRIVELOG_SEG=$SEG DRIVELOG_DROPOUT_SEG=$SEG bash tools/i6nv3_bench/acceptance.sh
```
| 다리 | 도구 | 무엇을 증명하나 |
|---|---|---|
| [4] 정적 점검 | `tools/ccnc_analysis/static_review.py` | sm 키/enum/capnp 필드/interp 표/Params 키 (audioFeedback KeyError 클래스) |
| [5] 프로세스 리플레이 | `process_replay_check.py <seg> selfdrived,controlsd,card` | **실제 데몬 3개**가 로그 위에서 죽지 않고 출력률 유지; controlsd 는 latActive 프레임이 로그와 일치(측방 경로가 실제로 돌았다는 증거); card 는 로그와 같은 차 구성으로 핑거프린트(steer type/flags/safetyParam) |
| [6] 프리플라이트 | `tools/ccnc_analysis/preflight_replay.py <route> <segs>` | 현재 CarController 가 다시 만든 LKAS_ALT 를 판다 안전 코드(libsafety)에 폐루프로 통과, 거부율 < 0.5 % |
| [7] E2E 차선 드롭아웃 | `replay_e2e_dropout.py <seg>` | 실제 controlsd 래치(Phase 39) → 실제 selfdrived 시각 경고까지 한 줄로 |
| (수동) card 패리티 | `replay_card_parity.py <seg>` | 실제 card 재생 프레임 수/활성 비율/각도 차이 요약 |
| (수동) controlsd 프로파일 | `profile_controlsd.py <seg> 2800 --dump out.pkl` | 실제 Controls 를 로그로 구동해 프레임당 wall 시간 + cProfile 핫스팟; `--dump` 출력을 최적화 전후로 비교하면 패리티 검증 |
| (수동) CarController 프레임 덤프 | `dump_cc_frames.py <route> <seg> out.pkl` | 실제 CarController 가 로그 입력으로 만든 모든 CAN 프레임 + 내부 상태 + 프레임당 wall 시간; 전후 덤프 바이트 비교 = 패리티 |

controlsd 최적화(2026-09-07): modelV2 한 메시지(20 Hz)에서만 정해지는 값(계획점 12/24개 3차 다항 적합, 차선확률,
진입보조 차선중심 곡률, BSM 가드 입력, 차선변경 상태)을 `_ModelFrame` 으로 한 번만 계산해 100 Hz 프레임이 재사용.
비싼 항목(다항 적합·차선중심 곡률·BSM 입력)은 처음 읽을 때만 계산해 비활성 프레임은 비용이 없음. 스칼라
np.interp/np.clip 은 같은 산술의 순수 파이썬 `_interp/_clip` 으로. 프레임당(x86, 2800 프레임) 활성 구간 seg 13
0.41 → 0.27 ms, 비활성 위주 seg 25 0.21 ms(변화 없음). 출력은 실제 데몬 리플레이 3 세그먼트 35,620행 비트 동일.
selfdrived 는 코어 4(card·controlsd 와 공유, 95–98 %)에서 코어 5(radard·plannerd CTRL_LOW)로 이동. 코어 6 은
camerad 의 격리 코어(비실시간 단일 폴 루프)라 실시간 이웃을 두지 않음.

card/CarController 최적화(2026-09-07): 프로파일에서 프레임당 np.clip 19회 + np.interp 23회(+ lateral.py 8회)가
CarController 시간의 ~36 %. `opendbc/car/scalar.py` 의 같은 산술 순수 파이썬 interp/clip/sign 으로 교체(carcontroller.py
61곳, lateral.py 15곳). 프레임당 0.30 → 0.17 ms(x86), 3 세그먼트 17,808 프레임의 CAN 바이트·내부 상태 비트 동일.

주행 중 CPU 전원 설정(hardware.py set_power_save): 시동 시 8코어 온라인, 두 클러스터 `performance` 거버너, 최대
1,689.6 MHz 캡(열 설계). 카메라 IRQ → 코어 6, GPU IRQ → 코어 7. 절전(big 클러스터 오프라인·ondemand)은 시동+화면
꺼짐일 때만. C-state 는 건드리지 않음.

리플레이 도구가 놓쳤던 세 구멍(2026-09-07 발견, 모두 도구 쪽 결함):
1. `process_replay` 의 fingerprint 경로는 `get_non_essential_params` 의 **일반 Ioniq 6 N 파라미터(토크 조향, CCNC 플래그 없음, safetyParam 2089)** 를 쓴다 →
   각도 조향 측방 경로가 통째로 스킵된 채 "녹색". 지금은 로그의 carParams/carParamsSP 를 그대로 Params 에 넣는다(`log_carparams_configs`).
2. controlsd 리플레이에 `selfdriveStateSP` 가 공급되지 않아 MADS 상태가 없고 latActive=False. pubs 에 sunnypilot 서비스를 추가.
3. 프리플라이트가 부팅 세그먼트에서 릴레이가 닫힌 구간의 카메라 0x110(버스 0)을 무장된 libsafety 에 먹여 relay_malfunction 이 래치 → 100 % 거부.
   지금은 로그의 pandaStates 가 hyundaiCanfd 로 바뀌는 시점에 무장한다.
card 리플레이는 서브모듈 `openpilot/sunnypilot/neural_network_data` 가 체크아웃돼 있어야 한다(장치에는 있음).

## 0-1. 정적 점검 결론 (장치 첫 부팅 플로우)
- **빌드**: i6nv3에는 `prebuilt` 마커가 없다 → 첫 부팅에서 `system/manager/build.py`가
  scons 전체 빌드(panda 펌웨어 + **모델 tinygrad 컴파일 포함**). 예상 20~40분,
  화면에 빌드 진행 표시. 실패 시 화면에 오류 고정 + `/tmp/launch_log`.
- **서브모듈**: opendbc_repo/panda는 인트리 벤더링(빌드 대상 아님). 나머지
  (msgq/tinygrad/rednose/teleoprtc/neural_network_data)는 업데이터가
  `submodule update --init --recursive`로 초기화하며, SSH 전환 시엔
  `switch_branch.sh`가 동일하게 처리. `launch_chffrplus.sh`의 심링크
  (`opendbc -> opendbc_repo/opendbc` 등)는 벤더링 구조와 정합.
- **panda 펌웨어**: `panda/SConscript`가 `opendbc.INCLUDE_PATH`(벤더링된 opendbc의
  safety)를 포함해 `panda/board/obj/panda_h7.bin.signed`를 생성 → pandad가 내장 panda
  서명과 비교해 다르면 플래시. **차 연결 없이 전원만으로 진행됨.**
- **롤백 메커니즘**: i6nv2는 `prebuilt` 마커(무빌드) + 커밋된 d60eecd 펌웨어
  바이너리(19개 obj 파일 추적). i6nv3의 obj/는 gitignore 대상이라 i6nv2 체크아웃이
  추적 파일로 덮어씀 → pandad가 서명 불일치로 **자동 재플래시**. 스크립트가 obj/를
  선제 정리해 잔재 혼입을 막는다.
- **안전 파라미터 기대치** (fingerprint 후 interface.py 산출):
  `EV_GAS(1) | CANFD_LKA_STEER_MSG(16) | CANFD_ALT_BUTTONS(32) | CANFD_LKA_STEER_MSG_ALT(128) | CCNC(2048)` = 2225,
  SP 파라미터 = 모델 id 11 << 4 = 176. C 헤더와 파이썬 enum 비트 일치는 검증 완료.
- **모델 id 경로**: 소프트웨어로 반증 완료(`test_hyundai_canfd_i6n.py`):
  같은 CCNC 파라미터에서 모델 id를 EV9로 바꾸면 집행 포락선이 EV9 물리로 바뀜 →
  encode→decode→테이블 선택기가 살아있음. 따라서 차량에서 임시 구별값 실험은
  **선택 사항**(장치 배선까지 포함해 보고 싶을 때만).

## 1a. 책상 벤치 (차 없음 — 위험 0)
전제: C4에 하네스 커넥터로 12V 공급(comma 파워 어댑터), WiFi.
1. SSH: `bash tools/i6nv3_bench/switch_branch.sh i6nv3` → `sudo reboot`
2. 빌드 완주 대기(화면). 실패 시: `/tmp/launch_log` 저장 → 롤백(아래) → 로그 분석.
3. `python3 tools/i6nv3_bench/panda_check.py` → 합격:
   - `PASS firmware signature matches` (pandad가 새 빌드를 플래시함)
   - `PASS no panda fault`, harness 상태 정상, heartbeat_lost False
   - safety_mode는 이 단계에서 noOutput/elm327 — 정상(차 미연결)
4. **롤백 리허설(필수)**: `switch_branch.sh i6nv2` → reboot → `panda_check.py`가
   i6nv2 서명 일치를 보고하는지. 왕복이 되면 1b로.
5. 다시 `switch_branch.sh i6nv3` → reboot → 1b 준비 완료 상태로 둔다.

## 1b. 차량 벤치 (정지 상태 — 여기부터 차 필요)
전제: 주차, Ready, 손은 핸들에, 주변 안전. **주행 금지.**
1. 시동 → onroad 전환 → 핑거프린트 확인(설정 화면 차종 = Ioniq 6 N).
2. `python3 tools/i6nv3_bench/panda_check.py --onroad 30` → 합격:
   - `PASS CarParams safetyParam has CCNC(2048)` + expected set
   - `PASS CarParamsSP angle model id = 11`
   - `PASS safety model is hyundaiCanfd`, `PASS panda safetyParam == CarParams`
   - `PASS rx checks valid` — CCNC 완화 rx 스펙이 실제 게이트웨이 트래픽에서 성립
   - `PASS no new rx-invalid`
3. MADS(LFA 버튼) 활성 → `controlsAllowedLateral=True` 확인, txBlocked 증가 없음.
4. 핸들을 가볍게 돌려 EPS 파지 → op 양보(ACIGain 하강) 확인, txBlocked 폭증 없음.
5. 30초 이상 활성 유지 후 이상 없으면 2단계로. **어느 항목이든 FAIL → 즉시 롤백.**

중단 조건: panda fault, safetyRxChecksInvalid True 지속, txBlocked 지속 증가,
경고음/에러 알림, 예상 밖 조향 토크.

## 2. 모델 고정 + 주차장 스모크
- 설정 → Model Selector에서 **i6nv2와 같은 계열의 모델 고정**(베이스 이식과 모델
  변경을 분리). 같은 계열이 없으면 기록하고 32/34a 재측정 계획을 앞당긴다.
- 주차장 저속(선행차 없으면 Phase 18로 passive가 정상 — 정체 추종 시 활성) →
  faults/알림 없음, 로그 생성 확인.

## 3. 첫 도로 주행 → 데이터 게이트
낮·한산한 직선로·짧게·손 가볍게. 로그 업로드 후 상시 검출기 + i6nv2 기준선
(셰이크 0.277, 커브 w/p 0.56, 릴리즈 p50 30°/s, pressed 8.7/min, faults 0)
대비 동등성 확인 → 통과 후에만 통상 주행 편입. 모델 업그레이드는 그 뒤 별도 단계.

## 롤백 (언제든)
```
bash tools/i6nv3_bench/switch_branch.sh i6nv2 && sudo reboot
```
부팅 후 `panda_check.py`로 i6nv2 서명 일치 확인. (1a-4에서 리허설된 경로)

## 대기 항목
- i6n 알림 스키마 추가(벤더링으로 가능; 알림 카운터→드라이버 연결)
- 모델 11 실 CarSpecs(wb 2.965/sr 14.96) 전환 — 벤치 통과 후 의식적 결정
- i6nv2에도 존재하는 LDW 쿨다운 25초 결함(보수 방향) 반영 여부

## 차량 전원과 오프로드 기능 (Phase 141 (power-3))

이 차에서 장치 전원은 시동과 함께 끊긴다: 시동을 끄면 장치가 아직 onroad 인 상태에서 하네스 전원이 내려가고
(마지막 pandaStates 는 ignitionLine=True, deviceState.started=True), 매니저의 오프로드 전환·정상 종료가 일어나지 않는다.
그 결과 차 안에서는:

* 오프로드 전원 관리가 동작하지 않는다 — MaxTimeOffroad, 11.8 V 충전 중지(VBATT_PAUSE_CHARGING), CarBatteryCapacity
  적산, DoShutdown. comma 4(mici) 는 deviceState.powerDrawW 가 0.0 으로 읽혀 배터리 용량 기준도 원래 동작할 수 없다.
* 오프로드 전용 프로세스(updated, models_manager, backup_manager, chestnut 플래시)는 벤치/오프로드 세션에서만 돈다.
* 각 주행의 마지막 세그먼트는 기록 중에 잘린다(route_extract 의 seg_err = 마지막 세그먼트는 예상된 것). Phase 141 (log-1)
  부터 loggerd 가 2 s 마다 rlog/qlog 를 zstd 블록 경계까지 내보내고 fdatasync 하므로, 잃는 꼬리는 몇 초 이내다.
* 주행당 UptimeOnroad 최대 60 s 가 저장되지 않는다.

## 조향 반전과 지연을 원래 발행 시각에서 측정하기

기존 `route_extract.py`는 연속 신호를 비교하기 위해 carState 시각으로 선형 보간한다. 0.1° 단위 송신각의 변화 횟수나 모델 발행 시각이 필요한 경우 `steering_events.py`로 각 메시지의 발생 순서를 보존한다. rlog 한 구간마다 새 파일을 지정한다.

route_extract v19(Phase 178)부터는 보간한 열 옆에 단계 값이 함께 저장된다: `cc_used`(그 단계가 쓴 명령), `tx_step_angle`·`tx_step_gain`·`tx_step_active`(그 단계가 보낸 0x110), `sp_guard`·`hand_flags`(carStateSP 깃발, 행 k 는 행 k − 2 단계 뒤의 값), `model_k20`·`model_t20`(20 Hz 모델 곡률과 시각). 재생은 `replay_cc.py ROUTE.npz OUT.npz --cmd used` 로 하면 차가 쓴 명령을 넣고 실제로 보낸 0x110 과 비교한다. 옛 기록에는 새 열이 없으므로 rlog 에서 다시 추출한다.

route_extract v20(Phase 185)은 `cc_avoid_wh`(회피 시 보정 풀기가 요청에서 덜어 낸 차선 보정, CarControlSP.laneAvoidWithheldDeg)를 더하고, `mz_flags` 는 carStateSP.mdpsZeroFlags 의 모든 비트를 담는다(행 k 는 행 k − 2 단계 뒤의 값). Phase 182·183·184 가 든 빌드의 주행은 v20 으로 추출한 뒤 아래 한 줄로 점검한다(보고서 §216). 이전 주행은 옛 기록 그대로 넣으면 된다.

```sh
PYTHONPATH=.:opendbc_repo python3 tools/i6nv3_bench/first_drive_checks.py p182 NEW.npz --earlier OLD1.npz OLD2.npz --save-replay replays
```

route_extract v21(Phase 192)은 `mdps_ang_hold`(각 carState 시각 직전에 마지막으로 받은 0xEA 의 조향각)와 `mdps_ang_age`(그 메시지의 나이, ms)를 더한다. 기존 `mdps_ang` 은 그대로 두었다: carState 앞뒤 메시지 사이를 선형 보간한 값이라 핸들이 도는 동안에는 제어기가 그 시각에 알 수 있던 값보다 앞선다(조향 속도 × 메시지 나이만큼). `replay_cc.py` 는 열이 있으면 유지값을 넣고(`--mdps auto`), 없으면 예전처럼 보간값을 넣는다(옛 기록의 재생 결과는 바뀌지 않는다). `--mdps interp` 또는 구성 옵션 `@interp` 로 예전 방식을 고를 수 있고, 두 방식을 한 번에 비교하려면 아래처럼 돌린다(장부는 유지값 구성을 보간값 구성에 견준 것).

route_extract v23(Phase 194)은 차선 몫의 기록 열 여섯 개를 더한다: `cc_share_wh`·`cc_share_in`(carControlSP 가 낸 몫의 두 부분, 핸들 각도), `cc_share_why`(안쪽 여유 몫이 0 이거나 줄어든 까닭, controlsd 의 `LIS_*` 비트), `sp_share_bus`·`sp_pto_bus`(차 제어기가 버스에 실은 몫과 뺀 미리 돌기), `sp_share_flags`(버스의 몫이 요청과 다른 까닭, carcontroller 의 `LSB_*` 비트). 옛 로그에서는 모두 0 이고, `first_drive_checks.py` 의 몫 표는 여섯 열이 모든 행에서 0 이면 "이 로그에는 없음" 으로 본다.

```sh
PYTHONPATH=.:opendbc_repo python3 tools/i6nv3_bench/replay_cc.py ROUTE.npz OUT.npz was@interp head
```

`first_drive_checks.py p182` 의 코너 진입(5번)은 Phase 192 부터 안쪽 선만으로 유효성을 판단한다. 순정 카메라의 차선 거리는 2.0248 m(511 × 0.0039625)에서 멈추므로, 넓은 차로에서 안쪽 선에 가장 가까운 순간에는 반대편 선이 이 값에 걸린다. 예전에는 양쪽 모두 2 m 미만을 요구해 그 프레임을 버렸다(3.5 m 차로에서 20 cm 가 56.6 cm 로 읽히거나 코너가 통째로 빠짐). 지금은 한계값에 걸린 선을 "그 이상 떨어져 있음"으로만 쓰고 정확한 거리로 읽지 않는다. 그때의 차로 폭은 모델 차선(`ll_y_*`, 확률 0.5 이상), 3초 이내의 마지막 카메라 폭, 그것도 없으면 하한값 순서로 정하고 `w_src`(camera / model / held / at least)에 출처를 남긴다. 코너마다 `inner`(카메라 측정 최솟값), `inner_agreed`(모델 차선과 15 cm 이내로 일치한 행만의 최솟값), `inner_cons`(급변 구간과 모델 차선까지 넣은 보수적 최솟값), `lost`(여유를 못 구한 행 수: 상태 / 미인식 / 급변), `disputed`(모델 차선과 어긋난 행 수)를 낸다. 한 행에 0.30 m 넘게 움직인 선은 다른 표시를 잡은 것으로 보고 앞뒤 0.3초, 그리고 원래 위치로 돌아오거나 모델 차선이 확인해 줄 때까지(최대 3초) 최솟값에서 뺀다. `corner_entries(d, drops=[])` 로 빠진 코너와 이유를 받을 수 있다. 6번(회피)은 `steerFlags` 비트 15 가 켜진 구간만 여는데, 비트 15 가 꺼진 채 발행된 보정(Phase 186·189, `cc_avoid_wh` ≠ 0)은 마지막 줄에 따로 집계한다. `model_ab.py` 는 차로 내 위치에 양쪽 선이 모두 필요해 2 m 조건을 그대로 두었다(넓은 차로의 안쪽 여유 사건 im30·im15·im0 은 적게 잡힌다).

```sh
python tools/i6nv3_bench/steering_events.py segment.rlog.zst events.npz
```

조향 중 모델 프레임 공백은 `steering_events.py --tripwire <기록 npz ...>`로 확인한다(이 도구의 기록과 route_extract 기록 모두 가능, 깃발이 서면 종료 코드 1, 모델 프레임이 없어 점검하지 못한 기록이 있으면 2). 이 도구의 `model` 표에는 카메라 EOF 시각 `eof_ns` 도 들어간다(프레임 간격 편차용). 시간 사슬 표는 `steer_latency.py --chain <rlog ...>`, Phase 156·160 첫 주행 점검은 `first_drive_checks.py p156 / p160`이다. Phase 179 부터 `first_drive_checks.py p154 / p158`(실제 CarController 재생), `lane`(코너 안쪽·바깥쪽 차선 여유, 처음 잡기, `--common` 으로 같은 GPS 칸)도 있다. 회전 부호: route_extract 기록에서 k_ctrl·k_model·k_meas > 0 은 오른쪽 회전, 조향각 센서(ang) > 0 은 왼쪽 회전이다.

`tx`는 sendcan 0x110 요청이다. `cb`는 버스 1의 0xCB, `mdps`는 같은 버스의 0xEA이고 `angle2`가 STEERING_ANGLE_2다. `model`에는 프레임 번호와 목표 곡률, 차선 위치가 있다. 차선이 없는 프레임에는 NaN이 들어간다. `state`는 carState 원시 행이며 속도 단위는 m/s다. 모든 표의 `t_ns`는 logMonoTime이다. `control.model_ns`는 해당 빌드의 controlsState.lateralPlanMonoTime이므로 실제 소비한 모델은 `model.t_ns`와 이 열을 맞춘다. 송신 요청과 차량 수신·모터 응답 시각은 따로 측정한다.

```python
import numpy as np
from tools.i6nv3_bench.steering_events import sample_at

with np.load("events.npz", allow_pickle=False) as data:
  tx = data["tx"]
  dt = np.diff(tx["t_ns"])
  ok = tx["valid"] & (tx["active"] == 2)
  pairs = ok[:-1] & ok[1:] & (dt > 0) & (dt <= 30_000_000)
  steps = np.count_nonzero(pairs & (np.abs(np.diff(tx["angle"])) > .095))
  model, age = sample_at(data["model"], data["state"]["t_ns"], max_age_ns=150_000_000)
  available = model["valid"] & data["state"]["valid"]
```

시간 제한은 위 예시에서 선택한 값이다. `sample_at`은 같은 시각에 여러 메시지가 있으면 로그 순서상 마지막 행을 반환한다. 첫 메시지 전에는 age가 -1이며, 만료되거나 무효인 행과 함께 valid가 거짓이다. valid를 확인한 뒤 해당 행을 사용한다. 반전 횟수는 정렬된 원본 요청에서 집계하고, 신호를 비교할 때만 시간축을 맞춘다.
