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

route_extract v23(Phase 198)은 차선 몫의 기록 열 여섯 개를 더한다: `cc_share_wh`·`cc_share_in`(carControlSP 가 낸 몫의 두 부분, 핸들 각도), `cc_share_why`(안쪽 여유 몫이 0 이거나 줄어든 까닭, controlsd 의 `LIS_*` 비트), `sp_share_bus`·`sp_pto_bus`(차 제어기가 버스에 실은 몫과 뺀 미리 돌기), `sp_share_flags`(버스의 몫이 요청과 다른 까닭, carcontroller 의 `LSB_*` 비트). 옛 로그에서는 모두 0 이고, `first_drive_checks.py` 의 몫 표는 여섯 열이 모든 행에서 0 이면 "이 로그에는 없음" 으로 본다.

route_extract v24(Phase 205)는 기록용 열 여덟 개를 더한다: `sp_gain_own`·`sp_gain_shift`·`sp_gain_last`·`sp_gain_sent`(carStateSP 의 gainStageOwn / Shift / Last / Sent 를 이득으로 — 차례로 메시지 직전 단계들에 들어가는 값, 영점 보정·추세 따라잡기 뒤의 값, 마지막 두 각도 단계에 들어가는 값, 메시지에 실린 값(대기 프레임은 0)), `sp_gain_why`(gainCauseFlags: 어느 규칙이 이득을 누르는지, carcontroller 의 `GC_*` / `HB_*` 비트 0–15 — 비트 15 는 Phase 204 의 칸 수 판정 버팀 동결 상한이 보낸 이득을 낮춘 프레임이고, 열과 추출기 버전은 그대로다), `cc_lat_cap`(carControlSP.laneShareInnerFlags 의 비트 13: 횡가속 한계가 요청을 요구 아래로 묶음), `cc_lane_open`(비트 14–15: 0 없음, 1 차로가 왼쪽으로 열림, 2 오른쪽), `cc_pitch_d1s`(pitchChange1s × 0.05, 도: 차의 피치 지금 − 1 초 전). `cc_share_why` 는 v24 부터 비트 0–12(안쪽 여유 몫의 까닭)만 담는다. `sp_` 열은 `mz_bus` 처럼 행 k 가 행 k − 2 단계 뒤의 제어기 상태이고, `cc_` 열은 `cc_avoid_wh` 처럼 유지값이다. 옛 로그에서는 모두 0 이다(없는 필드와 0 을 가릴 수 없다). `replay_cc.py --full` 은 같은 값을 `gst`·`gwy` 로(`gain_stages()` 가 네 이득으로 나눈다), `replay_chain.py` 는 `lg_bits`·`lg_pitch`·`gst`·`gwy` 로 낸다. 비트의 뜻은 STEERING_RULES 2-4 의 Phase 205 표, 네 값으로 이득 깎임을 읽는 법과 f4 의 예는 보고서 §230-3 에 있다.

route_extract v25(Phase 206)는 계획 곡률 열 여섯 개를 더한다: `k_plan_b`·`k_plan`·`k_plan_a`(modelDataV2SP 의 planCurvatureBefore / planCurvature / planCurvatureAfter × 1e-5, 1/m, `k_model` 의 부호: 모델 요청의 식을 계획의 요청 시점 0.1 초 앞 / 요청 시점 / 0.1 초 뒤에서 계산한 값), `plan_t_ms`(planActionTimeMs: 계획의 시계로 본 요청 시점, 0 = 그 프레임에 계획 없음 또는 필드가 없는 로그), `plan_age_ms`(그 행이 쥐고 있는 메시지가 기록된 뒤 지난 시간, 첫 메시지 전은 −1), `frame_age_ms`(modelV2 가 기록될 때 카메라 프레임의 나이 = logMonoTime − timestampEof, 메시지 전은 −1). 20 Hz 값을 100 Hz 행에 보간 없이 쥔다. 어느 행의 `k_plan` 이 가리키는 도로 시각은 `T − (plan_age_ms + frame_age_ms − plan_t_ms) / 1000` 이다. `ccsp_sidecar.py` 는 v25 이전 보관본의 격자에 같은 열(`frame_age_ms` 제외)을 만든다.

```sh
PYTHONPATH=.:opendbc_repo python3 tools/i6nv3_bench/replay_cc.py ROUTE.npz OUT.npz was@interp head
```

`first_drive_checks.py p182` 의 코너 진입(5번)은 Phase 192 부터 안쪽 선만으로 유효성을 판단한다. 순정 카메라의 차선 거리는 2.0248 m(511 × 0.0039625)에서 멈추므로, 넓은 차로에서 안쪽 선에 가장 가까운 순간에는 반대편 선이 이 값에 걸린다. 예전에는 양쪽 모두 2 m 미만을 요구해 그 프레임을 버렸다(3.5 m 차로에서 20 cm 가 56.6 cm 로 읽히거나 코너가 통째로 빠짐). 지금은 한계값에 걸린 선을 "그 이상 떨어져 있음"으로만 쓰고 정확한 거리로 읽지 않는다. 그때의 차로 폭은 모델 차선(`ll_y_*`, 확률 0.5 이상), 3초 이내의 마지막 카메라 폭, 그것도 없으면 하한값 순서로 정하고 `w_src`(camera / model / held / at least)에 출처를 남긴다. 코너마다 `inner`(카메라 측정 최솟값), `inner_agreed`(모델 차선과 15 cm 이내로 일치한 행만의 최솟값), `inner_cons`(급변 구간과 모델 차선까지 넣은 보수적 최솟값), `lost`(여유를 못 구한 행 수: 상태 / 미인식 / 급변), `disputed`(모델 차선과 어긋난 행 수)를 낸다. 한 행에 0.30 m 넘게 움직인 선은 다른 표시를 잡은 것으로 보고 앞뒤 0.3초, 그리고 원래 위치로 돌아오거나 모델 차선이 확인해 줄 때까지(최대 3초) 최솟값에서 뺀다. `corner_entries(d, drops=[])` 로 빠진 코너와 이유를 받을 수 있다. 6번(회피)은 `steerFlags` 비트 15 가 켜진 구간만 여는데, 비트 15 가 꺼진 채 발행된 보정(Phase 186·189, `cc_avoid_wh` ≠ 0)은 마지막 줄에 따로 집계한다. `model_ab.py` 는 차로 내 위치에 양쪽 선이 모두 필요해 2 m 조건을 그대로 두었다(넓은 차로의 안쪽 여유 사건 im30·im15·im0 은 적게 잡힌다).

`takeover_ledger.py`(Phase 205)는 주행 기록마다 손 개입 장부를 만든다. 개입 시각은 노면 충격이 아니라 손에서 잡는다: 누름 깃발(EPS 깃발 또는 제어기의 `hand_flags` 비트 1)이 서거나 같은 부호의 토크가 100 이상으로 10행 이어질 때이고(10행 이하로 잠깐 꺼져도 반대쪽으로 60 이상 넘어가지 않으면 같은 손으로 본다), 그 손으로 이어진 가벼운 접촉(같은 부호 60 이상 30행)이 있으면 그 첫 행이 시작이다. 몇 행 사이에 좌우로 흔들리는 충격은 손이 아니다. 손 없이 2초가 지난 뒤의 개입마다 분류(저속 / 깜빡이 / 차선 넘기 / 회전 / 기타), 직전 3초의 수치(속도, 곡률, 모델 차선과 순정 카메라 차선의 좌우 여유, 요청·버스·핸들, 게인, 직전 2초의 게인 컷), 영상 구간과 프레임 번호를 내고, 손 없는 구간마다 가까운 쪽 차선 여유가 0.20 m 미만·0 m 미만인 시간을 두 차선 출처로 낸다. 같은 주행의 기록이 둘 이상이면(첫 행들이 같은 기록: 다시 추출한 것, 잘린 사본) 가장 긴 하나만(길이가 같으면 기록 버전이 높은 것, 그다음은 먼저 준 것) 읽으므로 두 번 세지 않는다. 이 장부의 건수는 12-23 분석의 개입 목록과 같은 집단이 아니다: 그 목록은 누름 깃발 또는 토크 150 이상 10행을 손으로 보았고 0.2초 평균 토크 60 이상이면 손 없는 2초가 끊겼다. 여기서는 100 부터 손으로 보고 노면 충격은 손 없는 2초를 끊지 않으므로 더 많이 잡힌다(같은 81개 주행에서 1515건 대 727건). 견줄 수 있게 그 목록의 규칙으로 센 건수를 합계 옆에 함께 낸다. HOD 표시는 표의 열로만 나오고 어떤 선택에도 쓰지 않는다. `--span T0 T1` 은 손과 상관없이 그 구간의 여유 시간을 낸다. numpy 만 쓰고 기록 하나에 1초 안팎이다.

route_extract v27(Phase 212)는 자리 기억의 그림자 열 일곱 개를 더한다(carControlSP, 직전 값 유지; 없는 로그는 0): `pm_id`(앞에 있는 '개입이 있던 자리' 의 일련번호 — 표 안의 번호일 뿐 좌표가 아니다; 0 = 없음), `pm_flags`(비트 0 '했을 것', 1 개입 규칙, 2 여유 규칙, 3 / 4 왼 / 오른 굽이, 5 위치가 수신 위치, 6 수신이 끊긴 뒤 달린 거리, 7 이 프레임에 개입을 표에 적음, 8 표가 기기에 저장되지 않음 — 파라미터 읽기·쓰기 실패; 로그에서는 `placeConfidence` 의 비트 7), `pm_passes`(손 없는 통과 수), `pm_iv_l` / `pm_iv_r`(손이 왼쪽 / 오른쪽으로 간 개입 수, 15 에서 멈춤), `pm_bias`(배운 옮김 거리 m, + 왼쪽), `pm_conf`(0–100, `placeConfidence` 의 비트 0–6). `ccsp_sidecar.py` 는 같은 열을 만들고, `replay_chain.py` 는 `pm_id`·`pm_flags`·`pm_passes`·`pm_iv`·`pm_bias`·`pm_conf` 와 단계 시간 `dt_pm`(ns)을 낸다(빈 표에서 시작; 비교하는 세 열 crc / ccrc / sth 밖).

`place_memory_replay.py`(Phase 212)는 자리 기억의 오프라인 쌍둥이다: 차가 돌리는 모듈(`openpilot/selfdrive/controls/lib/place_memory.py`)을 보관본에 준 순서대로 돌려 — 차가 주행마다 배운 것처럼 — 주행별로 아는 칸 수, 개입이 있는 자리 수, 개입 수, '했을 것' 제안 수를 내고, 제안마다 자리 번호·통과·개입(왼 / 오른)·치우침·신뢰도와 그 통과에서 실제로 일어난 일(개입 여부, 손 방향, 차를 옮긴 거리, 좌우 최소 여유)을 한 줄로 낸다. 끝에는 실은 규칙과 `RULES` 의 다른 규칙들에 대해 자리 수, 첫 제안이 나온 주행, 제안 수, 운전자가 개입으로 답한 수(정밀도), 제안이 서 있던 개입 수(재현율), 배운 치우침 방향이 실제 옮김과 맞은 수, 손 방향이 맞은 수, 개입 없는 제안의 시간당 수, 그 가운데 여유 0.2 m 미만이 있었던 수를 표로 낸다. 자리는 번호로만 나오고 좌표는 어디에도 쓰지 않는다. 보관본의 위치는 100 Hz 로 보간된 값이라 10 행마다 한 번 수신으로 넣고, 순정 카메라 선은 `--fcam` 일 때만 넣는다(차의 controlsd 에는 지금 그 값이 없다). `--quiet` 는 제안 줄을 뺀다.

```
PYTHONPATH=. python3 tools/i6nv3_bench/place_memory_replay.py DRIVE1.npz DRIVE2.npz ...
```

`lane_opening_scan.py`(Phase 205)는 차로가 한쪽으로 열리는 곳을 찾는다: 손 없는 구간에서 모델 차로 폭이 1초 안에 0.40 m 이상 늘고, 확률이 높은 쪽 선(직전 1초 중앙값 0.8 이상)은 남아 있는 경우다. 사건마다 차가 열린 쪽으로 얼마나 갔는지(남은 선까지 거리의 변화, 모델 선과 순정 카메라 선 각각), 요청이 그쪽으로 얼마나 움직였는지, 그 뒤에 무엇이 왔는지(3초 안의 손과 미는 방향, 깜빡이, 없음), 이후 도로가 그쪽으로 굽었는지를 낸다. 깜빡이·차로 변경 구간은 따로 세고 목록에 넣지 않는다. 모델 선이 통째로 옮겨 가면 모델 기준 이동량이 커지므로 순정 카메라 값과 함께 읽는다. v24 기록에서는 빌드가 남긴 열림 깃발(`cc_lane_open`)을 옆 열에 보여 준다.

`lane_opening_scan.py --gates`(Phase 209)는 사건마다 한 줄을 더 낸다: t0 에서 2 초 뒤(손이 먼저 오면 손의 첫 행) 남는 선까지 거리의 변화(모델 선, 순정 카메라 선), 폭 증가 가운데 떠나는 선이 만든 몫(100 % = 남는 선은 그대로, 50 % 안팎 = 양쪽으로 넓어졌거나 그동안 차가 움직임), 폭 증가가 기준에 닿은 행에서 손까지의 시간(그 증가를 보는 규칙이 쓸 수 있는 시간), 그리고 차선 보정의 게이트가 닫힌 시각(t0 뒤 초: 차선 중앙 깃발 꺼짐, 회피 풀기 켜짐, 폭 4.6 m 초과, 약한 쪽 확률 0.5 미만 — 가까운 폭과 먼 폭의 차 게이트는 보관본에 앞쪽 선 위치가 없어 낼 수 없다). 합계는 언제나 나온다: 속도대(20–45, 45–70, 70–95, 95 km/h 이상)별 손 없는 1 시간당 열림 수와 뒤따른 것, 그리고 차가 2 초 뒤 열린 쪽으로 `--move-m`(0.30 m) 이상 간 열림에서 손이 남는 선 쪽으로 / 열린 쪽으로 밀었는지, 깜빡이, 없음.

`first_drive_checks.py p205`(Phase 205)는 12-23 원인 분석(보고서 §227)에서 나온 표 여섯 개를 기록 열만으로 낸다(재생 없음, v20 이상의 기록, 새 열은 있으면 읽는다). (a) 누름 기준 아래의 손에 맞서는 구간을 SAS 기준, MDPS 각 기준, 그리고 SAS 에서 손 토크가 만든 컬럼 비틀림(주행마다 맞춘 값, 토크 100 당 약 0.27°)을 뺀 기준으로 세고, 누름 깃발마다 토크 100 이상에서 깃발까지 걸린 시간과 직전 1초의 게인 × 맞서는 각도를 두 기준으로 낸다. 기존의 프리즈 깃발과 누름 페이드가 옆 열에 있다. (b) 직선 정숙 표: 80 km/h 이상, 손 없음, 직선성(느린 버스 각 1° 미만·1°/s 미만)으로 고른 4초 창에서 요청·버스·두 센서의 1–2 Hz / 2–5 Hz RMS, 버스 반전 횟수, 모델 출력 자체의 같은 대역 성분. 빌드끼리는 모델 잡음이 같을 때만 견준다. (c) 손 없는 게인 컷(3행 안에 0.25 이상 하락, 직전 0.5초 조용)과 원인: v24 의 단계 게인(`sp_gain_own` / `shift` / `last` / `sent`)과 원인 깃발(`sp_gain_why`)이 있으면 사슬에서 게인이 가장 많이 떨어진 단계(한 프레임에 두 단계가 내리면 더 많이 내린 쪽; 보낸 값으로의 하락이 비트 15 가 선 행에서 났으면 마지막 두 단계가 아니라 칸 수 판정 버팀 동결(Phase 204)로 적는다)와 그동안 선 깃발 전부(표에 이름이 없는 비트는 `bit N` 으로 적는다), 없으면 단계 깃발의 표시만. (d) 놓기: 놓은 뒤 핸들이 요청에서 달아난 각도, 패시브 행 수, 버스와 핸들이 돌아오는 시간, 이후 2.5초의 차선 여유. (e) 마루 보정 차선 여유: 1초 피치 변화가 ±0.6° 를 넘고 순정 차선이 읽히는 행은 순정 차선으로 채점하고 두 값을 함께 낸다. 피치 변화는 보정된 피치(`pose_pitch`)의 0.5초 뒤 평균에서 0.5초 앞 평균을 뺀 값이고, 그 열이 없는 기록은 v24 의 `cc_pitch_d1s`(지금 − 1초 전)를 0.5초 뒤 행에서 읽어 같은 가운데 기준으로 맞춘다. (f) 고정 장소: `--place 기준기록 시각` 으로 준 굽은 길(기준 기록 첫 행부터의 초)을 위치와 진행 방향으로 맞춰 이 주행의 통과를 기준 통과 옆에 낸다. 장소는 실행할 때 준 기록에만 있고 저장소에는 좌표나 지명이 없다.

`first_drive_checks.py p206`(Phase 206)은 진입 타이밍 표를 낸다 — 코너 진입에서 핸들이 제때 도는가. v25 열이 있어야 하고, 없는 보관본에는 계획이 기록되지 않았다고만 낸다. 손 없는 코너 진입은 기록된 계획 곡률(`k_plan`, 모델 프레임 사이는 직선으로 이음)의 크기가 2초 동안 1/800 m 아래에 있다가 넘는 곳(30 km/h 이상)이고, 고속 묶음은 1/2000 m·70 km/h 이상이다. 조향이 켜져 송신 중이고, 진입 1.5초 전부터 2초 뒤까지 누름 깃발·60 이상의 토크(5행 최솟값)·깜빡이·차선 변경이 없으며, 곡률이 그 수준의 4/3 까지 이어져야 한다. 속도대 30–50 / 50–70 / 70–90 / 90+ km/h 마다 (1) 계획·요청·버스 각·핸들(STEERING_ANGLE_2, SAS)·차의 곡률(요레이트 ÷ 속도)이 각자의 돌아 들어가는 폭(진입 2–1초 전 수준에서 진입 뒤 4초 안의 자기 꼭대기까지)의 25 / 50 / 75 % 에 닿는 시각의 중앙값, (2) 같은 도로 시각에서 차의 곡률이 계획의 곡률보다 늦는 시간(ms; 중앙값 [사분위] n; + = 차가 늦음, − = 계획보다 먼저 돎) — 요청 시점의 값과 그 0.1 초 앞·뒤의 값으로 세 번 읽는다, (3) 진입 0.5 / 1.0 초 뒤 바깥쪽 치우침(모델 차선, 진입 2–1초 전 대비, cm). 카메라 프레임 나이는 `frame_age_ms` 의 중앙값(5–250 ms 안일 때)을 쓰고 아니면 modeld 가 가정하는 50 ms 를 쓰며 표 머리에 어느 쪽인지 적는다. numpy 만 쓰고 기록 하나에 몇 초다.

route_extract v28(Phase 214)은 손 확신도 그림자의 열 넷을 더한다(carStateSP, 기록만; 필드가 없는 로그와 `HAND_CONF_LOG` 를 끈 빌드는 0): `sp_hand_conf`(handConfidence / 255 — 기억을 가진 손 확신도 0–1; 엄격 프레임의 토크만 올린다), `sp_hand_shadow`(handShadowGain × 0.004 — 확신도 하나로 모는 권한 법칙이 보냈을 이득 = min(보낸 이득, 1 − 확신도); 보낸 이득보다 클 수 없다), `sp_hand_ema`(handTorqueEma × 4 — 원시 토크 3 프레임 저역 통과의 크기, Nm, 1020 에서 멈춤), `sp_hand_hold`(handHoldGain × 0.004 — 둘째 그림자 '가볍게 얹은 손에서는 더 버팀': 엄격 프레임에서는 보낸 이득, 엄격 프레임 뒤 100 프레임 안에서는 보낸 이득 이상, 그 뒤 0.04 씩 보낸 이득으로). `sp_gain_sent` 와 같은 메시지에서 오므로 같은 행끼리 견준다(행 k 는 k − 2 번째 단계 뒤의 상태).

route_extract v30(Phase 263)은 `cc_hand_gap` 을 더한다: `CarControlSP.handGapCdeg`(0.01°), Phase 115 손 간격이 핸들과 송신 각도 사이에 허용하는 간격. 0 은 없음 또는 필드가 없는 로그다. replay_cc.py 가 차 제어기에 넣는다.

`first_drive_checks.py p263 NEW.npz`(Phase 263)는 누름 없이 그 손 간격이 송신 각도를 요청에서 2° 이상 뒤로 잡고 있던 사건과 시간을 반대 토크 유무로 나눠 적는다.

`phase264_letgo.py DRIVE.npz`(Phase 264)는 굽이에서 손을 놓은 뒤 0.5 초에 핸들 각도가 얼마나 남았는지(kept)와 요청까지의 거리(dist)를 놓은 장면마다 적는다. 힘이 1 에 닿기까지의 시간은 보조 값이다. 이미 잡힌 핸들은 그 힘이 필요 없어 None 이 나올 수 있다. 기록만 읽는다.

`phase350_grab.py DRIVE.npz`(Phase 350)는 깜빡이 없이 갑자기 잡은 장면마다 손을 거스른 힘(이득 × 각도 차)의 최댓값과 손이 있는 동안(최대 1 초)의 합, 누름 깃발까지의 프레임 수를 적는다. 기록만 읽는다. `--loop N` 은 실제 차 제어기를 간단한 핸들·손 모델에 물려 15–45 km/h 에서 이득과 핸들이 방향을 바꾸는 횟수를 스위치 켬/끔으로 비교한다.

`first_drive_checks.py p214`(Phase 214)는 그 그림자의 표를 낸다. 값은 보관본의 v28 열, 전체 주행의 재생(`replay_cc.py --full`, `--replay`), 또는 필드가 없는 빌드의 보관본이면 같은 법칙을 기록된 토크·누름·이득 단계로 여기서 계산한 것(`hand_conf_law`)에서 온다 — 표 머리에 어느 쪽인지 적힌다. **차의 손 감지(HOD) 값은 이 표에서 행을 고르는 데에만 쓰고, 차의 법칙은 그 값을 읽지 않는다.** (1) 확신도와 손 감지 값: 속도대별 행 수, AUC, 손 있음 / 없음 행 가운데 확신도가 0 보다 큰 몫과 0.5 이상인 몫, 잣대로 '지금 엄격 프레임' 의 같은 몫. (2) 운전자 조작(누름 행과 앞뒤 0.5 초): 0.25 이상의 이득 뒤집힘 수, 누름 사이 행에서 손에 맞서는 이득(행 수와 이득 × |버스 − 핸들|), 첫 엄격 행에서 이득이 반이 되기까지의 행 수 — 보낸 이득과 그림자(뒤집힘과 맞서는 이득은 버팀 이득도). (3) 놓은 뒤: 자리 잡은 이득의 반까지의 행 수(둘 다)와 그림자가 보낸 이득과 다시 같아지기까지. (4) 가볍게 얹은 손(손 있음, 누름 없음, 20 행 평균 토크 60–119): 보낸 이득·그림자·제어기 자체 이득·버팀 이득의 평균 — 최근 100 행에 엄격 행이 없는 행(여기서는 그림자가 **만든 방식대로** 보낸 이득과 같고, 다르면 표가 오류로 멈춘다)과 전체 —, 그리고 오늘 그 행들의 이득을 누르는 것: 속도대별 손 없는 수준, 사슬 단계별 낙폭, 그 행에 선 법칙 표시. (5) 손 없음: 확신도가 0 을 떠난 횟수와 그림자가 보낸 이득보다 0.05 이상 낮은 횟수.

```sh
python3 tools/i6nv3_bench/takeover_ledger.py DRIVE1.npz DRIVE2.npz
python3 tools/i6nv3_bench/lane_opening_scan.py DRIVE1.npz DRIVE2.npz
python3 tools/i6nv3_bench/lane_opening_scan.py --gates DRIVE1.npz DRIVE2.npz
python3 tools/i6nv3_bench/first_drive_checks.py p205 NEW.npz --place MORNING.npz 960 --place EVENING.npz 1002
python3 tools/i6nv3_bench/first_drive_checks.py p206 NEW.npz
python3 tools/i6nv3_bench/first_drive_checks.py p214 NEW.npz
python3 tools/i6nv3_bench/first_drive_checks.py p214 OLD.npz --replay REPLAY_OF_OLD.npz
```

세 도구가 옛 기록으로 낸 첫 값과 그 한계(장부의 건수는 정의에 달린 값, 차로 열림 316 곳은 영상으로 보지 않음, 직선 정숙 표는 추정 방법에 18–34 % 좌우됨)는 보고서 §230-4 에 있다.

`steer_scorecard.py`(Phase 211)는 주행마다 조향 품질 성적표를 낸다(보고서 §236). 보관본 하나에 범위(빌드, 모델, 조향 시간, 속도대별 토크 없는(TF) 시간, 비의 몫), 관문 5 개(걸리면 FAIL 과 T − T[0] 시각), 10 차원 지표의 값·기준·같은 자리 차이·판정(BETTER / SAME / WORSE / thin), 사건과 그 자리 번호를 찍고, 주행마다 JSON 하나를 `--history` 폴더에 쓴다. 이력 폴더는 **저장소 밖**에 둔다: 자리 표(`places.json`)의 원점이 거기에만 있고, 출력과 저장소에는 좌표가 없다(자리는 번호뿐). TF 는 '토크 없음'(누름 깃발 없음 ±1 초, 0.5 초 평균 |토크| < 60)이지 '손 뗌' 이 아니다 — 손 감지 라벨은 TF 마스크의 정밀도 한 줄에만 쓴다. 기준은 그 지표가 있는 직전 다섯 주행(주행의 순서는 보관본 이름의 16 진 번호)이고 `--ref-build <commit>` 으로 빌드를 지정할 수 있다. 처음에는 옛 보관본을 `--json-only` 로 한 번 넣어 이력을 만든다(같은 주행의 보관본이 여럿이면 추출기 판이 높은 것 하나만 쓴다, 10 초 미만은 건너뜀). `--by-build` 는 빌드별 표와 같은 자리 비교(두 빌드가 함께 TF 로 ±10 km/h 에서 지난 칸만), `--places` 는 사건이 되풀이되는 자리를 낸다. 노출이 모자란 지표는 `thin`, 열이 없는 옛 보관본의 지표는 `n/a`, 위치 열이 없으면 자리 대신 `no position` 이다. press_force 관문은 버스 각도와 핸들 각도로 만든 대용 지표이고 규칙 1 의 판정은 `takeover_ledger.py` 가 한다.

```sh
python3 tools/i6nv3_bench/steer_scorecard.py OLD1.npz OLD2.npz --history HISTORY_DIR --json-only
python3 tools/i6nv3_bench/steer_scorecard.py NEW.npz --history HISTORY_DIR
python3 tools/i6nv3_bench/steer_scorecard.py NEW.npz --history HISTORY_DIR --ref-build 391a429ff
python3 tools/i6nv3_bench/steer_scorecard.py --history HISTORY_DIR --by-build --builds 5 --places
```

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
