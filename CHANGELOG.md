i6nv3 (Ioniq 6 N, CCNC 각도 제어) — 2026-09-11, sunnypilot hkg-angle-steering-2025 (cfb38312, 2026.003.000) 기반 rebase
========================
* 기반: i6n 포트 + Phase 1–34 스택 3-way 이식, opendbc/panda 트리 내 벤더링, 패널 안전 스위트 1907/1907 순정 동일, phase_tests 294건
* 조향(CCNC 각도): Phase 35 고속 파지 즉각 양보·앵커 회복 가속, 36 저속 커브 hands-off 천장, 37a 고속 회복 완만화·와이퍼 강우 모드, 37b 사각지대 보호 3계층, 37c 양보 시작 속도 테이블, 38 송신각 거버너·비활성 프레임 실측각·거부 에코 재정렬, 39 차선 드롭아웃 래치·경고
* latcontrol 7a 곡률 트림: 7a-6 데드밴드·누설(Params LatFbTrim7a6), 7a-7 30 km/h 미만 통과(저속 EPS 데드밴드에 감기지 않게), 7c 진입 보조 하한 정렬
* Phase 39a/39b: 45 km/h 이하 놓은 뒤 권한 회복 0.004→0.012/프레임, 40 km/h 이하 얹은 손 양보 시작 30→60 Nm (실차: 놓은 뒤 갭>3° 68→36 %, 잡기 절반)
* Phase 40: MDPS 가 요청 속도만 따르는 특성에 맞춘 정지 킥 — 1.5° 를 0.1 s 스텝 뒤 1 °/s 복귀, 에피소드당 4회 (Kill: STALL_KICK_AMPLITUDE_DEG=0)
* Phase 153 (12-17, t211, 보고서 §187): **버티는 손 동결 — 낮아지면 그 값이 새 상한(소유자 12-17: '낮아지면 새 상한 방식으로 구현').** Phase 152 는 상한이 고정 값 아래로 내려가지 않아, 동결 없는 이득이 고정 값 아래로 내려갔다가 다시 오르면 보내는 이득도 고정 값까지 다시 올랐다(계속 버팀 climbhold 14.9 s/h 중 12.2 s/h 가 동결 중, 확대 추정 0.216). 테스트 phase_tests/test_phase153.py(새로), test_phase152.py(Phase 152 경로 = `HOLD_CLIMB_RATCHET = False` 로 검사, 본 트리 d23890085 의 digest 추가, 문서 행), test_phase150.py(문서 행). phase_tests 2091 건 통과.
  - 규칙(`HOLD_CLIMB_RATCHET = True`, `HOLD_CLIMB_SOFT_FLAT` 과 함께, 시작·해제 조건은 Phase 148–152 와 같음): 시작 때 고정 값(시작 직전에 보낸 이득의 0.8 배)과 프레임당 0.02 씩 그 값까지 내려가는 것은 Phase 152 그대로. 여기에 동결 중 **매 프레임**(내려가는 0.1 초 동안에도) 상한 = min(상한, 이번 프레임 동결 없는 이득(0.004 격자 내림)) — 낮아진 값이 새 상한이 되고 해제까지 오르지 않으므로 **동결 중 보내는 이득은 한 번도 오르지 않음**. 해제는 그대로(120 Nm 아래, 해제 프레임부터 20 프레임 = 0.2 초 안에 동결 없는 이득, 프레임당 max(0.04, 남은 차이 / 남은 프레임), 비 상태에서도 늦추지 않음, 그 뒤 상한 제거) — 다만 해제 때 차이가 더 클 수 있음. 새 상태 없음. 킬: `HOLD_CLIMB_RATCHET = False` = Phase 152 비트 동일(digest, 재생 72 주행 기록 배열 18 종 0 차이), 다른 킬 그대로.
  - 재생(실제 CarController 개루프, 와이퍼·HOD 입력, op 주행 72 개 93–e4, 12,161,151 프레임, 조향 16.5 h): 송신 각도·내부 이득·플래그 등 다른 출력 0 프레임 차이(steerGuardFlags 는 비트 16 만). 메시지 이득이 동결 없는 이득보다 높은 프레임 0(엄격 손 프레임 2,525,868 포함), Phase 152 보다 높은 프레임 0. **동결 중 메시지 이득이 오른 프레임 0**(시작 프레임 포함; Phase 152 60,305). 놓은 뒤 원래 값까지 5,880 회: 0 프레임 2,263 · 1–10 2,971 · 11–20 646 · 20 넘음 0, **최대 17 프레임 = 0.17 s** — 차이 0.2 넘는 해제 1,248 회(Phase 152 696)·0.4 넘는 335 회(163)도 최대 17 프레임, 가장 큰 차이 0.948. 놓은 뒤 0.2 초 넘은 프레임 차이 0. 놓은 뒤 낮은 손 뗀 프레임 17,640(Phase 152 11,421).
  - 효과: climbhold 동결 없음 41.4 · Phase 148 13.9 · Phase 150 38.2 · Phase 152 26.3 · **새 기본 13.3 s/h**(계속 버팀 27.8 · 3.7 · 23.9 · 14.9 · **2.9**; 동결 중 오름 0 — 남은 것은 시작 전 0.1 초). 확대 추정 0.266 · 0.168 · 0.258 · 0.216 · **0.169**(직전 1 초 오름이 있던 확대 90 회 중 오름 사라짐 69 · 5 · 35 · **68**) — Phase 148 수준. 대가: 낮아진 프레임 308,167(Phase 152 202,417), 평균 낮춘 양 0.148(0.133); 1 초 이상 버팀 1,390 회에서 버팀 끝 낮춘 비율 중앙값 44 %(Phase 152 0 %), 5 초 넘는 59 회 평균 63 %(20 %) — 오래 버틸수록 그동안 가장 낮았던 값에 머묾.
* Phase 152 (12-17, t210, 보고서 §186): **버티는 손 동결 — 시작 때 80 % 로 낮추고 버티는 동안 고정(소유자 12-17: '시작할 때 80 % 로 낮추고 버티는 동안은 그대로 고정').** Phase 150 은 상한이 이번 프레임 동결 없는 이득의 0.8 배를 오르내림 모두 따라가서 버티는 동안에도 이득이 올랐다(climbhold 38.2 s/h, 확대 추정 0.26). 테스트 phase_tests/test_phase152.py(새로), test_phase150.py(Phase 150 경로 = `HOLD_CLIMB_SOFT_FLAT = False` 로 검사, 본 트리 d3586803b 의 digest 추가), test_phase148.py(`_P148_HCF` 에 hcf_flat), test_phase133.py(비 상한 검사에서 고정 값에서의 0.2 초 복귀 허용). phase_tests 2070 건 통과.
  - 규칙(`HOLD_CLIMB_SOFT_FLAT = True`, 시작·해제 조건은 Phase 148·150 과 같음): 시작할 때 고정 값 = 시작 직전에 보낸 이득의 0.8 배(0.004 격자 내림)를 한 번 정해 둠(hcf_flat). 동결 중 상한은 시작 직전 값에서 프레임당 0.02 씩 그 값까지(0.1 초 안) 내려가고 **오르지 않음**. 메시지 이득 = min(동결 없는 이득, 상한) — 동결 없는 이득이 고정 값보다 낮아지면 그것을 따라 내려가고, 다시 오를 때는 고정 값까지만. 해제는 Phase 150 그대로(120 Nm 아래, 프레임당 max(0.04, 남은 차이 / 남은 프레임), 비 상태에서도 늦추지 않음, 해제 프레임부터 20 프레임 = 0.2 초 안에 동결 없는 이득, 그 뒤 상한 제거) — 다만 복귀의 '동결 없는 이득의 0.8 배 아래로는 내려가지 않음' 바닥은 뺌(고정 값이면 그 바닥이 놓는 프레임에 계단이 됨). 새 상태 hcf_flat 은 다른 hcf_* 와 함께 지움(조향 꺼짐·이득 없음), `_P148_HCF` 에 추가(복제본 수렴 비교 제외). 킬: `HOLD_CLIMB_SOFT_FLAT = False` = Phase 150 비트 동일(digest), `HOLD_CLIMB_SOFT = False` = Phase 148, `HOLD_CLIMB_FREEZE = False` = Phase 147.
  - 재생(실제 CarController 개루프, 와이퍼·HOD 입력, op 주행 72 개 93–e4, 12,161,151 프레임, 조향 16.5 h; 같은 재생기로 동결 없음·Phase 150(킬)·새 기본 세 설정, Phase 148 은 §184 재생 — 동결 없음·Phase 150 설정은 §184 재생과 기록 배열 16 종 모두 0 차이): 송신 각도·내부 이득·플래그·리드·조기 양보·차선 변경·비 상태·복제본 플래그 등 다른 출력 0 프레임 차이(steerGuardFlags 는 비트 16 만). 메시지 이득이 동결 없는 이득보다 높은 프레임 0(엄격 손 프레임 2,525,868 포함). **동결 중 상한이 오른 프레임 0, 고정 값이 바뀐 프레임 0, 메시지 이득이 시작 직전에 보낸 값보다 높은 프레임 0**(Phase 150 52,487). 놓은 뒤 원래 값까지 5,880 회: 0 프레임 3,277 · 1–10 2,225 · 11–20 378 · 20 넘음 0, **최대 17 프레임 = 0.17 s (a1)** — 차이 0.2 넘는 해제 696 회·0.4 넘는 163 회도 최대 17 프레임(가장 큰 차이 0.948, c4). 놓은 뒤 0.2 초 넘은 프레임 차이 0·상한 남음 0. 놓은 뒤 낮은 손 뗀 프레임 11,421(Phase 150 10,876), 부족분 최대 0.916(Phase 150 0.184 — 차이가 커서). 복귀 중 한 프레임 오름 − 동결 없는 경우 최대 오름 최대 0.132(b0; Phase 150 0.112).
  - 효과: climbhold(버팀 중 0.1 초 뒤 이득 +0.02 이상, cmp148 규칙) 동결 없음 41.4 · Phase 148 13.9 · Phase 150 38.2 · **새 기본 26.3 s/h**(계속 버티는 경우만 27.8 · 3.7 · 23.9 · 14.9; df 60.6→40.9, e0 55.8→23.5, e4 96.1→54.6 계속 버팀 기준 동결 없음→새 기본). 확대 추정(0.5 초 이상 버팀 708 회, 1 초 안 350 Nm 188 회, 직전 1 초에 동결 없는 이득이 오른 90 회 중 오름이 사라진 것 Phase 148 69 · Phase 150 5 · 새 기본 35): 0.266 · 0.168 · 0.258 · **0.216** — Phase 150 보다 낫지만 Phase 148 만큼은 아님. 남은 오름은 대부분 동결 안(시작·끝 모두 동결 중 12.2 s/h): 동결 없는 이득이 고정 값 아래로 내려갔다가 고정 값까지 다시 오르는 경우(규칙상 허용). 상한이 내려간 이득도 따라가 다시 오르지 않게 하면(오프라인 재계산 추정) 13.3/2.9 s/h·0.169 로 Phase 148 수준 — 소유자 결정 사항.
  - 낮추는 양: 낮아진 프레임 202,417(Phase 150 358,150, Phase 148 282,918), 평균 0.133(0.079, 0.165). 1 초 이상 버팀 1,390 회에서 동결 없는 이득 대비 가장 크게 낮춘 비율 중앙값 21.6 %, p75 45.8 %, p90 100 %(20 % 이하 677 회, 21–30 % 174, 30–50 % 230, 50 % 넘음 309). 그 프레임들(0.1 초 뒤부터 229,124) 평균 15.8 %. 100 % 는 시작 직전에 보낸 이득이 0 이던 경우(시작 5,880 회 중 1,131 회 고정 값 0, 고정 값 중앙값 0.384) — 그때는 버티는 동안 0 에 머묾(Phase 148 도 같음).
* Phase 150 (12-17, t208, 보고서 §184): **버티는 손 동결 완화 — 낮추는 양은 약 20 % 까지만, 놓으면 0.2 초 안에 원래 값(소유자 12-17: '줄이는 게 너무 세다. 20 % 정도만 낮춰 운전자가 풀리는 걸 느끼게 하고, 놓으면 0.2 초 안에 원래대로').** 테스트 phase_tests/test_phase150.py(새로), test_phase148.py(Phase 148 경로 = `HOLD_CLIMB_SOFT = False` 로 검사, 그 digest 추가), test_phase133.py(비 상한 검사에서 0.2 초 복귀 프레임 허용).
  - 규칙(`HOLD_CLIMB_SOFT = True`, 시작·해제 조건은 Phase 148 과 같음: 150 Nm 이상 op 반대 0.1 초(HOD 0 이면 0.3 초), 120 Nm 아래 해제): 동결 중 메시지 이득 = min(동결 없는 이득, 상한). 상한은 시작 직전에 보낸 이득에서 프레임당 `HOLD_CLIMB_DROP_RATE` 0.02 씩 이번 프레임 동결 없는 이득의 `HOLD_CLIMB_SCALE` 0.8 배까지 내려가고(20 % 낮추기가 0.1 초 안에 끝남), 그 뒤로는 0.8 배를 따라감(올라갈 때도) — 동결 없는 이득보다 20 %(+ 0.004 격자 한 칸) 넘게 낮아지지 않고 그보다 높아지지도 않음. 0.3 바닥·0.5 초 뒤 긴 감쇠는 없앰. 놓으면 상한이 프레임당 max(0.04, 남은 차이 / 남은 프레임(18 기준)) 로 올라가 해제 프레임부터 `HOLD_CLIMB_RETURN_FRAMES` 20 프레임(0.2 초) 안에 반드시 동결 없는 이득에 닿고 상한이 사라짐 — 비 상태라도 Phase 133 비 상한 속도로 늦추지 않음(차이가 20 % 이하라 작은 계단). 놓은 뒤 0.2 초 넘은 손 뗀 프레임은 동결 없는 이득과 비트 단위 동일. 결합 위치(모든 상한·Phase 145 가드·비 상한 뒤의 마지막 최솟값), 누름 판정 350/280/5, 송신 각도, 다른 모든 기계 그대로; Phase 145 복제본은 여전히 돌리지 않음. 기록은 그대로 steerGuardFlags 비트 4(16). 킬: `HOLD_CLIMB_SOFT = False` = Phase 148 과 비트 단위 동일(본 트리 1de5d8498 의 테스트 digest, 재생 cd·e4 기록 배열 15 종 동일), `HOLD_CLIMB_FREEZE = False` = Phase 147 과 비트 단위 동일(기존 digest).
  - 재생(실제 CarController 개루프, 와이퍼·HOD 입력, op 주행 72 개 93–e4, 12,161,151 프레임; 같은 재생기로 동결 없음·Phase 148·새 기본 세 설정): 송신 각도·내부 이득·플래그·리드·조기 양보·차선 변경·비 상태·복제본 플래그 등 다른 출력 0 프레임 차이(steerGuardFlags 는 비트 16 만). 메시지 이득이 동결 없는 이득보다 높은 프레임 0(엄격 손 프레임 2,525,868 포함). 0.8 배(격자 내림) 아래로 내려간 프레임 0 — 최대 낮춘 양 0.200, 20 % 를 넘은 양 최대 0.0032(격자 한 칸 안), 자리 잡은 뒤(동결 0.1 초 넘고 이득 0.2 넘고 일정) 상대 감소 최대 21.3 %(격자). 동결 작동 프레임은 Phase 148 과 같음(475,802). 낮아진 프레임 358,150(Phase 148 282,918), 낮춘 양 평균 0.079(Phase 148 0.165). 놓음 5,880 회: 원래 값까지 0 프레임 2,191 · 1–10 프레임 3,543 · 11–20 프레임 146 · 20 넘음 0, **최대 17 프레임(0.17 s, a3)** — Phase 148 은 최대 91 프레임. 놓은 뒤 낮은 손 뗀 프레임 10,876(Phase 148 22,672), 부족분 최대 0.184(Phase 148 0.932); 놓은 뒤 0.2 초 넘은 프레임 차이 0. 비 상태에서 낮아진 프레임 89,665 도 모두 같은 0.2 초 안 복귀. 복귀 중 한 프레임 오름이 동결 없는 경우의 최대 오름보다 큰 양 최대 0.112.
  - 그 대가(소유자 요청대로 약하게 한 결과): climbhold(버티는 동안 0.1 초 뒤 이득이 0.02 이상 오름, cmp148 규칙) 동결 없음 41.4 · Phase 148 13.9 · 새 기본 38.2 s/h(계속 버티는 경우만 27.8 · 3.7 · 23.9; df 85.7 · 24.7 · 79.4, e0 81.4 · 24.0 · 72.7, e4 148.0 · 51.6 · 136.9). 버팀 중 평균 이득 0.525 · 0.346 · 0.424. 확대 추정: 0.5 초 이상 버팀 708 회 중 1 초 안 350 Nm 188 회, 그 직전 1 초에 동결 없는 이득이 오른 90 회 중 오름이 사라진 것 Phase 148 69 회 → 새 기본 5 회(상한 추정 0.27 → Phase 148 0.17 → 새 기본 0.26; 개루프라 운전자 반응은 모름). 즉 20 % 로 낮추면 오름 자체는 거의 남고 크기만 0.8 배.
* Phase 148 (12-17, t204, 보고서 §180): **누름 판정 아래로 op 반대쪽으로 버티는 손에서 붙잡는 힘을 더 올리지 않음(§179 8.1), 로그 완전성(세그먼트 매니페스트·크루즈 메인 깜빡임 원인 기록), 차선 소실 알림 숨김 2 초, 로그 정리 — 소유자 결정 1·2·3·4 전부.** 테스트 phase_tests/test_phase148.py(30 건).
  - 버팀 동결(`HOLD_CLIMB_FREEZE`): 원시 토크 150 Nm 이상이 op 요청(정상 송신 각도 − 핸들, 0.5° 이상)과 반대쪽으로 0.1 초(HOD 가 손 뗌 0 이면 0.3 초) 이어지고 EPS 누름이 없으면, 메시지 이득이 직전 프레임에 보낸 값보다 오르지 않음(내려가면 따라 내려감). 0.5 초 뒤부터 프레임당 0.008 씩 0.3 까지 낮춤(0.3 아래는 그대로). 120 Nm 아래면 해제, 0.04/프레임(비 상태에서는 그 프레임의 Phase 133 비 상한 속도 이하)으로 복귀 — **소유자 문구('손 뗀 프레임은 그대로')와 다른 의도적 선택, 소유자 수락 필요**: 놓은 뒤 최대 0.93 초 동안 손 뗀 프레임의 이득이 HEAD 보다 낮음(중앙값 0.124 낮음, 0.5 넘게 낮은 시간은 조향 19.8 h 중 6.9 s, 이런 프레임 22,643 개 중 9,408 개는 비 상태라 Phase 133 이 복귀를 더 늦춤). 놓는 순간 이득이 계단처럼 뛰는 것(Phase 28·35b 가 막아 온 당김)을 피하려는 것. `HOLD_CLIMB_RELEASE_RAMP = False` 면 놓는 프레임에서 바로 HEAD 이득(계단, 비 상태에서는 Phase 133 이 여전히 경사로 올림). HOD 는 시작 시간만 늘림(혼자서는 걸거나 풀지 않음). 다른 모든 상한(111·112·127·129·144)·Phase 145 가드·Phase 133 비 상한 **뒤의 마지막 최솟값** — 그 상한들과 상태(p138_cap·rain_lim_last 등)는 동결이 없을 때와 똑같이 돌고, Phase 145 복제본은 동결을 돌리지 않으며(동결 없는 경로) 수렴 비교는 동결 전 이득으로 함. 그래서 보내는 이득은 프레임마다 정확히 min(동결 없을 때 이득, 상한) — 권한은 내려가기만(검토 1차 뒤 바꿈: 전에는 Phase 145 가드 앞이라 가드의 상태가 달라졌고, 즉시 해제 시험에서 HEAD 보다 높은 프레임이 나왔다). 누름 판정 350/280/5·송신 각도·내부 이득 상태 그대로. 기록: steerGuardFlags 비트 4(16, GF_HOLD_FREEZE). 킬 `HOLD_CLIMB_FREEZE = False`(HEAD c7161cc04 와 비트 단위 동일 — 테스트 digest, 재생 72 주행 전부에서 기록 배열 16 종 모두 동일).
  - 재생(실제 CarController 개루프, 와이퍼·HOD 입력, op 주행 72 개 93–e4, 1216만 프레임, 조향 19.8 h; 기준은 본 트리 c7161cc04 자체 재생): 송신 각도·내부 이득·플래그·리드·조기 양보·차선 변경 상한·비 상태·Phase 145 복제본 플래그 등 다른 출력 모두 0 프레임 차이(steerGuardFlags 는 비트 16 만). 메시지 이득이 HEAD 보다 높은 프레임 0. 낮아진 프레임 282,918(손 프레임 260,246, 나머지 22,672 는 놓은 뒤 0.91 초 안의 복귀 — 위의 의도적 차이: 부족분 중앙값 0.124·최대 0.93, 0.5 넘게 낮은 시간 7.0 s, 그중 비 상태 9,437 프레임), 마지막 손 프레임 1 초 뒤부터 차이 0. 동결 작동 4,758 s(조향 시간당 240 s), 낮아진 양 평균 0.165. 버티는 동안 프레임마다 이득 오름(climbhold, 앞을 보지 않는 지표) 51.9 → 14.7 s/h(df 87.2 → 17.3, e0 63.9 → 16.2, e4 125.1 → 35.2); 동결 중 오름 0 — 남은 것은 시작 0.1 초(HOD 0 이면 0.3 초). 확대: 0.5 초 이상 버팀 2,585 회 중 1 초 안 350 Nm 1,047 회(0.41), 그 직전 0.5 초에 HEAD 이득이 오른 414 회 중 381 회(92 %)에서 오름이 사라짐(개루프라 운전자 반응은 모름; 좁은 정의 708 회 기준 상한 추정 0.27 → 0.17). 깔끔히 놓은 296 회: HEAD 와 다시 같아지기 중앙값 0.03 s, 최대 0.91 s. 놓는 프레임의 이득 계단: 경사(기본) 최대 0.128(HEAD 와 같음), 즉시 해제(`HOLD_CLIMB_RELEASE_RAMP = False`)는 5,192 회 중 0.3 넘는 계단 781 회·0.5 넘는 계단 204 회·최대 0.97 — 그래서 경사를 기본으로 두고 소유자 결정을 기다림. 킬: 테스트 digest 동일, 재생 c6·cc·db·e4(비·복제본 포함) 기록 배열 17 종 모두 동일(1차 검증은 72 주행 전부). 예: e0 20:24:51(154–277 Nm) HEAD 0.15–0.52 오름 130 프레임 → 0.152 고정.
  - 로그 완전성(a): tools/i6nv3_bench/seg_check.py — drivelog 브랜치의 트리 목록만(blob 받지 않음)으로 주행별 빠진 세그먼트 번호를 보여줌(현재 72 주행 중 db 6–7, e3 12). 장치 업로드 스크립트 패치 /home/user/dl/z/t204/drivelog_148.patch(drivelog_141 위에 적용): upload·status 때 기기 세그먼트와 브랜치(보관+정리)를 대조해 대기(미업로드)·손실(기기에도 브랜치에도 없음) 번호를 계산, 손실이면 경고, 기기 여유 공간 13 % 미만(deleter 10 %)인데 가장 오래된 3 주행에 대기 세그먼트가 있으면 경고, upload 끝에 브랜치 루트 manifest.txt 에 주행별 한 줄(기기 수·번호 범위·대기·손실·그 줄이 바뀐 시각) 기록 — 바뀐 줄만 새 시각을 받고, 아무것도 안 바뀌면 push 를 생략(빈 커밋 없음).
  - 로그 완전성(b) 크루즈 메인 깜빡임: 추출기 v16 — 0x1AA CRUISE_BUTTONS_ALT 버튼 프레임(btn_raw), 0x10B 바이트 10(btn_10b), cruise_avail 하강마다 같은 시점의 버튼 프레임(avail_drop), buttons 에 0x1AA 원시 버튼 이벤트(0x10B 펄스는 물리 버튼이 확인될 때까지 buttons 에 넣지 않고 btn_10b·avail_drop 에만; 0x1AA 프레임이 없는 로그는 carState 이벤트 그대로). 원시 로그(e0 세그먼트 3, e4 세그먼트 4)로 확인: 이 차의 cruiseState.available 은 SCC_CONTROL.MainMode_ACC(TCS.ACCEnable 아님, 깜빡임 중에도 0)이고, **두 깜빡임 모두 0x10B 바이트 10 비트 3 의 약 80 ms 펄스가 MainMode 하강 30–50 ms 앞에, 복귀 앞에도 같은 펄스가 있었다** — 운전자 버튼 입력으로 보임(0x1AA 는 내내 0, 비트 0 펄스 뒤에는 ACC 켜짐). carstate 는 하강 때 SCC MainMode/ACCMode/VSetDis·TCS·0x1AA 프레임을 cloudlog 한 줄로, 복귀 때 꺼진 프레임 수를 남김(하강 줄은 1 초에 하나, 복귀 줄은 기록된 하강 뒤에만, 건너뛴 하강은 개수만 세고 서식 계산도 안 함; 킬 `CRUISE_AVAIL_DROP_LOG = False`). '메인 꺼짐 = 조향 꺼짐' 규칙 그대로.
  - 차선 소실 알림: selfdrived `LANE_DROPOUT_HAND_HOLD_S` 1.0 → 2.0 s(표시만, 래치 그대로). 기록된 알림 시작 58 개 중 새로 숨는 것 5 개(누름 뒤 1.02–1.86 s: b1, ce, e1 ×2, e3), 누름 2 초 밖·토크 120 Nm 미만인 알림 6 개는 그대로.
  - 로그 정리: Phase 130 carStateSP.fcamLane*·controlsState.laneOneSide* 쓰지 않음(card `FCAM_LANES_LOG = False`, controlsd `LANE_ONESIDE_LOG = False`; ECAN 0x1B5 파싱은 남김 — 게이트 옵션용, 추출기 fcam_l/fcam_r 은 원시 CAN 그대로; 추출기는 쓰이지 않은 os_* 를 NaN 으로). capnp 구조체는 고정 크기라 원시 rlog 는 줄지 않고 압축 뒤에만 약 1.3 kB/s 이하 줄어듦 — 실제로 큰 절감은 아래 manager 목록(약 3.28 kB/s). Phase 131 mdpsZeroOffset* 은 값·유효가 바뀐 프레임과 10 초마다(세그먼트마다 값이 남게, `MDPS_ZERO_LOG_REFRESH_FRAMES`)만(학습 그대로, 추출기가 마지막 값 유지, 킬 `MDPS_ZERO_LOG_ON_CHANGE = False`). encoderd 200 ms 대기(Phase 141 log-6, 효과 없음) 삭제 — 상류 코드로 복귀(clang -Werror 구문 검사 통과). manager.py 프로세스 목록은 바뀔 때만 print·cloudlog(킬 `RUNNING_LOG_ON_CHANGE = False`). 유지: 2 초 내구 플러시, steerGuardFlags, §179 5.2 의 유지 항목.
  - 시험: phase_tests 전체 2029 통과, opendbc 안전 시험(hyundai·hyundai_canfd·i6n) 3709 통과, opendbc car/hyundai 시험은 HEAD 와 같은 기존 실패 2 건(지문) 외 통과. 이전 phase 의 HEAD digest 시험(104 이후 108·114·127·133·144·145)에 이 킬을 추가, HOD 는 동결 시작에만 쓰므로 99·105 의 'HOD 는 제어기 밖' 시험을 그 한 곳으로 좁힘.
* Phase 147 (12-16, t203, 보고서 §179): **와이퍼 모드 입력을 레버 위치 전체(AUTO·LOW·HIGH)로 — 소유자 규칙: AUTO·LOW·HIGH 5 s 뒤 켜짐, 셋을 모두 벗어나고 60 s 뒤 꺼짐, 미스트로는 절대 켜지지 않음.** 테스트 phase_tests/test_phase147.py(23 건).
  - 해독(e4 12-16 소유자 와이퍼 시험, 18:38–18:40 레버 실험 + 미스트 10 회, LOW 에서 누른 북마크 18:50:37.08): 0x35C 바이트 18 **비트 0–1 두 비트가 레버 위치**(0 OFF, 1 AUTO, 2 LOW, 3 HIGH). 북마크 때 값 0x02(18:50:28.28–18:50:47.33, 닦임 13 회 주기 1.52 s) → LOW = 2. HIGH 는 주기 1.00–1.03 s, LOW 1.51–1.52 s. 미스트(레버를 반대로 밀어 한 번 닦기)는 0x40(비트 6 만, 0.14–0.31 s)이고 위치 값 0. 비트 3 은 정체 불명(d9·da·dc 주행 내내, e4 OFF 에서 0.85 s 한 번, 닦임 없음) — 읽지 않음. 버스 0·1·2 전 비트 비교에서 레버를 따라가는 다른 신호 없음. e3 08:19:55 정차 중 짧은 시험도 같은 해독. 이전 주행(cc–de)은 OFF/AUTO 만 있었고 위치 비트가 선 미스트(0x41–0x43)는 한 번도 없음.
  - 고친 것: 지금까지 비트 0 하나(`FRONT_WIPER_ON`)만 읽어 AUTO·HIGH 는 잡았지만 **LOW 는 와이퍼 꺼짐**으로 봤다. e4 17:56:58 HIGH 4.1 s → LOW 4.9 s → AUTO 에서 와이퍼 모드가 17:57:12.56 에야 켜졌다(새 규칙 17:57:03.52). DBC 에 `FRONT_WIPER_MODE : 144|2` 추가, carstate.wiper_mode(입력만, canValid 와 무관, 끊김 판정은 그대로 MDPS 기준 1 s), carcontroller._update_rain 이 `wiper_mode != 0` 을 켜짐 입력으로 씀(5 s 켜짐·60 s 꺼짐 디바운스, 끊김 = OFF 그대로). `byte18 != 0` 은 쓰지 않음(비트 3 이 db 를 12:15:11 부터 잘못 켜고 da 에 거짓 50 s). Phase 145 가드(`RAIN_DRY_SHADOW`, `P138_SHADOW`)·비 래치 꺼짐 그대로.
  - 킬: `RAIN_WIPER_MODE = False` (비트 0 만 = Phase 145, 테스트로 Phase 37a 기준 구현과 같음 확인). wiper_mode 가 없는 CarState(옛 하네스·CCNC 아님)도 비트 0 으로 동작.
  - 검증(실제 CarController 개루프 재생, 같은 트리에서 new / old(킬) / dry(와이퍼 입력 없음), cc·cd·d8·d9·db·de·df–e4 12 주행, /home/user/dl/z/t203/cmp/cmp203.txt): 와이퍼 모드 시간 old → new — e4 2883 → 2892 s(17:57:12.56 → 17:57:03.52 시작, 18:48:31–18:53:54 같음, 미스트 11 회는 아무것도 켜지 않음), cc 981·cd 1544·d8 845·d9 1922·db 3180·de 336·e3 1665 s 모두 같음, df–e2 0. new 와 old 가 다른 프레임은 e4 의 90 개뿐(조향 중, strict 에서 new 가 더 높은 이득 0). strict 프레임(§173 정의, 합 183243)에서 new 가 dry 보다 큰 이득 0·이득×|각도−핸들| 0(정확 비교); 각도만 dry 보다 핸들에서 먼 strict 91 프레임(최대 1.6°, cc 08:00:13 — §174 의 판다 창 사례, 그때 이득을 낮춰 힘은 dry 이하)은 old 와 같은 프레임. 넓은 손 집합(조향 중 누름 또는 |토크| ≥ 120)에서 dry 보다 큰 이득 22 프레임(e4 20, d9 2, 최대 +0.012, 대부분 게이트웨이 LVL2 아님)도 old 와 같은 프레임 — Phase 147 이 만든 것 아님. old 는 HEAD(h2 39600d749, rp198) 와 e4 모든 기록 배열이 비트 단위로 같음.
  - 추출기 v15: wiper_mode(바이트 18 & 3), 0x3D7 의 wipe_park(바이트 4 비트 2, 닦는 중 0), wipe_auto(바이트 5 비트 1, AUTO 닦기 요청), rain_lvl(바이트 3, 빗물 센서 값 — AUTO 에서 비가 올 때만 0 아님: cc ≤53·cd ≤42·e4 ≤18, 마른 AUTO dc·de 0). e4 구간 58 원시 로그로 확인: wiper_mode 2 가 19.05 s(북마크 구간), 그동안 wipe_park 하강 13 회, rain_lvl 은 AUTO 를 벗어난 0.1 s 안에 0. 빗물 센서 값 기반 판정은 후속 후보(소유자 결정, 이번 규칙에 없음).
  - 한계: LOW/HIGH 로 오래 달린 주행은 아직 없음(e4 LOW 32.6 s·HIGH 7.5 s, e3 3.8·1.6 s). 비가 와도 레버가 OFF 면(미스트만 써도) 와이퍼 모드가 아니고, 마른 길에서 AUTO 면 와이퍼 모드(dc 형) — 소유자 규칙대로.
* Phase 146 (12-16, t202, 보고서 §178): **상류 openpilot 1.0·sunnypilot 에서 차용(§177, 소유자 결정 — 차용·검토 항목 모두 적용).** 조향 수학·CarController·card 는 바뀌지 않음(실제 CarController 재생 n3 74 주행 1254만 프레임 sendcan 비트 동일). 테스트 phase_tests/test_phase146.py, opendbc test_hyundai_canfd_i6n.py.
  - 안전 모드 경합(robust-1): 상류 1.0 은 ControlsReady·FirmwareQueryDone·ObdMultiplexingChanged/Enabled 를 offroad 전환 때 지움. 앞의 둘은 Phase 70b 가 이미 지우고 있었고(§177 이 놓친 부분), OBD 멀티플렉싱 두 값도 같은 경합(pandad 가 이전 드라이브 값으로 멀티플렉싱 상태를 바꿈)이라 manager 가 함께 지움 — params_keys.h 대신 session_gates.py 에서(킬 `DROP_OBD_MUX_PARAMS`). pandad 는 빈 CarParams / CarParamsSP 로 안전 모드를 잡지 않고 다음 틱에 다시 봄(sunnypilot 5966b94, `SKIP_EMPTY_CAR_PARAMS`, C++ 빌드 필요·재플래시 불필요).
  - selfdrived(robust-3·robust-2): 100 Hz 루프의 UsbGpuLoading / UsbGpuActive 파일 읽기를 params_thread(10 Hz)로 옮김(상류 dc87154 "디스크가 바쁘면 100 ms 이상 막힘", Phase 141 2 초 fdatasync 환경; 표시 최대 0.1 초 늦음, bigModelFailed 한 번 규칙 그대로; 킬 `SELFDRIVED_PARAMS_OFFLOOP`). 한 번도 받지 않은 deviceMotion / vehicleParameters 의 기본값으로 posenetInvalid·locationdTemporaryError·paramsdTemporaryError 를 띄우지 않음(상류 68d829c; 첫 메시지 뒤 실제 고장은 그대로, 안 뜨는 프로세스는 commIssue/processNotRunning; 킬 `LOCALIZER_SEEN_GUARD`).
  - 판다 LKAS_ALT 토크 필드(ccnc-1, sunnypilot 3644532 LFA_ALT 방식): CCNC 각도 프레임에 TORQUE_REQUEST ≠ 0 Nm(raw ≠ 1024) 또는 STEER_REQ 가 실리면 거부. 두 carcontroller 경로 모두 0 을 고정해 보내므로 지금 프레임은 거부되지 않음(Sim 1500 프레임·test_phase75 실제 판다 검사 통과, 기록 sendcan 72 주행(93–e4) 480만 프레임 위반 0). 권한을 줄이기만 함. **판다 재플래시 필요.** 킬 `#define HYUNDAI_CCNC_TORQUE_FIELDS_IDLE 0`.
  - 차선 변경 입력 신선도(robust-21, 상류 8201ea4): 조향이 켜지기 전부터 깜빡이 쪽으로 누르던 입력은 nudge 로 안 셈 — 깜빡이를 켠 채 MADS 가 다시 켜지는 순간 바로 차선 변경이 시작될 수 있던 구멍. 350 판정(누름 시작이 조향 켜진 뒤여야 함)과 45 km/h 이상 220 살짝 밀기(128) 두 경로 모두 막음: 깜빡이가 이미 켜진 채 조향이 켜지며 preLaneChange 에 들어갈 때 밀고 있었다면 살짝 밀기도 한 번 놓아야 다시 무장. 128 살짝 밀기의 깜빡이 시작 기준 신선도·LC_HOLD·37b BSM 차단·차선 변경 끝 누름 재시작 그대로. 74 주행 preLaneChange 누름 890 프레임 중 달라지는 프레임 0. 킬 `LC_PRESS_FRESH`.
  - CPU(robust-4, sunnypilot 5c747cc): 먼저 측정(x86, Phase 145 복제본 작동) — CarController 프레임당 cd 0.408 ms(복제본 프레임 0.465, p99 0.89), d0 0.257 ms; card 의 carControlSP 변환 41 µs, controlsd 선행차 복사 20 µs, selfdrived 이벤트 정리 14.6 µs. 출력이 같은 것만 이식: EventsBase.clear/contains/create_alerts(selfdrived 14.6 → 5.4 µs/프레임, 무작위 이벤트열에서 카운터·이벤트·알림 동일, 킬 `EVENTS_CLEAR_FAST`), controlsd 선행차 값을 radarState 마다 한 번(35.5 → 24.4 µs/프레임, carControlSP 바이트 동일, 킬 `LEAD_CACHE`). card 의 capnp reader 직접 전달은 **이식 안 함** — 열거형 타입·ICBM BUTTONS 조회·기본값이 달라 동일하지 않음.
  - Always Offroad(robust-6, panda fb8db78 취지): pandad 가 NO_OUTPUT 을 먼저, 절전을 나중에 — 차가 안전 모드로 가로채는 동안 카메라↔차량 버스가 끊기는 틈 제거(pandad 만, 재플래시 불필요, 킬 `NO_OUTPUT_BEFORE_POWER_SAVE`). comma four 이전 세션 경고 잔상 제거(robust-17, 상류 6537be2; 킬 `STALE_ALERT_CLEAR`).
  - roadsim_cal(ccnc-2, 도구만): MDPS 각도 스텝 상한 `MDPS_STEP_DEG`(2.3°)·중계 지연 `MDPS_RELAY_FRAMES` 옵션, 프리셋 `*_STEP`·`*_STEP_R2`. HEAD 여유 표(STEERING_RULES §10) 변화 없음(선형 사슬; 비선형 시나리오에서도 상한이 걸리지 않음). 지연을 더한 민감도는 지연 여유 −0.02~−0.04 s.
  - 제외(§177 대로 리베이스 때): locationd 2→10, Ratekeeper 재동기, CANParser 주파수, radarTracks 무효 1 줄.
* Phase 145 (12-12, t198, 보고서 §174): **§173 이 찾은 strict 프레임 권한 증가 2 건 수정(소유자 결정) — 비 래치 해제, Phase 138 cc1-1 재활성 직후 상한.** 테스트 phase_tests/test_phase145.py.
  - rain: 0x35C 바이트 18 비트 0 은 와이퍼 스위치 **AUTO 위치**(t197 와이퍼 시험; 실제 닦임은 0x3D7). Phase 143 이 이를 작동 상태로 본 것은 틀렸고, 600 s 비 래치는 스위치 위치를 600 s 늘이기만 했다(de 마른 길 868 s, strict 24 프레임 이득 증가). `RAIN_LATCH = False` — 소유자 원래 규칙(AUTO 5 s 뒤 켜짐, AUTO 를 벗어나고 60 s 뒤 꺼짐). 큰 물방울(ui-7)·추출기 v14 유지. values.py·carcontroller.py·carstate.py·route_extract.py 주석을 '스위치 위치'로 정정. True 는 시험용으로만 남김.
  - rain 가드(`RAIN_DRY_SHADOW`): 래치를 꺼도 와이퍼 모드는 손 프레임에서 마른 길 경로보다 셀 때가 있었다(재생, 와이퍼 입력 vs 없음: cc 77·cd 277·d9 61·db 102 프레임, 최대 +0.68; Phase 133 상한은 min 만이라 원인 아님 — 느린 회복이 남긴 다른 상태). 와이퍼 모드가 작동할 수 있는 첫 프레임부터 제어기를 복제해 와이퍼 입력 없이 같은 입력으로 돌리고, 손 프레임(EPS 누름·운전자 누름·원시 |토크| ≥ 120 Nm)에서 송신 각도는 복제본보다 핸들에서 멀지 않게(핸들 쪽으로만, 판다 변화율 안), 송신 이득과 이득×|각도−핸들| 은 복제본 이하, 낮춘 뒤 0.04/프레임으로만 복귀. 와이퍼 모드가 꺼지고 가중치 < 0.001 뒤 상태가 같아지면(최대 60 s) 복제본 종료. 킬: `RAIN_DRY_SHADOW = False`.
  - p138 가드(`P138_SHADOW`): cc1-1 은 재활성·주차 래치 해제 직후 손 프레임에서 138 이전 경로보다 셌다(cc 07:51:14 이전 0.08 → 0.84–1.0, cd 20:22:25 각도 17.7° 차이). 조향 꺼진 동안 138 이전 규칙이 들고 있을 세 값(fr_episode, mh_armed, fr_restarts — 조향 꺼진 동안 달라지는 유일한 상태)을 따라가다가, 다르면 다시 켜지는 첫 프레임에 제어기를 그 값으로 복제해 138 이전 규칙으로 나란히 돌리고 같은 가드를 건다. 손을 뗀 프레임은 cc1-1 테이퍼 그대로. 상태가 같아지면(최대 60 s) 복제본 종료. 킬: `P138_SHADOW = False` (`FAST_RETURN_ARM_LAT_ONLY = False` 면 복제본도 없음).
  - 검증(실제 CarController 개루프 재생, 와이퍼 입력, op 주행 66 개 93–de, strict 617305 프레임): 새 빌드가 138 이전(de85c8697)과 HEAD(0ee01d084) **둘 다보다** 큰 strict 프레임 — 이득 0, 이득×|각도−핸들| 0, |각도−핸들| 0 (de85 보다 큰 것도 0). 사건별(이득 최대, de85 대비 상승 프레임 HEAD → 새): cc 07:51:14 0.836/2 → 0.080/0, cd 20:22:25 14 → 0, cd 20:04:15 0.432/3 → 0.080/0, cf 20:52:35 4 → 0, d0 21:09:11 0.588/14 → 0.528/0; 비 래치 cc 08:15:01–04 16 → 0, d5 21:14:00 14 → 0, 21:15:06 10 → 0, de 23:36:17–23 29 → 0, 23:43:40 7 → 0. 와이퍼 9 주행 손 프레임 비 > 건조 이득·힘 0(각도만 비 쪽이 핸들에서 최대 1.6° 먼 strict 81 프레임 — 판다 창 때문, 그때 이득을 낮춰 힘은 81 프레임 모두 건조 이하). 비 시간(s, HEAD → 새, 스위치 AUTO 시간): cc 1389 → 981 (816), cd 1566 → 1544 (1489), ce 1146 → 1082, d8 845 → 845, d9 1922 → 1922, db 3180 → 3180, de 876 → 336 (286), d5 448 → 66 (13), dc 754 → 754 (759) — **줄지 않음, 스위치 켜진 시간만 남기를 바란 소유자 기대 미충족**: 마른 길에서 스위치를 AUTO 에 둔 주행이라 스위치 규칙으로는 가를 수 없고, 0x3D7 닦임 기반 판정이 필요(미구현, 후속은 소유자 결정). de·d5 는 AUTO 시간 + 60 초 꺼짐 지연. 비 아닌 주행 HEAD 대비 이득 차 3.9 s(모두 낮아짐 쪽, 손 뗀 프레임 높아짐 0). 킬 스위치 모두(+ `RAIN_LATCH = True`)는 HEAD 와 비트 단위 동일(테스트 digest).
  - 복제본의 CAN packer 분리(검토 반영): 복제본이 본체 packer 를 같이 써서, 복제본이 도는 프레임마다 본체가 보내는 LKAS_ALT 0x110 등 packer 가 번호를 매기는 메시지의 COUNTER 가 건너뛰던 결함(d5 14014/14014, cf 997/997 프레임)을 고침 — 복제본은 자기 packer·counters 사본을 쓰고 본체 packer 는 건드리지 않음. 재생(cf·d5·de) COUNTER 끊김 0, 이득·각도 기록은 수정 전과 같음. 복제본이 공유하는 객체는 허용 목록(`_P145_SHARED`, 상수·입력뿐)으로 시험에서 고정.
  - 검토 2 차 반영: (1) 비 복제본 시작 조건을 종료 조건과 맞춤 — 가중치는 0 에 닿지 않아 `rain_w > 0` 조건이면 비가 그친 뒤 남은 주행 내내 매 프레임 복제본을 만들고 바로 버렸다(출력은 같고 계산만 +45 %). 이제 와이퍼 모드가 작동할 수 있을 때(켜짐 플래그, 가중치 ≥ 0.001, 이번 프레임에 5 s 조건이 참)만 만들고 그렇지 않을 때만 버림 — 비 한 번에 복제본 하나, 5 s 조건이 차는 프레임도 덮음. (2) p138 복제본이 조향 꺼진 동안 60 s 상한(또는 실행 실패)으로 버려지면 그 복제본이 들고 있던 138 이전 값(fr_episode, mh_armed, fr_restarts)을 추적이 이어받아, 다음 재활성에서도 복제본을 띄움 — 재생에서 실제로 있었음(b7 502 s·bc 453 s·c0 617 s: 넓은 손 집합에서 de85 보다 높던 30 프레임 → 0, 모두 낮아짐). (3) 복제본에 CS 얕은 사본(dict 복사)을 넘김 — create_ccnc 처럼 CS.msg_161/162 를 고치는 경로가 본체에 새지 않게(이 차는 그 경로를 타지 않음). (4) 가드를 TX_GOVERNOR 에 묶지 않음 — 그 킬을 써도 이득·힘 상한은 남고 각도 묶기만 꺼짐. (5) 기록: carStateSP.steerGuardFlags(@17, GF_* — 묶음·p138 복제본·비 복제본·복제본 실패), 실패 횟수 `p145_failures`. 재검증(66 주행): 둘 다보다 큰 strict 프레임 0/0/0 그대로, 넓은 손 집합 de85 초과 30 → 0, 1 차 대비 바뀐 프레임 73 개(모두 이득 낮아짐, strict 높아짐 0), 사건 10 개·비 시간 그대로, 기본 대 킬 COUNTER 차이 0. 시험 37 건, 전체 스위트 1948 통과.
  - 한계: 개루프 재생이라 운전자의 반응은 모델링하지 않음. 비가 와도 스위치가 OFF 면, 또는 마른 길에서 AUTO 면 규칙대로 동작(닦임 0x3D7 기반 판정은 미구현). 복제본이 도는 프레임은 제어 계산량 약 2 배(x86 프레임당 cd 0.389 ms 대 0.200 ms, de 0.362 대 0.187), 복제본이 없는 프레임은 킬과 같음(cd 0.191 대 0.191, de 0.174 대 0.172). 복제본은 비 내내, 재활성 뒤 최대 60 s, 둘이 겹치면 약 3 배 — 장치 루프 시간은 아직 재지 않음(현장 사용 전 비 + MADS 재활성에서 루프 시간 기록 필요, 빠듯하면 `P138_SHADOW_MAX_FRAMES`·`RAIN_DRY_TAIL_FRAMES` 축소).
* Phase 144 (12-11, t196, 보고서 §172): **커브 바깥쪽 밀기 조기 양보 CY130 시험 빌드(소유자 결정 1), 보정 sim 을 고속 지연·이득 변경의 평가 기준으로(소유자 결정 2).** 테스트 phase_tests/test_phase144.py.
  - CY130: op 커브(요청 곡률 |k_req| 0.8–4 ×10⁻³/m, 30 km/h 이상, 깜빡이·깜빡이 차선 변경 유지 없음)에서 운전자가 커브 바깥쪽으로 미는(풀기, tq·k_req < 0) 원시 토크만으로 Phase 111 조기 양보 기계(_ey_step, 같은 속도·유지·해제)의 세 번째 사본을 돌림, ACC·MADS 모두. 목표 interp(|tq|, [130, 400], [1.0, 0.2]). 송신 이득에 거는 min 하나라 권한을 늘리지 않음, 송신 각도·누름 기준(350/280/5) 그대로. 안쪽으로 미는 손은 손으로 보지 않음.
  - t196 시작 거르기: 바깥쪽 130 Nm 이상이 8 프레임(0.08 s) 연속일 때만 기계가 손으로 봄(한 번 양보가 시작되면 손이 떠날 때까지 매 프레임 반영). HOD 가 있는 31 주행에서 손 뗀 커브의 바깥쪽 튐은 모두 5 프레임 이하. 실제 CarController 재생(op 46 주행): 손 뗀(HOD 0 ±2 s) 커브 이득 하강 34.1 s·108 회(최대 0.232, 최저 이득 0.77) → 0, 송신 각도 차이 0 프레임, HEAD 보다 높은 이득 0 프레임(strict 0, strict 이득×각도차 0), 낮아진 434 구간 모두 직전 3 s 안에 0.08 s 이상 바깥쪽 밀기 있음. MADS 바깥쪽 이득 중앙값(160–350 Nm, dev / held-out): HEAD .89 .68 .61 .63 / .79 .69 .71 .69 → .68 .55 .50 .48 / .64 .58 .50 .45 (거르기 없는 t193 시제품과 0.03 이내). fight 수 불변, 힘 dev 174→171, held-out 143→138.
  - 킬: CURVE_YIELD = False (Phase 143 과 비트 단위 같음, 테스트 digest). 완화: CURVE_YIELD_CY160 = True (160 Nm 시작). CURVE_YIELD_ONSET_FRAMES = 0 은 t193 시제품.
  - 시험 주행 확인 목록(보고서 §172 §5): 완만한 커브 풀기의 무게감·최대 토크·press, 손 뗀 커브에서 바깥쪽으로 밀림(sag)이 없는지, 커브에서 손 얹은 채 이득 출렁임, 놓은 뒤 복귀. 바깥쪽 밀림이 느껴지면 CY160, 그래도 문제면 CURVE_YIELD = False.
  - 평가 기준: 보정 sim 을 tools/i6nv3_bench/roadsim_cal/ 로 옮김(roadsim_cal.py, cal.py, margins.py, validate.py, README, HEAD 여유 JSON; 이 트리의 controlsd.py 를 상대 경로로 읽음, 저장된 여유를 테스트가 재현). 100 km/h 이상에서 지연·이득을 건드리는 변경은 CAL_HI_G1 / CAL_SMALL_G1 프리셋과 lagged 모델로 판단(STEERING_RULES §10, HEAD 여유 표 §171).
* Phase 143 (12-10, t192, 보고서 §168): **소유자 보고 "와이퍼 AUTO 인데 안 움직일 때 물방울이 꺼짐 / 물방울이 너무 작음" — 비 래치, 물방울 확대.** 테스트 phase_tests/test_phase143.py.
  - rain-1: 신호 재확인 — 장치 버스(0·1·2)에 와이퍼 스위치 위치(OFF/AUTO/LOW/HIGH) 신호 없음(51 구간 전 비트 비교). CCNC_WIPER 바이트 18 비트 0 은 와이퍼 작동 상태라 AUTO 에서 빗물 센서가 닦기를 요청하지 않으면 0(cc 비 주행 중 92/195/297 초). 그래서 비 래치: 한 번 켜진 와이퍼 모드는 비트가 마지막으로 1 이었던 때부터 600 초 유지(RAIN_LATCH_HOLD_FRAMES = 60000), 켜진 동안 미스트(비트 6) 펄스가 유지 시간을 다시 시작(미스트만으로는 안 켜짐), 메시지가 60 초 끊기면 예전처럼 꺼짐, 5 초 켜짐 조건 그대로. 재구성(실제 CarController._update_rain): cc 와이퍼 모드 46.4 → 65.6 %(첫 켜짐 뒤 70.7 → 100 %, 주행 중 꺼짐 3 → 0), cd 90.4 → 91.7 %(98.6 → 100 %, 1 → 0), 건조 구간 0. 와이퍼 모드는 권한을 낮추기만 함. 한계: 첫 와이퍼 작동 전은 여전히 모름. 보고서 47 절(route 43)의 "Auto 위치에서 94 % 켜짐 = 스위치 상태" 해석은 틀렸음 — 비트는 작동 상태(§168). 킬: RAIN_LATCH = False (values.py, Phase 37a 그대로).
  - rain-2: carstate wiper_mist_pulse(드레인 안 모든 프레임 OR), CarStateSP.rainActive(@16, card.py 가 CC.rain_active 복사).
  - ui-7: mici 물방울 44×55 px(2.5 배), 밝은 하늘색·흰 반사점·어두운 테두리, rainActive 동안 표시(첫 3 초 40→100 %, 이후 완전 불투명), 핸들 아이콘 페이드와 분리, 카메라 영상 오른쪽 아래 구석(토크 바·알림·설정 속도·DM 아이콘과 겹치지 않음), 사각지대 표시·eGPU 아이콘이 떠 있을 때만 숨김. 와이퍼 모드가 꺼지면 바로 사라짐. 킬: RAIN_DROPLET_SHOWN = False.
  - ext-14: route_extract v14 — wiper_b18(바이트 18 전체), wiper_cnt(바이트 2 변경 카운터), rain_w / rain_act(carStateSP.rainWeight / rainActive).
* Phase 142 (12-09, t191, 보고서 §167): **§166 주행 외 감사 B 제안 소유자 결정 적용 — settings-3, log-8, dm-6, log-7, ui-6. 조향·종방향 명령 변경 없음.** 테스트 phase_tests/test_phase142.py(75 건, 항목별).
  - settings-3: 조이스틱 디버그 모드를 켤 수 없게 함. process_config 가 JoystickDebugMode 를 무시해(joystick_debug_requested) 차량에서는 controlsd 가 항상 돌고 joystickd·joystick_control 은 시작하지 않음(comma body·notCar 는 상류대로). manager_init 이 JoystickDebugMode 를 삭제. mici·큰 UI(sunnypilot 패널 포함) 개발자 토글 숨김(콜백은 False 만 씀), sunnylink 원격 설정(developer.yaml·settings_ui.json)에서도 제거. LongitudinalManeuverMode: 토글 숨김, manager_init 삭제, process_config 는 openpilotLongitudinalControl 일 때만 따름(long_maneuver_requested) — 1 차 리뷰에서 '이미 무효'가 틀렸음을 확인(프로세스 선택이 파라미터만 보고 있었음), 이제 순정 SCC 에서는 plannerd 만 돌고 maneuversd 는 돌지 않음. sunnylink 의 종방향 기동 토글은 #/macros/longitudinal 조건으로 그대로 둠. 킬: JOYSTICK_DEBUG_DISABLED / JOYSTICK_TOGGLE_HIDDEN / LONG_MANEUVER_TOGGLE_HIDDEN = False.
  - log-8: GNSS 보조 — pigeond 가 좋은 측위(hasFix, 수평 정확도 0–50 m, 위경도 0/0 아님, 고도 −500–9000 m, UTC 가 MIN_DATE–MAX_DATE)의 UTC 시각·위치(위도·경도·타원체 고도·정확도)를 GnssLastFix(PERSISTENT|DONT_LOG, JSON, BACKUP 아님)에 저장: 부팅 후 첫 좋은 측위, 이후 최소 60 s 간격, 비차단 원자적 쓰기, 오류는 무시. 시스템 시각이 유효하지 않은 부팅에서만 알마낙 복원(Phase 65) 직후 UBX-MGA-INI-TIME_UTC(저장 시각 + 65535 s, tAccS 65535 s = 18.2 h → 저장 시각부터 약 36 h 창, 저장 시각은 하한일 뿐이라 넓게 잡음, leapSecs 0x80 미상)과 UBX-MGA-INI-POS_LLH(1e-7°, cm, posAcc 100 km) 송신. 각 메시지 ACK 대기 최대 0.5 s, 하나가 실패해도 다른 하나는 보냄, 파라미터 없음·손상이면 아무것도 안 보냄, 부팅을 막지 않음. pyubx2 로 독립 디코드·체크섬 확인. 개인정보: initData 에 값이 안 들어가고(DONT_LOG), sunnylink 백업 대상 아님, sunnylinkd getParams/getParamsAllKeys 에서 제외(READ_BLOCKED_PARAMS)·saveParams 원격 쓰기 차단(BLOCKED_PARAMS). 주차 모드 보호: 더 빨라진 첫 측위가 'GPS 미수신' 주차 모드(101a) 걸림을 없애지 않도록, 시계가 유효하지 않은 상태로 controlsd 가 시작된 부팅에서만 gpsFixSeen 을 1500 프레임(15 s) 뒤 측위 프레임에서만 래치(GPS_FIX_SEEN_MIN_FRAMES). 시계가 유효한 재시작(OnroadCycleRequested, controlsd 재시작)은 HEAD 그대로. 이 보호는 주차 모드를 더 오래 유지할 수만 있어 권한을 늘리지 않음. n3 29 route: 출발 주차 모드 25 route 모두 7–12 s 에 걸림, 그중 GPS 미수신만으로 걸린 9 건(b1·b6·bc·c3·c4·c6·c9·ca·cd)은 보호가 없으면 빠른 측위로 모두 사라졌을 것 → 보호로 모두 유지. 현재 첫 측위 3–327 s(보통 100–215 s). 측위는 걸린 주차 모드를 풀지 않음. 첫 측위 단축 효과는 미측정(실차 필요). 36 h 넘게 세워둔 뒤(주말)에는 실제 시각이 창 밖 — 첫 측위가 HEAD(100–330 s)보다 늦으면 GNSS_ASSIST_SAVED = False. 킬: GNSS_ASSIST_SAVED = False (pigeond.py), GPS_FIX_SEEN_MIN_FRAMES = 0 (controlsd_ext.py).
  - dm-6: dmonitoringd 가 wheeltouch(얼굴 없음) 정책에서만 carStateSP.handFlags 의 HOD 비트(4, 수신 중·유효·신선할 때)를 steeringPressed 와 같은 운전자 응답으로 받음. vision 정책·red 단계 리셋 규칙 그대로. carStateSP 는 ignore_alive/avg_freq/valid 구독이라 없어도 DM 이 invalid 가 되지 않음. 조향 경로는 정책을 읽지 않음. 킬: DM_HOD_TOUCH = False (policy.py).
  - log-7: Sentry 오류 보고를 스위치 없이 끔 — sentry_sdk.init·전송을 하지 않음(cloudlog·로컬 crash 파일·tombstone 로컬 사본은 그대로, init 은 True 반환). 파라미터·UI 없음, 모듈 상수만: SENTRY_REPORTING_ENABLED = False (system/sentry.py). 그대로 켜져 있는 외부 전송(변경 없음): comma athenad·uploader(crash/ 포함)·statsd·registration·AssistNow 다운로드, sunnylink sunnylinkd·registration·statsd_sp·backup_manager·sunnylink_uploader, updated(git fetch), mapd_installer(sentry.io 연결 확인 포함), copyparty(로컬망 8080).
  - ui-6: 와이퍼 모드 비 가중치를 CarStateSP.rainWeight(@15, Float32)로 내보냄(card.py 가 CC.rain_w 를 0..1 로 잘라 복사, 비유한이면 0). mici 화면에서 rainWeight ≥ 0.02 이면 핸들(MADS) 아이콘 오른쪽에 하늘색 물방울(18×22 px, 불투명도 (0.35+0.65·w)×아이콘 알파, 위험 느낌표가 있으면 더 오른쪽). 필드 없음(예전 로그)·서비스 끊김·invalid·NaN 이면 0 → 안 그림. 표시만. 킬: RAIN_DROPLET_SHOWN = False (mici/onroad/hud_renderer.py).
  - 질문(오프로드 순정 LFA 캡처): 지금 그대로 — 변경 없음.
  - 범위 밖 참고: LateralManeuverMode 는 sunnylink Test Maneuvers 페이지와 큰 UI 에서 아직 켤 수 있음(141 settings-2 는 mici 만), LastGPSPosition·LastGPSPositionLLK(상류)는 DONT_LOG 가 아님 — 변경 안 함.
* Phase 141 (12-09, t190): **주행 외 감사(UI·설정·로깅·업로드·전원·도구) A 등급 수정 — 조향·종방향·작동 정책 변경 없음.** 테스트 phase_tests/test_phase141.py(id 별 1 건 이상).
  - ui-1: comma 4(mici) 에서 포크의 조용한 상태줄('Steering Paused: …', laneTurnLeft/Right) 중 두 번째 줄이 없는 것만 짧은 띠(140 px)·글자 ≤54 로 그림. 두 번째 줄이 있는 알림(factoryLfaActive 'openpilot Not Steering', lfaHoldOffPaused 'Factory LFA May Steer', 재개 힌트가 있는 'Steering Paused')은 HEAD 그대로 전체 높이·두 줄 — 누가 조향하는지 문구를 지우지 않음. 상단 아이콘(설정 속도/MAX)은 상류처럼 알림 중 숨김(MAX 상자가 띠 글자를 덮기 때문). 표시만. 킬: MICI_COMPACT_STATUS_LINE = False (mici/onroad/alert_renderer.py).
  - ui-2: selfdriveState 가 끊겼을 때(>5 s) MADS 조향만 켜져 있어도(크루즈 꺼짐) 화면 문구가 soundd 소리와 같은 'TAKE CONTROL IMMEDIATELY / System Unresponsive'(전에는 'Reboot Device'). 문구만, 발생·소리 그대로. 킬: TIMEOUT_TEXT_COUNTS_MADS = False.
  - ui-4: 허가 대기(사유 9)가 1 s 이어지면 화면 색도 일시정지(override) 모양 — 'Steering Paused: Not Granted' 상태줄과 일치. 1 s 대기는 onroad/offroad 전환마다 새로 시작. 끌 때 지연(히스테리시스)은 없음(상태줄 0.5 s 꼬리와 잠깐 어긋날 수 있음). 표시만. 킬: UI_OVERRIDE_ON_NOT_GRANTED = False (sunnypilot/ui_state.py).
  - ui-5: 'Dashcam Mode' 두 번째 줄에 이유 — CP.dashcamOnly(0x110 미검출, Phase 138 safety-1) 'Camera Not Seen at Start: Restart Car', 순정 LFA 캡처 'Stock LFA Capture: This Drive Only'. 캡처 여부는 selfdrived 시작 시 한 번 읽음. 문구만. mici 는 StartupAlert 를 small 로 그리지만 두 번째 줄도 그려짐(상류 test_alerts 의 'small 이면 text2 없음' 규칙과 어긋남 — 의도, 대시캠 세션 한정). 큰 UI 에서는 'Always keep hands on wheel…' 대신 이유가 보임. 킬: DASHCAM_REASON_TEXT = False (events.py).
  - settings-1: Offroad_ModelNotTuned 문구의 HTML(<b>) 제거 — mici 카드가 태그를 그대로 그리던 문제.
  - settings-2: Developer 'lateral maneuver mode' 숨김·파라미터 삭제 — controlsd 가 lateralManeuverPlan 을 구독만 하고 쓰지 않아, 켜면 'Lateral Maneuver Mode' 안내만 나오고 아무것도 명령되지 않았음. 킬: LAT_MANEUVER_TOGGLE_HIDDEN = False.
  - settings-5: 오프로드에서 'stock LFA capture' 문구를 'next drive only …' 로(다음 주행에 적용되고 시동을 끄면 해제), 오프로드에서는 재시작 요청 안 함.
  - log-1: loggerd 가 2 s 마다 rlog/qlog 를 zstd 블록 경계까지 내보내고(ZSTD_e_flush) 백그라운드 스레드에서 fdatasync — 시동과 함께 전원이 끊겨도 마지막 세그먼트가 몇 초 전까지 해독됨(전에는 128 KB 캐시·페이지 캐시 손실). 킬: LOG_DURABLE_FLUSH_S = 0 (loggerd.cc).
  - log-2(drivelog.sh, 이 트리 밖 ccnc-drivelog 브랜치): 복사본 크기가 목록 크기와 다르면(기록 중이라 커졌거나 전송이 끊김) 올리지 않음. rlog.lock 으로는 거르지 않음 — 시동과 함께 전원이 끊겨 마지막 세그먼트의 lock 이 남고 지울 주체가 없어, 거르면 그 세그먼트를 영영 못 받음. 패치만 작성(/home/user/dl/z/t190/log2/drivelog.patch).
  - log-3: hardwared 가 GithubRunnerSufficientVoltage·NetworkMetered 를 값이 바뀔 때만 쓰고 Offroad_TiciSupport 도 바뀔 때만 — 2 Hz 매번 fsync 4 회 제거.
  - log-4 / dm-2: startLocalProxy 가 연결 전에 URI(wss://, sunnypilot.ai·sunnylink.ai / comma.ai)와 포트를 검사, sunnylink 프록시는 TLS 검증(CERT_REQUIRED, localhost 개발 백엔드만 예외). comma 쪽 사전 검사 포트는 LOCAL_PORT_WHITELIST(22)만(연결 후 검사와 일치, 8022 는 연결 전에 거부). 배포 후 기기에서 sunnylink 원격 SSH 한 번 확인 — 실패하면 SUNNYLINK_PROXY_PRECHECK = False. 킬: SUNNYLINK_PROXY_PRECHECK / PROXY_PRECHECK = False.
  - log-5: athenad 업로드 큐 캐시에 업로드 중인 항목도 포함(id 중복 제거, 완료 항목은 제외) — 업로드 중 전원이 끊겨도 요청이 남음. 킬: CACHE_INFLIGHT_UPLOADS = False.
  - log-1·log-6 은 여기서 컴파일하지 않음: 기기 scons 빌드 후 route 하나로 첫 encodeId 0, 마지막 세그먼트 rlog 가 전원 차단 약 2 s 전까지 해독되는지 확인.
  - log-6: encoderd 가 퍼블리셔를 만든 뒤 200 ms 기다렸다 첫 프레임을 인코딩 — loggerd 가 재연결 전에 첫 키프레임을 놓쳐 매 route 의 첫 GOP(약 1 s) 영상이 빠지던 문제. 킬: ENCODERD_SUB_WAIT_MS = 0.
  - power-1: switch_branch.sh 의 onroad 검사가 존재하지 않는 IsOnroad 대신 IsOffroad("0" = onroad)를 읽음.
  - power-2: 빌드 실패 시 .build_failed 표시를 남겨 manager 가 부분 빌드 위에 quickboot(prebuilt)를 만들지 않음, 오류 화면 문구는 32 KB 로 자름(128 KB 초과 시 E2BIG 로 화면 없이 넘어가던 문제). 성공하면 표시 삭제. 킬: BUILD_FAILED_MARKER_ON = False (build.py).
  - power-3: 문서만 — 시동과 함께 전원이 끊겨 오프로드 전원 관리(MaxTimeOffroad, 11.8 V, 배터리 용량, DoShutdown)와 오프로드 전용 프로세스가 차 안에서는 동작하지 않음(tools/i6nv3_bench/README.md).
  - power-5: hardware.py 코어 배치 주석 정정(UI 20 fps, manager 의 {0,1,2} 마스크가 코어 1 포함).
  - dm-1: process_replay 의 card 입력에 carControlSP·longitudinalPlanSP, controlsd 입력에 gpsLocationExternal 추가 — 재생 비교 도구(replay_card_parity, process_replay_check)가 기본값 컨트롤러를 돌리던 문제(도구만). 입력이 바뀌어 이전 단계의 재생 결과와 바로 비교할 수 없음 — 다음 주행 단계 전에 기준 세그먼트로 acceptance.sh(DRIVELOG_SEG)와 replay_card_parity.py 를 다시 돌려 새 기준을 남길 것.
  - dm-4: athenad setNavDestination 은 {"success": 0, "error": "navigation not supported"} 반환(NavDestination 파라미터가 없어 매번 예외).
* Phase 140 (12-09, t189, 보고서 §163 B 등급 중 소유자 승인 6 건): **감사 제안 적용 — cc2-1, env-1, ctl-3, boot-5, can-5(a), eng-4.** 테스트 phase_tests/test_phase140.py.
  - cc2-1: 급커브 대기(PR_VM_REJECT)가 천천히 풀며 놓으면 끝나지 않던 문제. 대기 중 요청을 휠에 앵커(VM_REJECT_ANCHOR) → 휠이 한계 안이면 73b 테이퍼로 재조향. 예전이라면 대기로 남았을 경우, HEAD 가 아직 대기에 묶여 있을 동안(vmr_head_stuck: 시간 제한 없음, HEAD 자신의 앵커 — 무거운 그립·다른 대기 — 나 조향 꺼짐으로만 해제)과 그 앵커 / 대기 종료 / 마지막 손 프레임 뒤 VM_REJECT_AFTER_FRAMES(300) 동안 손 프레임 이득 0, 이후 37a 상한으로 상승(121/124 방식). 실제 CarController: 100 km/h 25° 뒤 천천히 풀기, HEAD 10 s 넘게 대기 → 약 1.4 s 뒤 재조향(경우별 0.65–4.7 s). strict 프레임 이득·이득×|와이어−휠| ≤ HEAD: 재검증 시뮬 332 경우 + 재잡기 60 경우(재조향 4 s·7 s 뒤 130/300 Nm 포함) 위반 0 (1 차 리뷰: 고정 3 s 창이라 늦게 돌아온 손에서 4,969 프레임 위반 → 수정). 킬 시 HEAD 와 메시지 비트 동일. 킬: VM_REJECT_ANCHOR = False.
  - env-1: 'Steering Paused' 상태줄이 켜져 있으면 내용 없는 steerOverride / gasPressedOverride 알림(우선순위가 같거나 낮은)을 선택 후보에서 뺌 → 상태줄 또는 같은 우선순위의 더 새 표시 알림이 이김(표시만). 킬: KEEP_PAUSED_STATUS = False (alertmanager.py).
  - ctl-3: 모델 action 이 MODEL_OUTPUT_INVALID_S(0.2 s = controlsd MODEL_NONFINITE_HOLD_S, 순수 유지가 끝나고 램프가 시작되는 시점) 이상 비유한이면 고장 이벤트 modelOutputInvalid(custom.capnp @31): MADS SOFT_DISABLE, 이어지는 동안 NO_ENTRY, 문구 'Driving Model Output Invalid'. 손 떼기 경고 아님, 유지·램프 그대로. 킬: MODEL_OUTPUT_INVALID_EVENT = False (selfdrived.py).
  - boot-5: 러너가 stock 이거나 번들이 EXPECTED_MODEL('OPM10V3')이 아니면 오프로드 알림 Offroad_ModelNotTuned('Driving model is <이름>; steering was tuned on OPM10V3.'). 알림만(A/B 도 같은 중립 문구). params_keys.h 키 추가(빌드 필요). 알림 쓰기가 실패해도 기록만 하고 모델 다운로드·상태 보고는 계속(한 번만 기록). 킬: MODEL_TUNED_ALERT = False (sunnypilot/models/tuned_alert.py).
  - can-5 (a): CCNC_0x162 가 수신된 적 없거나 0.5 s(CCNC_162_STALE_NS) 넘게 끊기면 carstate.ccnc_162_stale 표시와 에피소드당 한 번 기록. 기록만, 제어 변화 없음. 킬: CCNC_162_STALE_LOG = False.
  - eng-4: 허가 대기(사유 9)가 1 s 이어지면 상태줄 'Steering Paused: Not Granted'(상태줄만, 차임 없음). 킬: PAUSED_STATUS_NOT_GRANTED = False (lateral_info.py).
* Phase 139 (12-09, t188, 보고서 §164): **공식 릴리스·지원 차종 비교로 보수 설정 완화 검토 — 반영 없음, 조향 코드 변경 없음.**
  - 비교 대상: comma openpilot release-tizi(v0.11.3, opendbc·panda 포함), openpilot·opendbc master, sunnypilot hkg-angle-steering-2025·ccnc-port-angle(opendbc 포함), Tesla·BYD·Ford·PSA 각도 차종. 횡방향 18, 종방향 10, 기능 16, 안전 14 항목.
  - 결과: i6n 이 상류보다 보수적인 값은 대부분 로그 근거로 일부러 정한 값(10a, 13a, 18, 37a, 73b, 75a, 6h-5/6 등)이거나, 운전자가 잡고 있을 때 권한을 낮추는 값이라 규칙상 올릴 수 없음. 각도 한계(3.59/3.59, 360°, 판다 VM)는 이미 상류 최대치이고, 판다 차량 모델(62)과 CCNC rx 검사는 이미 sunnypilot 보다 느슨함. 종방향(op long, ICBM, 취소·재개)은 공식 릴리스의 IONIQ 6 와 같은 조건이고 상류 판다도 0x1AA 송신을 허용하지 않음.
  - 재생 검증 후 기각: 최저 조향 속도 0 (lat-7/feat-1, strict 프레임 1,990 개 권한 증가), 20 km/h 이하 상황 게이트 대기 단축 (feat-2, strict 프레임 이득 초과 113), 송신각 거버너 미러 30 km/h (safety-7, strict 프레임 383 개 초과·c8 41° 차이 사례).
  - 소유자 결정 대기(미반영): 최저 조향 속도 0 (safety-5, 대기열 서행 계속 조향), 도로 끝 차단을 운전자 밀기로 해제 (feat-5), DM 졸음 감지 (feat-6, 모델 교체 동반 권장). 자세한 내용은 보고서 §164.
* Phase 138 (12-09, t187, 보고서 §163): **첫 기동·주행 환경 전수 점검의 견고성 수정(A 등급) — 정상 주행 조향 권한 증가 없음.** 테스트 phase_tests/test_phase138.py(점검 id 별 1 건 이상).
  - cc1-1: 조향이 꺼진 동안(MADS 브레이크 대기·정지·미작동) 누른 것은 빠른 복귀·넘겨받기를 걸지 않고, 꺼진 동안 그 상태를 지움 → 다시 켜질 때 75d/73b/92 테이퍼로 복귀(권한은 낮아지기만 함). 킬: FAST_RETURN_ARM_LAT_ONLY = False(HEAD 와 비트 단위 동일, test_cc1_1_kill_switch_restores_head). 재잡기(re-grab) 재시작 블록 뒤에서 지우므로 조향이 꺼진 프레임에 리드가 다시 걸리지 않음.
  - cc2-2: 카메라 고장 대기(LKAS_ALT COUNTER 멈춤 약 0.55 s / FAULT_LFA)도 다른 대기처럼 휠에 앵커·이득 0 유지 → 풀린 뒤 0→0.7 이득 계단 대신 테이퍼. 킬: FAULT_PASSIVE_ANCHOR = False. 테스트 test_cc2_2_fault_passive_* / test_cc2_2_cam_stale_*.
  - ctl-2: 모델 출력이 비유한일 때 ANT 굳힘 0, 게시 추가각도 명령과 같은 램프로 감쇠, 조향 꺼지면 비유한 프레임 수 초기화(재작동 시 0.2 s 유지 먼저). 킬: MODEL_NONFINITE_STATE_RESET = False(controlsd.py).
  - ctl-1: get_lat_active 를 프레임당 한 번만 호출. **BlinkerPauseLateralControl 을 켠 경우 깜빡이 뒤 재작동 지연이 설정값 그대로가 됨(전에는 절반).** 기본값(꺼짐, 0 s)에서는 변화 없음.
  - eng-1/eng-2/eng-3: 부팅 재시도 중 NO_ENTRY 거부음 반복 제거(킬 SILENT_BOOT_RETRY_NO_ENTRY_QUIET, mads.py), MADS 켜짐 시 남은 NO_ENTRY 알림 정리(킬 MADS_ENGAGE_CLEARS_NO_ENTRY, selfdrived.py), 재생된 carState 의 버튼 이벤트 제거(MADS 이중 토글 방지). eng-1 게이트는 MADS 가 update_events 끝에서 지우는 이벤트(pcmDisable·buttonCancel·pedalPressed·wrongCruiseMode, MADS_REMOVED_EVENTS)를 무시 → 크루즈 모드 불일치·브레이크 유지 중에도 부팅 자동 켜짐은 HEAD 와 동일(test_eng_1_removed_no_entry_does_not_block_boot_enable).
  - can-1: OEM LFA 버튼 펄스를 한 drain 의 모든 프레임 OR 로 읽음. can-2: ACCELERATOR(0x35) alive 검사 복원(판다와 동일, 끊기면 CAN 오류) — 0x2E0 은 비필수 신호라 계속 무시. can-6: deinit 인자 순서 수정(호출처 없음).
  - safety-1: 지문 창(~1 s)에 카메라 버스 0x110(LKAS_ALT)이 없으면 이번 주행은 **대시캠 모드**(전에는 LFA 조향 구성으로 잘못 기동). 증상: 'Dashcam mode' 표시 — 시동을 껐다 켜면 다시 지문을 잡음.
  - safety-2(ccnc std-buttons rx 검사에 SCC_CONTROL 추가)는 되돌림: 이 차가 쓰지 않는 구성이고 판다 재플래시를 유발 → 제안만(B). hyundai_canfd.h 는 이번 변경에서 손대지 않음(판다 재플래시 없음).
  - boot-1(읽을 수 없는 CarParamsPersistent 는 지우고 FW 조회), boot-2/4, env-2/3, safety-3/5, cc1-3/cc2-4/cc2-5, eng-7: 문구·주석·문서·테스트 정리. boot-4 의 prebuilt 삭제는 추적되지 않는 파일일 때만(git ls-files 확인).
* Phase 137 (12-08): **N 모드(N2)에서 MADS 를 끄던 Phase 117 동작 삭제.** N2 로 ESC 설정이 바뀌어도 MADS 는 꺼지지 않고 'Steering Off / Drive Mode ESC Setting' 문구와 켜기 차단도 없다. 크루즈 해제는 차(순정 SCC)가 하는 것이라 그대로다. ICSC_02 ESC 모드는 carStateSP.escModeSta 로 기록만 한다(escModeOff 이벤트 번호는 남김). 삭제: mads.py ESC_MODE_MADS_OFF·esc_mode_off, events.py escModeOff 알림. 테스트 test_phase117.py 를 삭제 동작 기준으로 고침.
* 도구 (12-08, t186, 보고서 §162, tools/i6nv3_bench/MODELS.md): **주행 모델 A/B 준비 — 조향 코드 변경 없음.**
  - route_extract.py v13: 첫 initData 의 ModelManager_ActiveBundle·ModelRunnerTypeCache 로 주행 모델 이름·ref·러너·선택기 버전을 기록(model_name 등, 옛 npz 는 모름).
  - model_ab.py: 두 모델 주행을 같은 50 m 격자·진행 방향 칸끼리 짝지어 커브 안쪽·바깥 사건, 차선 여유·넘음, 되감김, 잡음, 경고를 주행 단위 부트스트랩으로 비교. 테스트 test_model_ab.py.
  - MODELS.md: 현재 모델 OPM10V3, 고를 수 있는 77 개 모델과 특성, A/B 후보(C210M, RDFM, SCM, OMV5), 주행 계획, 분석 명령.
* Phase 133 (12-07, t181·t182, 보고서 §159): **비 올 때 오버레이가 붙잡는 힘을 되돌리는 속도도 와이퍼 모드 상한을 따름 — 켬.** 비 올 때 메시지 게인이 되돌아 오르는 속도를 비 가중치로 제한합니다.
  - 최종 메시지 게인에 min(게인, 직전 전송 + 속도)을 한 번 겁니다. 0.004 격자에 정상 경로와 같은 방식으로 반올림합니다.
  - 속도: 일반 0.04 + rain_w x (비 표(60/100 km/h: 0.02/0.008) - 0.04), Phase 104 리드 프레임 min(0.02, 비 표) 혼합, Phase 108 프레임 0.12 -> 0.06 혼합.
  - 정상 경로의 37a 상한보다 낮게 걸지 않습니다. 하강과 와이어는 그대로이고, 어떤 상태기계도 이 값을 다시 읽지 않습니다.
  - rain_w가 RAIN_CLIMB_MIN_W(1e-3)보다 작으면 건조로 보며, 기존과 비트 단위로 같습니다. 비가 그친 뒤의 감쇠는 0에 정확히 닿지 않기 때문입니다.
  - 킬: RAIN_CLIMB_SCALE = False.
  - 확인(실제 CarController 재생, cc·cd 우천): 비 상한 초과 상승 25.5/26.0 % → 2.2/3.4 %(Phase 108 제외 0 %), strict 프레임 137245 개 중 이득·이득×|와이어−휠| 초과 0, 와이어 차이 0, 건조 ca·cb·c4·c7 비트 단위 동일. cd 20:15 사례 기록 이득 0.108→0.592(0.12 s) 가 0.108→0.348 로. 테스트 test_phase133.py.
* Phase 134 (12-07, t182, 보고서 §159): **차선 소실 알림에서 손 지시 문구 삭제 — 켬.** 차선 소실 알림 'Lane Lines Lost'의 둘째 줄을 'Holding steering'으로 바꿨습니다(손 관련 문구 삭제).
  - 우선순위·크기·무음은 그대로입니다.
  - 운전자가 조향 중이면(|컬럼 토크| 120 이상, 또는 1초 안에 EPS 눌림) 알림을 표시하지 않습니다. 표시만 바뀌고 조향은 그대로입니다.
  - 킬: LANE_DROPOUT_NO_HANDS_TEXT = False / LANE_DROPOUT_HAND_SUPPRESS = False.
  - 테스트 test_phase134.py. phase_tests 1610.
* 도구 (12-07, 보고서 §159): route_extract.py v12 — 앞 와이퍼 스위치(0x35C 바이트 18 비트 0, 버스 1)를 `wiper` 필드로 기록(없으면 −1). 비 오는 날 로그에서 와이퍼 모드 구간을 직접 확인하기 위함.
* 도구 (12-07, t180, 보고서 §158): route_extract.py 가 npz 를 임시 파일에 쓴 뒤 이름을 바꾸고, 남은 공간이 100 MB 미만이면 쓰지 않음 — 디스크가 가득 차 cb npz 가 필드 25 개를 잃은 채 저장된 문제. 조향 코드 변경 없음. ca·cb 첫 주행 점검 결과는 보고서 §158.
* Phase 131 (12-05, t174, 보고서 §152): **MDPS 영점 차이 b 를 시동마다 학습해 기록 — 기록만(송신 각도 그대로).**
  - 배경: MDPS 는 자기 각도(STEERING_ANGLE_2)에 맞추는데 op 는 조향각 센서 기준으로 요청을 만든다. 그래서 두 센서의 영점 차이가 직선 곡률 치우침이 된다.
  - 계산: b = 중앙값(STEERING_ANGLE_2 − steeringAngleDeg + 0.004 × steeringTorque).
  - 학습 프레임: 10 km/h 이상, |각| ≤ 15°, 각속도 0(4°/s 단위 신호), |토크| ≤ 40 이고 1 초 동안 누름·토크 없음, HOD 1–4 아님(모름은 손 뗌), |가속| ≤ 2.5, |값| ≤ 3°.
  - 0.1° 칸 히스토그램의 그룹 중앙값(칸 안 보간)을 100 샘플마다 다시 구하고, 3000 샘플(30 초)부터 유효로 본다.
  - card.py 가 carStateSP.mdpsZeroOffsetDeg / mdpsZeroOffsetN / mdpsZeroOffsetValid 로 넘긴다. 아무도 읽지 않는다.
  - 로그(26 주행): b 는 c3 −0.37 … bc +0.34(9f +0.64)이고, MDPS 자료가 있는 24 주행 중 20 주행에서 2–25 분 뒤 유효가 된다. 한 주행 안 5 분 블록 차이는 0.01–0.13°(b4 0.28)다. 45 km/h 이상 직선 곡률 오차는 b 1° 당 +0.29e-3 1/m 이다(r 0.97, 8 주행).
  - 추출기 v11 에 mdps_b / mdps_b_n / mdps_b_ok 를 더했다.
  - Kill: `MDPS_ZERO_LEARN = False`(values.py). 테스트 test_phase131.py. phase_tests 1575. 
* Phase 130 (12-05, t174, 보고서 §152): **순정 카메라와 모델의 한쪽 차선 불일치 표시 — 기록만(조향 그대로).**
  - 배경: c7 00:49:12–21 에 모델 왼쪽 안쪽 차선이 0.4–1.2 m 바깥으로 밀렸다(표준편차 0.34–0.84, 모델 차선 폭 3.5–4.4 m). 순정 카메라(FR_CMR_03_50ms 0x1B5)는 3.0–3.2 m 로 보았고 오른쪽 차선은 모델과 0.06 m 안으로 맞았다. 차선 중앙 보정이 엉뚱한 중앙을 따라가 차가 왼쪽으로 0.4 m 흘렀고, 운전자가 −391 Nm 로 눌렀다(21.3).
  - 읽기: 0x1B5 는 이 HDA2-ALT 차에서 ECAN(버스 1)에 직접 나온다(카메라 버스 캡처는 계속 건너뜀). CarState.fcam_lines 로 읽는다. 입력 전용이고 canValid 에 영향이 없으며 0.5 s 지나면 모름(-1)이다. card.py 가 carStateSP.fcamLaneLeftM / fcamLaneRightM / fcamLaneQualLeft / fcamLaneQualRight 로 넘긴다.
  - 판정(lib/lane_oneside.py): 두 순정 차선의 품질이 2 이상이고 0.3 < |y| < 1.99, 모델 두 차선 확률 0.5 이상인 상태에서, 한쪽 모델 차선이 순정보다 0.4 m 넘게 바깥이고 다른 쪽이 0.15 m 안으로 맞는 것이 0.3 초 이어지면 표시한다.
  - 유지와 해제: 순정이 판단하지 못하는 동안(흐림·끝값)에는 모델 차선이 깨끗할 때 폭보다 0.25 m 넓은 동안 유지한다. 두 카메라가 다시 맞거나 폭이 돌아오면 풀린다.
  - 기록: controlsState.laneOneSide 와 laneOneSideErrLeftM / laneOneSideErrRightM(모델 − 순정, m, 비교 불가 NaN).
  - 로그(26 주행 재생): op 조향 40 km/h 이상, 차선 변경 제외 298 분 동안 15 회 27 초(8 주행: c7 3, b6 5, ba 2, b0·b2·b4·bb·c5 각 1). c7 00:49:13.55–21.16 이 표시되고, 거기서 뺄 보정 2.31e-3 s 중 1.93 은 순정 중앙에서 멀어지는 쪽이었다. b6 T2025.0(2.6 s, 67 km/h)과 T6041.4(1.4 s, 50 km/h)는 반례로, 뺄 보정 1.27e-3 s 가 모두 순정 중앙 쪽이었다.
  - 그래서 `LANE_ONESIDE_GATE` 는 끈 채 출하한다. 켜면 표시 중 차선 중앙 보정(비례·적분·자기 위치·맞춤)에 0 을 곱하고 1.5 초에 걸쳐 되돌리며, 학습 상태를 멈춘다. 권한을 줄이기만 한다.
  - 추출기 v11 에 os_flag / os_el / os_er 를 더했다.
  - Kill: `LANE_ONESIDE_LOG = False`(controlsd.py), `FCAM_LINES_PARSE = False`(values.py). 게이트는 `LANE_ONESIDE_GATE = False`(출하값). 테스트 test_phase130.py.
* Phase 129 (12-05, t174, 보고서 §152): **MADS 단독(크루즈 꺼짐)에서도 직선 손 힘 구간 순정식 조기 양보 — 켬.** Phase 111 은 ACC 에서만 동작해서, MADS 직선에서 손을 얹고 버티면 op 가 계속 붙잡았습니다(재생 c4–c9 맞섬 힘 MADS 126 deg·s/h, ACC 8.5. 0xCB 이득 80–120/120–160/160–200 Nm 에서 op 0.94/0.92/0.92, 순정 LFA 0.64/0.50/0.44). 같은 기계를 따로 하나 더 두고 크루즈가 꺼진 프레임에서만 적용합니다. 시작은 110 Nm(MADS 손 뗌 직선 원시 토크 p99 107 Nm, ACC 82 Nm)이고, 목표는 interp(|토크|, [110, 400], [1.0, 0.2]) 입니다. 깜빡이·커브·30 km/h 미만에서는 동작하지 않습니다. 이득을 낮추기만 합니다. 재생 10 개 경로: HEAD 보다 이득·힘이 큰 프레임 0, ACC 변경 프레임 0, 손 뗌 구간에서 이득이 낮아진 시간 0 초. MADS 맞섬 126 → 112 /h. 중앙값 0.90/0.80/0.74/0.51 (80–300 Nm). 닫힌 고리 손 얹음: 이득 반전 -27 %, 처짐 +0.014°. Kill: `EARLY_YIELD_MADS = False`. 테스트 test_phase129.py.
* Phase 128 (12-05, t174, 보고서 §152): **깜빡이 쪽으로 살짝 밀면 op 차선 변경이 시작됨 — 켬.**
  - 문제: 모델 차선 변경 시작(preLaneChange → laneChangeStarting)은 EPS 누름(350)이 있어야 했다. c7 00:56:10·00:58:50 은 260–352 Nm 로 건넜는데 lcs 0/1, des_lc 0.00 그대로였고, 계획이 옛 차선으로 되당겼다.
  - 변경: card.py 가 100 Hz 로 판정한다.
    - 조건: 깜빡이 하나가 켜져 있고, 그쪽으로 기둥 토크 220 Nm 이상이 8 프레임, 최근 0.5 초 안에 반대쪽 60 Nm 이상이 없을 것.
    - 판정은 10 프레임 유지해 carStateSP.laneChangeSoftPush 로 보낸다.
    - desire_helper 는 45 km/h 이상에서 이것을 '새로 민 것'일 때만 시작 확인으로 쓴다.
    - op 가 차선 변경을 끝내고 깜빡이가 켜진 채 preLaneChange 로 돌아오면, 손을 한 번 놓았다가 다시 밀어야 한다. 끝까지 밀고 있던 힘으로 다음 차선 변경이 또 시작되지 않게 하기 위해서다(c3 18:59:57.74).
  - 양보 문턱(350/280/5)과 누름 경로, BSM·도로 끝 차단, BSM 중단은 그대로다.
  - 전수 조사(b0–c9, op 조향 9.0 h, 깜빡이 345 회, 20 Hz 표본):
    - 꺼짐에서 시작한 157 회 중 126 회는 누름과 동시라 변화가 없다. 15 회는 더 일찍 시작하고, 16 회는 기존에 시작되지 않던 것이다(c7 00:56:10·00:58:51 포함). 이 31 회 모두 6 초 안에 공장 카메라 선을 넘었다.
    - 차선 변경 뒤 되돌아온 경우는 새로 민 3 회만 시작하고 모두 선을 넘었다. c3 18:59:57.74 의 잘못된 재시작은 없어졌다.
  - 20 mph 하한만 두면 38–40 km/h 교차로에서 잘못된 시작이 3 회 생겨(c6 23:00:08, c9 02:48:43, b6 T2526) 45 km/h 하한을 넣었다.
  - 모델 반응은 재생할 수 없어 '깜빡이 먼저, 손 얹고 대기' 주행 확인이 필요하다.
  - Kill: `LC_DESIRE_SOFT_NM = 0.0`(desire_helper.py). 테스트 test_phase128.py. 
* Phase 127 (12-05, t174, 보고서 §152): **깜빡이 쪽으로 살짝 밀어도(350 Nm 판정 없이) 차선 변경 유지가 걸림 — 켬.**
  - 문제: 차선 변경 유지(112)는 누름(EPS 플래그·운전자 누름)이 있어야 걸렸다. 그래서 150–349 Nm 로 건너면 op 가 깜빡이 동안 이득 0.2–0.45 로 버텼다(c7 00:58:50 57 km/h −229…−352 Nm, c7 00:56:10 98 km/h −260…−317 Nm).
  - 변경: 깜빡이가 켜져 있고 그쪽으로 원시 토크 150 Nm 이상이 8 프레임 이어지면(86 의 '운전자 개입' 기준) 별도 복제 유지 기계가 걸린다.
    - 조건: 45 km/h 이상, 그 프레임 |핸들| < 15°, 114 교차로 게이트.
    - 깜빡이 한 번에 한 번만 걸린다. 깜빡이가 0.5 초 이상 꺼져야 새 깜빡이로 보고, 0.03–0.46 초 램프 끊김은 같은 깜빡이다.
    - 놓음·6 초·122 복귀는 기존과 같다.
  - 이 상한은 최종 min() 에만 들어가 이득은 내려가기만 한다.
  - 재생(c0·c3·c4–c9·b4·b5·b6, 300 만 프레임, 엄격 43.9 만): 기존보다 송신 이득·힘×각도차가 큰 프레임 0, 송신 각도 변화 0, 이득이 낮아진 프레임 1716.
  - 새로 걸린 유지 4 회는 모두 실제 차선 변경이다: c7 00:56:10 0.42 → 0.03(3.2 s), c7 00:58:51 0.47 → 0.07(2.4 s), b4 T2006, b5 T1518.
  - 새로 걸린 것 중 교차로 회전은 0 이다. t173 시제품의 c6 23:00:08 은 속도 하한으로 빠졌다. b4 T379.5·c3 19:19:06 은 기존 114 유지와 함께 걸려 이득 변화가 없다.
  - 폐루프 손 얹음 60–150 Nm(108 칸): 한 번만 걸리고, 이득 방향 바뀜이 11.5 → 6.4 로 줄어 떨림이 없다. 핸들 1.5–4 Hz 흔들림은 평균 +1.5 %, 최악 +38 % 다(가벼운 손 150 Nm, 이득 0 이라 기존 유지와 같은 현상).
  - Kill: `LC_HOLD_SOFT_ARM_NM = 0.0`. 테스트 test_phase127.py.
* 시험 후 반영 안 함 (12-05, t171·t172, 보고서 §150): **Phase 125**(Phase 90 곡률 트림을 반경 125–250 m 로 넓혀 안쪽 붙음 줄이기) — 누름 원칙을 지키려면 손이 1 초 이상 떨어져 있을 때만 쓸 수 있는데, 소유자 손이 거의 항상 1 초 안에 닿아 있어 실제 작동은 해당 코너의 12 %, 위치 변화 0–1 cm(무조건 적용 시 1.7–5 cm 이지만 원칙 위반). **Phase 126**(차선 중앙 항을 30 → 20 km/h 부터) — 20–30 km/h 에서 중앙 0.3 m 넘게 벗어나는 시간(6.7/7.8 %)은 평균 2.1 초짜리 짧은 벗어남(27 회, 최장 6.9 초)이고 지속 편차가 없어 P 항으로 고칠 대상이 아님. 실제 구간 개루프 효과 중앙값 1.9 cm, 대가로 1–5 Hz 떨림 +2–4 %, 35 km/h 안정 여유 7.5/1.2 → 6.6/1.0 s. 둘 다 코드에 넣지 않음.
* Phase 124 (12-05, t172, 보고서 §150): **저속(20 km/h 미만)에서 손으로 버티는 동안 저속 잡음 대기가 풀렸다 걸렸다 하지 않음 — 켬.** 저속 잡음 대기(13a, 대기 사유 6)는 260 Nm 미만이 0.5 초 이어지면 풀려서, 손이 120–260 Nm 로 꾸준히 버티는 중에도 풀리고 op 가 손을 거슬러 다시 조향했다(c5 21:18:15–35, 6–13 km/h: 256–329 Nm 를 버티는데 붙잡는 힘 0.15–0.20, 송신 각도와 핸들 차이 12–16°, 약 1 초마다 반복). 기록(기존 빌드) c0·c3·c4–c9·bc·bf: 20 km/h 미만 대기 해제 44 회 중 19 회는 해제 뒤 1 초 안에 손이 120 Nm 이상으로 0.3 초 넘게 남은 채 op 가 힘을 줌, 16 회는 2 초 안에 다시 대기(b0–bb 18/70, 22/70). (a) 해제 계산에 Phase 104 놓음 판정을 더함: 원시 토크가 120 Nm 미만이거나 빠지는 중인 프레임만 0.5 초에 셈 — 120–260 Nm 유지·증가 중이면 대기 유지, 놓으면 0.5 초 뒤 해제(20 km/h 미만 손 뗌 토크 p90 28–44 Nm). (b) 놓아서 풀린 뒤 2 초 안에 원시 260 Nm 이상(빠지는 중 아님)이 0.1 초 이어지면 다시 대기(350 Nm 아래로 되미는 손). (c) 기존과 대기 상태가 달라진 순간부터 대기가 끝난 뒤 3 초까지 손 프레임(EPS·운전자 누름·120 Nm 이상 유지·증가)은 붙잡는 힘 0 에서 다시 올림(121 과 같은 방식). 재생 10 주행(엄격 프레임 464,181): 기존보다 붙잡는 힘·힘×각도차가 큰 프레임 0; 기존보다 큰 프레임은 손 뗌 프레임 624 개뿐(120 Nm 미만, 빠지는 중 149 Nm 1 개, 이득 +0.24 이하). 25 km/h 미만 대기 해제 411 → 240, 2 초 안 재대기 243 → 119, 손이 120 Nm 이상 유지·증가 중 해제 112 → 0, 20 km/h 미만 200 Nm 이상에서 op 가 0.05 넘는 힘으로 5° 넘게 맞선 프레임 2833 → 1609, c5 21:18:15–35 대기 전환 12 → 3. 진짜 놓음 뒤 해제는 마지막 손 프레임에서 p50 0.25 → 0.49 s, p90 0.49 → 0.49 s(기존 중앙값이 빠른 것은 손이 남은 채 풀렸기 때문). 30 km/h 이상 변화는 25 km/h 해제 직후 3 초 꼬리의 손 프레임 이득 감소뿐(852 프레임, 송신 각도 차 0.3° 이내). 대가: 손이 120 Nm 이상 남아 있는 동안 op 가 늦게 돌아옴(10 주행 대기 시간 2286 → 2602 s). Kill: `LOW_SPEED_GRIP_HOLD = False` + `LOW_SPEED_GRIP_REGRAB_FRAMES = 0`(둘 다 끄면 기존과 같음). 테스트 test_phase124.py. phase_tests 1482.
* Phase 122 (12-05, t169, 보고서 §149): **차선 변경 유지가 끝나면 0.8 초에 원래 힘으로 — 켬.** 깜빡이 차선 변경 유지(112) 동안 붙잡는 힘은 그대로 0(소유자 결정; 10 % 바닥 기능은 `LC_HOLD_FLOOR_FRAC` 로 남겨 두되 0.0 으로 출하). (B) 깜빡이가 꺼지면 0.8 초 동안 직선으로 원래 힘으로 복귀(전에는 초당 0.25). 손이 아직 잡고 있으면(강하게 잡음·120 Nm 이상 유지 또는 증가) 112 제한이 그대로라 기존보다 세지지 않음. (D1) 같은 쪽 깜빡이가 0.5 초 안으로 끊겼다 다시 켜지면 유지가 이어짐(c4 08:08:50, c7 00:14:21·00:59:18·01:02:19, c8 01:45:15·01:55:48 — 연속 변경 중 짧은 맞섬 2 건의 원인). (D2) 6 초 시간 초과로 끝날 때도 같은 복귀(c8 02:18:35). 재생(c4·c7·c8, 유지 72 회): 잡고 있는 프레임 160,000 여 개 중 기존보다 붙잡는 힘·힘×각도차가 큰 프레임 0, 유지 중 붙잡는 힘 0(기존과 같음), 깜빡이 꺼진 뒤 0.9 까지 중앙값 손 얹음 0.86–1.8 s(기존 1.6–3.4 s), 손 뗌 0.2–0.7 s(기존 0.2–0.9 s); 10 주행 손 뗌 0.71 s(기존 1.40 s, p90 3.79 → 1.49 s). 30 km/h 미만 교차로 회전에는 여전히 걸리지 않음. Kill: `LC_HOLD_RETURN_S = 0.0`(시간 초과 복귀도 꺼짐), `LC_HOLD_GAP_DEBOUNCE_FRAMES = 0`, `LC_HOLD_TIMEOUT_RAMP = False`. 테스트 test_phase122.py. phase_tests 1425.
* Phase 121 (12-05, t169, 보고서 §149): **크게 꺾은 채 잡았다가 놓을 때 각도 대기를 바로 끝냄 — 켬.** 각도 대기(6d/14-1: 핸들 40° 이상에서 누름)는 놓은 뒤에도 0.5 초(260 Nm 미만 50 프레임) 붙잡는 힘 0 을 유지해 커브에서 핸들이 저절로 풀렸다(c6 22:32:26 34 km/h 2.3 초 대기; c8 01:45:54 45 km/h 바깥으로 42 cm). 30 km/h 이상에서 Phase 104 놓음 판정(EPS 플래그·driver_pressed·깜빡이 없음, 120 Nm 미만 또는 빠지는 중, 3 프레임)이 나고, 핸들이 op 요청에서 멀어지며 풀리거나(손 뗀 위치에서 2° 이상, 요청과 차이 20° 이하) 요청과 같은 각도(108 범위)면 대기를 풀어 104/108 이 넘겨받는다. 다시 잡는 프레임은 바로 대기로 돌아감. 요청 쪽으로 풀림(자연 복원)·30 km/h 미만(교차로·주차)·요청과 20° 넘게 다른 경우는 그대로. 해제 뒤 3 초까지 손 프레임은 붙잡는 힘 0 에서 다시 올림. 재생 13 주행: 엄격 프레임 613,310 중 기존보다 붙잡는 힘·힘×각도차가 큰 프레임 0, 조기 해제 63 건, 놓은 뒤 붙잡는 힘 0.6 까지 중앙값 0.85 → 0.31 s. c6 22:30:36(28 km/h)은 속도 하한으로 그대로. Kill: `ANGLE_PASSIVE_EARLY = False`. 테스트 test_phase121.py.
* Phase 119 (12-05, t169, 보고서 §149): **조향 대기 상태 줄 문구 수정 — 켬.** (a) 대기가 끝난 뒤 0.5 초 꼬리 동안 사유 0 때문에 'Steer Manually' 가 뜨던 것을 마지막 사유 문구 유지로 바꿈(c4–c9 재현 37 회(로그 29 회) → 0). (b) 최근 2 초 안에 운전자 누름(steeringPressed 또는 SF_DRIVER_PRESSED/SF_EPS_PRESSED)이 있는 급커브(PR8)는 'Turn Too Sharp' 대신 'Driver Steering' 으로 표시하고 알림음 안내 생략(c4–c9 6 회 → 0). 화면 표시만, 조향·상태 줄 시간·알림 횟수 변화 없음. Kill: `PAUSED_STATUS_REASON_LATCH = False` / `PAUSED_PR8_PRESS_TEXT = False`(lateral_info.py). 테스트 test_phase119.py.
* 분석 정정 (12-05, t170, 보고서 §149): **30–56 km/h 커브에서 차는 바깥이 아니라 안쪽(약 12–17 cm)에 있다.** §142-4 와 t157/t168 코너 위치 스크립트가 곡률 부호(+ = 오른쪽)를 왼쪽으로 읽어 안쪽·바깥과 좌·우를 뒤집었다(차선 변경 위치 점프 방향, 핸들각 기준 양쪽 선 거리, GPS 방위각 세 방법으로 확인). 그래서 Phase 90 트림은 결함이 아니라 안쪽 파고듦 방지이며, 그 근거로 만든 Phase 123(30–56 km/h 곡률 부족 줄이기)은 안쪽 파고듦을 7–24 cm 키우므로 반영하지 않음. §145 c0 07:53:55 의 '바깥 20–25 cm' 도 실제로는 안쪽.
* Phase 120 (12-05, t169, 보고서 §149): **잡음 프레임에서 코너 미리 돌기 추가분을 붙잡는 힘이 아니라 송신 각도에서 뺌 — 켬(소유자 승인 예외).** Phase 107 은 손 프레임(EPS 신호·운전자 누름·원시 |토크| ≥ 120 Nm, 커브에서는 op 자신의 유지 토크 포함)에서 붙잡는 힘을 그림자 × (간격 − A)/간격 으로 깎아, 간격이 작으면 한 프레임에 0.2–0.65 씩 떨어졌다(c4–c9 287 회/h, c6 22:27:46.39 1.000 → 0.496, MDPS 가 실제로 받음; c8 01:45:42.7 램프에서도 0.71·0.19). 이제 손 프레임에서는 추가분을 송신 각도에서 뺀다(Phase 106 경로: 핸들 쪽으로만, 넘지 않음, 판다 변화율 안). 실제 누름(EPS·운전자 누름) 프레임의 붙잡는 힘은 Phase 107 이득 사슬 이하라 힘·힘×각도차가 기존 이하(재생 10 경로 초과 0). 원시 토크만 120 Nm 이상인 프레임은 그림자 이득을 유지 — 이 프레임에서 힘이 기존보다 높을 수 있음(추가분 없는 기준 +0.1° 이내; 소유자 승인 예외, 12-05). 손이 떠나면 추가분이 0.5 s 에 걸쳐 돌아옴. 재생 c0·c3–c9 급락 1466 → 433(추가분 없음 373), b4+b6 867 → 184; 손 뗌 창 밖 송신 각도 차이 0. Kill: `ANT_WIRE_SHADOW = False`. 테스트 test_phase120.py. phase_tests 1464.
* Phase 118 (12-05, t168, 보고서 §148): **손이 얹혀 op 가 스스로 묶은 경우에는 'take control / turn exceeds limit' 를 띄우지 않음 — 켬.** 이 차에서 조향 한계 판정은 '차 쪽 출력이 op 요청과 2.5° 넘게 벌어짐'이다. 손이 얹혀 있으면(유지 토크 보정 후 60 Nm 이상) Phase 58 손 얹음 간격 제한이 요청을 핸들 각도 6° 안으로 일부러 묶으므로, 모델이 더 꺾으려 할 때 이 차이가 한계로 셈해졌다. 지금까지 기록된 경고 32 건 중 28 건이 이 경우(c9 02:48:28 37 km/h 모델 1.77 m/s², 핸들 −28° 에서 손이 버팀, 요청 −41°·출력 −35°; c3 403 s 27 km/h 같은 양상). 최근 0.5 s 안에 간격 제한이 묶었고(carStateSP.steerFlags SF_HAND_GAP) 모델 횡가속이 2.9 m/s² 미만이면 경고만 뺀다. op 상한(3 m/s²)에 걸린 진짜 한계는 손이 있어도 그대로 띄운다(c5 21:26:15 106 km/h 3.2 m/s², c7 00:13:55 44 km/h 3.6 m/s²). 조향·lac.saturated 는 그대로. Kill: `HAND_GAP_SAT_EXEMPT = False`. 테스트 test_phase118.py. phase_tests 1349.
* Phase 117 (12-05, t168, 보고서 §148): **N2 처럼 주행 모드가 ESC 설정을 바꾸면 MADS 도 함께 꺼짐 — 켬.** c7 00:16:00·00:16:49: N2 진입 순간 주행 모드 통합 상태 ICSC_02(0x205, ECAN, 100 ms)의 ESC 모드(DMIC_EscModSta)가 2 → 5 가 되고 같은 10 ms 안에 순정 SCC 가 크루즈를 해제했다. 크루즈 메인은 켜진 채이고 espDisabled 도 0 이라 MADS 는 계속 조향했다. N1 은 Drv 2 → 0 과 MDPS·ECS·VCU 모드만 바뀌고 ESC 는 2 그대로(크루즈 유지). DBC 에 ICSC_02(DMIC_DrvModSta, DMIC_EscModSta) 추가, CarState.esc_mode 로 읽음(입력 전용, canValid 무관, 1 s 지나면 모름 = -1), card.py 가 carStateSP.escModeSta(@6) 로 전달. ESC 모드가 알려져 있고 2 가 아니면 MADS 에 escModeOff(@30): 꺼짐(해제음, 'Steering Off / Drive Mode ESC Setting'), 그 동안 켜기 막음(LFA 버튼에 'Drive Mode ESC Setting'), 조용한 재시도는 버림. 일반 모드로 돌아와도 저절로 켜지지 않고, 크루즈를 켜거나(Phase 75m) LFA 버튼으로 켠다. 모름(-1)은 아무것도 하지 않음. Kill: `ESC_MODE_MADS_OFF = False`(mads.py), `ESC_MODE_PARSE = False`(values.py). 테스트 test_phase117.py.
* 분석 (12-05, t168, 보고서 §148): 'take control' 경고 원인 — 위 Phase 118. 빗물 센서: 우적량(BCM_09 Wiper_RainAmount)·센서 상태(BCM_10)는 바디 CAN 에만 있어 장치가 받지 못함(c0 확인: 0x422 없음, 0x41C 는 다른 16 바이트 메시지). 와이퍼 모드는 그대로 와이퍼 스위치(0x35C)로 판단 — 소유자는 비 올 때만 오토에 둠.
* Phase 111 (12-02, t161, 보고서 §144): **손 힘 구간에서 순정처럼 일찍 양보 — 켬.** 순정 LFA 는 직선에서 원시 토크 약 80 Nm 부터 이득을 낮춘다(80–120 / –160 / –200 / –250 / –300 Nm 에서 0.91 / 0.75 / 0.71 / 0.65 / 0.63, 누름 판정 순간 0.12); op 는 약 250 Nm 까지 0.98 을 유지하다 판정에서야 내렸다(0.73). 송신 이득에 상한 interp(원시 |토크|, [80, 400], [1.0, 0.2]) — 프레임당 0.014 로 내려가고, 손이 있는 동안에는 0.7 s 유지 뒤 0.004 로만 오름(손 얹음+노면 톱니질 방지). 손을 떼면(80 Nm 미만 0.2 s) 또는 누른 뒤 놓으면(Phase 104 놓음) 0.04 로 복귀. 조건: ACC, 30 km/h 이상, 깜빡이 없음, op 요청 직선(|곡률| ≤ 0.8e-3, 핸들 약 2°). 원시 토크 사용(직선 손 뗌 p99 79 Nm). 기존 이득과의 최소값이라 권한은 절대 늘지 않음. 재생 b0–bf 303 만 프레임: HEAD 보다 이득 큰 프레임 0, 엄격 프레임 이득·힘 증가 0, 손 뗌 프레임 동일. 직선 이득(p50) 120–160 / 160–200 / 200–250 Nm 0.98 / 0.98 / 0.95 → 0.88 / 0.85 / 0.78, 판정 0.1 s 전 0.92 → 0.65, 가벼운 손 이득 반전 분당 89 → 79. 폐루프 손 얹음 360 칸: 떨림 −0.7 %, 반전 −35 %, +5 % 초과 3 칸(누름 뒤 무거운 손 108 칸: 3 칸, 0.05° 무효 변경 기준선 6 칸). 손 얹음 시 정적 핸들 처짐 최대 +0.39°(순정과 같은 방향의 양보). Kill: `EARLY_YIELD = False`. 테스트 test_phase111.py. phase_tests 1291.
* Phase 112 (12-02, t161, 보고서 §144): **깜빡이 차선 변경 동안 양보 유지 — 켬.** 순정은 차선 변경 내내(약 4.5 s) 이득을 0 근처로 두었다가 초당 0.25 로 올린다; op 는 밀고 1.5–2 s 만에(차선을 넘기 전) 0.6–0.9 로 돌아왔다. 깜빡이가 켜진 동안 또는 켜지기 2 s 전 안에 누름(EPS 플래그·driver_pressed)이 있고 30 km/h 이상이면, 깜빡이가 켜진 동안(최대 6 s) 송신 이득 상한을 0 으로(0.05/프레임) 내리고 깜빡이가 꺼지면 초당 0.25 로 올린다. 손을 놓으면(60 Nm 미만 0.5 s; Phase 80c) 바로 끝내고 0.04/프레임으로 돌아와 op 가 마무리(순정 차선 변경 56 건 중 이 기준으로 중간에 끊기는 것 5 건). Phase 104·108 은 깜빡이 중 원래대로 쉬고, 꺼진 뒤에는 이 상한 아래에서 동작. 재생 221 건: 깜빡이 0.5–2.5 s 이득 0.13–0.39 → 0.00, 꺼진 뒤 원래로 복귀 p50 1.6 s / 최대 3.9 s, 엄격 프레임 증가 0. Kill: `LC_HOLD = False`. 테스트 test_phase112.py.
* 문서 (12-04): STEERING_RULES.md 에 '6. 와이퍼가 켜졌을 때 — 비·눈 등' 추가 — 와이퍼 모드(Phase 37a·37c, 판단 기준은 비가 아니라 앞 와이퍼 스위치)의 켜짐·꺼짐 조건, 놓은 뒤 회복 속도·저크 상한·양보 시작 토크 비교, 104·108 에는 적용되지 않는다는 주의, 눈길 로그 없음. 이후 장 번호 하나씩 밀림. 코드 변경 없음.
* Phase 115 (12-02, t166, 보고서 §147): **차선이 흐린 커브에서 운전자가 op 반대로 잡고 있으면 송신 각도를 핸들 쪽으로 — 켬.** c0 07:53:55–07:54:02(45–49 km/h 좌커브, ACC): 운전자가 좌로 517 Nm 밀고 이어 우로 −600 Nm 로 핸들 −25° → 모델 계획이 차 자세를 따라 다시 차선 쪽(요청 +20…+25°)으로 돌아왔고, 운전자는 −200…−320 Nm(강하게 잡음 기준 아래)로 2.5 s 버팀; 이득 0.1↔0.8 반복, Lane Lines Lost, 크루즈 취소. 원인은 섞기·래치·차선 항이 아니라 **모델 계획 자체**(로그 곡률 = 재생 곡률). 6g 섞기는 Phase 57 커브 신뢰로 꺼짐, Phase 41 상한은 커브에서 30 °/s 라 통과, 소실 유지는 회전 출구(56a)로 막혔다가 1 프레임 뒤 56c 역토크 해제, 카컨트롤러는 손 간격 6° 상한만 작동. 로그(b0–c3) 같은 유형 166 건(모델 계획 84 %). 변경: 차선이 흐리고(lane_min < 0.5, 1 s 유지) 손이 op 반대쪽으로 잡음 구간(원시 |토크| ≥ 120 Nm, 강하게 잡음 아님, 30 km/h 이상에서 시작)에서 버티면, 송신 각도가 핸들 쪽으로는 자유롭게 오지만 멀어지지는 못하고 허용 간격이 10 °/s 로 2° 까지 좁아짐; 손이 떠나면(80 Nm 미만 0.3 s, 차선 복귀, 강하게 잡음, 25 km/h 미만) 10 °/s 로 다시 넓어짐. Phase 106 과 같은 `pressFadeDeg` 경로(둘 중 큰 쪽) — controlsd 요청·상태·이득 경로는 그대로, 송신 각도만 핸들 쪽으로(넘지 않음). HOD 미사용. 카컨트롤러 재생 b0–b6+c0: 엄격 프레임 이득·힘 증가 0, c0 다툼 구간 힘 평균 1.92 → 0.08, 최대 6.66 → 1.20, 송신 각도가 바뀐 프레임 1.08 %(그 프레임 힘 1.02 → 0.33). 시뮬은 운전자 토크가 없어 C1–C6 동일(C6 48/48). 제외: 요청 자체를 controlsd 에서 자르기(카컨트롤러 이득 상승으로 엄격 위반), 소실 유지 확장(엄격 위반·해제 때 14° 계단), Phase 57 커브 신뢰 제거(효과 없음). 위험: 커브에서 손을 120 Nm 이상 얹어만 둔 경우에도 op 가 덜 도움(힘은 줄어드는 방향). Kill: `HAND_LANE_GAP = False`. 테스트 test_phase115.py(17 개). phase_tests 1327.
* Phase 116 (12-02, t167, 보고서 §146): **도로에서 걸린 오래된 주차 모드는 곧은 주행으로 해제 — 켬.** c0 07:36:59 정체 대기열(앞차 2–5 m)에서 핸들 −330° 로 주차 모드가 다시 걸렸다. MADS 는 07:34:11 부터 켜져 있어 켬 동작이 없었고(Phase 103 미적용), 6 분 정차 뒤 차선 없는 도로(차선 ≤ 0.38, 20–28 km/h)에서 조향이 12.8 s(07:43:19–32)와 5.5 s(07:44:20–26) 대기했다. 도로를 달린 뒤 걸린 주차 모드(출발이 아닌 도중·도착)는 핸들 90° 미만이 60 s 이어진 상태에서 20 km/h 이상, 핸들 30° 이내, 요청 10° 이내가 3 s 이어지면 차선과 관계없이 꺼진다. 출발 때의 주차 모드에는 적용하지 않는다. 로그 재현(b0–bf·c0·c3): c0 678.9 → 617.1 s(첫 대기 12.8 → 4.4 s, 둘째 대기 없음), b2 2545.0 → 2544.5 s(차선 있는 도로), 나머지 모두 같음. 주차장 안에서 20 km/h 3 s 직진 직전 '핸들 90° 미만' 시간은 최대 19 s(bc 출발), 도로에서 걸린 것은 12.5 s(b0 도착)로 60 s 에 못 미침. 실제 카컨트롤러 재생: 주차 모드가 달라진 구간 밖 변화 0, 누름 기준 그대로. 속도만 보는 해제(18–22 km/h 3 s)는 여러 출발·도착 주차장 안에서 풀려 제외, MADS 를 시동부터 '켬'으로 보는 안은 c0 에서 효과 없음. Kill: `PARKING_V2_STALE_FRAMES = 0`. 테스트 test_phase116.py(8 개). phase_tests 1310.
* Phase 114 (12-02, t165, 보고서 §145): **차선 변경 양보 유지(112)가 교차로 회전에서는 걸리지 않음 — 켬.** c3 19:14:39 교차로 좌회전(깜빡이 24 km/h, 핸들 128°, 누른 채 30 km/h 통과) 뒤 40 km/h 우커브에서 이득이 3 s 동안 0.06–0.56 으로 남아 −404 Nm 로 잡음; 전 경로 237 회 중 41 회(17 %)가 교차로 회전. 깜빡이가 30 km/h 이상에서 켜졌고 걸기 직전 3 s 동안 |핸들| < 30° 일 때만 유지. 누르는 중(누름 신호·운전자 누름·원시 |토크| ≥ 120 Nm 상승/유지)에는 이득을 기존 112 값 이하로 제한하고, 그 밖에서는 이 제한이 0.04/프레임으로 풀림. 재생 16 경로(b0–bf, c0, c3): 회전 41 → 0, 차선 변경 196 → 191(5 건 상실 — 모두 직전 3 s 에 핸들 30–112°), 엄격 프레임 이득·힘 증가 0, 송신 각도 변화 0, c3 19:14:38 이득 0.37–0.56 → 0.58–0.96, 차선 변경 이득 곡선(깜빡이 기준) 중앙값 동일. Kill: `LC_HOLD_TURN_GATE = False`. 테스트 test_phase114.py(11 개). phase_tests 1302.
* Phase 113 (12-02, t162, 보고서 §144): **차선 신뢰도(Blendful 방식) — 반영 안 함.** 차선 확률 × 표준편차 계수로 신뢰도를 만들고, 흐려지는 차선은 0, 신뢰도는 즉시 내리고 1.5 초에 걸쳐 올리며 차선 보정은 0 쪽으로 빠르게(2.0 m/s²/s)·멀어지는 쪽 느리게(0.5) 바꾸는 덧씌우기. 재생(b0–b6, 35 km/h 이상 차선 소실 73 건): 나중 운전자 교정과 반대 방향 10 → 7 건, 1.5 초 뒤 절반 이상 남음 12 → 6, 정상 직선·커브 변화 없음. 폐루프 시뮬 커브 중 차선 소실에서 이탈 +0.7–6.5 cm, 명령 계단 +88–130 % 로 불합격 — 효과를 낸 부분(느린 복귀·빠른 놓기)이 바로 실패 원인, 나머지(표준편차 가중·흐려짐 감지)는 73 건 중 변화 0. 시도 코드는 보관(/home/user/dl/z/t162/best.diff), 저장소에는 넣지 않음.
* Phase 109 (12-02, t160, 보고서 §143): **상위 위생 묶음 — 켬.** (1) MDPS 각도 인터페이스 고장 읽기: 상위(opendbc carstate.py:261)처럼 MDPS_ADAS_AciFltSig_Lv2(0xEA 비트 148–150) ≠ 0 을 steerFaultTemporary 로 읽음(이식 때 빠졌던 것). 주행 중(정차 아님, 1 m/s 이상) 5 프레임(50 ms) 연속일 때만 — 시동·주차·정차에서는 켜지지 않음. 원본 로그 1009 세그먼트(29 경로, 시동 세그먼트 29 개, MDPS 597 만 프레임) 전부 0. 실제 고장이면 기존 'Steering Assist Temporarily Unavailable'(소프트 해제) — 새 경고 아님. (2) panda 7b80be39: 레지스터 맵 범위 밖 쓰기 수정(REGISTER_MAP_SIZE 0x400, 해시 마스크 SIZE−1). 호스트 ASan 확인(이전 overflow → 수정 후 정상), 펌웨어 빌드는 여기 툴체인이 없어 미확인. (3) 안전: MADS 상태를 RX 프레임당 1 회 갱신(3b4d6af8), (재)켜기 요청 때 MADS 하트비트 불일치 횟수 초기화(878f2a6f/66b40028) — 우리 차 동작은 같고 위생 수정. i6n 하트비트 재요청 그대로. (4) selfdrived 과도 작동 오탐 수정(9ada6b94a): 횡 판정에 곡률이 요레이트와 같은 방향·크기여야 하고 paramsd 유효 필요, 종 판정 1 초 대기. 끄기: `ACI_FAULT_READ = False`(values.py), `EXCESSIVE_ACT_AGREE = False`(helpers.py). 테스트 test_phase109.py(17 개).
* Phase 110 (12-02, t160, 보고서 §143): **LaneTurnDesire 점검 — 코드 기본값 꺼짐 유지(동작 변경 없음).** 깜빡이 하나 + 그쪽 BSM 없음 + min(LaneTurnValue, 20 mph) 미만이면 매 프레임 모델에 회전 의도를 넣음(히스테리시스·교차로 판단 없음). 20 mph 미만에서는 차선 변경이 시작되지 않으므로 32 km/h 미만에서 차선 변경용 깜빡이도 '회전'으로 들어감. 기록된 모든 경로(97–bf)가 이미 차량 설정 LaneTurnDesire=1/20 으로 주행: op 조향 중 32 km/h 미만 깜빡이 28 회 중 17 회가 차선 변경형(방향 변화 25° 미만, 전부 앞차 있음) — 모델 회전 의도 82 %, 핸들이 깜빡이 쪽 30° 이상 35 %(32–50 km/h 차선 변경 5 %), 예: ba 1586 s 28 km/h 0.57 초에 58°, 운전자 0.8 초 반대로 버팀. 검증 가능한 게이트가 없어 켜지 않음 — 차량 설정 'Use Lane Turn Desires' 끄기 권장. 테스트 test_phase110.py(6 개, 현재 동작 고정).
* 분석 (12-02, t160): `mode_split.py` 에 차선 변경 구간 제외 지표 추가(깜빡이 −3…+6 초, 순정 카메라 차선 넘기 8 초 전). ACC 직선 30 km/h 이상, 차선 변경 제외 잡기 시작: op 14 / 100.1 분 = 0.14/분, 순정 1 / 46.1 분 = 0.02/분.
* 문서 (12-02): STEERING_RULES.md 에 '2. 조향 목표를 만드는 방법' 추가 — 주행 모델과 읽는 시점(계획 약 0.39 초 앞, 고속 ±0.3 초 평균), 양쪽 차선 중앙 추종(2.0 초 앞 12–80 m), 직선 치우침 적분, 차선 맞춤(1 초 앞 15–45 m 2 차식, 1.5 초 앞 목표), 회피 시 보정 풀기, 코너 미리 돌기(앞 2.5 초), 차선이 흐리거나 사라질 때(6g·39·80b), 송신 직전 안전 제한. 코드 변경 없음.
* 분석 (12-02, 보고서 §142): WK2 이월 후보 5 가지 검토 — 조향 변경 없음. ACC / MADS 단독 분리 분석 도구 `tools/i6nv3_bench/mode_split.py` 추가. 앞보기 연장·탈출 미리 풀기·차선 중앙 적분 시작값·잡을 때 남은 보정 모두 이 차 로그로는 근거 없음.
* 문서 (12-02): **`tools/i6nv3_bench/STEERING_RULES.md` 추가** — 조향 원칙, 손 상태(손 뗌·손 얹음·잡음·강하게 잡음·놓음)별 반응, 속도·도로 상황별 반응, 주차 모드 켜짐·꺼짐, 대기 사유와 화면 표시, 끄는 스위치를 표로 정리. 이후 조향 동작이 바뀌면 이 CHANGELOG 와 함께 같은 커밋에서 갱신한다. 코드 변경 없음.
* Phase 108 (12-01, t155): **코너에서 운전자가 op 계획과 같은 각도로 잡고 있다가 놓으면 바로 넘겨받음(맞춘 인계).** 원인(HEAD 개루프 재생, 각도 일치 정상 커브 놓음 41 회, 이득 0.6 도달 전 908 프레임): 평상 이득 상승 속도가 조향 오차에 비례(|오차| 0.5° 미만 0.004/프레임, 0.5–1.5° 에서 0.04 까지, 잡은 뒤 2° 이상은 다시 0.004) — 각도가 맞을수록 오차가 작아 이득이 천천히 오르고 핸들이 풀려 오차가 생겨야 단단해짐(오차 제한 47 %, 37a 상한 0.04/프레임 31 %, 손 토크 양보 13 %, 97/98 하강 잔여 8 %); 놓는 순간 이득은 중앙 0.14–0.18. Phase 104 선행 복귀는 요청이 송신각과 0.5° 넘게 다를 때만 시작해 이 경우를 다루지 않음. **동작:** Phase 104 의 놓음 판정(누름 신호·운전자 누름·깜빡이 없음, 원 토크 120 Nm 미만 또는 280 Nm 아래에서 떨어지는 중, 3 프레임)이 되는 프레임에 한 번 판정 — 손이 마지막으로 잡고 있던 핸들 각도와 op 요청 차이가 속도별 띠(40 km/h 이하 2.5°, 100 km/h 1.5°) 안이고, 지금 핸들도 그 2 배 안, 송신각-핸들도 띠 안, |요청| ≥ 3°(직선 근처 제외), 15 km/h 이상이면 보내는 이득만 손 뗌 수준(Phase 104 와 같은 목표)으로 최대 0.12/프레임(남은 차이의 1/3 씩, 부드럽게 접근)으로 올림. 목표가 내려가면 0.04/프레임으로 내려감. 토크 지도는 Phase 104 와 같음(120 Nm 이하 전부, 280 Nm 평상). 송신 각도·평상 경로 상태는 전혀 바꾸지 않는 메시지 이득 덧씌우기; 놓음이 아닌 프레임(누름 신호·운전자 누름·120 Nm 이상 상승/정지·깜빡이)·비활성·순정 LFA 대역·거부 프레임이면 같은 프레임에 평상 이득으로; 평상 이득이 따라잡으면 끝. 누름 1 회당 1 번(토크만으로 끝나면 다시 무장하지 않음). 누름 문턱(350/280/5)·HOD·모니터링 그대로. **재생(실제 카컨트롤러 개루프, b0–bf 303 만 프레임):** 엄격 프레임(누름 신호·운전자 누름·120 Nm 이상 비하강) 58 만 2,496 개에서 이득·힘(이득 × |송신 − 핸들|)이 HEAD 보다 큰 프레임 0(±0.1° 요청 기준선 23,892 / 28,270·힘 50,467 / 90,551), 송신각 차이 0 프레임, HEAD 보다 낮은 프레임 0; 바뀐 프레임 2,128 개 전부 놓음 프레임에서 위쪽. 인계 142 회(15–76 km/h p10–p90 27–76): 이득 0.6 도달 p50/p90 0.175/0.527 → 0.04/0.364 s, 0.1 s 뒤 이득 중앙 0.38 → 0.71; 1 s 이내 다시 잡음 121 회 전부 같은 프레임에 HEAD 이득; 프레임당 이득 상승 최대 0.12(HEAD 0.04), 따라잡아 끝날 때 하강 최대 0.036. 각도 일치(<2°) 정상 커브 놓음 13 회: 0.6 도달 0.215 → 0.085 s; 2–5°·5° 초과는 거의 그대로(띠 밖); 코너 아닌 놓음 282 회 중 12 회만 바뀜(요청 3–5°, 위쪽만). **폐루프 시뮬(실제 카컨트롤러 + MDPS·복원 토크 장난감 모델, 50–110 km/h):** 각도 일치 놓음에서 핸들 풀림 −30–40 %(예 70 km/h 2.6 → 1.6°), 1 s 바깥 밀림 3–8 cm 감소(90 km/h 3.7 → −0.1 cm), 이득 0.6 도달 0.27–0.34 → 0.06–0.07 s; 불일치(±4°)는 동일. 복원 토크가 큰 모델의 50 km/h 는 판정 전에 핸들이 띠를 벗어나 효과가 작음. 실차 미확인. 기본값: `MATCH_HANDOVER = True`, `MATCH_HANDOVER_DEG_V = [2.5, 1.5]`(40/100 km/h), `MATCH_HANDOVER_MIN_DEG = 3.0`, `MATCH_HANDOVER_MIN_KPH = 15.0`, `MATCH_HANDOVER_RATE = 0.12`. `FAST_RETURN = False` 면 놓음 판정이 없어 같이 꺼짐. Kill: `MATCH_HANDOVER = False`(HEAD 와 비트 동일, 테스트). 테스트 `phase_tests/test_phase108.py`(23 개), test_phase89 는 MATCH_HANDOVER 끈 상태로 고정.
* Phase 107 (12-01, 보고서 §140): **코너 진입 예비 조향·핸들 단단하게 — 107a·c·d 켬(사용자 결정 12-01), 107b 꺼짐.** 107a 진입 예비 조향: controlsd 가 모델 계획의 앞 2.5 s 곡률에서 다가오는 커브의 크기·시작 시점을 찾아 시작 1.4–0.6 s 전부터 S 자 가중으로 다가올 곡률의 최대 25 %(핸들 1.0° 상한)를 더하고, 모델 요청이 올라오면 같은 만큼 빠진다(정상 커브에서 0). 107b 탈출 예비 풀기(최대 15 %, 1.6–0.8 s 전). 107c 커브 전 핸들 단단하게: `CarControlSP.cornerAhead`(@10) 로 손 뗀 상태(누름 신호·운전자 누름·토크 120 Nm 이상·1 s 이내 손·잡은 뒤·Phase 104·깜빡이 없음, 30 km/h 이상)에서만 기존 손 뗌 오차 증폭 상한까지 이득을 미리 올림. 107d 두 단 0.12 s 저크 제한. 예비 조향 가산량을 `cornerAheadAddDeg`(@11) 로 보내 카컨트롤러가 이득을 가산 없는 명령으로 계산(`ANT_GAIN_SHADOW`). 결과(시뮬·로그): 핸들 움직임 시작이 커브보다 +0.2–0.5 s 빨라짐(로그 중앙 +0.28 s), 진입 머뭇거림 0.29 → 0.10°, 직선·마진·정상 커브 변화 없음; 대가 진입 직후 안쪽 +1–2 cm(50–90 km/h), 100 km/h 탈출 바깥 +3 cm. 107b 는 시뮬에서 탈출을 4–6 cm 바깥으로 밀어 실패. 꺼진 이유: 개루프 재생에서 누름·강한 토크 프레임 중 이득이 평상보다 높은 프레임이 2,454 개(누름 신호 70) 남음 — 요청을 0.1° 만 바꿔도 16,555–20,312 개가 나오는 재생 특성(기존 이득 회복 로직의 반응)이지만 사용자가 '새 기능이 누르는 중 직접 권한을 올리지 않음'을 기준으로 켜기로 결정. 기본값: `ANT_PRETURN = True`, `ANT_UNWIND = False`, `ANT_FIRM = True`, `ANT_JERK = True`, `P.ANT_FIRM = True`, `P.ANT_GAIN_SHADOW = True` — Kill: `ANT_PRETURN = False`(107a 꺼짐이면 107c 도 동작 없음, Phase 106 과 동일). 테스트 `phase_tests/test_phase107.py`(28 개).
* Phase 106 (12-01, 보고서 §140): **누르는 중에는 모델 곡률만 — 차선 보정은 송신 각도에서만 뺀다.** 운전자가 누르는 동안(누름 신호·운전자 누름) 차선 중앙·차선 맞춤·진입 예고 등 모델 위에 더한 보정을 0.3 s 에 걸쳐 빼고 놓으면 0.4 s 에 걸쳐 되돌린다(smoothstep). 빼는 양은 요청과 핸들 사이로만(핸들 쪽으로만, 넘지 않음). controlsd 의 요청(actuators.steeringAngleDeg)은 그대로 두고 빼는 양을 `CarControlSP.pressFadeDeg`(@12) 로 보내, 카컨트롤러는 이득·플래그·Phase 104 선행 복귀를 전부 기존 요청으로 계산하고 송신 각도만 그만큼 핸들 쪽으로 옮긴다; 판다 허용치 때문에 옮긴 각도가 핸들을 못 따라가는 고속 프레임은 힘이 같아지도록 이득만 낮춤. 재생(b0–b6 200 만 프레임): 누름·강한 토크 36 만 4 천 프레임에서 이득·힘(이득 × |송신 − 핸들|)이 평상보다 큰 프레임 0, 이득 상태·요청·플래그 차이 0, 최대 송신 이동 1.4°. 누르는 중 빠지는 양 p90 0.28° / 최대 1.42°(차선 항의 44 %, 나머지는 이미 핸들 쪽). Kill: `PRESS_MODEL_ONLY = False`(controlsd), `PRESS_FADE_WIRE = False`(values.py). 테스트 `phase_tests/test_phase106.py`(22 개).
* Phase 105 (12-01, 보고서 §140): **손을 얹은 동안 학습 멈춤.** 손을 얹고 있어도 계속 배우던 두 상태 — 차선 중앙 적분(직선 치우침, Phase 77/79)과 '평소 위치' 평균(Phase 83) — 을 손이 있는 동안 그대로 멈추고 손을 뗀 뒤 0.3 s 부터 다시 배운다. 손 = 누름 신호, 운전자 누름, 유지 토크를 뺀 운전자 토크 ≥ 60 Nm, HOD 1–4(유효할 때). HOD 는 학습 멈춤에만 쓰고 조향에는 쓰지 않음(테스트). 카컨트롤러가 누름·토크 비트를, card 가 HOD 비트를 `carStateSP.handFlags`(@5) 로 보낸다. 재생(b0–b6, 30 km/h 이상): 손 얹은 동안 적분 흐름 0.31–1.02 °/분 → 0, 놓을 때 배운 값 튐 최대 0.106 → 0.002°, 평소 위치 변화 최대 0.24 → 0.007 m. 학습이 멈추는 시간 14 %(HOD 있는 bc/bf 24–31 %) — 도로 기울기 학습이 조금 느려짐; 누르는 중 적분은 0 쪽으로 빠지지 않고 유지. Kill: `LEARN_FREEZE_HANDS = False`(HOD 만: `LEARN_FREEZE_HOD = False`). 테스트 `phase_tests/test_phase105.py`(12 개).
* Phase 104 (12-01, 루트 b0–bf 177 회 깨끗한 놓음, 보고서 §139): **핸들을 놓자마자 조향 복귀.** 누름 신호가 꺼지고 토크가 120 Nm 아래이거나 120–280 Nm 에서 계속 떨어지는 중(10 프레임 평균 30 Nm 이상 하강 + 3 프레임 전보다 10 Nm 이상 낮음이 5 프레임 연속)이면 3 프레임 뒤 '선행 복귀'를 시작 — 송신 각도가 마지막 송신값에서 요청으로 50 °/s·500 °/s² 이내로 따라가고, 이득은 토크 지도(120 Nm 이하 손 뗌 수준, 280 Nm 에서 평상 이득, 사이 선형)로 0.02/프레임씩 오른다(송신 이득 상승 0.04/프레임 상한 유지). 다시 잡으면(누름 신호·운전자 누름·토크 상승 또는 120 Nm 이상 정지·깜빡이) 같은 프레임에 끝내고, 송신 각도가 평상 경로로 돌아올 때까지 이득을 '평상 경로와 같은 힘(이득 × |송신 − 핸들|)' 이하로 낮춘 뒤 0.04/프레임으로 회복. 기준점·재기준·손 간격 제한·저속 파지 유지 등 기존 상태는 건드리지 않는 덧씌우기. 원칙 변경(사용자 승인): 누름 신호가 꺼진 뒤 120–280 Nm 에서 떨어지는 중인 프레임에 한해 평상보다 높은 이득 허용. 실제 카컨트롤러 개루프 재생 303 만 프레임: 누름 신호·운전자 누름·120 Nm 이상 상승/정지 프레임 58 만 2 천 개에서 이득·힘이 평상보다 큰 프레임 0, 이득 상승 최대 0.04/프레임, 송신 각도 변화 최대 60 °/s. 놓은 뒤(p50/p90): 이득 0.3 도달 0.29/0.87 → 0.22/0.80 s, 0.6 도달 0.43/1.31 → 0.34/1.24 s, 요청 2° 이내 0.29/2.21 → 0.24/1.92 s; 차이 3° 이상인 경우 0.6 도달 0.63 → 0.46 s, 잡은 뒤 넘겨받기 구간 0.57 → 0.23 s, 손 간격 제한 1.79 → 0.80 s, 20–40 km/h 0.38 → 0.20 s. 저속 파지 유지·시나리오 조건 구간은 그대로. 위험: 선행 복귀 1,358 회 중 313 회가 op 자신의 당김(120 Nm 이상 상승)으로 스스로 취소되어 이득이 잠깐 낮아짐(중앙 0.41). 실차 미확인. Kill: `FAST_RETURN = False`. 테스트 `phase_tests/test_phase104.py`(12 개), test_phase89 는 FAST_RETURN 끈 상태로 고정.
* Phase 103 (12-01, 루트 bc·bf, 사용자 영상 확인, 보고서 §138): **운전자가 켠 주차 래치는 흐린 차선 도로에서 해제.** bc 07:38:44 정체 교차로 진입 직전 핸들 300° 이상(골목 우회전)으로 걸린 래치가 크루즈 켬(4 km/h)→브레이크 뒤 철도 건널목(차선 없음)을 지나 363 s 동안 조향을 막았다. 래치 중 크루즈·MADS 를 켰거나(래치가 걸리기 10 s 전까지의 켬 포함 — bf 순서) 한 래치는 차선 ≥ 0.3, 10–30 km/h, 핸들 30° 이내, 요청 10° 이내가 1 s 이어지면 해제(기존: 차선 ≥ 0.5 3 s 또는 30 km/h 3 s). 운전자가 켜지 않은 래치(도착 등, MADS 가 미리 켜져 있던 경우)는 그대로. 로그 재현: bc 536.7 → 453 s, bf 주차장 나선 구간 유지(10 km/h 이상에서 차선 ≤ 0.08) 뒤 출구 211.9 s(기존 214), b3 218 → 122 s, b7 618 → 188 s. 차선 대신 앞차 추종을 조건으로 하면 bf 주차장 안(163 s)에서 풀려 제외. 래치가 켬 뒤 10 s 안에 걸려도 'Steering Paused / Parking Mode' 안내 1 회(101c 확장). Kill: `PARKING_V2_ENGAGED_FRAMES = 0`, `PAUSED_PROMPT_ENGAGE_PRE_S = 0`. 테스트 test_phase101.py 에 10 개 추가(101b 테스트는 103 을 끄고 검사).
* Phase 102 (12-01, 보고서 §137): **조향 대기 상태 상시 표시.** 조향이 켜져 있는데 요청이 대기(passive)인 동안 화면에 소리 없는 한 줄 상태를 계속 띄운다 — 'Steering Paused: <사유>'(카메라 신호 끊김·LFA 고장·후진·주차 모드·저속·급커브·허가 대기), 주차 모드는 'Resumes at 30 km/h for 3 s or on marked lanes', 저속은 'Resumes when moving on' 를 둘째 줄에. 운전자 조작에 따른 사유(각도 양보 5·저속 파지 6·핸들 앞지름 10)는 표시하지 않음. 1 s 지속 뒤 표시(저속 사유는 5 km/h 이상에서 2 s), 대기가 풀리면 0.5 s 뒤 사라짐. 우선순위 최하위 — 다른 경고가 있으면 그것이 보인다. 대기 진입 시 알림음 1 회(Phase 75o/101c)는 그대로. 표시만 하며 차량의 손 감지·운전자 주의 경고에는 관여하지 않는다. 새 이벤트 `lateralPausedStatus`(custom.capnp @29). Kill: `PAUSED_STATUS = False`(lateral_info). 테스트 `phase_tests/test_phase101.py` 에 12 개 추가.
* Phase 101 (12-01, 루트 b0–b7·ba, 보고서 §137): **출발 직후 주차 래치.** 첫 출발에서 크루즈를 눌렀다 브레이크를 밟으면 조향이 켜지지 않던 증상 — Phase 76 주차 래치가 MADS·판다·게이트웨이 모두 정상인 채 요청만 대기로 붙잡았다(P 출발 b2·b5·b7: 운전자 켜기 뒤 15–551 s, 'GPS 미수신'만으로 걸린 냉시동 b0·b1·b3·ba: 174–239 s). **101a** 'GPS 미수신' 주차 신호는 시작 후 300 m 이내에서만 유효하고, 그것만으로 걸린 래치(P·R·핸들 300° 없음)는 300 m 를 지나면 풀린다 — 로그상 해제 174–239 s → 84–121 s. Kill: `PARKING_V2_GPS_SIG_MAX_M = 0`. **101b** 래치 중 운전자가 크루즈나 MADS 를 켜면 10 s 동안 차선 해제 조건(차선 ≥ 0.5, 15 km/h 이상, 핸들 30° 이내, 요청 10° 이내)을 3 s → 0.3 s 로 줄인다. 브레이크로 크루즈가 취소돼도 창은 유지, 차선 없는 곳에서는 여전히 풀리지 않음(81a 의 a9 주차장 사례). 로그의 세 P 출발에서는 켜기 직후 10 s 안에 차선 확률이 0.36 이하라 해제되지 않았다 — 표시가 있는 도로에서만 효과. Kill: `PARKING_V2_ENGAGE_WINDOW_FRAMES = 0`. **101c** 래치 중 켜기가 있으면 1 s 뒤에도 래치가 남아 있을 때 'Steering Paused / Parking Mode' 안내를 속도·크루즈 상태와 관계없이 한 번 띄운다(b7 은 안내 없이 551 s). Kill: `PAUSED_PROMPT_ON_ENGAGE = False`(lateral_info). 테스트 `phase_tests/test_phase101.py`(20 개), test_phase75b·76 의 안내 시점 1.5 → 1.0 s 반영. 정정: 12-01 '순정 명령 처리' 비교의 속도 조건이 km/h 단위를 m/s 로 잘못 나눠 ≥ 19 km/h 였다 — ≥ 70 km/h 로 다시 계산해도 결론 같음(순정 카메라 명령 1–5 Hz 0.077–0.084°, op 송신 0.081–0.117°, 바퀴 순정 0.050–0.069° 대 op 0.048–0.072°).
* Phase 100 (12-01, 루트 b0–b6 + 순정 9b·9f, 보고서 §136): **모델 계획 구간 평균 + 고속 무시 구간 0.10°.** 명령 1–5 Hz 잔떨림의 약 80 %·방향 바뀜의 약 82 % 가 모델 재계획 출렁임. 70→80 km/h 에서 모델 액션을 action_t ±0.3 s 5 점 평균(상태 없음, 0.1–0.2 Hz 위상 ≈ 0)으로 서서히 바꾸고, 같은 구간에서 명령 무시 구간 0.15°→0.10°. 70 km/h 이하는 그대로, 핸들 누름 중에는 둘 다 꺼짐(0.15° 유지·단일점 액션). 시뮬(80–120 km/h): 바퀴 1–5 Hz −13 %, 0.2–1 Hz −3.5 %, 지연 여유 +0.02–0.03 s, 흩어짐 −1 %, 고속 커브 탈출 +2.1 cm·90 km/h 차선 끊김 소폭 악화(기준표 C4·C6 미달, 사용자 결정으로 켬, 실주행 측정으로 보정 예정). 지연 여유 확보안(계획 앞 읽기·앞당김·모터 이득·보간)과 강한 루프 C1–C3, 출렁임 감소 후보(EMA·추적 필터·노치 등), 속도·선행차·커브·차선 상태별 최적화는 모두 기준 미달(§136). Kill: `PLAN_WIN_HALF_S = 0.0`(drive_helpers), `CMD_HYSTERESIS_SPEEDS_MS/V = [7,12]/[0.50,0.15]`. 테스트 `phase_tests/test_phase100.py`(19 개), test_phase89·91 보정.
* Phase 99 (12-01, 루트 b4·b7·ba·bb + 순정 9b·9f, 보고서 §135.9): **차량 정전식 파지 감지(HOD) 읽기, 입력만.** HOD_FD_01 은 DBC 의 0x2AF 가 아니라 ECAN(버스 1) 0x208 에 200 ms 로 온다(16 바이트, CRC 정상 70,327/70,327, 카운터 2 씩 증가). HOD_Dir_Status 0 손 뗌 / 1 가볍게 닿음 / 3 쥠 / 4 세게 쥠. `CarState.hod_state`(-1 = 미수신·1.5 s 지남·스위치 꺼짐)로 읽고 canValid 에는 관여하지 않는다. 송신·위조·응답 없음, 아직 아무 로직도 쓰지 않음(조향 동작 변화 없음). 추출기 v10 에 'hod' 배열 추가. 검증: 노면 충격에는 반응 없음, 150 Nm 미만 가벼운 터치 검출, 손 없이 |토크| ≥ 100 Nm 프레임 5,912(노면·op 반동). 순정 LFA 의 손 뗌 경고는 HOD 0 이 12 s 이어지면 뜨고 가벼운 터치 0.1 s 에 해제(§47 의 약 20 s 추정 정정). 손 얹음과 실제 조작은 둘 다 대부분 '쥠(3)'으로 읽혀 구별되지 않는다 — HOD 로 막은 양보 후보(약한 조작·누름 직후)는 손 얹음 폐루프 시험에서 이전과 같이 탈락. Kill: `HOD_PARSE = False`. 테스트 `phase_tests/test_phase99.py`(6 개), `test_phase75_extract.py` v10.
* Phase 98 (12-01, 루트 b0–bb 재생, 보고서 §135.8): **눌림 시작을 원 토크로 앞당김**(carcontroller, Phase 97 보조). EPS 눌림 플래그는 원 컬럼 토크가 350 을 넘은 뒤 5 프레임 뒤에 서고, MDPS 는 우리가 보낸 게인을 3–5 프레임 늦게 받으므로 Phase 97 하강이 시작될 때 운전자는 이미 약 430 Nm 로 밀고 받는 게인은 0.6–0.8 이다. 켜면 원 |토크| ≥ `ACIGAIN_PRESS_RAW_NM`(350, 플래그와 같은 값)이 `ACIGAIN_PRESS_RAW_FRAMES` 프레임 이어질 때도 Phase 97 하강을 쓴다. steeringPressed·임계(350/280/5)·HOD·DM·양보 목표·기준 게인(aci_gain_ref, Phase 85 근거)·송신각·활성 비트는 그대로이고 게인을 낮추기만 한다. 재생(실제 CarController 개루프, 10 루트, 후보값 2): HEAD 보다 높은 프레임 0, 송신각·활성 차이 0; 플래그 프레임에서 보낸 게인 p50/p90 0.44/0.78→0.15/0.46, MDPS 가 받는 게인(3–4 프레임 지연 감안) 약 0.59→0.43, 눌림 첫 0.3 s 평균 0.12→0.09. 플래그 없는 짧은 350 Nm 이상 밀기(10 Hz 토크 진동 포함) 약 40 회에서 몇 프레임 게인이 0.07–0.28 낮아진다. **켬으로 넣음(`ACIGAIN_PRESS_RAW_FRAMES = 2`, 소유자 결정), Kill 0 = 비트 동일.** 테스트 `phase_tests/test_phase98.py`(6 개).
* Phase 96d (11-30, 루트 bb = 빌드 8fe8eab94, 보고서 §135.7): **저속 순정 LFA 인계 끔(`LFA_HANDOFF = False`, 소유자 결정).** bb 분석: 순정이 활성으로 조향하는 동안은 깨끗했다(30 km/h 미만 0.4 km 선 넘음 없음, 급교정 0). 문제는 30 km/h 되찾기다 — 순정이 꺼진 뒤에도 차량 제어기가 2–5 s 동안 우리 요청을 넘기지 않고(gw_flags 17, cb_gain→0) 그 사이 아무도 조향하지 않는다. 정지 뒤 출발로 교차로 안에서 30 km/h 를 넘을 때 일어나, bb 운전자 급교정 5 건(되찾기 공백 4, 대기 무전달 1)과 북마크 1097 의 원인이었다. 이 공백은 차량 쪽 동작이라 우리 쪽에서 없앨 수 없다. 96b/96c 코드와 테스트는 그대로 두며 다시 켜면 그 동작이 쓰인다. Phase 97 은 켬 유지.
* Phase 97 (11-30, 루트 b0–b6, 보고서 §134.3·§135.6): **운전자가 누르는 동안 조향 권한(ACI 게인)을 더 빨리 내림**(carcontroller). **켬으로 넣음(`ACIGAIN_PRESS_RATE_DN = 0.10`, 소유자 결정), Kill 0.0 = 비트 동일.** 순정 LFA 는 눌림 플래그가 설 때 게인이 이미 낮다(눌림 게인 p90 0.10–0.13). op 는 눌림 직후 0.3 s 동안 재생 p50 0.15 / p90 0.58 이었다. 눌림 뒤 게인이 프레임당 0.03 씩만 내려가서다(목표값은 이미 하한 근처). 켜면 EPS 눌림 플래그(`steeringPressed`, 350/280 문턱·5 프레임 디바운스 그대로)가 서 있는 동안 하강 속도가 최소 0.10/프레임이다(Phase 42b 밀어내기와 같은 값). 속도 게이트는 없다(80 km/h 이상도 바뀜). 목표값·문턱·핸즈온 감지·운전자 모니터링은 그대로이고, 플래그가 서기 전 프레임은 바뀌지 않는다. **놓은 뒤**: 이 변경이 없었을 때의 게인(`aci_gain_ref`, 같은 함수를 기존 하강 하한으로 한 번 더 계산)을 기존 상승 상한(프레임당 0.04 이하)으로 따라잡고, 그 위로는 오르지 않는다. 따라잡는 값은 0.004 게인 격자로 내림한다(통합 때 추가: 내부 게인이 HEAD 가 만들지 않는 격자 밖 값을 갖지 않고, 한 프레임 상승이 상한을 넘지 않게). **Phase 85 결합 수정**: 바퀴 추월 수동 전환의 '운전자 관여' 근거(`WHEEL_OUTRUN_DRIVER_GAIN` 0.5)는 이제 `aci_gain_ref` 를 읽는다 — 짧은 눌림 뒤 남은 낮은 게인을 운전자로 읽어 노면 충격에 수동 프레임이 생기던 문제(§134.3a, 합성 180 건 중 100 건)가 0 건이 된다. 끄면 `aci_gain_ref` = `aci_gain_last` 라 판정이 종전과 같다. **실제 CarController 개루프 재생**(b0–b6 5.4 h, 199.7 만 프레임, 야간·구 빌드 4240b263, 차는 바뀐 명령에 반응하지 않음): 눌림 중 송신 게인 p90 15–30 km/h 0.38→0.17, 30–55 0.46→0.18, 55–70 0.25→0.16, 70–80 0.36→0.17, 80–90 0.35→0.15, 90+ 0.31→0.14(순정 0.10–0.13). 눌림 직후 0.3 s p50/p90 0.15/0.58→0.08/0.26. 바뀐 프레임 12,850 개(눌림 중 11,674, 놓은 뒤 1,176, 놓은 뒤 3 s 넘어 0), **80 km/h 이상 3,053 개**(눌림 중 2,450, 놓은 뒤 603), 전부 게인을 낮추는 쪽 — 게인이 더 높은 프레임 0, 송신각·활성 비트가 바뀐 프레임 0, `aci_gain_ref` 는 7 주행 모든 프레임에서 끈 값의 게인과 같다. 놓을 때 게인이 낮은 채 시작하는 경우 701 회 중 126 회(최대 0.49), 끈 값으로 돌아오기까지 중앙 5 / p90 17 / 최대 78 프레임(따라잡기 없이는 62 / 165 / 279), 놓은 뒤 게인 부족 적분 12.2 → 1.6 gain·s. 플래그는 섰지만 보정 운전자 토크가 60 미만인 눌림 프레임 333 개에서 게인이 더 낮다(누르는 동안 권한을 덜 주는 쪽). 끄면(0.0) b0–b6 전부 HEAD 와 비트 단위로 같다(송신 게인·내부 게인·송신각·요청·플래그·CAN·상태 다이제스트, 새 상태 `aci_gain_ref` 제외). **한계**: 개루프라 운전자가 더 가벼운 핸들에 어떻게 반응하는지, 차 위치가 어떻게 바뀌는지는 측정하지 않았다(눌림 중 권한만 바뀌므로 폐루프 차로 시뮬로도 운전자 모델 없이는 볼 수 없다). 순정 비교 자료는 다른 날·다른 도로(13735ff9). 남은 p90 약 0.15 는 비보정 눌림의 hands-off 하한 0.15 와 40 km/h 이하 하한 0.08 에서 나오며 바꾸지 않았다. 켜면 Phase 89 골든 트레이스(72 km/h 눌림)의 게인 샘플이 달라진다(송신각은 같음) — 켤 때 그 기준값을 갱신해야 한다. 재생 수치는 격자 내림 전의 형태(b0–b6)이고, 통합본으로 b3·b5 를 다시 돌린 결과 끈 값은 HEAD 기록과 7 개 기록 항목 모두 동일, 켠 값은 게인이 더 높은 프레임 0·송신각/요청/플래그 변화 0·`aci_gain_ref` = 끈 값 게인, 내림 때문에 b3 에서 34 프레임이 최대 0.06 더 낮다(바뀐 프레임 b3 161→164, b5 834→881). 테스트 `phase_tests/test_phase97.py`(10 개: 기본값 꺼짐, 더 빠른 하강·110 km/h, 플래그 없으면 비트 동일, 권한 증가 없음·`aci_gain_ref` = 끈 값 게인, 놓은 뒤 상승 상한, 노면 충격 Phase 85 판정 동일(눌림 8 프레임·지연 14/20 포함 — 근거를 `aci_gain_last` 로 되돌리면 실패), Phase 75e 정지(순정 LFA 활성·횡제어 미허가·거부 프레임) 뒤 기준값 초기화, 스위치 위치, Phase 89 트레이스). 켜고 전체 테스트를 돌리면 실패는 `test_phase89` 골든 트레이스와 `test_off_by_default` 둘뿐이다(1049 통과). 실차 미확인. Kill: `ACIGAIN_PRESS_RATE_DN = 0.0`.
* Phase 96c (11-30, 보고서 §135.5): 인계 검증 2 차에서 나온 지적 반영. ① **주차 모드 래치·후진·후진 뒤 서행(10 km/h 미만)에서는 순정 LFA 를 켜지 않고, 켜져 있으면 끈다** — op 가 일부러 운전자에게 맡기는 상황인데 b0–b6 재생에서 순정 활성 시간의 약 39 % 가 op 수동 프레임(대부분 주차 래치)이었다. 래치가 풀리면 새 구간으로 본다. ② 켜기 펄스가 받아들여진 뒤 바로 되찾을 때(MADS 끔·일시정지·30 km/h 초과) 재시도 대기(1.5–3 s)를 기다리지 않고 0.3 s 확인 뒤 끈다(이전: MADS 끈 뒤 최대 2.7 s 순정 조향). ③ 속도가 비정상(NaN)이면 구간 밖으로 본다. Kill: `LFA_HANDOFF = False`. 테스트 20 개.
* Phase 96b (11-30, 루트 ba = 빌드 5548d3c9d 첫 주행, 보고서 §135.4): **정차마다 순정 LFA 를 끄던 것 수정.** 96 은 op 조향이 꺼지면(CC.latActive) 일시정지로 보고 순정을 끄고 그 구간 재시도를 막았는데, op 조향은 브레이크로 약 4 km/h 아래로 내려갈 때마다 꺼진다. ba 28 분에서 켜기 13 회 중 10 회가 그 정차에서 꺼졌다(순정 활성 2 %, 대기 13 %). 이제 MADS 자체가 일시정지(MADS active False)일 때만 끄므로 순정은 정차·재출발 동안 켜진 채 핸들을 잡는다. 그 밖의 96 동작은 ba 에서 의도대로였다: 켜기 펄스 13 회 모두 0.1 s 안에 받아들여짐, 30 km/h 위 되찾기 3 회(31–34 km/h) 정상, 운전자가 약 300 Nm 로 돌렸을 때 순정이 스스로 대기(1)로 물러난 1 회에는 펄스를 보내지 않음, 80 km/h 이상 순정 활성 0. Kill: `LFA_HANDOFF = False`. 테스트 `test_phase96.py` 18 개(정차 유지·MADS 일시정지).
* Phase 96 (11-30, 루트 b0–b6 + 순정 97/99/9b/9f, 보고서 §135): **저속 순정 LFA 인계**(차량 제어기, 72a 루프 재사용). **켬으로 넣음(`LFA_HANDOFF = True`, 소유자 결정) — 끈 값은 HEAD 와 비트 동일.** 30 km/h 아래에서 순정 LFA 가 op 보다 덜 흔들리고(§134 L1·L2: 0.2–1 Hz 흔들림 2.1–2.4 vs 4.2–4.3°, 직선 산포 9–11 vs 14–17 cm, 5–15 km/h 조향 점유율 73 vs 33 %) 그 구간은 순정에 맡기자는 안이다. 켜면: MADS 가 켜진 채 `LFA_HANDOFF_ON_KPH`(20 km/h) 아래로 내려가면 72a 루프가 목표를 '켜짐'으로 바꿔, 아이콘 0 이 0.3 s(눌림 없음) 이어지면 LFA 버튼 펄스 1 회로 순정 LFA 를 켠다(대기·재시도·60 s 8 회 창·중단은 72a 그대로). 순정이 활성(아이콘 2)이면 순정이 조향하고 72c 가 우리 요청을 핸들 ±1° 에 둔다. 대기(아이콘 1)이면 제어기가 우리 요청을 그대로 넘긴다. `LFA_HANDOFF_OFF_KPH`(30 km/h)를 넘거나 MADS 가 꺼지면 기존 꺼 두기가 0.3 s 확인 뒤 끈다. 켜는 펄스는 누르는 동안·해제 중(3)·모름에는 나가지 않고, 정지 중에는 양쪽 다 나가지 않으며(무시될 수 있고 창만 소모), 60 s 창의 마지막 4 펄스(`LFA_HANDOFF_RESERVE`)는 끄는 쪽 몫으로 남긴다(인계가 꺼 두기 중단을 부르지 않게). **구간 진입 1 회만 시도**: 20 km/h 아래 한 번 들어올 때 켜는 펄스는 최대 `LFA_HANDOFF_MAX_TRIES`(2) 회, 한 번 켜진 뒤 순정이 스스로 꺼지면(자체 손 뗌 경고 단계·고장·운전자 버튼) 그 구간에서는 다시 켜지 않고 op 가 조향한다. 끝내 안 켜져도 op 가 조향한다. 30 km/h 를 넘으면 다음 진입에서 다시 시도한다. FAULT_LFA 중에는 켜지 않고, op 조향이 일시정지(MADS 브레이크 정지 등)되면 켜지 않으며 켜져 있던 것도 끄고 그 구간에서는 다시 켜지 않는다. **자료**: 순정은 0–30 km/h 에서도 켜져 있는 시간의 58–72 % 를 활성으로 조향하고 정차 중에도 72 %(크루즈 없이) 핸들을 잡는다. 활성 진입은 게인 0.03–0.05 에서 시작해 약 1 s 에 0.5 로 오르고(계단 없음), 해제는 0.3 s 에 게인 0. b0–b6 의 꺼 두기 펄스 19 회는 전부 받아들여졌다(0.08–0.10 s, 모두 50–105 km/h, 크루즈 걸 때). 저속·정차 펄스 자료는 없다(정차 중 무시 1 건, §96). **재생**(1 회 시도 규칙 이전 판 기준, 실제 CarController 개루프, b0–b6, 순정 LFA 모형을 되먹임; 기록된 핸들은 반응하지 않으므로 누가 조향할지와 송신값만 본다): 펄스 44 /h(켜기 112·끄기 129 회), 꺼 두기 중단 0, 인계로 30 km/h 위에서 순정이 켜져 있던 시간 106 회·147 s(최대 3.3 s, 아이콘 3 포함; 끄는 펄스 0.5 s 뒤 속도 p50 33 / 최대 50 km/h). 80 km/h 이상 바뀐 프레임 0(모형과 기록 아이콘이 다른 차 자체 켜짐 ±3 s 1,285 프레임 제외). 순정 활성 몫(모형, 손 뗀 lat 시간): 5–15 km/h 65 %, 15–20 71 %, 20–30 44 %(op 단독 49 / 64 / 86 %). **소유자 결정**: ① 눌림 권한(이 구간 예외로 받아들이고 켬) — 20 km/h 아래에서 op 는 눌리면 수동(게인 평균 0.001–0.005)인데 순정은 눌림 중 평균 0.015–0.031·p90 0.08–0.14 를 준다. '누르는 동안 권한을 더 주지 않는다' 규칙에 걸린다. ② 시내 왕복 약 20 회/h(아이콘 변화 2 회씩), 순정 진입마다 약 1 s 권한이 낮다. ③ 위치 이득은 측정하지 않았다(순정 점수는 다른 날·다른 도로). Kill: `LFA_HANDOFF = False`. 테스트 `phase_tests/test_phase96.py`(17 개). 실차 미확인.
* Phase 95 (11-30, 루트 b0–b6, 보고서 §132): **운전자가 핸들을 잡고 버티는 동안 뜨던 'take control / turn exceeds limit' 안내 제외**(selfdrived, 조향 변화 없음). **켬으로 넣음.** b0–b6(5.4 h)에 이 안내가 13 건 있었다(빨간 'TAKE CONTROL IMMEDIATELY' 는 0 건). 6 건은 깜빡이 패턴(Phase 86 에서 처리), 2 건(b4 710.8 s, b6 3775.5 s, 30–33 km/h)은 운전자가 컬럼 토크 140–380 으로 핸들을 잡고 있던 경우다: 눌림 문턱(350) 아래이거나 잠깐만 넘어 '최근 눌림 2 s' 보호가 걸리지 않고, 차량 제어기는 손에 양보해 권한 0.4–0.9, 핸들이 요청에 못 미쳐 포화로 집계됐다. 이제 컬럼 토크가 한쪽으로 150 이상인 프레임이 8 개 연속(Phase 85·86 의 '운전자 관여' 기준; 노면 충격은 2–3 샘플에 부호가 뒤집힘)이었고 그 뒤 1.5 s 이내이면 steerSaturated 이벤트를 내지 않는다. 방향 무관, 깜빡이 불필요. 이벤트 한 줄만 바뀌고 조향·`steeringPressed`·`lac.saturated`·핸즈온 감지·운전자 모니터링은 그대로이며, 손을 떼고 있으면 안내는 전과 같이 뜬다. **기록 신호로 판정 재생**(b0–b6, 기록된 steerSaturated 프레임 25 개): 16 개가 제외 대상 — b4 710.8, b6 3775.5(목표 2 건), b4 809.6(18 km/h 교차로 회전, 핸들이 15–25° 뒤처진 실제 한계였으나 운전자가 ±270–290 으로 잡고 있었고 1 s 뒤 직접 조향), 깜빡이 6 건(Phase 86 과 중복). 남는 것: b1 765.6(87 km/h 커브 한계, 요청 횡가속 3.3–3.8 m/s²), b4 1161.1(27 km/h 헤어핀, 7 프레임), b4 1463.6·1463.9(73 km/h, 게인이 순간 0 이 되며 핸들이 7° 풀림). **한계**: ① 손이 150 이상으로 핸들을 잡고 있는 동안에는 실제 한계 상황에서도 이 안내가 뜨지 않는다(b4 809.6 이 그 예). 조향 활성·비눌림 시간 중 제외 조건이 선 비율은 주행마다 8–63 % 로 크다 — 손을 얹고 다니는 운전에서는 사실상 꺼진 안내다. ② 판정은 기록된 이벤트 프레임에 규칙을 겹쳐 본 것이고 selfdrived 전체 재생이 아니다. ③ 새 빌드 주행 자료 없음. Kill: `HAND_HOLD_SAT_EXEMPT = False`. 테스트 `phase_tests/test_phase95.py`(10 개: 좌우 8 프레임, 손 뗌·149 이하, 노면 충격 파형, 부호 뒤집힘, 유지 시간 만료, 기록 2 건, 스위치, 다른 파일이 읽지 않음). 실차 미확인.
* Phase 92·94 보정 (11-30, 보고서 §133): 통합본 독립 검증의 지적 반영. **Phase 92**: ① 꼬리는 직진 쪽으로 푸는 첫 프레임에 끝난다 — 전에는 푸는 쪽도 꼬리 속도로 묶여, b6 113:33(39–41 km/h, 손 뗌)에서 송신각이 끈 값보다 최대 5.5° 더 감겨 있었다(실주행 재생 39 프레임). ② 디바운스된 steeringPressed 에서 꼬리가 끝난다(누르는 동안은 꼬리 없는 속도). 재생(b0–b6): 끈 값보다 더 감긴 송신 프레임 0, 65 km/h 이상 변화 0, 게인이 높아진 프레임 0. b2 11:27 송신각이 핸들보다 앞선 최대 85 → 9.2°(전과 같음). 꼬리가 짧아져 바뀐 송신 프레임은 1286(CAN 389) → 320(CAN 320), 최고 속도 62.4 km/h, 누름 중 3 프레임(b4, 게인 동일). Phase 92 를 끈 값은 b0–b6 에서 319aebab 과 송신각·요청·게인·플래그·CAN·앵커 프레임 모두 동일. **남은 판단**: 꼬리 구간에 손이 닿을 때 같은 순간의 게인 숫자가 끈 값보다 높은 합성 사례는 240 건 중 84 건으로 그대로다(손이 닿기 전 송신각이 핸들에 더 가까웠던 차이에서 생김; 60° 요청에서 게인×간격 합이 더 큰 경우 28 건 중 12 건). 주행 재생 0 프레임. 엄격히 보면 `ENGAGE_TAPER_TAIL_FRAMES = 0`. **Phase 94**: 게이트 `TURN_UNWIND_MAX_MS` 70 → 45 km/h(두 사건 36–38 km/h 는 그대로 — b6 controlsd 재생이 이전 기본값과 명령 열 비트 동일). 70 km/h 게이트는 4.5 m/s² 이상 가속으로 80 km/h 를 넘으면 명령이 최대 3.9–5.0° 달랐다. **문서 정정**: Phase 94 의 '모델보다 10.8°' 는 기록된 이전 빌드 모델 출력 기준이고, 재생에서 cap 이 따르는 요청 기준으로는 11.3 → 6.2°(둘째 사건 4.9 → 3.7°). Phase 90 을 끈 비교는 377 → 375 프레임, 작은 사건 1.0 → 0.6°. Phase 93 의 '1 s 넘는 60 km/h 미만 손 뗀 유지는 둘뿐' 은 셋이다 — b4 57:27(1.02 s, 43–49 km/h)이 더 있고 Phase 93 은 그것을 바꾸지 않는다. Phase 92 합성 누름 수치(60° 요청)는 §133 의 표로 대체. 테스트 `test_phase92.py`(누름·푸는 쪽), `test_phase94.py`(45 km/h 경계). 실차 미확인.
* Phase 94 (11-29, 루트 b0–b6, 보고서 §131): **급커브 직후 저신뢰 cap 풀림**(controlsd + lowconf_rate_cap). **켬으로 넣음.** 급커브에서 모델이 꺾임을 덜어내도 회전 탈출 면제(Phase 56b)는 요청이 정점의 절반으로 내려와야 열린다. 그때까지 Phase 41 cap(커브에서 30 °/s)이 이미 덜어낸 조향을 붙들고, 면제가 열리는 순간 ISO 한계로 한 번에 놓았다 — b6 14:07(우커브, 36 km/h, 안쪽 선 약함, 타이어가 선 위): 기록된(이전 빌드) 모델 출력보다 10.8° 더 감긴 채였다가 0.1 s 에 14.4°. 이제 급커브 안과 직후(차의 곡률이 5 s 안에 `TURN_EXIT_K` 이상)에는 cap 이 **같은 쪽의 더 작은 요청을 `LOWCONF_UNWIND_AFTER_S = 0.25` s 끊김 없이 붙잡고 있었을 때부터** `TURN_UNWIND_DPS = 60` °/s 로 푼다. 직진 쪽으로만이다: 0 을 넘어가는 요청, 0.25 s 보다 짧은 골, 모든 꺾기는 종전 cap 그대로이고, 누름은 대기를 처음부터 다시 시작하며, `TURN_UNWIND_MAX_MS`(45 km/h, 11-30 보정에서 70 → 45) 이상 프레임에서는 규칙이 돌지 않는다(덜 감긴 명령의 여파는 게이트 뒤 약 1 s 까지 남는다 — 합성: 커브를 빠져나오며 9 m/s² 까지는 80 km/h 이상 변화 0, 10–14 m/s² 에서는 80–97 km/h 에서 최대 2.6° 덜 감김). cap 뒤의 ISO 제한이 더 느리면 실제 보낸 명령에서 이어 간다. **실제 `Controls.state_control` 개루프 재생**(b0–b6, 199.7 만 프레임, 야간, 이전 빌드 로그; 차는 바뀐 명령에 반응하지 않음): 바뀐 프레임 50 개(0.5 s), 두 구간, 전부 b6, 36–38 km/h, 80 km/h 이상 0. b6 14:07: 모델보다 더 붙잡은 조향 10.8 → 4.4°, 0.1 s 최대 변화 14.4 → 9.2°(모델 자체 7.4°), 변경 전보다 최대 7.2° 덜 감김. b6 113:33(38 km/h, 앞뒤로 누름): 6.0 → 4.0°, 8.9 → 7.5°, 최대 2.7° 덜 감김. **송신단(실제 차량 제어기 연쇄 재생, §131.10)**: 달라진 프레임 113 개(CAN 53), 전부 b6 14:07 — 둘째 사건은 손을 놓은 뒤 진입 테이퍼(Phase 73b) 안이라 송신 프레임이 하나도 바뀌지 않는다. b6 14:07 에서 송신각은 기록된 핸들에서 최대 18.0° 떨어진다(변경 전 14.7°; 기록된 핸들은 변경 전 명령을 따라간 것). 누름 중 바뀐 프레임 0, 게인이 높아진 누름 프레임 0. **한계**: ① 근거가 얇다 — 한 주행의 두 사건(송신단까지는 한 사건), 야간, 개루프. 차가 실제로 덜 안쪽으로 가는지는 보이지 않았고 cm 추정도 하지 않았다. ② 0.25 s 는 자료에 맞춘 값이고 여유가 작다: b4 11:51(두 누름 사이 손 뗀 0.19 s, 운전자는 그 뒤 더 꺾기를 원함)은 18–19 프레임이라 제외되고 b4 09:00 은 정확히 25 프레임이라 한 프레임 차로 제외된다. ③ 0.25 s 보다 긴 잘못된 골은 통과한다 — 풀림 60 °/s, 되돌아옴 30 °/s(합성 0.3 s·17.7° 골: 10.5° 풀림, 변경 전 9.0°). 방향은 커브 바깥쪽이다. ④ 풀린 뒤 요청이 0 을 넘으면 덜 감긴 데서 출발하므로 0 에 더 일찍 닿는다(0 을 지나는 속도는 종전 cap 의 것). ⑤ **변경 전보다 더 감기는 경우가 하나 있다**: cap 뒤의 차선 이탈 유지가 풀림을 막고 있다가 풀릴 때. 변경 전에는 cap 내부 상태가 유지 뒤에서 30 °/s 로 계속 가 있다가 풀리는 순간 명령이 거기로 뛰고(0.1 s 에 12.7°), 변경 후에는 실제 보낸 명령에서 60 °/s 로 이어 가므로 시험한 경우 0.3 s 동안 더 감겨 있다(합성 9.3°; 유지가 더 길면 0.6 s · 14.4° 까지, 표시된 선에서 멀어지는 쪽, 0.1 s 변화 6.0°). ⑥ Phase 90 을 끄면 두 사건이 5·2 프레임 길어지고 작은 것 둘(0.6°, 0.3°)이 더 생긴다 — 트림이 같은 커브에서 요청을 낮춰 풀 것이 줄어든 상태의 수치다. 구분해서 보는 법: cap 플래그(steerFlags 의 LOWCONF_CAPPED)가 선 채로 명령이 직진 쪽으로 30 °/s 보다 빠르게 움직이면 이 변경이다(45 km/h 미만, 급커브 뒤 5 s 안). Kill: `TURN_UNWIND_DPS = 0.0` — b0–b6 전 프레임이 변경 전과 바이트 단위로 동일. 테스트 `phase_tests/test_phase94.py`(44 개: 대기 뒤 60 °/s·그 전은 비트 동일, 좌우 대칭, 0 을 넘는 요청, 50–200 ms 골, 끝난 풀림 뒤 20–100 ms 골이 끔 값과 비트 동일(좌·우), 되돌아옴은 보낸 명령에서 30 °/s, 창 밖·완만한 커브·창 만료, 45 km/h 경계, 누름과 누름 사이 틈, ISO 제한, 차선 이탈 유지, cap 단위 시험, 스위치, 비유한 요청). 실차 미확인.
* Phase 93 (11-29, 루트 b0–b6, 보고서 §131): **차선 소실 유지 중 풀림**(controlsd). **끔으로 넣음 — 코드와 시험만 있고 동작 변화 없음.** 차선 소실 유지(Phase 39-2)는 선 없는 도로에서 모델이 더 감는 것을 막으려는 것인데, 모델이 스스로 덜 꺾으라고 한참 요청해도 낡은 값을 붙들었다 — b6 06:14(교차로, 43 → 40 km/h): 왼쪽 꺾임의 정점 −5.39e-3 을 1.55 s 붙든 동안 요청은 −1.3e-3 까지 풀렸고 운전자가 되돌렸다. 켜면: 요청이 유지값보다 `LANE_DROPOUT_UNWIND_S = 1.0` s 계속 낮았을 때부터 유지가 요청을 따라간다 — 유지값과 직진 사이에서만(유지값보다 더 감지 않고 반대쪽으로 넘어가지 않음), 어느 방향이든 30 °/s(`LOWCONF_RELEASE_DPS`) 이하, 그 유지가 `LANE_DROPOUT_UNWIND_MAX_MS`(60 km/h)에 한 번이라도 닿으면 남은 유지 동안은 원래의 고정. 더 감는 요청은 종전처럼 막고, 누름·반대 토크 200 은 종전처럼 유지를 끝낸다. **실제 `Controls.state_control` 개루프 재생**(b0–b6, 199.7 만 프레임, 야간, 이전 빌드 로그; 차는 바뀐 명령에 반응하지 않음): 바뀌는 구간은 b6 06:14 하나(302 행, 명령 286 프레임, 375.62–378.67 s, 29.8–41.3 km/h), 60 km/h 이상 0 프레임. 첫 1.0 s 는 고정, 그 뒤 −4.63e-3(375.7 s) → −2.34(376.1) → 약 −0.3(377.1); 변경 전은 유지가 끝날 때 아직 −5.39, 377.1 s 에 −3.34. 유지 + 2 s 의 |명령 − 모델 요청| 평균 2.33 → 1.07e-3(−54 %), 변경 전과의 최대 차 3.13e-3(약 8.9° 덜 왼쪽). b5 35:29(0.8 s 골 뒤 되돌아옴)는 전 구간 동일. 나머지 13 건의 유지와 b0–b5 전체도 동일. 대기 0.5 s 는 b5 에 3.4° 골을 되살리고 1.5 s 는 b6 이득을 없앤다(유지가 1.55 s) — 1.0 s 는 두 사건 사이의 판단값이다. **끔으로 넣는 이유(미결 사항)**: ① 고속 동일 조건이 주행 자료에서만 충족된다 — 풀린 뒤 59 km/h 에서 3 m/s² 로 가속하는 합성에서 80 km/h 이상 프레임이 끔 값과 2.5–11.6° 다르다. ② 송신단 연쇄 재생(§131.10)에서 그 한 사건의 누름 프레임 12 개(b6 378.41–378.52 s)에서 LFA 게인이 변경 전보다 높다(0.096–0.436 대 0.080–0.384, 송신각은 동일하게 핸들에 고정, 게인×간격 0.48 대 0.42). 기록 속 핸들이 변경 전 명령을 따라간 개루프 수치이지만 엄격히 읽으면 누르는 손 아래 권한 증가이므로, 핸들이 송신각을 따라가는 조건에서 확인되기 전에는 켜지 않는다. ③ 풀리는 중 요청이 한 프레임만 낮지 않거나 모델이 비유한이면 유지값으로 되감고(합성 최대 14°, 30 °/s) 1 s 대기를 다시 시작한다 — 고치지 않았고 현재 동작을 시험으로 고정했다. 주기 1 s 넘게 오르내리는 요청은 3 s 유지 안에서 꺾기–풀기–꺾기를 만들 수 있다. ④ 60 km/h 를 넘는 순간의 되감김은 합성에서 10–11° 다. ⑤ b6 에서 유지 뒤 운전자 토크 반대 방향으로 약 4.5° 되돌아가는 구간이 생기고, 누름 프레임 10 개에서 명령이 2.9e-6 1/m 크다(수렴 꼬리). ⑥ 이득 1 건·무해 1 건이 근거의 전부다(5.4 h 의 유지 14 건 중 60 km/h 미만·1 s 초과·손 뗌은 이 둘뿐). 켜기: `LANE_DROPOUT_UNWIND_MAX_MS = 60.0 / 3.6`. Kill(넣은 값): `LANE_DROPOUT_UNWIND_MAX_MS = 0.0` — b0–b6 전 프레임이 변경 전과 바이트 단위로 동일. 테스트 `phase_tests/test_phase93.py`(31 개: 넣은 값이 끔이고 고정과 같음, 켬 값에서 대기 뒤 따라감·짧은 골 고정·더 감기 차단·반대쪽은 직진에서 멈춤·속도 30 °/s 제한·60 km/h 도달과 그 뒤·새 유지의 독립·누름과 반대 토크·비유한 모델(처음부터 / 풀리는 중)·한 프레임 끊김의 되감김·Phase 90 트림과의 관계·좌우). 실차 미확인.
* Phase 92 (11-29, 루트 b0–b6, 보고서 §131): **진입 테이퍼 꼬리**(solo). **켬으로 넣음.** 개입 직후 요청 속도를 4 → 30 °/s 로 묶는 1.5 s 진입 테이퍼(Phase 73b)가 끝나는 프레임에 상한이 한 번에 사라져, 요청이 아직 멀리 있으면 송신 각속도가 한 프레임 만에 저속 한계로 뛰었다 — b2 11:27(추출 기준 683.9 s, 7 km/h, 요청이 79° 남음) 30 → 250 °/s, 0.8 s 뒤 송신각이 실제 핸들보다 85° 앞섬. 이제 **테이퍼가 끝날 때 상한이 아직 걸려 있으면** 상한이 30 °/s 에서 프레임당 +1.04 °/s(초당 104 °/s)로 계속 오르고, **요청이 따라잡아 상한이 걸리지 않는 첫 프레임에 끝나** 다음 앵커까지 다시 켜지지 않는다. 테이퍼 안에서 이미 따라잡은 요청에는 꼬리가 없으므로, 개입 뒤 나중에 시작하는 회전 진입은 변경 전과 프레임 단위로 같다. 속도 게이트는 없다(65 km/h 를 넘으면 기존 VM 각속도 한계가 테이퍼의 30 °/s 아래라 꼬리가 시작되지 않는다 — 합성 측정: 테이퍼 직후 한계 55 km/h 43.6, 60 km/h 37.3, 65 km/h 30.0, 66 km/h 28.8 °/s). 상한은 요청 속도를 낮출 뿐이고, 순정 LFA 추종 밴드가 켜지면 꺼진다(Phase 75g). `ENGAGE_TAPER_TAIL_FRAMES = 450`(30 → 500 °/s 에 걸리는 프레임 수 = 기울기), `ENGAGE_TAPER_TAIL_END_DPS = 500.0`(프레임당 최대 각속도). **세 형태를 같은 재생으로 비교해 고른 것**(기준은 재생 전에 적어 둠): ⓐ 시간만으로 3 s 동안 오르는 꼬리(30 → 500 °/s) ⓑ 30 km/h 미만에서 30 °/s 를 따라잡을 때까지 유지 ⓒ ⓐ의 기울기 + ⓑ의 '따라잡으면 끝'. ⓐ는 앵커 뒤 1.5–4.5 s 에 시작하는 정상 회전 진입까지 늦췄고(재생 8 구간, 합성 18 km/h 60° 요청 0.16 → 0.39 s), b2 11:27 최대 각속도가 146 °/s 로 실제 핸들(100–160 °/s)과 같은 수준이었다. ⓑ는 80° 오차 도달이 1.25 s 늦고 게이트를 20–30 km/h 로 흐리면 25 km/h 에서는 효과가 없다. ⓒ는 늦은 회전 진입을 건드리지 않아 기울기를 낮출 수 있다 — 단 기울기를 78 °/s² 이하(600 프레임 이상)로 낮추면 b6 6809 s 에서 ACI 게인이 변경 전보다 높은 프레임이 20–24 개 생겨(누름 없음, 최대 +0.12–0.25) 탈락, 450 이 게인 변화 0 인 가장 낮은 기울기다. **실제 차량 제어기 개루프 재생**(b0–b6, 199.7 만 프레임, 5.4 h, 야간, 이전 빌드 로그; 핸들·차의 반응은 재생되지 않음): 송신 CAN 이 달라진 프레임 389 개(25 구간, 전부 테이퍼 끝에서 시작), 달라진 프레임의 최고 속도 62.4 km/h, **65 km/h 이상 0 프레임**(요청·게인·플래그·상태 해시 포함). 테이퍼가 끝날 때 5° 넘게 남아 있던 개입 8 건의 각속도 계단(끝 뒤 0.05 s 평균 − 끝 앞 0.05 s 평균) 222 / 106 / 74 / 60 / 44 / 40 / 20 / 18 → 6 / 6 / 6 / 6 / 2 / 4 / 4 / 6 °/s. b2 11:27: 송신 각속도 최대(0.1 s 창) 250 → 107 °/s, 송신각이 핸들보다 앞선 최대 85 → 9°, 0.8 s 뒤 조향이 꺼질 때 송신각 −153° → −73°(기록된 핸들 −79°). b6 6809 s(39 km/h 회전 탈출): 30 → 70 °/s 계단이 사라지고 송신 거버너 포화 14 → 1 프레임. 꼬리 구간(앵커 뒤 1.5–5.5 s)의 송신각 2–8 Hz RMS 는 0–15 km/h −33 %, 15–25 −2.8 %, 25–43 −1.2 %, 그 위 0 %; 방향 바뀜 3038 → 3034 회. ACI 게인이 달라진 프레임 0 개, 플래그가 달라진 프레임 18 개(거버너 포화·손 간격 캡 비트). 운전자 누름 중 달라진 송신 프레임 3 개(b4 378.60–378.63 s, 30 km/h) — 셋 다 송신각이 핸들에 더 가깝고(−21.3 → −19.8°, 핸들 −17.0°) 게인은 같다. 핸즈온 감지·누름 문턱·운전자 모니터링은 건드리지 않는다. **한계**: ① 드문 상황의 편의 개선이다 — 5.4 h 에 뚜렷한 사건 1 건(b2 11:27)과 작은 사건 7 건, 불만 ④(저속 개입 직후 급조향)만 다루고 급커브 안쪽·출렁임·교차로·지연에는 효과가 없다. 기울기 450 은 그 한 사건과 게인 조건으로 정한 값이다. ② b2 11:27 의 107 °/s 는 0.8 s 뒤 조향이 꺼져 오르던 중에 끊긴 값이다. 계속 켜져 있었다면 더 오른다(합성 80° 오차 102 °/s, 150° 오차 156 °/s; 변경 전 7–18 km/h 250–350, 25–29 km/h 130–180 °/s). 개루프라 송신각이 기록된 핸들보다 최대 12° 뒤에 있었다 — 실제 핸들은 기록보다 그만큼 느리게 돈다는 뜻이며 체감은 추정이다. ③ 큰 오차로 개입한 회전은 늦어진다: 재생에서 요청이 종전보다 5° 넘게 뒤진 구간 5 건(b2 11:27 94°·0.8 s, 나머지 5–8°·0.04–0.14 s; 39–40 km/h 회전 탈출 1 건 포함, 경로 추정 최대 4 cm), 2° 넘게 뒤진 프레임 190 개(15 km/h 이상 55 개). 단순 핸들 모델(송신각을 0.23 s 늦게 따라가고 120 °/s 로 제한) 합성: 핸들이 2° 안에 드는 시간 40° 오차 +0.15 s, 80° +0.37 s, 150° +0.39 s; 경로 추정 80° 오차 18 km/h 9 cm · 25 km/h 16 cm, 150° 오차 18 km/h 38 cm · 25 km/h 68 cm (이런 개입은 b0–b6 에 없고 20 km/h 미만에서는 선행차 추종이 아니면 45° 넘는 회전에 op 가 들어가지 않는다 — 외삽). ④ '따라잡음'은 상한이 한 프레임 걸리지 않는 것으로 판정하므로, 따라잡은 직후 명령이 다시 크게 움직이면 그 움직임은 변경 전 속도다 (b2 397.2 s: 테이퍼 끝 계단 106 → 6 °/s 는 없어지지만 0.34 s 뒤 명령 자체의 150 °/s(0.1 s 평균) 이동은 그대로; b2 209.6 s: 풀린 직후 두 프레임 105 · 127 °/s, 변경 전 같은 프레임 81 · 111 °/s). ⑤ 손: 재생에서 게인이 높아진 프레임은 없다. 폐루프에서는 요청이 늦게 닿는 만큼 게인 일정도 늦게 오므로 변경 전 같은 프레임보다 잠깐 높을 수 있다(테스트로 묶은 범위: 손 없는 개입에서 변경 전의 직전 0.6 s 최댓값 이하). 합성(60° 요청, 테이퍼 끝 뒤 0.2–0.4 s 에 누르는 손 600, 27–36 km/h): 변경 전에는 핸들이 이미 40° 를 넘어 angle-passive(게인 0)로 들어가던 것이, 꼬리에서는 핸들이 아직 29° 라 일반 누름 양보(게인 0.98 → 0.08, 0.3 s)로 처리된다 — 같은 프레임 게인이 최대 111 프레임 동안 높지만(최대 +0.73) 요청은 손의 핸들에 고정되고 |송신각 − 핸들| 최대 6°(변경 전 18°), 게인×간격 합 31(변경 전 119)이다. 꼬리 도중 핸들을 잡는 손(토크 200 / 340 / 600, 7–36 km/h)은 남은 이동을 더 많이 만난다(44 가지 도착 시점 중 6–14 가지에서 게인×간격 합이 큼; 도착 시점 전체의 최악값은 게인·간격·합 모두 12 조합에서 변경 전 이하). 누름을 놓은 뒤에는 요청이 아직 이동 중인 동안 게인 회복이 변경 전보다 빠르다(같은 합성에서 손을 뗀 뒤 게인 0.5 도달 0.78 → 0.35 s; 그 시점에 남은 요청은 34–41° 대신 55–59°) — 변경 전에는 angle-passive 에서 돌아오고 꼬리에서는 누름 양보에서 돌아오기 때문이다. **게인 숫자가 누르는 손 아래에서 변경 전보다 높은 이 합성 결과(주행 재생에서는 0 프레임)를 권한 증가로 볼지는 차주가 정할 일이다**: 요청은 핸들에 고정되고 게인×간격은 작지만, 숫자만 보면 높다. 받아들이지 않으면 끔 값 0 으로 둔다. ⑥ 순정 LFA 밴드 예외는 실주행에서 확인된 적이 없고 합성 시험에만 근거한다. ⑦ 자료는 이전 빌드 야간 주행이고 Phase 88·90(controlsd)은 재생에 없다 — 요청을 만드는 쪽이라 겹치지 않는다고 보지만 추론이다. Phase 85–91 과 구분해서 보는 법: 이 변경은 개입(또는 정지 후 출발·꽉 잡았다 놓음·순정 LFA 밴드 종료) 1.5 s 뒤에도 요청이 아직 따라가는 중일 때만, 그리고 65 km/h 미만에서만 작동한다(Phase 88·90 은 30–40 km/h 이상 급커브, Phase 91 은 직선 잔떨림). 로그에서는 latActive 가 켜진 뒤 1.5 s 시점의 송신 각속도가 한 프레임에 뛰지 않고 프레임당 +1.04 °/s 이하로 오르는지, 도로에서는 서행·정체 중 핸들이 많이 돌아간 상태로 개입했을 때 1.5 s 뒤 핸들이 '휙' 돌지 않는지를 본다. 큰 오차 개입에서 회전이 답답하면 `ENGAGE_TAPER_TAIL_FRAMES = 300`(157 °/s²), 끄려면 0. Kill: `ENGAGE_TAPER_TAIL_FRAMES = 0` — b0–b6 전 구간(199.7 만 프레임, 다이제스트 105 묶음)과 스크립트·퍼즈 31.9 만 프레임에서 송신 CAN 전 바이트·요청·게인·플래그·제어기 상태 다이제스트가 변경 전과 동일(새 상태 변수 `engage_tail` 하나는 변경 전에 없으므로 다이제스트에서 제외). `ENGAGE_TAPER_FRAMES = 0`(Phase 73b 스위치)이면 꼬리도 함께 꺼진다. 테스트 `phase_tests/test_phase92.py`(62 개: 7–36 km/h 계단 없음, 따라잡으면 끝·한 번만, 늦은 회전 진입 프레임 동일, 효과가 끝나는 속도 60 / 65 / 66 km/h 와 40°·90° 요청, 66–130 km/h 프레임 동일, 좌우 대칭, 순정 LFA 밴드 예외, 누름, 꼬리 도중 도착하는 누르는 손 27–36 km/h(요청 고정, 게인×간격이 끔 값 이하, 게인 숫자 차는 기록), solo 가 아닌 경로에서는 꼬리가 서지 않음, 스위치), 전체 1025 개 통과. 조합 재생(§131.10)에서 Phase 93·94 와 같은 프레임을 바꾸는 일이 없었다. 실차 미확인.
* 정리 (11-28, Phase 89–91 푸시 재검토 — **조향 동작 변화 없음**, 차량에서 실행되는 코드는 주석만 바뀜): ① Phase 91·Phase 90 항목의 서술 두 곳 정정(Phase 91: sp_smooth_angle 앞의 백래시 밴드 0.5° / 0.15° 는 그대로임을 명시; Phase 90: 차선 맞춤 항이 되돌리는 비율은 47 km/h 가 아니라 40 km/h 부터 0 → 32 %). ② `sp_smooth_angle` docstring·`values.py` 주석의 낡은 수치(alpha 0.05, 삭제된 controlsd 저역) 정정. ③ 폐루프 시뮬레이터 `tools/i6nv3_bench/sim/roadsim.py` 의 제어기 이식본에 Phase 90 트림이 빠져 있던 것을 넣음 — 그 전에는 |곡률| 8e-3 1/m 초과·20 km/h 초과 구간의 시뮬 결과가 Phase 90 이전 제어기 기준이었다(그 아래 곡률의 기존 결과는 동일). ④ 테스트 추가: `test_phase90.py`(차선 맞춤 항 활성 시 실효 트림, 차선 오프셋 항과의 독립, 누름·깜빡이 중 적용), `test_phase91.py`(차량 제어기 수준에서 백래시 밴드가 그대로임), `test_bench_sim.py`(시뮬 이식본의 트림 = 실제 state_control). ⑤ `tools/UPSTREAM_SYNC_PLAYBOOK.md`: Phase 89 에서 삭제된 스위치 5 개·계층을 취소선 처리, 현재 스위치(`MODEL_K_TRIM` 등) 추가, 'i6nv3 는 업스트림과 공통 조상(cfb38312)이 있어 3-way 병합 가능'으로 정정. ⑥ 입력을 만들 도구가 삭제된 요약 스크립트 `e92_sim63_compare.py` 삭제, 프로브 docstring 의 읽지 않는 `REPLAY_PROFILE` 안내 삭제. 첫 주행에서 볼 것(추가): 폐루프 시뮬(급커브는 보정 범위 밖 외삽)에서 트림 뒤 차 위치는 15–37 cm 바깥으로, 모델 되돌림이 약한 경우 32–38 km/h 에서 43–59 cm 까지 옮겨 가고, 반경 105–125 m(트림이 들어오는 8–11e-3 구간) 커브의 느린 좌우 흔들림(0.07–0.15 Hz)이 1.3–1.9 배 커진다 — 30–45 km/h 급커브에서 바깥 선까지 거리와 느린 흔들림을 보고, 차가 차선 중앙에서 40 cm 넘게 바깥이거나 흔들리면 조정하지 말고 `MODEL_K_TRIM = 0.0`.
* Phase 91 (11-28, 보고서 §127–128): **저속 0.1° 명령 불감대 삭제**. 40 km/h 미만에서 직전 송신값과 0.1° 미만으로 다른 명령은 보내지 않고 직전 값을 유지하던 단계(Phase 6g-2c, 6h-1 에서 0.4° → 0.1°)를 뺐다. 이제 이 단계에 도달한 명령 변화는 모두 속도별 EMA 를 그대로 지난다(그 앞의 Phase 12b / 32 백래시 밴드 — 25 km/h 이하 0.5°, 43 km/h 이상 0.15° — 는 그대로라, 밴드 안의 작은 명령 변화는 여전히 흡수된다; 아래 재생 수치는 이 밴드를 포함한 실제 제어기 값이다. EMA 는 유지 — 빼면 2–8 Hz 떨림 +10–15 %). 상수 `SMOOTHING_ANGLE_DEADBAND_DEG`·`SMOOTHING_ANGLE_DEADBAND_MAX_VEGO` 삭제. 실제 차량 제어기 개루프 재생(b0–b6, 손 뗀 40 km/h 미만 2,133 s, 삭제 전 → 후): 송신 각도의 2–8 Hz 성분 +0.5~2 %(최악 주행·속도대 +5.5 %), 요청과의 평균 차 0.006–0.020° 개선. **부작용**: 불감대는 CAN 0.1° 양자화 앞의 1 칸 히스테리시스 역할도 했다 — 송신 각도의 방향 바뀜이 분당 0–10 km/h 164 → 186, 10–20 135 → 152, 20–30 92 → 111, 30–40 93 → 120(+13~30 %), 1 칸 왕복(A → A±0.1° → A)이 66 → 98, 46 → 69, 30 → 50, 31 → 56(+50~78 %). 요청이 일정하면 송신값은 전혀 움직이지 않고(정지·서행 포함) 한계 진동은 없다. 1 칸 잔떨림이 MDPS 에서 느껴지는지는 재생으로 알 수 없다 — 느껴지면 revert. 경계는 11.0 m/s(39.6 km/h)였고 그 위는 경계를 넘는 순간의 이월(112 만 프레임 중 송신값 1 프레임) 외에 변화 없음. 스위치 없음(소유자 요청으로 삭제) — 되돌리려면 이 커밋을 revert. 테스트 `phase_tests/test_phase91.py`. 실차 미확인: 15–40 km/h 매끈한 직선에서 핸들 잔떨림 여부 확인 필요.
* Phase 90 (11-28, 루트 b4–b6, 보고서 §126–128): **급커브 트림**. 반경 90 m 이하 커브에서 주행 모델이 차가 이미 안쪽에 있는데도 실제보다 5–14 % 더 꺾으라고 요청해(요청/실제 곡률 0.998 — 차는 요청대로 돌았다) 안쪽 타이어가 선을 넘었다: b6 46:36 램프(36–46 km/h) 선 위 0–17 cm, b5 30:53 램프(47–54 km/h) 차 중심이 안쪽 선에서 0.5–0.6 m(타이어 바깥면이 선을 35–45 cm 넘음, 2.5 s; 전방 영상으로 확인, 모델 차선·순정 카메라 값과 0.1–0.2 m 안에서 일치). 차선 항은 바깥으로 밀고 있었으나 이득·상한·속도 문턱에 묶였고, 상한만 올리는 것은 재생에서 효과 0. 이제 모델 곡률이 11e-3 1/m 을 넘으면 명령을 7 % 줄인다(8e-3 = R 125 m 부터 선형으로 들어옴, 좌우 대칭, 차선은 보지 않음). `MODEL_K_TRIM = 0.07`, `MODEL_K_TRIM_K = [8e-3, 11e-3]`. 모델 출력이 비유한이라 붙잡아 둔 명령에는 적용하지 않는다(매 프레임 거듭 줄어드는 것을 막음). 실제 controlsd 재생(b4–b6): 다섯 구간 중 넷에서 바깥쪽 추가 명령 0.83 / 1.08 / 0.84 / 0.16e-3, R 118 m 구간은 페이드 초입이라 약 1 %; 스위치 0 이면 22 만 프레임에서 이전과 동일. 예상 횡이동 15–45 cm(트림 ÷ 모델 되돌림 강성 2.2e-3 1/m per m — 한 구간 17 s 의 실측 하나에 기댄 추정). **한계**: §126 의 사전 기준(O1–O5)은 통과하지 못했고 소유자 결정으로 도로 시험에 들어간다 — 원래 안쪽이 아니던 급커브(b6 14:02, 11 cm 안쪽)는 11–25 cm 더 바깥으로 가고, 좌측 급커브 자료 0 건, 작동 시간의 47 % 는 선이 안 보여 바깥 여유 미확인. **속도 조건**(중저속 견고성 점검, §128): 20 km/h 미만은 트림 없음, 30 km/h 부터 전부(`MODEL_K_TRIM_V_MS = [20/3.6, 30/3.6]`, 선형). 속도 조건이 없으면 작동 시간의 83–88 % 가 30 km/h 미만(교차로·주차 회전)이고 20 km/h 미만에서 핸들을 최대 15° 덜 돌리는데, 그 속도에서는 차가 원래도 요청 곡률의 58–87 % 만 돌아 깎을 근거가 없다. 재생(b0–b6): 20 km/h 미만은 트림 없는 것과 동일, 30 km/h 이상은 속도 조건 없는 트림과 비트 단위로 동일, 80 km/h 이상 달라진 시간 0 s. 기대 효과(재생 + 추정): 30–70 km/h 손 뗀 사건 40 여 건 중 선 넘음 11 → 8 건, 최악 −46 → −22~−30 cm; b5 30:53 은 여전히 20–30 cm 넘을 수 있다. 차선 맞춤 항이 40 km/h 부터 트림의 일부를 되돌린다 — 실제 state_control 실측 43 / 45 / 47 / 50 / 55 km/h 에서 5 / 10 / 14 / 21 / 32 %(실효 트림 6.6 / 6.3 / 6.0 / 5.6 / 4.8 %, 40 km/h 이하는 7.0 %). 트림은 운전자 누름·깜빡이 중에도 같은 비율로 적용된다(누름·깜빡이는 종전대로 차선 항만 끈다). 끄는 기준: 트림 전 급커브(30 km/h 이상, |모델 곡률| > 11e-3)의 모델 요청/주행 곡률 비는 이미 1.10–1.15 이고 트림이 제대로 작동하면 그만큼(4.5–7 %) 더 오른다 — 비가 그보다 더 오르는데 차 위치가 그대로면 모델이 상쇄한 것이므로 올리지 말고 끈다. 알아 둘 점: ① selfdrived 의 'Turn Exceeds Steering Limit' 판정은 트림 전 모델 요청과 차의 곡률을 비교하므로 트림 구간에서 여유가 20 % → 약 10 % 로 준다('부족 + 선회' 조건 시간 b4 60.7 → 61.4 s, b5 25.1 → 30.1 s, b6 61.0 → 68.7 s 추정; 안내는 조향 포화가 겹쳐야 뜬다 — 거짓 안내가 늘면 보고). ② 트림은 횡가속 3 m/s² 상한 앞에 있어 모델 요청이 3.23 m/s² 를 넘으면 효과가 없다(트림 구간 중 3 m/s² 초과 b4 2.2 / b5 8.2 / b6 4.8 s — b5 30:53 램프 포함). ③ 8–11e-3 구간에서는 모델 곡률 변화가 명령에 0.67–0.81 배로 전달된다(단조·연속). 합친 트리 대조: Phase 89–91 을 합친 뒤 `MODEL_K_TRIM = 0.0` 으로 두고 Phase 91 의 불감대를 되살리면 07980724 의 기준 다이제스트 1134 개(1,188 만 프레임: 차량 제어기·controlsd·lagd·b0–b6 재생)와 전부 같다 — 두 변경은 다른 곳을 건드리지 않는다. Kill: `MODEL_K_TRIM = 0.0`(전체), `MODEL_K_TRIM_V_MS = [-2.0, -1.0]`(속도 조건만). 테스트 `phase_tests/test_phase90.py`. 실차 미확인.
* Phase 89 (11-28, 보고서 §127): **순정 LFA 와 같이 조향하던 'legacy' 프로파일과 그 전용 계층 삭제 — 조향 동작 변화 없음(solo 비트 동일)**. Phase 72 부터 차는 solo(순정 LFA 를 꺼 두고 모델 action 을 직결)로만 달렸고, solo 4.37 h 에서 legacy 전용 14 계층은 한 번도 실행되지 않았다(§127). 순정 LFA 병행은 다시 쓰지 않으므로 전환 스위치와 그 뒤에만 있던 코드를 지웠다(소스 12 개 파일 −1303 / +110 줄, 상수 121 개, 차량 제어기 상태 32 개·함수 4 개). **삭제**: `common/steer_profile.py`(`SOLO_DEFAULT`·`ProfileLatch`)와 `CarControlSP.stockLfaWithOp` 쓰기; controlsd — 명령 저역(6h-1)·3 차 lookahead 리드(6f-5 / 6h-2)·t_ahead 상한(41-2)·계획 요레이트 리드(55b / 55c)·지연 맞춤(60 / 64b / 67b / 68 / 69a)·진입 보조(7c); latcontrol — 7a / 7b 곡률 트림(파라미터 `LatFbTrim7a6` 포함); 차량 제어기 — 커브 트림(12a / 13b / 63a / 63c / 69c)·정지 킥(40)·진입 부스트(63b)·탈출 리드(69b)·MDPS 보상기(59 / 59b)·MADS 에지 동기화 펄스·카메라 LFA 버튼 비트 전달(`hyundaicanfd.create_steering_messages` 의 `lfa_button_mirror` 인자); lagd — legacy 프로파일(시드 0.65 s·탐색 1.0 s·공개 상한 0.80 s)과 주행 중 프로파일 재평가. **`LFA_HOLD_OFF` 스위치도 삭제**: False 는 'Phase 71 동작'이었는데 그 동작이 없어졌으므로, 남기면 순정 LFA 가 조향하는데 거기에 맞춘 계층은 하나도 없는 미검증 모드가 된다. Phase 72 전체를 끄는 스위치는 이제 없고 되돌리는 방법은 이 커밋의 `git revert` 뿐이다(72c `GW_FOLLOW_BAND_DEG` 와 Phase 73–88 의 kill 스위치는 전부 그대로). **남긴 것**: 순정 LFA 수집 모드(`stock LFA capture`, Phase 70 — 별도 파라미터 `StockLfaCapture` 로 차를 passive 로 돌리는 것이라 이 스위치와 코드가 겹치지 않음, 손대지 않음); 운전자 양보·손 감지·주차·안전 계층 전부; 스키마 필드 `stockLfaWithOp @7`·`angleFbInteg @68`(이제 쓰지 않음 = 항상 False / 0, 옛 로그용, 메시지 바이트 동일); 텔레메트리 비트 자리(controlsState.steerFlags 3·8·9·10 과 차량 steerFlags 30·31 은 예약 — solo 에서 원래 0, `GW_SOLO` 는 항상 1); 삭제된 단계들이 solo 에서 더하던 `+ 0.0` 두 줄(−0.0 → +0.0 정규화, 기록되는 0 의 부호 비트까지 같도록). **검증**: 삭제 전 커밋(07980724, solo)과 삭제 후를 새 프로브 `probes/qa/e184_solo_identity.py` 로 프레임마다 SHA-256 비교 — 차량 제어기는 실제 CANPacker 가 만든 모든 송신 프레임 바이트 + 플래그 + 제어기 내부 상태 전체, controlsd 는 실제 `LatControlAngle` 까지 포함한 명령(float64 비트 그대로: NaN = NaN, −0.0 ≠ 0.0)·플래그·상태 전체. 차량 제어기 699 만 프레임(시나리오 13 종 11.6 만, 무작위 폐루프 206 만, 실주행 9 개 b0–b6·aa·ac 6.5 h 개루프 235 만, 남은 kill 스위치 13 개 각각 + 전부 끈 조합 246 만, `CarController.update()` 전체 경로 3 천), controlsd 311 만 프레임(무작위 76 만 — NaN / inf action·차선 소실·차선 변경·−0.0 포함, 실주행 9 개 235 만), `e180` 전 구간 재생 b0–b6 200 만 프레임, lagd 설정·캐시 규칙·추정기 소스 해시: **차이 0**. 하네스 민감도 확인: solo 상수 하나(`LANE_FIT_GAIN` 0.35 → 0.36, `ENGAGE_TAPER_FRAMES` 150 → 7, `LAGD_SOLO_PUBLISH_MAX_S` 0.50 → 0.51)만 바꿔도 각각 차이를 보고. 삭제 전후 모듈 이름 비교: 사라진 것은 위 목록뿐, 새로 생긴 이름 없음. phase_tests 926 → 795: 삭제된 계층의 테스트 삭제(test_phase40·55·59·59b·60·63·63c·68·69 전체, 7a 트림·lookahead·지연 맞춤·프로파일 전환 테스트), legacy 를 발판으로만 쓰던 것은 solo 로 옮김(Phase 73 이전 규칙을 다루는 8 개 묶음은 `harness.pre73_rules` 로 이후 Phase 의 스위치를 끈 상태에서 — 그 규칙은 스위치로 여전히 도달 가능), `test_phase89.py` 추가(삭제된 이름 부재·비트 자리·삭제 전 커밋에서 뽑은 짧은 기준 궤적). 안전 스위트 1963 + 165·정적 점검·ruff 그대로 통과. 삭제된 계층만 다루던 벤치 프로브 12 개 삭제(lac_replay·la_replay·night_calib·e60·e64·e71·e93·e116·e134, e72 / e91 / e155 실행 스크립트), `replay_state_control`·`e180`·`time_state_control`·`attrib_replay` 는 단일 경로에 맞춤(`REPLAY_PROFILE` 은 더 이상 읽지 않음 — Phase 71 이전 빌드의 주행은 재현되지 않음), `e162` 는 legacy 명령 행을 뺌.
* Phase 88 (11-28, 보고서 §122): **차선 맞춤 항을 40–55 km/h 에서 켬(이전 45–60)**: 60 km/h 미만 커브에서 아직 안쪽으로 11 cm(45–60 km/h, 161 s) 파고드는 것을 줄인다. `LANE_FIT_SPEED_MS = [40/3.6, 55/3.6]`. 실제 controlsd 재생(b0·b2·b6·aa·ac): 손 뗀 정상 커브 45–60 km/h(137 s, 41 구간)에서 맞춤 항의 바깥쪽 곡률이 커브 곡률의 2.7 % → 4.6 %(60–80 km/h 는 5.3 %), 바뀐 시간의 98 % 가 바깥쪽; 35–45 km/h 는 0.0 → 1.2 %; 60 km/h 이상은 그대로. 독립 재계산(느슨한 커브 정의, 390 s)도 3.0 → 4.9 %, 94 % 바깥쪽. 맞춤 상태의 프레임당 변화 p99 ×1.15, 최대는 5 개 주행에서 같고 b0·b2·b6 만 보면 +7 %; 비트 14 켜짐 +4 %; 최종 명령의 프레임당 변화는 동일. 폐루프 시뮬(R 400/200/125 m): 45/50/55 km/h 정상 안쪽 치우침 −2.1/−1.8/−1.6 cm(약 1/5), 진입 최대 안쪽·S 커브 흔들림 감소, 20 cm 스텝 오버슈트 +0.5~1.3 점, 지연 여유 0.68/0.61/0.55 s(60 km/h 의 0.53 이상), 핸들 활동 +2~5 %(55 km/h 는 시드에 따라 +4.9~5.1 % 로 기준 +5 % 선상). 제안값 35–50 km/h 는 효과가 두 배지만 사전 기준 탈락(맞춤 상태 변화 p99 ×1.33·최대 ×1.4, 50 km/h 핸들 활동 +8.5 %)으로 기각. 40 km/h 미만과 가장 급한 커브는 거의 그대로다(급커브 21.5 → 약 19 cm 예상). Kill: `LANE_FIT_SPEED_MS = [45.0 / 3.6, 60.0 / 3.6]` (b0·b2·b6 재생에서 f4c0b287 과 비트 단위로 동일함을 확인). 테스트 `phase_tests/test_phase88.py`, 전체 888 통과.
* Phase 87 (미적용, 검증에서 탈락 — 리뷰 재계산으로 확인): 솔로 직접 경로에 정상 커브 트림(7a 계열, 조향각 센서 기준 곡률 오차, 한도 0.6°, 55–65 km/h 부터)을 켜는 안을 사전 기준 A–D 로 검증했으나 B2(커브 위치)·D(전환)에서 탈락해 코드 변경 없음. "우커브 80–90 %"의 대부분은 주행별 센서–명령 오프셋(직선 b4 +0.29 / b5 −0.08 / b6 +0.16°)이며, 직선에서 차선 항이 이미 명령에 실어 두고(명령 − 모델 +0.109 / −0.024 / +0.057e-3, 오프셋 환산값 +0.100 / −0.027 / +0.056e-3 과 일치) 커브에서도 좌우 평균으로 유지한다(+0.12 / +0.01 / +0.09e-3). 커브에서 원시 오차로 트림하면 오프셋을 두 번 보정해, 폐루프 시뮬 80 km/h 에서 우커브 위치가 오프셋에 따라 +5.0 ~ +11.8 cm 안쪽으로 움직이고(HEAD 는 오프셋과 무관하게 +0.0) 좌커브 탈출 흔들림이 7.3 → 17.6 cm 로 커진다. 변형 2 종(한도 0.3°·느린 적분 / 직선 평균 기준 오차)도 탈락 — 뒤쪽은 좌우 모두 3–5.6 cm 안쪽으로 가는데 실측 좌커브는 이미 4–7 cm 안쪽이다. 오프셋을 뺀 실제 부족은 0.40°/(m/s²) 컴플라이언스(센서 기준 전달률 좌 0.94–0.97, 우 0.89–0.92; 우측이 약 0.1° 더 큼). 개루프 재생은 한도 초과 0, 직선 0.000°, 부호 일치 89–95 %(커브 정의에 따라 경계선). 짧은 누름 뒤 트림이 한도까지 다시 감기는 문제와 깜빡이 잔류 0.235° 는 고칠 수 있는 결함이라 탈락의 결정 근거는 아니다. 한계: 위치 수치는 시뮬 근거이고 시뮬은 실측의 커브 좌측 치우침을 재현하지 못한다. 킬 스위치 해당 없음(커밋 없음). 근거 스크립트는 스크래치 `S/p86/trim/`, 리뷰 재계산은 `S/p86/trim_rev/`.
* Phase 86 (11-28, 루트 b4·b5·aa·ac, 보고서 §118.2·§119 약점 2): **깜빡이를 켜고 운전자가 먼저 넘어갈 때 뜨던 거짓 'take control / turn exceeds limit' 안내**. 기록된 안내 15 건 중 8 건(b4 1084·1992·2007 s, b5 1505·1582·1930 s, aa 1020 s, ac 1039 s)이 같은 패턴: 차선 변경이 preLaneChange 에서 확인 토크(눌림 350)를 기다리는데 운전자는 150–349 로 이미 넘어가는 중이라 '최근 눌림 2 s' 보호가 걸리지 않고, 모델은 차선 변경 의도 없이 되돌리려 하며(요청 횡가속 1–2 m/s²), 차량 제어기는 깜빡이 양보로 권한 0.16–0.45 → 못 채운 요청이 포화로 집계. 이제 selfdrived 의 이벤트 추가 한 줄에서만 예외 처리: 깜빡이 한쪽 켜짐 + preLaneChange + 깜빡이 방향 컬럼 토크 150 이상이 8 프레임 연속(Phase 85 의 '운전자 관여' 기준, 노면 충격은 2–3 샘플에 부호가 뒤집힘)이었고 그 뒤 1.5 s 이내이면 steerSaturated 를 내지 않는다(8 건에서 밀기를 멈춘 뒤 안내까지 0.29–1.12 s; 건넌 뒤 힘을 빼거나 되잡는 동안에도 요청은 아직 미충족). 차선 변경 시작·조향·`lac.saturated` 는 그대로, 깜빡이 꺼짐·비상등·방향 바뀜·상태 이탈 시 즉시 해제, 손을 떼고 있으면 안내는 전과 같이 뜬다. 기록 신호로 판정 재생(12 루트 8.1 h, 기록된 시작 32 건 전부 재현): 깜빡이 8 건 348 프레임 → 0, 나머지 9 건(19–36 km/h 급회전 5, 노면 충격 b4 1463 s, 커브 한계 b1 765 s·a8 947 s 등) 프레임 수 동일, 8 건 밖에서 사라진 프레임 0, 토크를 0 으로 넣으면 전부 원래대로. 문턱 200(8 프레임)은 ac 1039 s(−178…−212) 를 놓치고, 유지 1.0 s 는 b4 1084 s 에 13 프레임이 남는다. 독립 재검: 기록된 시작 32 건 중 깜빡이·preLaneChange 14 건(8 묶음) 모두 시작 시점에 예외가 켜져 있고, 나머지 18 건은 깜빡이가 없어 예외 대상이 될 수 없음. Kill: `LC_PUSH_SAT_EXEMPT = False`. 실차 미확인. phase_tests 900 (Phase 88 포함).
* Phase 85 (11-27, 루트 b0–b6 = Phase 80–84 첫 실차 5.4 h, 보고서 §118): **노면 충격으로 커브 중 조향이 풀리던 것**. b4 1463 s·b6 4981 s(둘 다 북마크 직전, 75 km/h 커브, 손 뗌): 충격으로 MDPS 각도가 두 샘플 연속 0.3° 씩 튀자 '운전자가 핸들을 빠르게 돌린다'(Phase 38-3)로 보고 수동 프레임을 보냄 → 토크가 사라져 핸들이 17° → 0° 로 0.25 s 에 풀림(이 움직임이 다시 '빠름'이라 0.4–0.75 s 유지) → 차가 30–80 cm 벗어남. 수동 프레임은 운전자가 관여했을 때만 들어간다: 눌림 판정, 권한 0.5 미만, 또는 같은 부호의 컬럼 토크 150 Nm 이상이 8 프레임 이어짐(충격은 2–3 샘플 안에 부호가 뒤집힌다). 73 개 루트 1432 건 중 99 건(핸들이 중앙으로 풀린 21 건 포함)이 해당하고 그 근처에 panda 거절은 없었다. 운전자가 미는 경우는 전환이 0.02 s → 0.08 s 로 늦어진다. Kill: `WHEEL_OUTRUN_NEEDS_DRIVER = False`. phase_tests 878.
* Phase 84 (11-26, 보고서 §116, 조향 일관성 감사): 방향·상한·게이트 연속성·되돌림 스위치는 모두 일관됨을 확인(스위치를 끈 HEAD = 빌드 19454511, a7–a9 전 프레임 동일). 고친 것은 **상태 초기화 누락**: ① 조향이 꺼질 때 차선 맞춤 항(Phase 82)·'평소 위치'와 가중치(Phase 83)·차선 변경 블렌드 면제 카운터(Phase 80b)가 남아, 5 s 꺼졌다 켠 첫 프레임에 0.1e-3 1/m(70 km/h 약 0.3°)이 들어가고 다른 도로의 '평소 위치' 때문에 차선 항이 몇 초 1/4 로 줄 수 있었다 → 이전 항들과 같은 자리에서 지움. ② 차선 변경 뒤 '평소 위치'가 변경 시간이 5 s 를 넘느냐에 따라 유지되거나 잊혔다(기록 12 건이 5.0–7.9 s) → 차선 변경이면 항상 잊고 새 차선에서 3 s 워밍업. ③ 차선 확률 NaN 한 프레임이 차선 항 상태를 전부 0 으로 만들던 것 → 가중치 0 으로만 처리. Kill: `LANE_STATE_RESET = False`. **기록**: `steerFlags` 비트 14(차선 맞춤 항 작동)·15(회피로 차선 항 풀림) 추가 — 다음 주행에서 Phase 82/83 을 재생 없이 판정. 문서 정정: 81a 안내 속도(위), 80c 재생 수치(0x400 깜빡이 기준 12 건 중 5 건 개선, 누름 프레임 송신 변화 최대 3°·0.2 s), Phase 82 를 Phase 81 과 같게 되돌리려면 `LANE_FIT_GAIN = 0` + Phase 79 KE 에 더해 `LANE_AVOID_RELEASE = False`. phase_tests 864.
* Phase 83 (11-26, 보고서 §115): **회피 시 차선 보정 풀기**(solo 직결 경로). 모델이 평소 달리던 자리에서 일부러 벗어나려 할 때(공사 구간, 차로를 침범한 차, 자전거) 차선 중앙 항·차선 맞춤 항이 되돌려 당기지 않도록 한다. '평소 자리' = 2 s 앞의 (계획 − 차선 중앙)을 10 s 평균한 값; 계획이 거기서 벗어난 거리에서 커브 여유(0.25 × |요청 곡률| × L² / 2 — 모델은 커브를 원래 안쪽으로 자른다)를 뺀 값이 20 cm 를 넘으면 세 부분의 가중을 줄여 45 cm 에서 0, 푸는 것은 즉시·되돌리는 것은 1.5 s, 가중 0.5 미만이면 적분 정지(누설도 없음). 푸는 동안에는 평균을 절반 속도로만 갱신(긴 우회는 천천히 새 기준이 됨), 차선을 5 s 못 쓰면 기준을 잊고 다음 3 s 는 평균만 낸다(첫 한 프레임을 기준으로 삼으면 재생에서 풀림이 과다했다). 60 주행 8.1 h(손 뗀·두 선 인식): 완전히 풀리는 시간 0.45 %, 0.5 s 이상 3.4 회 / h, 그중 40 % 가 운전자 press 와 겹침(전체 평균 7 %). 실제 controlsd 재생(a7·a8·a9): 평균 가중 0.978–0.987, 완전히 풀림 0–0.4 %, Phase 82 의 커브 바깥 보정 3–9 % 감소. 실제 장애물이었는지는 로그로 확인 불가. Kill: `LANE_AVOID_RELEASE = False`. 실차 미확인. phase_tests 857.
* Phase 82 (11-26, 보고서 §113–114): **차선 맞춤 항**(solo 직결 경로, 45 km/h 이상) — 차선 중앙 항의 편차 비례 부분(Phase 77/79 KE)을 대체. 차 앞 1 s 거리의 차선 중앙에 2 차식을 맞춰 편차·차선 방향·차선 곡률을 얻고, 0.5–1.5 × 1.5 s 앞 구간에서 차를 중앙에 올리는 곡률(1.432 e / L² + 1.653 ψ / L + k_lane)과 모델 요청의 차이의 35 % 를 더한다(기존 가중·상한·0.3 s 저역 공유, 목표는 그대로 순정 카메라 기준 중앙). 방향은 카메라가 뒤축보다 1.8 m 앞에 있는 만큼 보정(정상 커브에서 측정한 ψ / k 중앙값 1.6–2.0 m; 보정이 없으면 방향 항이 0.2–0.5e-3 안쪽으로 밀어 나머지를 상쇄). 업스트림 Blendful 의 기하를 가져오되 곡률은 가까이에서 읽는다 — 1.5 s 앞에서 읽으면 시뮬에서 진입 안쪽 18 → 26 cm, 탈출 바깥 5 → 20 cm. 시뮬(측정한 맞춤 잡음, 0.5 s 선행, 팔 길이 오차 ±1 m, 모델 변형 7 종 × 편향 두 부호, R 400 m 65 km/h, Phase 79 대비): 커브 중 안쪽 10.4 → 6.5 cm(팔 오차에 따라 4.0–9.0), 진입 최대 안쪽 17.5 → 12.6, 탈출 바깥 4.9 → 4.8, S 커브 흔들림 30 → 21, 20 cm 스텝 오버슈트 14 → 13 %, 최악 지연 여유 0.50 → 0.44 s(85 km/h 0.37 → 0.40, 100 km/h 0.29 → 0.35), 직선 흔들림 8.4 → 6.7 cm, 핸들 움직임 동일. 실제 controlsd 재생(a9 348 s / a7 212 s 손 뗀 구간): 커브 바깥 보정 +0.035 → +0.121 / +0.097 → +0.138e-3, 직선 0.5 s 변화 표준편차 0.058 → 0.063 / 0.055 → 0.058e-3. Kill: `LANE_FIT_GAIN = 0.0` + `LANE_CENTER_KE = [0, 0.3e-3, 0.3e-3, 0.15e-3]`. 한쪽 차선 모드는 넣지 않음(§114). 실차 미확인. phase_tests 847.
* Phase 81 (11-24, 루트 a7–a9, 보고서 §112 선택 항목 A·B·C): **81a** 크루즈를 켜도 주차 래치를 풀지 않음(`PARKING_V2_CRUISE_FRAMES` 100 → 0) — 이 차는 버튼 한 번에 메인과 크루즈가 같이 켜지고 세 번의 출발 모두 주차장 안에서 눌러, a9 에서는 해제 뒤 26 s 를 차선 없는 곳에서 조향했다. 해제는 30 km/h 3 s 또는 차선 인식으로만. 래치 중 크루즈가 켜진 채 15 km/h 를 넘으면 1.5 s 뒤 'Steering Paused' 안내가 뜬다(25 km/h 하한은 크루즈가 꺼졌을 때만 해당하고 그때는 안내 자체가 없다 — Phase 84 감사에서 정정). 되돌리기: 100. **81b** 부팅 직후 panda RX 점검 플래그에도 안전 모드 전환 유예(시작 10 s·초기화 4 s)를 적용 — a9 11.64–12.56 s 의 controlsMismatch(1 Hz 점검이 모드 전환 순간에 걸림). Kill: `RX_CHECK_BOOT_GRACE = False`. **81c** 래치 없이 30 km/h 이상 3 s 를 달리면 'GPS 미수신' 주차 신호를 해제 — 30 km/h 위에서 제어기가 시작되면 첫 수신(오프라인 약 190 s)까지 신호가 살아 있어 첫 감속에서 주차 모드가 걸릴 수 있었다(관측된 적 없음). Kill: `PARKING_V2_GPS_CLEAR_ON_ROAD = False`. phase_tests 838.
* Phase 80 (11-24, 루트 a8·a9 = Phase 76–79 첫 실차, 보고서 §111): **깜빡이 해석 + 차선 변경 중 손을 놓은 뒤**. **80a** `BLINKERS_ALT`(0x400) 4 번 바이트 비트 0–2 는 램프 두 비트가 아니라 상태값 하나(1–3 좌: 처음 4 s / 4 s 뒤 / 정지, 4–6 우)였다 — 비트로 읽어 우측 깜빡이는 4.0 s 뒤 좌+우(비상등처럼)로, 좌측 깜빡이는 4.5 s 뒤 꺼진 것으로 보였다(가짜 좌측 a8 44 s / a9 8 s, 놓친 좌측 a9 10 s; 차체 제어기 0x3E3 램프 비트와 a8·a9 의 깜빡이 25 회 전부 대조). 상태값으로 해석하고, 깜빡이지 않는 신호이므로 0.5 s 램프 유지도 제거(꺼짐 인식 1.05 → 0.55 s). Kill: `BLINKERS_ALT_STATE = False`. **80b** op 자신의 차선 변경(laneChangeStarting)과 그 뒤 1 s 는 저신뢰 블렌드(6g)를 적용하지 않음 — 차선 변경 중에는 차선 확률이 0 이 되는 것이 정상인데 블렌드가 명령을 붙잡아, 손을 놓은 순간 모델은 이미 풀고 있는데 꺾던 값이 남았다(a9 503.4–504.1: +18e-4 유지, 모델 +11.6 → −12.8e-4). 깜빡이만 켠 상태·preLaneChange 는 그대로. Kill: `CONF_BLEND_LC_EXEMPT = False`. **80c** op 자신의 차선 변경 중 운전자가 손을 놓으면(press 없음 + 운전자 토크 260 Nm 미만 0.3 s) 깜빡이 양보(낮춘 오버라이드 문턱 45/100/150 Nm, 게인 상한 0.45)를 끝내고 평소 문턱·상한으로 — 놓은 뒤에도 컬럼 토크가 150–300 Nm 남아 완전 오버라이드로 읽혀, 송신 각도 = 핸들 각도인 채 차가 흘렀다(a9 377.3–379.1 1.75 s). 실제 카 컨트롤러 재생(a8·a9 차선 변경 12 건): 손 놓은 구간 권한 0.00–0.35 → 0.7–1.0 이 6 건, 나머지 변화 없음, press 중 송신 변화 0. 다시 잡으면 즉시 양보 복귀, BSM 쪽·preLaneChange 는 그대로. Kill: `LC_RELEASE_FRAMES = 0`. **80d** 차선 변경 도중 속도가 회전 desire 속도 아래로 떨어져도 차선 변경 desire 유지(a8 1838.7: 회전 desire 가 1 s 끼어들고 차선 변경 펄스가 두 번 들어감). Kill: `LANE_TURN_NOT_IN_LANE_CHANGE = False`. 재생·테스트만, 실차 미확인. phase_tests 832.
* Phase 79 (11-24, 보고서 §110): **차선 중앙 항의 편차 게인(KE) 하향** — Phase 77 값의 첫 주행 전 조정. a1·a7 에 맞춘 폐루프 시뮬(모델 변형 10 종)에서 Phase 77 의 `[0, 0.5e-3, 0.8e-3]` @ 45 / 60 / 80 km/h 는 20 cm 스텝 오버슈트 21 / 24 / 27 %(65 / 75 / 85 km/h; 방향 게인이 약한 변형 59–90 %), 최악 변형 지연 여유 0.27 / 0.19 / 0.12 / 0.04 s(65 / 75 / 85 / 100 km/h)였다 — §107 의 '오버슈트 ≤ 22 %'는 재현되지 않았다. 새 값 `LANE_CENTER_KE = [0, 0.3e-3, 0.3e-3, 0.15e-3]` @ 45 / 60 / 80 / 110 km/h: 오버슈트 14 / 12 / 11 %, 최악 여유 0.33 / 0.27 / 0.22 / 0.13 s, 시뮬 상 직선 흔들림 이득의 절반가량 유지(차이 0.2–0.6 cm, 분해능 2 cm 아래). 적분(직선 치우침)은 그대로. Kill: `LANE_CENTER_KE = [0, 0, 0, 0]`. 실차 미확인(Phase 76–79). phase_tests 820.
* Phase 78 (11-24, 보고서 §108–109): **진입 예고 조향**(solo 직결 경로). 모델 계획을 '알려 준 지연 + 0.10 s' 시점으로 다시 읽은 값과 현재 요청의 차이를, 그 차이가 요청을 같은 방향으로 키울 때(커브가 커지는 구간)만 더한다. 상한 0.15e-3(60 km/h 에서 핸들 약 0.5°), 앞으로의 곡률 0.15–0.4e-3 에서 가중 0 → 1(직선 제외), 0.6 s 워시아웃으로 시작 부분만 당기고 커브가 계속 커져도 도로 뺀다(반대 방향 펄스 없음). 탈출·정상 커브·차로 변경·방향지시등·운전자 조작·30 km/h 미만에는 작용하지 않음. 실제 controlsd 재생(a1 24 진입 / a7 3 진입): 요청 시작(20 % 시점) 50 ms 앞당김, 추가 곡률 최대 0.09e-3(약 0.3°), 작용 1.5 s, 개루프 안쪽 이동 중앙 7 cm(p90 13 cm); 직선에서 작용 1 %·최대 0.036e-3, 탈출 0. 워시아웃 없이는 상한에 3 s 머물러 안쪽 21 cm 였다. `STEER_FLAG_ENTRY_LEAD`(1 << 13). Kill: `ENTRY_LEAD_S = 0.0`. T2(진입 핸들 속도 제한)는 넣지 않음. phase_tests 816.
* Phase 77 (11-24, 루트 a7, 보고서 §107): **차선 중앙 항 보강 + 손 놓은 뒤 복귀**(solo). a7 직선에서 항은 평균 −0.12e-3(도로 횡경사 + 모델 선호)을 밀고 있었고 적분이 상한 0.15e-3 에 걸린 채 +5 cm 가 남았다 → `LANE_CENTER_KI` 0.03e-3 → 0.06e-3, `LANE_CENTER_I_CAP` 0.15e-3 → 0.30e-3. 커브(안쪽 15 cm)는 적분이 멈추고 2 s 앞 계획만 보는 비례항이 약해서 → 차 자신의 편차에 대한 비례항 추가 `LANE_CENTER_KE = [0, 0.5e-3, 0.8e-3]` @ 45 / 60 / 80 km/h(저속은 계획 항이 이미 강해 0; 두 비례항이 상한 공유, 0.3 s 저역). 루프 시뮬(a7 모델 법칙): 커브 안쪽 60 / 80 / 110 km/h 15.5 / 22.4 / 27.5 → 10.4 / 11.7 / 13.9 cm, 직선 20 s 뒤 오차 8.5–10.7 → 4.4–5.1 cm, 스텝 오버슈트 ≤ 22 %. 실제 controlsd 재생(a7 4 구간, 로그와 0.001–0.02e-3 일치): 고주파 성분 변화 없음. Kill: `LANE_CENTER_KE = [0, 0, 0]` + 위 두 값 복귀. 운전자 손이 요청을 잡고 있던 뒤(그립 앵커·각도 수동)의 진입 완화는 4 가 아니라 10 °/s 에서 시작(`ENGAGE_TAPER_DRIVER_START_DPS`; Kill 4.0). 정정: §106 의 '놓은 뒤 복귀 1.54 s'는 3 s 안에 다시 잡은 경우가 섞인 값 — 다시 잡지 않은 7 건은 각도 1° 이내 0.24 s, 게인 0.8 초과 0.52 s(a1 0.84 s)로 느려지지 않았다. phase_tests 810.
* Phase 76 (11-24, 루트 a7 = Phase 75 첫 실차 + 14 주행의 출발·도착, 보고서 §105): **주차 모드 규칙 교체**(solo). 진입: 30 km/h 미만 3 s + (|핸들| ≥ 300°, 후진, P, 또는 시동 뒤 GPS 가 아직 한 번도 안 잡힘 — 첫 수신·첫 해제 뒤에는 무효). 서행(크립)·문/벨트·시동 표식은 삭제(신호 대기에서 걸리던 원인). 해제: 30 km/h 이상 3 s, 또는 차선 ≥ 0.5(이전 0.8)·|핸들| < 30°·15 km/h 이상 3 s, 또는 운전자가 건 크루즈가 1 s 유지(15 km/h 이상, |핸들| < 30°, 요청이 핸들 10° 이내). Kill `PARKING_V2 = False`(이전 규칙 전체), `PARKING_V2_GPS_SIGNATURE`, `PARKING_V2_CRUISE_FRAMES = 0`. `CarControlSP.gpsFixSeen`(controlsd 가 gpsLocationExternal.hasFix 를 래치). 'Steering Paused' 안내: 운전자 조향 계열 사유(각도·저속 그립·휠 앞지름)에는 내지 않고, 주차 모드는 크루즈를 건 채 1.5 s 넘게 풀리지 않을 때만(`PAUSED_PROMPT_SKIP_REASONS`, `PAUSED_PROMPT_PARKING_NEEDS_CRUISE`). a7 재생(이전 규칙으로 로그와 일치): 첫 조향 217.8 → 139.0 s, 주차 모드로 조향 없던 시간 173 → 135 s, a7 의 안내 8 → 1 회 상당. phase_tests 802.
* Phase 75 (11-23, 보고서 §103–104): "누가 MDPS 에 명령하는가" 감사의 개선안 H1·H2·H4–H10 (H3 제외). 모두 solo 프로파일에서만 동작. **75a** TX 거버너를 50 km/h 부터 panda 식 그대로 한 단위 안쪽으로 — 전송 각속도 60/70/80/90 km/h 에서 20/10/10/10 → 40/30/20/20 °/s(실제 panda 라이브러리 5–130 km/h 거부 0; a1 재생 포화 16.2 → 4.6 s). Kill `TX_GOVERNOR_MIRROR`. **75b** 꺼 두기 재시도 대기를 아이콘 0 을 0.2 s 본 뒤 지움(60 s 에 2 회까지; 재점등 응답 0.9–9.4 → 0.3 s). Kill `LFA_HOLD_OFF_CLEAR_FRAMES = 0`. **75c** 묵은 주차 표식 정리(`PARKING_STALE_SIGNATURE_CLEAR`). **75d** 첫 제어 프레임을 핸들에 고정(`FIRST_FRAME_ANCHOR`). **75e** 순정 LFA 활성·panda 거부 3 프레임 연속·횡 허가 전에는 내부 게인 0(`ACI_HOLD_ZERO_UNRELAYED`), `CarControlSP.latGranted`(pandaStates 의 횡 허가) 가 False 인 동안 수동 프레임 + 요청을 핸들에 고정(`LAT_GRANT_GATE`, `LAT_GRANT_FROM_PANDA`) — 버튼으로 껐다 켠 직후의 튐 대책. **75f** 크루즈를 건 뒤 1.5 s 안에는 꺼 두기 확인 0.3 → 0.1 s(`LFA_HOLD_OFF_FAST_WINDOW_FRAMES = 0`). **75g** 추종 밴드를 MDPS 각도 기준으로, 밴드 종료 시 완화 1 회(`GW_FOLLOW_MDPS_REF`, `GW_FOLLOW_EXIT_TAPER`). **75h** 크립 구간을 벗어나 저속 게이트가 열릴 때 대기 1.0 → 0.3 s(`LOW_SPEED_SCEN_CREEP_EXIT_FRAMES = 100`), 손 뗀 저속 게인 천장 0–10 km/h 0.45·20 km/h 0.60(`ACIGAIN_LOWSPEED_RAISE_V = [0, 0, 0]`) — **저속 핸들 떨림 여부 주행 평가 필요**. **75i** 수동 사유 코드 `carStateSP.lateralPausedReason`, 카메라 정지·LFA 결함도 수동 표시. **75j** 모델 값이 비정상인 프레임에는 차선 중앙 항을 더하지 않음(`LANE_CENTER_NONFINITE_GUARD`). **75k** 'Turn Exceeds Steering Limit' 포화 경고 복구(요청이 수동이거나 순정 조향·추종 밴드 중에는 제외; `SAT_CHECK_UPSTREAM`). **75l** MADS 횡 불일치 카운터가 panda 와 일치하는 동안 감소(`LATERAL_MISMATCH_DECAY_FRAMES`). **75m** SCC 메인이 꺼진 채 LFA 버튼 → 켜지 않고 'Switch Cruise Main On' 안내(`LKAS_BUTTON_NEEDS_MAIN`); 메인이 켜진 상태에서 크루즈를 걸면 MADS 복귀(통합 인게이지 토글 켜짐일 때; `CRUISE_EDGE_ENABLE`). **75n** 횡제어 최저 속도 히스테리시스(5 km/h 에서 켜고 4 km/h 에서 끔; `LAT_MIN_SPEED_HYST_MS = 0`). **75o** 조향이 수동인 채 1 s(15 km/h 위, 운전자 미조작; 크루즈 중이면 0.1 s) → 'Steering Paused' + 사유 + 알림음(에피소드당 1 회, 20 s 에 1 회), 'Factory LFA Active'·꺼 두기 중지 안내(`lateral_info.PAUSED_PROMPT`, `FACTORY_LFA_INFO`). 차의 손 감지·주의 경고는 손대지 않음. `route_extract` v6(MADS·panda 허가·버튼·기어·선행차·FCA_ESA·카메라 프레임). 하지 않은 것: LKA_ASSIST/LKA_ICON 을 실제 조향에 묶기(계기판 관찰 뒤), panda 펌웨어. phase_tests 792.
* Phase 74 (11-22): 개발자 메뉴에서 `stock LFA with op (old)` 와 `stock LFA next start` 삭제 — 토글, 파라미터(`StockLfaWithOp`, `StockLfaCaptureNext`), 시동 켤 때 수집 주행을 시작하던 manager 분기까지 제거. 조향 프로파일은 항상 solo 이고 이전 동작은 코드 상수(`steer_profile.SOLO_DEFAULT = False` 또는 `LFA_HOLD_OFF = False`)로만 돌아간다. 순정 LFA 수집은 `stock LFA capture`(지금 전환, 시동 끄면 해제) 하나만 남는다. 장치에 남아 있던 두 파라미터 값은 읽지 않는다. 조향 동작 변화 없음. phase_tests 658(삭제된 기능의 테스트 9 건을 5 건으로 대체).
* Phase 73 (11-22, 루트 a1 = solo 첫 주행, 보고서 §101): a1 에서 Phase 72 는 설계대로였다(순정 LFA 활성 0 %, 전달 100 %, 펄스 3 회, 지연 학습 0.316 s). 드러난 세 가지를 solo 에서만 고침. (73a) 신호 대기는 주차장이 아니다 — 선행차 없는 정차가 '크립' 표식으로 주차 래치를 매번 다시 걸어(9 건 중 7 건) 출발 뒤 33 km/h 2 s 까지 4–6 s 씩 조향이 없었고(해제 33–46 km/h), 전에는 순정 LFA 가 그 구간을 메웠다. 래치 해제 속도를 넘겨 도로에 나온 뒤에는 크립 표식이 래치를 걸지 않음(실제 주차 표식 — 핸들 270° 이상·후진·P·문/벨트 — 이 다시 허용). a1 재생: 래치 9 → 2 건, 출발 뒤 조향 시작 33–55 → 18–24 km/h, 25–35 km/h 조향 시간 48 → 69 %. Kill: `ROAD_STOP_NO_PARKING = False`. (73b) 조향 진입 완화 — 대기 상태가 풀릴 때 요청이 핸들에서 명령으로 VM 한계 속도로 달려가는데 이제 MDPS 가 그대로 따라와 손 뗀 채 0.2 s 에 6.3° 까지 움직였다. 요청이 핸들에 고정됐던 뒤 1.5 s 동안 요청 속도를 4 → 30 °/s 로 제한. Kill: `ENGAGE_TAPER_FRAMES = 0`. (73c) 차선 중앙 항(controlsd 직접 경로) — 모델은 차를 차선과 나란히 두지만 중앙으로 당기는 힘이 약하다(action = 0.77 k_lane + 0.048 ψ + 0.55e-3 e: 76 km/h 에서 횡 스프링 0.24 1/s², 적분 없음). 그래서 a1 은 순정 카메라 기준 중앙에서 왼쪽 19 cm(순정 LFA +0.4 cm)에 머물고 커브에서 10–30 cm 안쪽으로 파고들었다(순정 0–8 cm). 미리보기 거리 v × 2 s 에서 계획이 차선 중앙을 지나도록 0.5 × 2(중앙 − 계획) / L² 를 더하고(0.4 m/s² 상한, 0.3 s 저역통과) 직선에서만 도는 느린 적분(0.03e-3 /(m·s), 상한 0.15e-3)으로 남는 치우침을 없앤다. 두 안쪽 차선 확률 0.5–0.8, 차로 폭 2.5–4.6 m 와 변화 25 % 이내, 방향지시등·차선 변경·눌림·소실 유지 아님, 30–45 km/h 에서 페이드 인. 루프 시뮬: 정상 오차 17.6 → 1–2 cm, 커브 안쪽 22 → 7 / 12 / 15 cm(50 / 76 / 100 km/h), 지연 +0.2 s·모델 이득 절반에도 안정. a1 재생: 직선에서 중앙 쪽으로 +0.21e-3, 좌 커브 바깥쪽으로 +0.22e-3, 명령의 0.3–5 Hz 성분은 변하지 않음. Kill: `LANE_CENTER_WEIGHT = 0.0`, `LANE_CENTER_KI = 0.0`. `controlsState.steerFlags` 비트 12. phase_tests 662(+19).
* Phase 72 (11-21, 루트 97–a0 + 69–93 재추출, 보고서 §96–98): **openpilot 단독 조향** — MDPS 는 우리 LKAS_ALT 가 아니라 차의 ADAS 제어기(0xCB)가 명령하고, 제어기는 순정 LFA 가 활성이 아닐 때만 우리 요청을 넘긴다(30 ms 뒤 1:1). Phase 71 까지는 'MADS ↔ 계기판 동기화 펄스'가 MADS 를 켤 때마다 순정 LFA 를 같이 켜서, 55 km/h 이상 op 조향 시간의 84–95 % 를 순정 LFA 가 몰았다(혼합 구간의 모든 지표가 순정 단독과 같음). Phase 59–69 가 'MDPS 특성'으로 맞춘 것은 그 중재였고 실제 MDPS 는 요청을 180 ms 뒤 0.95 로 따른다. (72a) 순정 LFA 꺼 두기: `LFAHDA_CLUSTER.LFA_ICON`(bus 1) 을 읽어 켜져 있으면(0.3 s) LFA 버튼 펄스 1 회, 1.5 / 3 / 6 / 10 s 간격 재시도, 해제 중(3)·모름(−1) 에는 보내지 않음, 60 s 에 8 회 넘으면 120 s 쉼; 카메라의 실제 버튼 비트는 제어기에 넘기지 않음(MADS 토글에는 그대로 사용). (72b) 직접 프로파일: carcontroller 의 커브 트림·스톨 킥·진입 부스트·탈출 리드·보상기, controlsd 의 lookahead / 지연 맞춤 / 진입 보조 / 추가 저역통과, latcontrol 7a 트림을 건너뛰고 모델 action 을 그대로 각도로(모델 신뢰도 가드·VM 한계·손 로직·저속 래치는 유지); lagd 는 시드 0.32 s·공개 상한 0.5 s·다른 프로파일의 캐시 버림·순정 LFA 활성 창 제외. (72c) 순정 LFA 가 활성/해제 중이면 요청을 핸들 ±1° 안에 — 전환 순간 쌓인 요청이 통째로 실리던 계단(266 건 중 3° 이상 32 %, 손 뗀 채 최대 11°) 제거. 순정 수집 주행 40 분에서 새 사슬을 그대로 재생(`e162`): 예측 핸들의 흔들림이 순정보다 작고(90+ 0.3–0.6 Hz 0.107 / 0.200°, 1.2–2.5 Hz 0.061 / 0.073°) 순정보다 70–100 ms 먼저 돈다. 개발자 메뉴 `stock LFA with op (old)`(Params `StockLfaWithOp`) = 이전 동작 그대로(조향이 꺼진 동안 전환). 기록: `carStateSP.gatewayFlags`(GW_*), `controlsState.steerFlags` 비트 11. Kill: `LFA_HOLD_OFF = False` 또는 `steer_profile.SOLO_DEFAULT = False`(전체), `GW_FOLLOW_BAND_DEG = 0`(72c). op 조향 중 계기판 LFA·HDA 아이콘은 꺼진다. phase_tests 643(+36).
* Phase 70b (11-21, 루트 8b–91): 순정 LFA 수집 모드의 ADAS 경고 수정 — `stock LFA capture` 를 켠 세 번 모두 카메라 계열 기능(하이빔 보조·전방 안전·차로 안전·속도 제한·부주의 경고)이 '점검'. 로그: 수집 세션 내내 panda 가 차 안전 모드(릴레이 가로챔)였고 passive 인 openpilot 은 송신하지 않아 **차가 0x110·0x362 를 한 프레임도 받지 못함**, 고장 신호는 그 0.5 s 뒤에 서서 세션 내내 유지. 원인: pandad 는 `FirmwareQueryDone`·`ControlsReady` 가 서 있으면 `CarParams` 의 안전 모드를 거는데 셋 다 다음 onroad 에지에서야 지워지고, 시동이 켜진 채 재시작하면 pandad 가 manager 보다 먼저 그 에지를 봐 **끝난 세션의 값으로 재무장**(passive card 는 `ControlsReady` 를 쓰지 않아 끝까지 그대로). 수정: 세션이 끝날 때(offroad 전환) manager 가 두 게이트를 삭제 → pandad 는 새 card 를 기다림(수집 주행은 elm327·릴레이 해제 유지). 설정 변경으로 인한 일반 재시작의 같은 구멍(약 10 s 무송신)도 함께 닫힘. 경고는 메시지가 다시 닿으면 1.2 s 안에 풀림 — 시동을 다시 걸 필요 없음. 예비 경로 `stock LFA next start` 토글(다음 시동을 처음부터 passive, 1 회용). d52fd252 에 넣었던 '릴레이 먼저 해제' 대기와 onroad cycle 2 s 는 원인이 아님이 확인돼 제거(재시작 타이밍은 b62f36a0 과 동일) (Kill: common/session_gates.py DROP_SESSION_GATES=False / common/stock_lfa_capture.py STOCK_LFA_CAPTURE=False)
* Phase 70 (11-15): 순정 LFA 수집 모드 — 가진 로그에는 순정 LFA 가 이 MDPS 를 직접 조향하는 프레임이 하나도 없어(카메라 0x110 은 전부 핸들 각도를 되돌려 보내는 대기 프레임), comma 4 개발자 화면의 quickboot mode 다음에 `stock LFA capture` 토글 추가. 켜면 openpilot 이 재시작해 그 주행을 passive(panda noOutput — 릴레이가 순정 카메라를 그대로 통과, "Dashcam Mode" 표시)로 달리고 로그는 평소대로 남긴다. **그 주행에만 유효**: 시동이 꺼지면 manager 가 해제하고, 부팅 때도 초기화(CLEAR_ON_MANAGER_START). 전환은 정차 중·미인게이지에서만 (Kill: common/stock_lfa_capture.py STOCK_LFA_CAPTURE=False)
* Phase 69 (11-15, 39 루트 재분석 §91–92): (69a) 70 km/h 이하 총 조향 시점 0.8 s — 멈춘 핸들은 요청이 움직이기 시작한 뒤 약 0.9 s 가 지나야 출발하고 이 시간은 요청 속도·간격·속도대와 무관(손 뗀 진입 71 건), 차로 변경 외 운전자 개입의 46–63 % 가 코너 진입; 실차에서 진입은 모델보다 240–330 ms, 탈출은 125–205 ms 늦음. LOOKAHEAD_DELAY_EXTRA_S 앞 세 구간 0.3 → 0.5, 셋째 구간점 62.5 → 70 km/h(80 km/h 부터는 학습 지연 그대로). (69b) 70 km/h 초과 탈출 리드 — 그 위는 추가 앞당김이 없고 63a 트림이 탈출을 더 늦춤(시뮬 530 → 595 ms): 명령이 풀리는데 핸들이 명령보다 0.5° 넘게 더 꺾여 있는 동안만 요청을 풀림 초과분 × 0.2 만큼 더 풀어 줌(상한 1.5°·명령의 절반, 핸들이 따라오면 0, 70 km/h 이하는 0). (69c) 커브 트림이 큰 잔차(데드밴드 밖 0.5 → 2°)에서 70 km/h 이하 최대 4 °/s — 2 °/s 램프는 1 s 에 6–34 % 만 전달되고 빠른 변화는 50–80 %. 전체 사슬 시뮬(RF / 출발 지연 반영 RFW, 이전 빌드 대비): 모델 → 차 지연 380 → 320 / 450 → 420 ms, 진입 30–55 km/h 380 → 345 / 375 → 340, 55–70 km/h 400 → 280 / 390 → 340, 70–90 km/h 545 → 485 / 480 ms, 탈출 70–90 km/h 595 → 505 / 500 ms, 의도 오차 −0.7 / −0.9 %, 저크 ×1.00–1.05. 실제 7a–7f 개루프: 트림 중앙값 3.0 → 4.0°(30–55 km/h)·2.7 → 3.6°(55–70), 와인드업 0.99 → 1.04 /분, 탈출 리드 작동 op 의 0.3–0.8 %(최대 0.5°) (Kill: LOOKAHEAD_DELAY_EXTRA_S=[0.3]*5·셋째 구간점 62.5 / EXIT_LEAD_GAIN=0 / CURVE_TRIM_FAST_RATE_DPS=0)
* Phase 68 (11-10): 총 조향 시점을 0.6 s 에 고정하지 않음 — 64b 는 모델 지연이 0.6 s 를 넘으면 controlsd 가 그만큼 되돌려(학습 0.69 → −0.09 s) 측정된 지연보다 늦게 조향했음. 이동분은 모자란 만큼만 채우고 음수가 되지 않게 → 총 시점 = max(모델 지연, 0.3 + E(v)); lagd 공개 상한 0.65 → 0.80 s 로 학습값 0.69 s 가 modeld·controlsd 에 그대로 전달. 전체 사슬 시뮬(RF, 298 창, 하네스 정정 후): 총 0.60 → 0.69 s 에서 모델 → 차 지연 420 → 380 ms, 55–70 km/h 코너 진입 480 → 400 ms, 저크·흔들림 변화 없음, 의도 오차 +0.3 %(55–70 km/h +3 %); 0.80 / 0.90 s 는 지연 290 / 260 ms 지만 의도 오차 +1.0 / +2.7 %(55–70 +8 / +13 %) (Kill: LOOKAHEAD_DELAY_PIN_TOTAL=True / lagd LAGD_PUBLISH_MAX_S=MAX_LAG)
* Phase 67 (11-10): Phase 66 뒤 재검토 3 건 — (67a) 모델에 내보내는 지연을 순정 상한 0.65 s 로 묶음: 66 이 학습값 0.69 s 를 그대로 modeld 의 신경망 입력·action 시점으로 넘겼는데 순정은 0.65 초과를 준 적이 없고, 총 조향 시점은 64b 로 0.6 s 고정이라 타이밍 이득도 없었음(학습·블록·캐시·lateralDelayEstimate 는 실제값 유지); (67b) 진입 선행 저크 예산이 모델 지연만큼 느슨해지던 것(0.65 에서 +36 %, 커브 프레임의 5–7 % 가 이 예산에 걸림) — 예산 구간에서 지연 이동분 제외; (67c) 스톡 모델 러너가 라이브 학습 토글을 무시하던 것(토글 off 면 0.35 s 이르게 조향) — modeld_v2·controlsd 와 같은 규칙으로 (Kill: lagd LAGD_PUBLISH_MAX_S=None / LOOKAHEAD_BUDGET_EXCLUDES_SHIFT=False / modeld LAT_DELAY_FOLLOWS_TOGGLE=False)
* Phase 63c (11-09, 7a–7f 개루프): 커브 트림 상한을 요청 크기에도 묶음 — 63a 가 고속 게이트를 1.5° 로 낮춘 뒤 속도 상한(70 km/h 4.86°, 87 km/h 2.9°)만으로는 1.6–4° 요청에 트림이 2–3.5 배까지 감겼음(개루프: 70–90 km/h 요청 ≥ 2×명령이 트림 시간의 57 %, 명령 1.6° 에 TX 5.9°, 3.9° 에 10.6°; 핸들은 명령의 60–75 % 를 따라 필요 트림은 0.5–1°). 트림 ≤ max(1.5°, 1.6 × |요청|) 추가(속도 상한과 min) — 1.6× 는 MDPS 전달률 0.385 까지 완전 추종분 허용, 90+/70–90/55–70 km/h 트림 시간의 5/23/7 % 만 자름. 시뮬 85 km/h 요청 1.65° 트림 3.09 → 2.64°, 큰 요청 불변 (Kill: CURVE_TRIM_CMD_CAP_K=0.0)
* Phase 66 (11-09, 7a–7f): 지연 학습값 0.60 s 는 탐색 상한 클립이었음 — lagd 는 지연 후보를 0.15–0.60 s 에서만 찾고 끝에 걸린 피크는 보간 없이 0.600 으로 돌려줘 이 차 수용 추정의 76 % 가 정확히 0.600(실제 명령→요 피크는 0.65–0.75 s, 중앙값 0.70 = Phase 60 의 639 ms). 넓히면 드러나는 분산(블록 0.48–0.85, 표준편차 > 0.1 → invalid → 캐시 삭제)은 창 안의 운전자 눌림 때문(낮은 추정의 87 % 가 0.5 s 미만 눌림 포함, 눌림 없는 창은 2.7 %). CCNC 프로파일: 탐색 1.0 s 까지, **60 s 창 안에 어떤 길이의 눌림도 없을 때만 수용**, 시드 0.65, 캐시 VERSION 2. e115 재생: 7c 31 분 완료, 최종 0.691 s·17 블록·표준편차 0.064, invalid 0 (총 조향 시점은 64b 로 0.6 s 유지) (Kill: lagd LAGD_MAX_LAG_S=MAX_LAG / LAGD_PRESS_FREE_S=0.0)
* Phase 64d (11-09, 7a–7f): 학습 전 지연 시드 — lagd 완료 전(unestimated)·캐시 없음이면 modeld 가 steerActuatorDelay + 0.2 = 0.30 s 를 받았으나, 측정 학습값은 0.55–0.60 s. CCNC 프로파일에서 이 기본값을 LAGD_SEED_S = 0.55 s 로 교체(get_msg 의 unestimated 분기만) — 부팅부터 모델이 실제 지연을 계획, 학습은 그대로 돌고 완료되면 학습 블록 평균이 덮음(어댑티브). Phase 64b 로 총 타이밍 불변(controlsd 앞당김이 0.3+0.3−모델지연이라 시드는 보정을 모델 계획으로 이동). e112 재생: 시드 on 이면 학습 전 modeld 0.55 즉시, 완료 후 학습값 0.553→0.569 추종, 최종 0.558 s·26 블록. 함께 조사한 '가벼운 터치 유지(64c)'는 효과 +1 %(가벼운 정전식 터치는 토크 350 문턱을 안 넘어 이미 학습 유지)라 기각 (Kill: lagd LAGD_SEED_S=None)
* Phase 65 (11-07, 7a–7f): GPS 첫 위치 3–7 분 대응 — 인터넷이 없고 부팅 시계가 OS 빌드 시각(실제보다 약 101 일 전)이라 ublox 에 시각을 못 주는 데다, pigeond 의 5 분 주기 almanac 백업이 수신기 동작 중에 시도돼 매번 NACK(주행당 5–9 회 전부)라 매 시동이 완전 냉시동. 부팅당 한 번 수신기 정지(UBX-CFG-RST 0x08) → 백업(UBX-UPD-SOS) → 재시작(0x09, 핫 스타트, GNSS 1–2 s 공백·조향 무관): fix 누적 12.5 분 뒤 2 s 이상 정차 중(정차가 없으면 누적 25 분에), 실패 시 5 분 뒤 재시도·최대 3 회. 7a–7f 재생: 네 주행 모두 1 회 실행(18.7–33.7 분) (Kill: pigeond ALMANAC_SAVE_STOPPED=False)
* Phase 64 (11-06, 7a–7f): (64a) 지연 학습(lagd)이 이 차에서 끝나지 않던 문제 — 순정 조건(상관 ≥ 0.95, 신뢰도 ≥ 0.7, ≥ 80 km/h, 핸들 press 뒤 2 s 제외)으로는 45 분 주행에 수용 추정 0–160(완료 500, 미완성 블록은 시동 off 에 소실); 원인은 MDPS 가 순수 지연이 아니라 상관 0.95 를 못 넘는 것(7c 탈락 2730 vs 수용 160, 수용값은 0.575–0.600 s 로 일정)과 80 km/h 조건·HOD 터치. 현대 CCNC(각도 조향) 차량은 상관 ≥ 0.9, 신뢰도 ≥ 0.5, ≥ 60 km/h, 회복 1 s, 0.5 s 이상 유지된 press 만 핸들 조작으로 인정 — 7a–7f 재생에서 7c 한 번에 ≥ 60 km/h 약 12 분 만에 완료, 학습값 0.56–0.57 s(블록 표준편차 0.07). (64b) 학습 완료 뒤 이중 앞당김 방지 — Phase 60 앞당김 0.3 s 는 모델이 0.3 s 지연을 들을 때 맞춘 값이라, controlsd 가 modeld 가 실제로 쓰는 지연을 읽어 E_eff = E + 0.3 − 모델 지연만 더하고 계획 기준 시점·진입 선행 창도 같은 만큼 이동(총 시점 유지, 학습된 부분은 모델 자신의 계획이 담당); 학습 전에는 동작 동일 (Kill: lagd CCNC_PROFILE=False / LOOKAHEAD_DELAY_FOLLOW_MODEL=False)
* Phase 63 (11-06, 7a–7f + 50–73): 코너 진입 늦음·고속 커브 덜 돎 대응 — 손 뗀 진입에서 TX 는 모델보다 0.69 s 앞서지만 핸들은 TX 출발 0.75 s 뒤에야 움직이고(98e912d 0.57 s), CCNC MDPS 는 요청의 변화 속도만 따름(위치 오차 무시, 0.7–2.2 °/s 아래 변화는 버림, 변화의 60–78 % 만 전달 — 재식별 플랜트 RF). (63a) 커브 트림 진입/유지 문턱·잔차 데드밴드를 속도별로 4/3/0.7° → 70 km/h 부터 1.5/1/0.35°(≥ 70 km/h 지속 커브의 67–74 % 가 4° 미만이라 트림이 꺼져 있었음, 요/모델 0.79–0.87), 상한은 70 km/h 까지 그대로·90 km/h 2.5°·108 km/h 부터 1.5°. (63b) 코너 진입 부스트: 명령이 느린 기준(τ 1 s)보다 바깥으로 1° 넘게 앞서는 동안 초과분 × 0.4 를 더하고, 정착하면 MDPS 문턱 아래인 0.5 °/s 로 빼서 핸들이 얻은 각도를 유지; 풀림·S 커브 반전·손 얹음·깜빡이·45 km/h 미만에는 없음, 상한 3.0/2.5/2.0°, steerFlags 비트 31. 전체 사슬 시뮬(298 창, 플랜트 M1·RF): 진입 지연 55–70 km/h 680 → 480 / 510 → 360 ms, 30–55 km/h 480 → 360 / 385 → 265 ms, ≥ 70 km/h 커브 전달 0.52 → 0.91–0.94, 의도 오차 −6 % / −3 %; 대가 고속 저크 ×1.09–1.29·흔들림 ×1.07–1.12(bf36aa2 실측이 98e912d 대비 저크 −48 ~ −56 % 인 여유 안). 실제 7a–7f 개루프: 부스트 작동 10–18 %(30–70 km/h), 크기 p50 0.6–0.8°·최대 3.0°. 저속 재평가: 상황별로는 빌드 탓 악화 없음(합산 악화는 교차로 회전 비중 23 vs 14 %, 스냅 대부분 운전자 조작) (Kill: ENTRY_BOOST_GAIN=0 / CURVE_TRIM_GATE_V=[4,4]·HOLD_V=[3,3]·DEADBAND_V=[0.7,0.7]·CAP [8.3,27.8]/[6,4])
* Phase 62 (11-05, 76–79): 안전 차량 모델값을 아이오닉 6 N 실제 제원으로 — panda 안전 펌웨어(hyundai_canfd_angle_models.h [11])와 carcontroller 의 보조 안전 VM 이 스포티지 기준값(조향비 13.7, 휠베이스 2.756 m)을 쓰고 있어 같은 ISO 횡저크·횡가속 한도가 이 차에선 11–16 % 낮은 핸들 각속도로 환산됐음(60 km/h 36.4 → 41.6 °/s, 100 km/h 15.6 → 17.2 °/s). 둘을 함께 CarSpecs(조향비 14.96, 휠베이스 2.965 m — 공개 제원 2,965 mm 일치, slip −4.919e-4)로 교체. 76–79 실주행 재생: 예측 거부 −40 %, 송신각 거버너 포화 4.7 → 4.0 %, ≥ 55 km/h 프레임당 허용 이동 p99 0.20 → 0.30°, 새 유형 위반 0. 주행 중 거부 9 건(≈ 4 /h)은 거버너 1 s 포화 뒤 블라인드 재동기(의도된 1 프레임 손실), 시동 직후 24 건은 무해. panda 안전 테스트(hyundai·canfd·i6n) 3600 통과. 다음 시동 때 panda 펌웨어 한 번 재설치 (Kill: 헤더 [11] 과 ANGLE_SAFETY_OWN_SPECS 를 함께 이전 값으로)
* Phase 61 (11-05, 31520b9 첫 주행 76–79): 60 km/h 이상 좌우 흔들림·코너 늦은 반응 대응 — Phase 59 보상기가 핸들이 따라오지 않는 동안(가볍게 얹은 손·1° 미만 요청 무시) 보정을 적분해 6° 클램프에 붙어 있다가(55–70 km/h 26.5 % vs 이전 0.6 %, 적분 포화 3.4 vs 1.1 회/분) 한꺼번에 풀려 흔들림(핸들 0.2–1 Hz 1.93 → 2.35°, 70–90 km/h 1.66 → 2.42°), 코너 진입은 차가 모델보다 518 → 639 ms 늦고 정점 핸들 0.75 → 0.56. 59b 재설계(보정분 누설 2 s·핸들 무반응 시 적분 정지·속도별 상한 6/5/4/3/3°)는 실제 76–79 개루프 재생에서 포화 2.2 → 0.1 회/분이지만 전체 사슬 시뮬에서 70–90 km/h 횡 저크 p95 0.57(트림·킥 0.35)이라 **보상기는 기본 끔**(59b 는 켤 때 쓰이도록 유지), 커브 트림·스톨 킥 복귀, Phase 60 계획 앞당김 전 속도 0.3 s — 시뮬 의도 오차 0.854 → 0.827e-3, 모델 → 차 지연 500 → 300 ms, 저크 0.34 → 0.35 (Kill: LOOKAHEAD_DELAY_EXTRA_S 전부 0 / 보상기 다시 켜기 MDPS_COMP_LAMBDA=2.0)
* Phase 60 (11-01, 102 라우트): 속도별 계획 기반 지연 맞춤 — 모델 action → 차 곡률 실측 지연 400/500/550/600 ms(40–55/55–70/70–90/90+ km/h, 모델 가정 375 ms, lagd 는 이 운전에서 미수렴). controlsd 가 action 을 모델 계획 곡률(요레이트/속도)을 따라 속도별 E 만큼 이동(30–40 +0.2 s, 40–55 +0.1 s, 55 이상 0; ±2.5·|E|/v² 상한, 25–30 km/h 페이드 인, 차로 변경 중 끔); Phase 59 의 직선 연장 미리보기는 끄고 MDPS 지연은 공통 0.20 s 로 재적합(대역별·공통·선형 교차검증 차이 1–2 %). 전체 사슬 시뮬(실제 controlsd + CarController + 식별 MDPS, 206 창): 모델 의도 오차 0.802 → 0.773e-3(Phase 59 이전 0.854), 모든 속도대 개선, 횡 저크 p95 0.74 → 0.62(59 이전 0.34) (Kill: LOOKAHEAD_DELAY_EXTRA_S 전부 0 / MDPS_COMP_PREVIEW=1)
* Phase 59 (11-01, 102 라우트): MDPS 역모델 보상기 — MDPS 가 요청 변화의 45–67 % 만 전달하고 남은 오차는 느리게 닫으며 스스로 복원되는 특성을 출력오차로 적합(교차검증 0.55–1.6° vs 순수 지연 1.9–5.3°), 역모델 + 핸들 피드백(λ 2/s, |TX − 기준| ≤ 6°)으로 요청 생성; 30 km/h 이상에서 커브 트림·스톨 킥 대체, 손 감지·press·gain < 0.5 이면 피드백 멈추고 명령 복귀. 실제 CarController 폐루프(528 창 192 분): 핸들−명령 RMS 2.37 → 2.14°, p95 4.1 → 2.8°, 지연 380 → 240 ms, 커브 전달률 0.54 → 0.99; 대가 간격 > 8° 2.7 → 4.5 %. 실시간 학습(RLS)은 고정값보다 낫지 않아 보류; steerFlags 비트 30 (Kill: MDPS_COMP_LAMBDA=0, 이전 코드 경로와 동일)
* Phase 58 (10-31, 라우트 50–73): 손 얹음 간격 상한 — 커브에서 요청이 핸들보다 5° 이상 앞선 채 쌓였다가(44 회/h) 손이 살짝 거들 때 한꺼번에 풀리는 '휙'(≥ 40 °/s 스냅 8.3 회/h, 35 건 중 33 건 뒤 파지; 간격 8–12° 24 %, ≥ 12° 48 %). 손이 얹힌 동안(보상 후 토크 ≥ 60, 40 미만 0.5 s 로 해제) 요청을 핸들 ± 6° 안으로, 20 °/s 로 좁히고 손 떼면 10 °/s 로 복귀. 재현: 스냅 직전 저장 간격 ≥ 8° 69 → 29 %, 기대 스냅 8.5 → 4.7; steerFlags 비트 29 (Kill: HAND_GAP_CAP_DEG=0)
* Phase 57 (10-17, 라우트 50–52 남산 S-벤드): (1) Phase 41 저확신 속도 캡이 저역 필터 출력에 매 프레임 다시 묶여 실효 0.4–0.7 °/s(설계 6)로 동작하던 버그 — 캡이 자기 출력 기준으로 램프; (2) 커브(|action| 1.5 → 3e-3)에서는 캡 6 → 30 °/s·6g 블렌드 해제(계획 신뢰) — 둘째 코너 1.5–4 s 지연 후 점프(차선 넘나듦) 해소, 전 로그에서 홀드 중 모델이 차 경로에 더 가까움 56–63 %·운전자 파지 2–4 배 (Kill: LOWCONF_CAP_OWN_STATE=False / LOWCONF_CURVE_K=[1e9,1e9])
* Phase 56 + 55c (10-14, 55b 실차 로그 근거): 56 — 교차로 회전 직후(차의 실제 곡률이 5 s 내 ≥ 8e-3, 모델이 절반 이하로 풀림) 차선 소실 홀드 금지·0 쪽 변화는 저확신 6 °/s 캡과 6g 블렌드 면제·홀드 중 반대 방향 운전자 토크 ≥ 200 해제 — 55b 주행의 op 원인 차선 넘어감 2 회(회전 곡률을 붙잡고 오른쪽 선 0.6 m 넘음)를 실제 state_control 재생으로 해소. 55c — 선행을 계획이 곡률 증가를 예측할 때 0.5, 풀림 0.2(연속·슬루), 데드밴드 0.15e-3, 직선 없음 — 55b 의 커브 끝 1.5 s 조기 풀림(정상 커브 6–10 cm 바깥 밀림) 제거, 진입 개선 유지 (Kill: TURN_EXIT_K=1e9 / LANE_DROPOUT_COUNTER_TQ=1e9 / WEIGHT_SHRINK=0.5·DEADBAND=0·GATE=[0,0])
* Phase 55b (10-14): Phase 55 를 Δ형으로 교체 — 모델 명령(action)을 대체하지 않고 그대로 둔 채, 계획이 예측하는 곡률 변화(요레이트/속도 0.9 s + tau − 0.3 s)의 절반을 더함(게이트 없음, 예산 0.7·(0.9+tau)/v²). 폐루프 시뮬(실측 오프셋에 맞춘 3 설정)에서 Phase 55 는 커브 차선 오프셋 +15–63 %(모델의 차선 되먹임 손실), 55b 는 이전 빌드 대비 −11–31 %·명령 떨림 −24 %·횡저크 −27 %; 실제 함수 재생 도로 곡률 대비 직선 −23 %·진입 −27 %·커브 −16 %·탈출 −15 %, 직선 명령 변화 0.091 → 0.068 (Kill: LOOKAHEAD_ORIENT_T_S=0.0 / LOOKAHEAD_ORIENT_WIDE_BUDGET=False)
* Phase 55 (10-14, 55b 로 대체): 룩어헤드 선행을 계획 3 차 피팅 곡률(0.24–0.37 s 앞) 대신 계획 요레이트 / 속도의 0.9 s + tau(v) 지점에서 읽고, 횡저크 예산도 같은 구간으로 확대 — 9 주행 39 만 프레임 재생 기준 0.45 s 뒤 도로 곡률 대비 명령 오차 직선 −23 %·진입 −30 %·커브 −27 %·탈출 −43 %, 직선 명령 떨림 0.091 → 0.083, 계획보다 먼저 부호가 바뀌는 프레임 0.2 % 중 97 % 는 도로도 같은 방향; 25–30 km/h 아래·차로 변경 중·계획 배열 이상 시 기존 경로(0.5 s 교차 전환); steerFlags 비트 9(요레이트 선행)·10(예산 제한) (Kill: LOOKAHEAD_ORIENT_T_S=0.0 / 예산만 되돌리기 LOOKAHEAD_ORIENT_WIDE_BUDGET=False)
* Phase 54 (10-13): 알림 볼륨 곡선 — 실내 소음 22 dB 이하 15 % · 30 dB 20 % · 42 dB 35 % · 48 dB 60 % · 56 dB 100 %(로그 보간); 정차 중 대부분의 알림이 upstream 대비 +4–8 dB (Kill: VOLUME_CURVE_I6N=False)
* Phase 53 (10-13): comma 4 UI 30 → 20 fps, 건너뛴 vblank 에서 소비 루프(ui_state.update) 실행 제거 — 프레임 단위 타이머(주행 중 밝기 타이머 등)가 2–3 배 빨리 흐르던 버그 수정, UI 부하 35 % → 약 15–25 %
* Phase 52 (10-13): UI 를 실시간 스케줄링에서 제외(SCHED_OTHER nice +5)하고 풀 코어 0–2 로 이동 — selfdrived 와 같은 코어·같은 FIFO 53 에서 차로 변경 알림 재그리기 프레임이 selfdrived 를 120 ms 막아 "System Lagging" 이 뜬 원인 제거; 제어 코어(3–7)에 다른 프로세스가 핀을 걸지 않는지 테스트로 보장
* Phase 51 (10-13): HOD 경고 해소용 가벼운 터치(0.09 s·100–250 Nm·EPS 미감지)를 파지로 보지 않도록 토크만의 양보 경로 0.3 s 디바운스 — 권한 하락 없음, steerFlags 비트 28 (Kill: HOD_TOUCH_DEBOUNCE_FRAMES=0)
* Phase 49 (10-12): 차선 소실 유지(Lane Lines Lost)를 양쪽 차선 < 0.30 + 손 뗀 0.3 s 로 한정, 잡으면 즉시 해제, 한쪽 복귀로 해제 — 라우트 3d–42 재생 39 → 10 래치 (Kill: LANE_DROPOUT_MAX_LM=1.01 / LANE_DROPOUT_HANDS_OFF=False / LANE_DROPOUT_EXIT_ON_ONE_LINE=False)
* Phase 47/48 (10-06): 부팅 GPIO udev 규칙 일괄화(콜드 부팅 코어 100 % → 41–45 %), modeld_v2 import 시 tinygrad 장치 탐색 제거
* Phase 46 (10-03): 부팅·관측성 — 46-1 모델 프로세스(modeld_v2) import 단계별 시간 기록(매 부팅 시작→main() 11–13 s, 원인 확인용 로그 1줄); 46-2 각도 제어 차량은 쓰지 않는 lateralTorqueParameters 를 selfdrived 준비 조건에서 제외(부팅 인게이지 ~1 s 지연·조향 시작 직후 통신 오류 경고 2.6–3 s 제거); 46-3 모델 첫 출력 전까지 "초기화 중" 유지(최대 30 s, 첫 출력 뒤 3 s) — 매 부팅 11 s "Communication Issue"·16 s "openpilot Unavailable" 경고 대신, 진입 가능 시점은 동일; 46-4 판정 플래그 controlsState.steerFlags(저확신 캡·룩어헤드 캡·신뢰도 블렌드·드롭아웃·이탈/BSM 홀드·진입 보조) · carStateSP.steerFlags(패스스루·주차·파지·빠른 하강·가속 양보 등 28비트), 로그 크기 변화 0 B; 패널 안전 모드 불일치 유예를 초기화 후 4 s 로도 보장(늦은 초기화로 부팅마다 Controls Mismatch 가 뜨는 것 방지); CI 에 tinygrad 서브모듈 추가(controlsd 계열 테스트 70건이 건너뛰어지던 문제) (Kill: INIT_MODEL_WAIT_MAX_S=6.0)
* Phase 45 (10-03): 주차 모드 래치를 차선이 선명한 도로에서 해제 — 안쪽 차선 확률 0.8 이상·15 km/h 이상·핸들 30° 미만·op 요청과 핸들 차이 10° 미만이 3 s 지속되면 해제(기존: 33 km/h 2 s). 새 전용 신호 CarControlSP.laneLineProbMin(값 없으면 0 → 해제 안 함). 차선이 선명한 동안 크롤 징후 미적립·해제 후 20 s 크롤 재진입 금지(깜빡임 방지), 급회전·후진·P단은 해제 직후에도 즉시 재진입. 실로그 재생: 4개 중 3개 라우트에서 일찍 해제, 잘못된 해제 0, op 조향 라우트당 +0.4–0.8 분 (Kill: PARKING_RELEASE_FRAMES=0)
* Phase 44a (10-02): 빠른 양보(42a 하강 바닥)의 파지 조건에 EPS 핸들 잡음 신호(350 Nm) 추가 — 깜빡이보다 먼저 핸들을 트는 차로 변경 등 350–400 Nm 밀기에서도 즉시 양보 (재생: 잡은 뒤 권한 ≤0.2 도달 p90 2.00 → 0.72 s, 손 뗀 상태 영향 없음) (Kill: GRIP_FLOOR_EPS_PRESSED=False)
* Phase 43 (09-23): 43a 42a 의 도시 빠른 하강을 디바운스된 파지에만 적용(토크 160 Nm 팔은 35a 속도표로 복귀) — 얹은 손에서 권한이 펌핑되며 생긴 저속·도시 핸들 떨림 회귀 수정(5–60 km/h 떨림 창 9–12 % → 14 %, 빠른 하강 창에서 32 %); 43b 운전자가 가속 페달을 밟고 1.5→3.0 m/s² 가속할 때(≥20 km/h) 권한 천장 1.0→0.5 배 (급가속 중 파지 분당 16–37 회 vs 정속 2–11) (Kill: TQ_ARM_FLOOR_V=RATE_DN_FLOOR_V / ACCEL_YIELD_SCALE_V=[1,1])
* Phase 42 (09-20, 을지로 좌회전 파지 충돌): 42a 도시 속도 파지 시 권한 하강 바닥 0.03/프레임(35a 의 60 km/h 이상 한정을 전 속도로; 도시 파지 후 바닥 도달 p50 0.80 s → ~0.2 s), 42b 700 driver-Nm 이상 밀기는 0.1 s 안에 바닥, 42c 파지 플래그 깜빡임 뒤 0.3 s 핸들 앵커 유지(0.1 s 이상 놓으면 해제) (Kill: RATE_DN_FLOOR_V=[0,0.03] / SHOVE_RATE_DN=0 / ANCHOR_HOLD_FRAMES=0)
* Phase 41 (09-17): 안쪽 차선 확률 < 0.3 이고 손 뗀 상태(≥30 km/h, 깜빡이·차선변경 아님)에서 조향 요청 각속도 6 °/s 캡, 해제 시 1 s 램프 — 병합·분기에서 모델 재정렬을 따라가는 낚아채기(운전자 반대 토크 21건 중 14건이 이 대역)를 느린 드리프트로 (Kill: LOWCONF_CAP_DPS=0); 41-2 룩어헤드 캡 0.27→0.32 s (코너 진입 플랜→차량 0.7 s 중 요청 측 손잡이)
* panda: MADS 측면 허용이 하트비트로만 회수됐을 때 op 준비 뒤 재요청(부팅 "Controls Mismatch: Lateral" 제거), IRQ 속도 폴트 자동 해제, FDCAN 오류 IRQ 폭주 가드
* 부팅·성능: QuickBootAuto(푸시 후 첫 부팅만 scons), CarParamsCache VIN 없이 사용 + CarParamsPersistent 폴백(FW 조회 8 s·OBD 창 생략), controlsd 모델 프레임 캐시 −30 %, card 스칼라 경로 −40 %, selfdrived/proclogd 코어 배치, proclogd 커널 스레드 제외·PSS 분산, comma 4 UI 30 fps·IRQ 코어 배치
* 도구: tools/i6nv3_bench(리플레이 관문, A/B, 추종 오차, 실차 프로브, MDPS 식별·폐루프/전체 사슬 시뮬 probes/qa), phase_tests, ROUTE8_REPORT §1–82

sunnypilot Version 2026.002.000 (2026-06-28)
========================
* What's Changed (sunnypilot/sunnypilot)
  * ui: update gates for certain toggles by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1830
  * release: ignore upstream IsReleaseBranch by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1831
  * manager: disable DEVELOPMENT_ONLY reset by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1833
  * sunnylink: fix max time offroad values by @nayan8teen in https://github.com/sunnypilot/sunnypilot/pull/1835
  * ui: show default model name by @nayan8teen in https://github.com/sunnypilot/sunnypilot/pull/1837
  * sunnylink: add CarParams fallback for brand-specific capabilities by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1839
  * sunnylink SDUI: tweak DisableUpdate param for clarity by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1842
  * Revert "DM: Lancia Delta HF Integrale model" by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1849
  * modeld_v2: safe model validation by @Discountchubbs in https://github.com/sunnypilot/sunnypilot/pull/1855
  * Revert "deprecate `carState.brake`" for Honda Gas Interceptor by @mvl-boston in https://github.com/sunnypilot/sunnypilot/pull/1860
  * sunnylink: deprecate legacy params metadata by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1862
  * ui: reset Enforce Torque Control and NNLC if both are enabled by @sunnyhaibin in https://github.com/sunnypilot/sunnypilot/pull/1863
* What's Changed (sunnypilot/opendbc)
  * Rivian: suppress ACM hold-the-wheel warning during MADS-only lateral by @lukasloetkolben in https://github.com/sunnypilot/opendbc/pull/465
  * Sync: `commaai/opendbc:master` → `sunnypilot/opendbc:master` by @sunnyhaibin in https://github.com/sunnypilot/opendbc/pull/479
  * safety: add option to ignore frequency check for RX checks by @sunnyhaibin in https://github.com/sunnypilot/opendbc/pull/480
  * Revert "deprecate carState.brake" for Honda Gas Interceptor by @mvl-boston in https://github.com/sunnypilot/opendbc/pull/481
* New Contributors (sunnypilot/sunnypilot)
  * @mvl-boston made their first contribution in https://github.com/sunnypilot/sunnypilot/pull/1860
* Full Changelog: https://github.com/sunnypilot/sunnypilot/compare/v2026.001.007...v2026.002.000
************************
* Synced with commaai's openpilot (v0.11.1)
  * master commit 69e2c321e49760e52f7983eaa0a5f77cb95de637 (June 02, 2026)
* New driver monitoring model
* Improved image processing pipeline for driver camera
* Improved thermal policy for comma four
* Acura MDX 2022-24 support thanks to mvl-boston!
* Rivian R1S and R1T 2025 support thanks to lukasloetkolben!

sunnypilot Version 2026.001.000 (2026-05-06)
========================
* What's Changed (sunnypilot/sunnypilot)
  * Complete rewrite of the user interface from Qt C++ to Raylib Python
  * comma four support
  * ui: sunnypilot toggle style by @nayan8teen
  * ui: fix scroll panel mouse wheel behavior by @nayan8teen
  * ui: sunnypilot panels by @nayan8teen
  * sunnylink: centralize key pair handling in sunnylink registration by @devtekve
  * ui: reimplement sunnypilot branding with Raylib by @sunnyhaibin
  * ui: Platform Selector by @Discountchubbs
  * ui: vehicle brand settings by @Discountchubbs
  * ui: sunnylink client-side implementation by @nayan8teen
  * ui: `NetworkUISP` by @Discountchubbs
  * ui: add sunnypilot font by @nayan8teen
  * ui: sunnypilot sponsor tier color mapping by @sunnyhaibin
  * ui: sunnylink panel by @nayan8teen
  * ui: Models panel by @Discountchubbs
  * ui: software panel by @Discountchubbs
  * modeld_v2: support planplus outputs by @Discountchubbs
  * ui: OSM panel by @Discountchubbs
  * ui: Developer panel extension by @Discountchubbs
  * sunnylink: Vehicle Selector support by @sunnyhaibin
  * [TIZI/TICI] ui: Developer Metrics by @rav4kumar
  * [comma 4] ui: sunnylink panel by @nayan8teen
  * ui: lateral-only and longitudinal-only UI statuses support by @royjr
  * sunnylink: elliptic curve keys support and improve key path handling by @nayan8teen
  * sunnylink: block remote modification of SSH key parameters by @zikeji
  * [TIZI/TICI] ui: rainbow path by @rav4kumar
  * [TIZI/TICI] ui: chevron metrics by @rav4kumar
  * ui: include MADS enabled state to `engaged` check by @sunnyhaibin
  * Toyota: Enforce Factory Longitudinal Control by @sunnyhaibin
  * ui: fix malformed dongle ID display on the PC if dongleID is not set by @dzid26
  * SL: Re enable and validate ingestion of swaglogs by @devtekve
  * modeld_v2: planplus model tuning by @Discountchubbs
  * ui: fix Always Offroad button visibility by @nayan8teen
  * Reimplement sunnypilot Terms of Service & sunnylink Consent Screens by @sunnyhaibin
  * [TIZI/TICI] ui: update dmoji position and Developer UI adjustments by @rav4kumar
  * modeld: configurable camera offset by @Discountchubbs
  * [TIZI/TICI] ui: sunnylink status on sidebar by @Copilot
  * ui: Global Brightness Override by @nayan8teen
  * ui: Customizable Interactive Timeout by @sunnyhaibin
  * sunnylink: add units to param metadata by @nayan8teen
  * ui: Customizable Onroad Brightness by @sunnyhaibin
  * [TIZI/TICI] ui: Steering panel by @nayan8teen
  * [TIZI/TICI] ui: Rocket Fuel by @rav4kumar
  * [TIZI/TICI] ui: MICI style turn signals by @rav4kumar
  * [TIZI/TICI] ui: MICI style blindspot indicators by @sunnyhaibin
  * [MICI] ui: display blindspot indicators when available by @rav4kumar
  * [TIZI/TICI] ui: Road Name by @rav4kumar
  * [TIZI/TICI] ui: Blue "Exit Always Offroad" button by @dzid26
  * [TIZI/TICI] ui: Speed Limit by @rav4kumar
  * Reapply "latcontrol_torque: lower kp and lower friction threshold (commaai/openpilot#36619)" by @sunnyhaibin
  * [TIZI/TICI] ui: steering arc by @royjr
  * [TIZI/TICI] ui: Smart Cruise Control elements by @sunnyhaibin
  * [TIZI/TICI] ui: Green Light and Lead Departure elements by @sunnyhaibin
  * [TIZI/TICI] ui: standstill timer by @sunnyhaibin
  * [MICI] ui: driving models selector by @Discountchubbs
  * [TIZI/TICI] ui: Hide vEgo and True vEgo by @sunnyhaibin
  * [TIZI/TICI] ui: Visuals panel by @nayan8teen
  * Device: Retain QuickBoot state after op switch by @nayan8teen
  * [TIZI/TICI] ui: Trips panel by @sunnyhaibin
  * [TIZI/TICI] ui: dynamic ICBM status by @sunnyhaibin
  * [TIZI/TICI] ui: Cruise panel by @sunnyhaibin
  * ui: better wake mode support by @nayan8teen
  * Pause Lateral Control with Blinker: Post-Blinker Delay by @CHaucke89
  * SCC-V: Use p97 for predicted lateral accel by @yasu-oh
  * Controls: Support for Torque Lateral Control v0 Tune by @sunnyhaibin
  * [TIZI/TICI] ui: ensure null checks for `CarParams` and `CarParamsSP` by @sunnyhaibin
  * [TIZI/TICI] ui: use `vCruiseCluster` and `vEgoCluster` for SLA `preActive` by @sunnyhaibin
  * Fix display of values when using use_float_scaling by @CHaucke89
  * models: fix default & index "0" by @nayan8teen
  * [TIZI/TICI] visuals: Improved speed limit by @angaz
  * ICBM: ensure button timers update on disable to clear stale presses by @jamesmikesell
  * [TIZI/TICI] ui: simplify Smart Cruise Control text rendering by @sunnyhaibin
  * controlsd: fix steer_limited_by_safety not updating under MADS by @zephleggett
  * soundd: trigger timeout warning during MADS lateral-only by @zephleggett
  * pandad: flasher for Rivian long upgrade module by @lukasloetkolben
  * modeld_v2: tinygrad transformation warp by @Discountchubbs
  * tools: block `manage_sunnylinkd` in sim startup script by @sunnyhaibin
  * [MICI] ui: need superclass `_render` in `HudRendererSP` by @sunnyhaibin
  * [TIZI/TICI] ui: Speed Limit Assist active status by @sunnyhaibin
  * ui: reimplement "Screen Off" option to Onroad Brightness by @sunnyhaibin
  * ui: don't hide steering wheel when blindspot disabled by @royjr
  * ui: Speed Limit Assist `preActive` improvements  by @sunnyhaibin
  * ui: consolidate Speed Limit Assist `preActive` status rendering by @sunnyhaibin
  * [MICI] ui: Speed Limit Assist `preActive` status by @sunnyhaibin
  * sunnypilot modeld: remove thneed modeld by @Discountchubbs
  * modeld_v2: decouple planplus scaling from accel by @Discountchubbs
  * sunnylink: Handle exceptions in `getParamsAllKeysV1` to log crashes by @devtekve
  * [TIZI/TICI] ui: Developer UI cleanup by @sunnyhaibin
  * [TIZI/TICI] ui: dynamic alert size by @nayan8teen
  * i18n(fr): Add French translations by @didlawowo
  * Toyota: Stop and Go Hack (Alpha) by @sunnyhaibin
  * ui: `AlertFadeAnimator` for longitudinal-related statuses by @sunnyhaibin
  * pandad: gate unsupported pandas before flashing by @sunnyhaibin
  * Rivian: Flash xnor's Longitudinal Upgrade Kit prior supported panda check by @lukasloetkolben
  * [TIZI/TICI] ui: add back gate steering arc behind toggle by @sunnyhaibin
  * ui: gate Onroad Brightness Delay on readiness by @sunnyhaibin
  * ui: add new timer options for Onroad Brightness Delay by @sunnyhaibin
  * [TIZI/TICI] ui: branch switcher is always available by @sunnyhaibin
  * pandad: always prioritize internal panda by @sunnyhaibin
  * sunnylinkd: fetch compressed params schema by @sunnyhaibin
  * sunnypilot locationd: remove unused car_ekf filter by @sunnyhaibin
  * modeld_v2: update deprecated temporalPose ref by @sunnyhaibin
  * NNLC: restore pre-v1 PID gains in torque extension by @mmmorks
  * MADS safety: enable heartbeat and lateral controls mismatch checks by @sunnyhaibin
  * [MICI] ui: models panel enhancements by @nayan8teen
  * [TIZI/TICI] ui: fix unintended selection while scrolling in TreeOptionDialog by @TheSecurityDev
  * tools: script for video concatenation by @Discountchubbs
  * tools: profile memory usage by @Discountchubbs
  * [TIZI/TICI] ui: remove per-frame param sync by @sunnyhaibin
  * [MICI] ui: always offroad by @nayan8teen
  * controls: always default Torque Lateral Control to v0 Tune by @sunnyhaibin
  * Revert "controls: always default Torque Lateral Control to v0 Tune" by @sunnyhaibin
  * Reapply "controls: always default Torque Lateral Control to v0 Tune" (#1806) by @sunnyhaibin
  * [MICI] ui: add sunnylink info & connectivity check by @nayan8teen
  * sunnylink: Remove unused API endpoint by @devtekve
  * DM: wheel touch enforcement in MADS by @sunnyhaibin
  * torque: show static override values in Dev UI & gate `useParams` on custom torque tune by @sunnyhaibin
  * MADS: suppress espActive event when long is not engaged by @sunnyhaibin
  * sunnylink: SDUI by @sunnyhaibin
  * [MICI] ui: align upstream changes with sunnypilot settings buttons by @nayan8teen
  * ui: fix cellular toggles by @AmyJeanes
  * sunnylink: switch athena domain by @devtekve
  * Platform List: dynamically migrate CarPlatformBundle by @sunnyhaibin
* What's Changed (sunnypilot/opendbc)
  * Honda: DBC for Accord 9th Generation by @mvl-boston
  * FCA: update tire stiffness values for `RAM_HD` by @dparring
  * Honda: Nidec hybrid baseline brake support by @mvl-boston
  * Subaru Global Gen2: bump steering limits and update tuning by @sunnyhaibin
  * Toyota: Enforce Stock Longitudinal Control by @rav4kumar
  * Nissan: use MADS enabled status for LKAS HUD logic by @downquark7
  * Reapply "Lateral: lower friction threshold (#2915)" (#378) by @sunnyhaibin
  * HKG: add KIA_FORTE_2019_NON_SCC fingerprint by @royjr
  * Nissan: Parse cruise control buttons by @downquark7
  * Rivian: Add stalk down ACC behavior to match stock Rivian by @lukasloetkolben
  * Tesla: remove `TESLA_MODEL_X` from `dashcamOnly` by @ssysm
  * Hyundai Longitudinal: refactor tuning by @Discountchubbs
  * Tesla: add fingerprint for Model 3 Performance HW4 by @sunnyhaibin
  * Toyota: do not disable radar when smartDSU or CAN Filter detected by @sunnyhaibin
  * Honda: add missing `GasInterceptor` messages to Taiwan Odyssey DBC by @mvl-boston
  * GM: remove `CHEVROLET_EQUINOX_NON_ACC_3RD_GEN` from `dashcamOnly` by @sunnyhaibin
  * GM: remove `CHEVROLET_BOLT_NON_ACC_2ND_GEN` from `dashcamOnly` by @sunnyhaibin
  * Hyundai Longitudinal: deprecate ramp update for dynamic tune by @Discountchubbs
  * Rivian: long upgrade messages on bus 1 by @lukasloetkolben
  * Toyota: Stop and Go Hack (Alpha) by @sunnyhaibin
  * Toyota: gate Smart DSU behind Alpha Longitudinal by @sunnyhaibin
  * Toyota: Gas Interceptor always set `standstill_req` by @sunnyhaibin
  * MADS safety: dedicated `controls_allowed_lateral` by @sunnyhaibin
  * Platform List: include community supported platforms by @sunnyhaibin
* New Contributors (sunnypilot/sunnypilot)
  * @TheSecurityDev made their first contribution in "ui: fix sidebar scroll in UI screenshots"
  * @zikeji made their first contribution in "sunnylink: block remote modification of SSH key parameters"
  * @Candy0707 made their first contribution in "[TIZI/TICI] ui: Fix misaligned turn signals and blindspot indicators with sidebar"
  * @CHaucke89 made their first contribution in "Pause Lateral Control with Blinker: Post-Blinker Delay"
  * @yasu-oh made their first contribution in "SCC-V: Use p97 for predicted lateral accel"
  * @angaz made their first contribution in "[TIZI/TICI] visuals: Improved speed limit"
  * @jamesmikesell made their first contribution in "ICBM: ensure button timers update on disable to clear stale presses"
  * @zephleggett made their first contribution in "controlsd: fix steer_limited_by_safety not updating under MADS"
  * @lukasloetkolben made their first contribution in "pandad: flasher for Rivian long upgrade module"
  * @didlawowo made their first contribution in "i18n(fr): Add French translations"
  * @mmmorks made their first contribution in "NNLC: restore pre-v1 PID gains in torque extension"
* New Contributors (sunnypilot/opendbc)
  * @AmyJeanes made their first contribution in "Tesla: Fix stock LKAS being blocked when MADS is enabled"
  * @mvl-boston made their first contribution in "Honda: Update Clarity brake to renamed DBC message name"
  * @dzid26 made their first contribution in "Tesla: Parse speed limit from CAN"
  * @firestar5683 made their first contribution in "GM: Non-ACC platforms with steering only support"
  * @downquark7 made their first contribution in "Nissan: use MADS enabled status for LKAS HUD logic"
  * @royjr made their first contribution in "HKG: add KIA_FORTE_2019_NON_SCC fingerprint"
  * @ssysm made their first contribution in "Tesla: remove `TESLA_MODEL_X` from `dashcamOnly`"
* Full Changelog: https://github.com/sunnypilot/sunnypilot/compare/v2025.002.000...v2026.001.000
************************
* Synced with commaai's openpilot (v0.11.1)
  * master commit c001f3c9b490a80e69539f0af6022f6e07ceb721 (April 16, 2026)
* New driver monitoring model
* Improved image processing pipeline for driver camera
* Rivian R1S and R1T 2025 support thanks to lukasloetkolben!
* New driving model #36798
  * Fully trained using a learned simulator
  * Improved longitudinal performance in Experimental mode
* Reduce comma four standby power usage by 77% to 52 mW
* Kia K7 2017 support thanks to royjr!
* Lexus LS 2018 support thanks to Hacheoy!
* Improved inter-process communication memory efficiency
* comma four support

sunnypilot Version 2025.002.000 (2025-11-06)
========================
* What's Changed (sunnypilot/sunnypilot)
  * models: bump model json to v8 by @Discountchubbs
  * Bug: Model UI Crash Fix by @nayan8teen
  * controlsd: add `CP_SP` to `get_pid_accel_limits` by @THERoenPR
  * sunnylink: update uploader button logic to support novice tier and above by @devtekve
  * Tesla: Coop Steering by @AmyJeanes
  * ui: update discord references and add forum widget by @devtekve
  * ui: Fix spacing in sunnylink panel by @devtekve
  * docs: Update README installation branches and discord links by @mpurnell1 in
  * stats: sunnylink integration by @devtekve
  * bug: Fix initial registration for sunnylink by @devtekve
* What's Changed (sunnypilot/opendbc)
  * Honda: add brake hold messages for Clarity by @mvl-boston
  * interface: add `CP_SP` to `get_pid_accel_limits` method signature by @roenthomas
  * Honda: use fixed accel min/max constants for Gas Interceptor by @roenthomas
  * Tesla: Coop Steering by @AmyJeanes
* New Contributors (sunnypilot/sunnypilot)
  * @THERoenPR made their first contribution in "controlsd: add `CP_SP` to `get_pid_accel_limits`"
  * @AmyJeanes made their first contribution in "Tesla: Coop Steering"
  * @mpurnell1 made their first contribution in "docs: Update README installation branches and discord links"
* Full Changelog: https://github.com/sunnypilot/sunnypilot/compare/v2025.001.000...v2025.002.000

sunnypilot Version 2025.001.000 (2025-10-25)
========================
* 🛠️ Major rewrite
  * Most features are intended to be identical to previous versions with slight improvements
  * Fully adopts upstream commaai’s openpilot, opendbc (car interface and safety), and panda test suites to ensure consistent safety compliance and reliability across all systems
  * Added regression testing to verify expected behavior and maintain stability across core modules
  * Aligns with comma.ai’s safety policy: preserving driver monitoring, actuation checks, and safety test suite coverage
  * Some features have not yet been reimplemented in this rewrite and are temporarily disabled in this release. They may return in future releases once fully ported and validated. See the end of the changelog to get a list of what's not going to be present.
* 🌟 Major Features & Systems
  * Modular Assistive Driving System (MADS)
    * Complete driving assistance framework
  * Driving Model Manager
    * Custom driving model selection with support for about 86 models (as of writing), from Night Strike (October 2023) up to The Cool People’s Models (October 2025)
  * Neural Network Lateral Control (NNLC) (Formerly NNFF)
    * Advanced torque-based lateral control
  * Dynamic Experimental Control (DEC)
    * Intelligent longitudinal control adaptation
  * Speed Limit Assist (SLA)
    * Comprehensive speed limit integration featuring @pfeiferj's `mapd` for offline map limits downloads, a Speed Limit Resolver for sourcing data (from car, map, combined, etc), on-screen UI for Speed Limit Information/Warning, and Speed Limit Assist (SLA) to adjust cruise speed automatically.
    * Currently disabled for Tesla with sunnypilot Longitudinal Control in release and Rivian with sunnypilot Longitudinal Control in all branches
      * May return in future releases
  * Intelligent Cruise Button Management (ICBM)
    * System designed to manage the vehicle’s speed by sending cruise control button commands to the car’s ECU.
  * Smart Cruise Control Map & Vision (SCC-M / SCC-V)
    * When using any form of long control (sunnypilot longitudinal control or ICBM) it will control the speed at which you enter and perform a turn by leveraging map data (SCC-M) and/or by leveraging what the model sees about the curve ahead (SCC-V)
  * Vehicle Selector
    * If your vehicle isn’t fingerprinted automatically, you can still use the vehicle selector to get it working
  * sunnylink Integration
    * Cloud connectivity and settings backup/restore
    * PENDING: The infrastructure is ready for remote setting management, including remote driving model switching. An announcement will be made when this is ready to use in current and future releases.
  * External Storage Support
    * Expanded storage options
  * mapd Integration (thanks to @pfeiferj)
    * Allow downloading OpenStreetMap databases for your area, which could be useful for Speed Limit Assist (SLA)
* User Interface Enhancements
  * Complete UI Redesign from Default openpilot Experience
    * A total overhaul of the sunnypilot offroad user interface for a modern and intuitive experience.
  * New Settings Panels
    * Reorganized settings into dedicated panels: Steering, Longitudinal, Vehicle, Models, Visuals, Display, and Trips.
  * Advanced Controls Toggle
    * Out of the box experience has a slightly reduced set of settings for a lower barrier of entry, once you are ready, you can get a few extra settings by toggling on the Advanced Controls.
  * Models Panel
    * A dedicated panel for model management, featuring a download manager, model folders, a favorites system, fuzzy search, and a cache refresh button.
  * Visuals & Display
    * Extensive customization options including brightness controls, custom interactivity timeouts, green light indicator, lead vehicle indicator, on-screen turn signals, blind spot indicators, lead chevron info, standstill timer, road name display, and a Tesla-like 🌈 rainbow road path.
  * Screen Off while driving
    * Options to turn the screen off while driving and customize wake-up behavior for alerts.
  * Branch & Platform Selectors
    * Improved software management with a searchable branch selector and a platform selector that displays the current fingerprint.
  * Developer UI
    * An enhanced developer UI with better alert positioning and an integrated error log viewer.
  * Convenience Features
    * Added an “Exit Offroad” button, “Always Offroad” mode, Quiet Mode, and customizable max time offroad settings.
  * OpenStreetMap Database Downloader
    * The OpenStreetMap database downloader now includes a search feature for easily finding areas.
* Model and AI Improvements
  * Modular Model Backend
    * Major refactor of `modeld` to support modular runners (SNPE, thneed, tinygrad) and dynamic model inputs.
  * Enhanced Model Outputs
    * Models now provide additional outputs like “turn desires” for improved control.
  * Live Parameter Adjustments
    * Support for live delay adjustments and software delay controls directly from the UI.
  * Model Management
    * Added model caching, automatic refresh capabilities, and shape inference from inputs for better compatibility.
* Control Systems
  * Pause Lateral on Blinker
    * Option to temporarily pause lateral control when the turn signal is active.
  * Custom ACC Setpoint Increments
    * Configure custom increments for adjusting the ACC set speed for applicable vehicle platforms.
  * Steering on Brake Press
    * Customizable steering behavior when the brake pedal is pressed.
  * Enforce Torque Lateral Control
    * New customized settings for fine-tuning torque-based steering.
  * Automatic Lane Change
    * Support for automatic lane changes, including a mode to disable it.
* Technical Infrastructure
  * Custom Cereal Implementation
    * Migrated sunnypilot-specific events, car parameters, and car controls to a dedicated cereal for better compatibility and performance.
  * Car Interface Abstractions
    * Refactored car interfaces to support brand-specific settings and easier integration.
  * Param Store Caching
    * Implemented a cache for the parameter store to reduce startup times, with support for live parameter updates.
  * Enhanced Error Handling
    * Improved exception management and Sentry logging for better stability and debugging.
  * Docker & CI/CD
    * Full Docker image support, a dedicated GitHub runner service, and comprehensive improvements to the entire CI/CD pipeline for automated testing, building, and releasing.
* Bug Fixes and Stability
  * Registration Requirement Removed
    * No longer necessary to register the device to go onroad.
  * Panda Firmware Checks
    * Improved firmware checks to gracefully handle deprecated Panda devices.
  * Numerous Fixes
    * Addressed a wide range of bugs across the system for a more stable and reliable experience.
* Developer Experience
  * CLion IDE integration and external tools
  * Comprehensive testing and build automation
  * Model building and publishing automation
  * UI preview generation and testing
  * Release drafting and version management
  * Code quality and maintenance workflows
* Translations and Localization
  * Korean translation updates
  * Automated translation management system
* ❌ Removed
  * Navigate on openpilot (NoO)
    * Navigate on openpilot (NoO) has been removed as upstream is prioritizing improving the driving model’s capabilities and simplifying the training stack.
    * The feature may return in a future upstream release by comma.ai once model improvements from upstream make it more reliable.
  * Visuals: Rocket Fuel
  * Visuals: Displaying Braking Status
  * Vehicle: Toyota - Enforce Stock Longitudinal Control
  * Subaru: Increase Steering Torque
  * Longitudinal: Acceleration Personality
  * UI: Display CPU Temperature on Sidebar
  * Lateral: Block Lane Change with Road Edge Detection
  * UI: Display DM Camera in Reverse Gear
  * UI: Auto-hide Selected UI Elements
  * Visuals: Display End-to-End Longitudinal Status
  * Toyota: Stop and Go Hack (alpha)
  * Visuals: Onroad Settings
  * Honda: Serial Steering Support
  * Volkswagen: Non-ACC Platforms Support
  * Longitudinal: Dynamic Personality
  * Honda Nidec: Allow Stock Longitudinal Control
  * Lateral Planner: Dynamic Lane Profile
  * Lateral Planner: Laneful Mode
  * Lateral: Custom Camera and Path Offsets
  * Toyota: Door Controls
* New Contributors (sunnypilot/sunnypilot)
  * @royjr made their first contribution in "NNLC: bump max similarity for higher accuracy (#704)"
  * @nayan8teen made their first contribution in "UI: Update AbstractControlSP_SELECTOR and OptionControlSP (#800)"
  * @wtogami made their first contribution in "TOYOTA_RAV4_PRIME NNLC tuning gen 1 (#850)"
  * @dparring made their first contribution in "FCA: Ram 1500 improvements (#797)"
  * @Kirito3481 made their first contribution in "Update ko-kr translation (#1167)"
  * @michael-was-taken made their first contribution in "Reorder README tables: show -new branches first (#1191)"
  * @dzid26 made their first contribution in "params: Fix loading delay on startup (#1297)"
  * @HazZelnutz made their first contribution in "Visuals: Turn signals on screen when blinker is used (#1291)"
  * @sirmuskrat made their first contribution in "ui: openpilot Longitudinal Control → sunnypilot Longitudinal Control (#1422)"
* New Contributors (sunnypilot/opendbc)
  * @chrispypatt made their first contribution in "Toyota: SecOC Longitudinal Control (sunnypilot/opendbc#93)"
  * @Discountchubbs made their first contribution in "Hyundai: EPS FW For 2022 KIA_NIRO_EV SCC (sunnypilot/opendbc#118)"
  * @lukasloetkolben made their first contribution in "Tesla: enableBsm is always true (sunnypilot/opendbc#163)"
  * @roenthomas made their first contribution in "Honda: int flag for modified EPS configs (sunnypilot/opendbc#254)"
  * @AmyJeanes made their first contribution in "Tesla: Fix stock LKAS being blocked when MADS is enabled (sunnypilot/opendbc#286)"
  * @mvl-boston made their first contribution in "Honda: Update Clarity brake to renamed DBC message name (sunnypilot/opendbc#282)"
  * @dzid26 made their first contribution in "Tesla: Parse speed limit from CAN (sunnypilot/opendbc#308)"
  * @firestar5683 made their first contribution in "GM: Non-ACC platforms with steering only support (sunnypilot/opendbc#229)"
************************
* Synced with commaai's openpilot (v0.10.1)
  * master commit c9dbf97649a27117be6d5955a49e2d4253337288 (September 12, 2025)
* New driving model
  * World Model: removed global localization inputs
  * World Model: 2x the number of parameters
  * World Model: trained on 4x the number of segments
  * Driving Vision Model: trained on 4x the number of segments
* Honda City 2023 support thanks to vanillagorillaa and drFritz!
* Honda N-Box 2018 support thanks to miettal!
* Honda Odyssey 2021-25 support thanks to csouers and MVL!

sunnypilot - 0.9.7.1 (2024-06-13)
========================
* New driving model
  * Inputs the past curvature for smoother and more accurate lateral control
  * Simplified neural network architecture in the model's last layers
  * Minor fixes to desire augmentation and weight decay
* New driver monitoring model
  * Improved end-to-end bit for phone detection
* Adjust driving personality with the follow distance button
* Support for hybrid variants of supported Ford models
* Fingerprinting without the OBD-II port on all cars
* Improved fuzzy fingerprinting for Ford and Volkswagen
************************
* UPDATED: Synced with commaai's openpilot
  * master commit f8cb04e (June 10, 2024)
* NEW❗: sunnylink (Alpha early access)
  * NEW❗: Config/Settings Backup
    * Remotely back up and restore sunnypilot settings easily
    * Device registration with sunnylink ensures a secure, integrated experience across services
    * AES encryption derived from the device's RSA private key is used for utmost security
    * Settings are encrypted on-device, transmitted securely via HTTPS, and stored encrypted on sunnylink
    * Prevents loss of settings after device resets, offering peace of mind through end-to-end encryption
    * Early alpha access to all current and previous GitHub Sponsors and Patreon supporters
  * GitHub account pairing from device settings scanning QR code
    * Pairing your account will allow you to access features via our API (still WIP but accessible if you dig a little on our code 😉)
    * Allow inheritance of your sponsorship status, allowing you to get extra features and early access whenever applicable
* NEW❗: iOS Siri Shortcuts Navigation support thanks to twilsonco and mike86437!
  * iOS and macOS Shortcuts to quickly set navigation destinations from your iOS device
  * comma Prime support
  * Personal Mapbox/Amap/Google Maps token support
  * Instructions on how to set up your iOS Siri Shortcuts: https://routinehub.co/shortcut/17677/
* NEW❗: Forced Offroad mode
  * Force sunnypilot in the offroad state even when the car is on
  * When Forced Offroad mode is on, allows changing offroad-only settings even when the car is turned on
  * To engage/disengage Force Offroad, go to Settings -> Device panel
* UPDATED: Auto Lane Change Timer -> Auto Lane Change by Blinker
  * NEW❗: New "Off" option to disable lane change by blinker
* UPDATED: Pause Lateral Below Speed with Blinker
  * NEW❗: Customizable Pause Lateral Speed
    * Pause lateral actuation with blinker when traveling below the desired speed selected. Default is 20 MPH or 32 km/h.
* UPDATED: Hyundai CAN Longitudinal
  * Auto-enable radar tracks on platforms with applicable Mando radar
* UPDATED: Hyundai CAN-FD Camera-based SCC
  * NEW❗: Parse lead info for camera-based SCC platforms with longitudinal support
    * Improve lead tracking when using openpilot longitudinal
* RE-ENABLED: Map-based Turn Speed Control (M-TSC) for supported platforms
  * openpilot Longitudinal Control available cars
  * Custom Stock Longitudinal Control available cars
* UPDATED: Continued support for comma Pedal
  * In response to the official deprecation of support for comma Pedal in the upstream, sunnypilot will continue maintaining software support for comma Pedal
* UPDATED: Driving Model Selector v4
  * NEW❗: Driving Model additions
    * North Dakota (April 29, 2024) - NDv2
    * WD40 (April 09, 2024) - WD40
    * Duck Amigo (March 18, 2024) - DA
    * Recertified Herbalist (March 01, 2024) - CHLR
  * Legacy Driving Models with Navigate on openpilot (NoO) support
    * Includes Duck Amigo and all preceding models
* UPDATED: Bumping mapd by [@pfeiferj](https://github.com/pfeiferj) to version [v1.9.0](https://github.com/pfeiferj/mapd/releases/tag/v1.9.0) thanks to pfeiferj!
* UPDATED: Reset Mapbox Access Token -> Reset Access Tokens for Map Services
  * Reset self-service access tokens for Mapbox, Amap, and Google Maps
* UPDATED: Upstream native support for Gap Adjust Cruise
* UPDATED: Neural Network Lateral Control (NNLC)
  * Due to upstream changes with platform simplifications, most platforms will match and fallback to combined platform model
  * This will be updated when the new mapping of platforms are restructured (thanks @twilsonco 😉)
* UI Updates
  * Display Metrics Below Chevron
    * NEW❗: Metrics is now being displayed below the chevron instead of above
    * NEW❗: Display both Distance and Speed simultaneously
    * NEW❗: View sunnylink connectivity status on the left sidebar!

sunnypilot - 0.9.6.2 (2024-05-29)
========================
* REMOVED: Screen Recorder
  * Screen Recorder is removed due to unnecessary resource usage
  * An improved version will be available in the near future. Stay tuned!

sunnypilot - 0.9.6.1 (2024-02-27)
========================
* New driving model
  * Vision model trained on more data
  * Improved driving performance
  * Directly outputs curvature for lateral control
* New driver monitoring model
  * Trained on larger dataset
* AGNOS 9
* comma body streaming and controls over WebRTC
* Improved fuzzy fingerprinting for many makes and models
* Alpha longitudinal support for new Toyota models
* Chevrolet Equinox 2019-22 support thanks to JasonJShuler and nworb-cire!
* Dodge Durango 2020-21 support
* Hyundai Staria 2023 support thanks to sunnyhaibin!
* Kia Niro Plug-in Hybrid 2022 support thanks to sunnyhaibin!
* Lexus LC 2024 support thanks to nelsonjchen!
* Toyota RAV4 2023-24 support
* Toyota RAV4 Hybrid 2023-24 support
************************
* UPDATED: Synced with commaai's openpilot
  * master commit db57a21 (February 22, 2024)
  * v0.9.6 release (February 27, 2024)
* UPDATED: Dynamic Experimental Control (DEC)
  * Synced with dragonpilot-community/dragonpilot:beta3 commit f4ee52f
* NEW❗: Default Driving Model: Certified Herbalist v2 (February 13, 2024)
* UPDATED: Driving Model Selector v3
  * NEW❗: Driving Model additions
    * Certified Herbalist v2 (February 13, 2024) - CHv2
    * Certified Herbalist (February 5, 2024) - CH
    * Los Angeles v2 (January 24, 2024) - LAv2
    * Los Angeles (January 22, 2024) - LAv1
  * NEW❗: Model Caching thanks to DevTekVE!
    * Model caching allows the selection of previously downloaded Driving Model
    * Users can now access cached versions of selected models, eliminating redundant downloads for previously fetched models
  * Legacy Driving Models support
    * New Delhi (December 21, 2023) - ND
    * Blue Diamond v2 (December 11, 2023) - BDv2
    * Blue Diamond (November 18, 2023) - BDv1
    * Farmville (November 7, 2023) - FV
    * Night Strike (October 3, 2023) - NS
  * Certain features are deprecated with newer Driving Models
    * Dynamic Lane Profile (DLP)
    * Custom Offsets
* UPDATED: Dynamic Lane Profile (DLP)
  * Continued support for Legacy Driving Models (e.g., ND, BDv2, BDv1, FV, NS)
  * Deprecated support for newer Driving Models (e.g., CHv2, CH, LAv2, LAv1)
* UPDATED: Custom Offsets
  * Continued support for Legacy Driving Models (e.g., ND, BDv2, BDv1, FV, NS)
  * Deprecated support for newer Driving Models (e.g., CHv2, CH, LAv2, LAv1)
* UPDATED: Hyundai/Kia/Genesis - ESCC Radar Interceptor
  * Message parsing improvements with the latest firmware update: https://github.com/sunnypilot/panda/tree/test-escc-smdps
* UI Updates
  * NEW❗: Visuals: Display Feature Status toggle
    * Display the statuses of certain features on the driving screen
  * NEW❗: Visuals: Enable Onroad Settings toggle
    * Display the Onroad Settings button on the driving screen to adjust feature options on the driving screen, without navigating into the settings menu
  * REMOVED: "Device ambient" temperature option on the sidebar
* FIXED: New comma 3X support
* FIXED: New comma eSIM support
* Bug fixes and performance improvements

sunnypilot - 0.9.5.3 (2023-12-24)
========================
* UPDATED: Dynamic Experimental Control (DEC)
  * Synced with dragonpilot-community/dragonpilot:lp-dp-beta2 commit 578d38b
* UPDATED: Driving Model Selector v2
  * Driving models sort in descending order based on availability date
  * Experimental/unmerged driving models are only available in "dev-c3" branch
    * To select and use experimental driving models, navigate to "Software" panel, select the "dev-c3" branch, and check for update
* UPDATED: Vision-based Turn Speed Control (V-TSC) implementation
  * Refactored implementation thanks to pfeiferj!
  * More accurate and consistent velocity calculation to achieve smoother longitudinal control in curves
* NEW❗: Speed Limit Warning
  * Display alert and/or chime to warn the driver when the cruising speed is faster than the speed limit plus the Warning Offset
  * Customizable Warning Offset, independent of Speed Limit Control (SLC)'s Limit Offset
* UPDATED: Speed Limit Source Policy
  * Selectable speed limit source for Speed Limit Control and Speed Limit Warning
  * Applicable to: Speed Limit Control, Speed Limit Warning
* UPDATED: Speed Limit Control (SLC)
  * Engage Mode: Removed "Warning Only" mode - this has been replaced by the new Speed Limit Warning sub-menu
* UPDATED: OpenStreetMap (OSM) implementation
  * Refactored implementation thanks to pfeiferj!
    * Less resource impact
    * Significantly smaller sizes with databases
    * All regions are available to download
    * Weekly map updates thanks to pfeiferj!
    * Increased the font size of the road name
  * C3X-specific changes
    * Altitude (ALT.) display on Developer UI
    * Current street name on top of driving screen when "OSM Debug UI" is enabled
* UPDATED: Map-based Turn Speed Control (M-TSC) implementation
  * Only available in "staging-c3" and "dev-c3" branches. If you are using "release-c3" branch, navigate to "Software" panel, select the desired target branch, and check for update
  * Refactored implementation thanks to pfeiferj!
  * Based on the new OpenStreetMap implementation
  * Improved predicted curvature calculations from OpenStreetMap data
* UI updates
  * RE-ENABLED: Navigation: Full screen support
    * Display the map view in full screen
    * To switch back to driving view, tap on the border edge
* Hyundai Bayon Non-SCC 2019 support thanks to polein78!

sunnypilot - 0.9.5.2 (2023-12-07)
========================
* NEW❗: MADS: Allow Navigate on openpilot in Chill Mode
  * Allow navigation to feed map view into the driving model while using Chill Mode
  * Support all platforms, including platforms that do not support openpilot longitudinal control & Experimental Mode
* NEW❗: Neural Network Lateral Controller
  * Formerly known as "NNFF", this replaces the lateral "torque" controller with one using a neural network trained on each car's (actually, each separate EPS firmware) driving data for increased controls accuracy
  * Contact @twilsonco in the sunnypilot Discord server with feedback, or to provide log data for your car if your car is currently unsupported
* NEW❗: Driving Model Selector
  * Easily switch between driving models without reinstalling branches. Offering immediate access to the latest models upon release
    * An internet connection is required for downloading models. Each model switch currently involves downloading the model again. Future updates may allow for offline switching
  * Warning is displayed for metered connections to avoid unexpected data usage if on cellular data
  * Change driving models via **Settings -> Software -> Current Driving Model**.
* NEW❗: Hyundai CAN longitudinal:
  * NEW❗: Enable radar tracks for certain Santa Fe platforms
    * Internal Combustion Engine (ICE) 2021-23
    * Hybrid 2022-23
    * Plug-in Hybrid 2022-23
* NEW❗: Lane Change: When manually braking with steering engaged, turning on the turn signal will default to Nudge mode
* Volkswagen MQB CC only platforms (radar or no radar) support thanks to jyoung8607!

sunnypilot - 0.9.5.1 (2023-11-17)
========================
* UPDATED: Synced with commaai's master commit e94c3c5
* NEW❗: Farmville driving model
* NEW❗: Onroad Settings Panel
  * Onroad buttons (i.e., DLP, GAC) moved to its dedicated panel
    * Driving Personality
    * Dynamic Lane Profile (DLP)
    * Dynamic Experimental Control (DEC)
    * Speed Limit Control (SLC)
* NEW❗: Display main feature status on onroad view in real-time
  * GAP - Driving Personality
  * DLP - Dynamic Lane Profile
  * DEC - Dynamic Experimental Control
  * SLC - Speed Limit Control
* NEW❗: Dynamic Experimental Control (DEC) thanks to dragonpilot-community!
  * Automatically determines and selects between openpilot ACC and openpilot End to End longitudinal based on conditions for a more natural drive
  * Dynamic Experimental Control is only active while in Experimental Mode
  * When Dynamic Experimental Control is ON, initially setting cruise speed will set to the vehicle's current speed
* NEW❗: Hyundai CAN longitudinal:
  * NEW❗: Parse lead info for camera-based SCC platforms
    * Improve lead tracking when using openpilot longitudinal
  * NEW❗: Parse lead distance to display on car cluster
    * Introduced better lead distance calculation to display on the car's cluster, replacing the binary "lead visible" indication on the SCC cluster
    * Lead distance is now categorized into different ranges for more detailed and comprehensive information to the driver similar to how stock ACC does it
  * NEW❗: Parse speed limit sign recognition from camera for certain supported platforms
* NEW❗: Subaru - Stop and Go auto-resume support thanks to martinl!
  * Global (excluding Gen 2 and Hybrid) and Pre-Global support
* NEW❗: Toyota - Stop and Go hack
  * Allow some Toyota/Lexus cars to auto resume during stop and go traffic
  * Only applicable to certain models and model years
* NEW❗: Toyota: ZSS support thanks to dragonpilot-community and ErichMoraga!
* NEW❗: MSPA (Cereal structs refactor)
  * Make sunnypilot Parsable Again - @sshane
  * sunnypilot is now parsable with stock openpilot tools
* NEW❗: Display 3D buildings on map thanks to jakethesnake420!
* openpilot Longitudianl Control capable cars only
  * UPDATED: Gap Adjust Cruise is now a part of Driving Personality
    * [DISTANCE/FOLLOW DISTANCE/GAP DISTANCE] physical button on the steering wheel to select Driving Personality on by default
    * Status now viewable in onroad view or Onroad Settings Panel
    * REMOVED: Gap Adjust Cruise toggle
* UPDATED: Speed Limit Control (SLC)
  * NEW❗: Speed Limit Engage Mode
    * Select the desired mode to set the cruising speed to the speed limit
      * Warning Only: Warn the driver when the vehicle is driven faster than the speed limit
      * Auto: Automatic speed adjustment on motorways based on speed limit data
      * User Confirm: Inform the driver to change set speed of Adaptive Cruise Control to help the driver stay within the speed limit
    * Supported platforms
      * openpilot Longitudinal Control available cars (Excluding certain Toyota/Lexus, Ford, explained below)
      * Custom Stock Longitudinal Control available cars
    * Unsupported platforms
      * Toyota/Lexus and Ford - most platforms do not allow us to control the PCM's set speed, requires testers to verify
  * NEW❗: Speed limit source selector
    * Select the desired precedence order of sources used to adapt cruise speed to road limits
* UPDATED: Custom Stock Longitudinal Control
  * RE-ENABLED: Hyundai/Kia/Genesis CAN-FD platforms
* UPDATED: Custom Offsets reimplementation
  * Camera Offset only works in Laneful (Laneful Only or Laneful in Auto mode when using Dynamic Lane Profile)
  * Path Offset can be applied to both Laneless and Laneful
* UPDATED: Refactored Torque Lateral Control custom tuning menu
  * NEW❗: Less Restrict Settings for Self-Tune (Beta)
  * NEW❗: Custom Tuning for setting offline and live values in real-time
* UPDATED: Auto-detect custom Mapbox token if a personal Mapbox token is provided
  * REMOVED: "Enable Mapbox Navigation" toggle
* UI updates
  * New Settings menu redesign and improved interactions
* FIXED: Retain hotspot/tethering state was not consistently saved
* FIXED: Map stuck in "Map Loading" if comma Prime is active
* FIXED: OpenStreetMap implementation on C3X devices
  * M-TSC
  * Altitude (ALT.) display on Developer UI
  * Current street name on top of driving screen when "OSM Debug UI" is enabled
* Hyundai Kona Non-SCC 2019 support thanks to Quex!
* Kia Seltos Non-SCC 2023-24 support thanks to Moodkiller and jeroid_!

sunnypilot - 0.9.4.1 (2023-08-11)
========================
* UPDATED: Synced with commaai's 0.9.4 release
* NEW❗: Moonrise driving model
* NEW❗: Ford upstream models support
* UPDATED: Dynamic Lane Profile selector in the "SP - Controls" menu
* REMOVED: Dynamic Lane Profile driving screen UI button
* FIXED: Disallow torque lateral control for angle control platforms (e.g. Ford, Nissan, Tesla)
  * Torque lateral control cannot be used by angle control platforms, and would cause a "Controls Unresponsive" error if Torque lateral control is enforced in settings
* REMOVED: Speed Limit Style override
* Honda Accord 2016-17 support thanks to mlocoteta!
  * Serial Steering hardware required. For more information, see https://github.com/mlocoteta/serialSteeringHardware
* mapd: utilize advisory speed limit in curves (#142) thanks to pfeiferj!

sunnypilot - 0.9.3.1 (2023-07-09)
========================
* UPDATED: Synced with commaai's 0.9.3 release
* NEW❗: Display Temperature on Sidebar toggle
  * Display Ambient temperature, memory temperature, CPU core with the highest temperature, GPU temperature, or max of Memory/CPU/GPU on the sidebar
  * Replace "Display CPU Temperature on Sidebar" toggle
* NEW❗: Hot Coffee driving model
* NEW❗: HKG CAN: Smoother Stopping Performance (Beta) toggle
  * Smoother stopping behind a stopped car or desired stopping event.
  * This is only applicable to HKG CAN platforms using openpilot longitudinal control
* NEW❗: Toyota: TSS2 longitudinal: Custom Tuning
  * Smoother longitudinal performance for Toyota/Lexus TSS2/LSS2 cars thanks to dragonpilot-community!
* NEW❗: Enable Screen Recorder toggle
  * Enable this will display a button on the onroad screen to toggle on or off real-time screen recording with UI elements.
* IMPROVED: Dynamic Lane Profile: when using Laneline planner via Laneline Mode or Auto Mode, enforce Laneless planner while traveling below 10 MPH or 16 km/h
* REMOVED: Display CPU Temperature on Sidebar

sunnypilot - 0.9.2.3 (2023-06-18)
========================
* NEW❗: Auto Lane Change: Delay with Blind Spot
  * Toggle to enable a delay timer for seamless lane changes when blind spot monitoring (BSM) detects an obstructing vehicle, ensuring safe maneuvering
* NEW❗: Driving Screen Off: Wake with Non-Critical Events
  * When Driving Screen Off Timer is not set to "Always On":
    * Enabled: Wake the brightness of the screen to display all events
    * Disabled: Wake the brightness of the screen to display critical events
  * Currently, all non-nudge modes are default to continue lane change after 1 seconds of blind spot detection
* NEW❗: Fleet Manager PIN Requirement toggle
  * User can now enable or disable PIN requirement on the comma device before accessing Fleet Manager
* NEW❗: Reset all sunnypilot settings toggle
* NEW❗: Turn signals display on screen when blinker is used
  * Green: Blinker is on
  * Red: Blinker is on, car detected in the adjacent blind spot or road edge detected
* IMPROVED: mapd: better exceptions handling when loading dependencies
* UPDATED: Green Traffic Light Chime no longer displays an orange border when executed
* FIXED: mapd: Road name flashing caused by desync with last GPS timestamp
* FIXED: Ram HD (2500/3500): Ignore paramsd sanity check
  * Live parameters have trouble with self-tuning on this platform with upstream openpilot 0.9.2
* Hyundai: Longitudinal support for CAN-based Camera SCC cars thanks to Zack1010OP's Patreon sponsor!

sunnypilot - 0.9.2.2 (2023-06-13)
========================
* NEW❗: Toyota: Allow M.A.D.S. toggling with LKAS Button (Beta)
* IMPROVED: Ram: cruise button handling

sunnypilot - 0.9.2.1 (2023-06-10)
========================
* UPDATED: Synced with commaai's 0.9.2 release
* UPDATED: feature revamp with better stability
* UPDATED:
  * M.A.D.S.
    * Path color becomes LIGHT ORANGE during Driver Steering Override
  * Gap Adjust Cruise (now known as Driving Personality in upstream openpilot 0.9.3):
    * Updated profiles and jerk changes
    * Experimental Mode support
    * Three settings: Stock, Aggressive, and Maniac
    * Stock is recommended and the default
    * In Aggressive/Maniac mode, lead follow distance is shorter and quicker gas/brake response
  * Dynamic Lane Profile
    * Display blue borders on both sides of the driving path when Laneline mode is being used in the planner
    * Auto Mode optimization
      * Permanent: Laneless during Auto Lane Change execution
  * Mapd
    * OpenStreetMap Database: new regions added
  * Developer UI (Dev UI)
    * REMOVED: 2-column design
    * NEW❗: 1-column + 1-row design
  * Custom Stock Longitudinal Control
    * NEW❗: Chrysler/Jeep/Ram support
    * NEW❗: Mazda support
    * NEW❗: Volkswagen PQ support
    * DISABLED: Hyundai/Kia/Genesis CAN-FD platforms
* NEW❗: Switch between Chill (openpilot ACC) and Experimental (E2E longitudinal) with DISTANCE button on the steering wheel
  * To switch between Chill and Experimental Mode: press and hold the DISTANCE button on the steering wheel for over 0.5 second
  * All openpilot longitudinal capable cars support
* NEW❗: Nicki Minaj driving model
* NEW❗: Nissan and Mazda upstream models support
* NEW❗: Pre-Global Subaru upstream models support
* NEW❗: Display End-to-end Longitudinal Status (Beta)
  * Display an icon that appears when the End-to-end model decides to start or stop
* NEW❗: Green Traffic Light Chime (Beta)
  * A chime will play when the traffic light you are waiting for turns green, and you have no vehicle in front of you.
* NEW❗: Lead Vehicle Departure Alert
  * Notify when the leading vehicle drives away
* NEW❗: Speedometer: Display True Speed
  * Display the true vehicle current speed from wheel speed sensors.
* NEW❗: Speedometer: Hide from Onroad Screen
* NEW❗: Auto-Hide UI Buttons
  * Hide UI buttons on driving screen after a 30-second timeout. Tap on the screen at anytime to reveal the UI buttons
  * Applicable to Dynamic Lane Profile (DLP) and Gap Adjust Cruise (GAC)
* NEW❗: Display DM Camera in Reverse Gear
  * Show Driver Monitoring camera while the car is in reverse gear
* NEW❗: Block Lane Change: Road Edge Detection (Beta)
  * Block lane change when road edge is detected on the stalk actuated side
* NEW❗: Display CPU Temperature on Sidebar
  * Display the CPU core with the highest temperature on the sidebar
* NEW❗: Display current driving model in Software settings
* NEW❗: HKG: smartMDPS automatic detection (installed with applicable firmware)
* FIXED: Unintended siren/alarm from the comma device if the vehicle is turned off too quickly in PARK gear
* FIXED: mapd: Exception handling for loading dependencies
* Fleet Manager via Browser support thanks to actuallylemoncurd, AlexandreSato, ntegan1, and royjr!
  * Access your dashcam footage, screen recordings, and error logs when the car is turned off
  * Connect to the device via Wi-Fi, mobile hotspot, or tethering on the comma device, then navigate to http://ipAddress:5050 to access.
* Honda Clarity 2018-22 support thanks to mcallbosco, vanillagorillaa and wirelessnet2!
* Ram: Steer to 0/7 MPH support thanks to vincentw56!
* Retain hotspot/tethering state across reboots thanks to rogerioaguas!

sunnypilot - Version Latest (2023-02-22)
========================
* UPDATED: Synced with commaai's master branch - 2023.02.19-04:52:00:GMT - 0.9.2
* Refactor sunnypilot features to be more stable

sunnypilot - Version Latest (2022-12-16)
========================
* UPDATED: Synced with commaai's master branch - 2022.12.16-06:31:00:GMT - 0.9.1
* NEW❗: GM:
    * NEW❗: Gap Adjust Cruise support - Chill, Normal, Aggressive
    * NEW❗: Experimental Mode: Hold DISTANCE button on the steering wheel for 0.5 second to switch between Experimental Mode and Chill Mode
* REMOVED❌: Toytoa: SnG Hack
    * This method is not recommended and may cause some cars to not behave as expected
    * SDSU is strongly recommended to enable SnG for Toyota vehicles without SnG from factory
* commaai: radard: add missing accel data for vision-only leads (commaai/openpilot#26619) - pending PR
    * VOACC performance is drastically improved when using Chill Mode
* IMPROVED: M.A.D.S. events handling
* IMPROVED: UI: screen recorder button change
* IMPROVED: OpenStreetMap Offline Database optimization
* FIXED: Toyota: vehicles' LKAS button no longer has a delay with toggling M.A.D.S.
* FIXED: Toyota: brake pedal press at standstill causing Cruise Fault
* FIXED: Volkswagen MQB: reduce Camera Malfunction occurrences (requires testing)
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-12-10)
========================
* IMPROVED: NEW❗ Developer UI design
    * Second column metrics is now moved to the bottom of the screen
        * ACC. = Acceleration
        * L.S. = Lead Speed
        * E.T. = EPS Torque
        * B.D. = Bearing Degree
        * FRI. = Friction
        * L.A. = Lateral Acceleration
        * ALT. = Altitude
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-12-07)
========================
* NEW❗: Screen Recorder support thanks to neokii and Kumar!
* NEW❗: End-to-end longitudinal start/stop status icon
    * Only appears when Experimental Mode is enabled
* NEW❗: End-to-end longitudinal car chime when starting
    * Hyundai/Kia/Genesis CAN platform, Honda/Acura Bosch/Nidec, Toyota/Lexus
    * i.e. Traffic light turns green, stop sign ready to go, etc.
    * Only appears when Experimental Mode is enabled AND longitudinal control is disengaged
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-12-05)
========================
* UPDATED: Synced with commaai's master branch - 2022.12.04-22:46:00:GMT - 0.9.1
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-11-12)
========================
* UPDATED: Synced with commaai's master branch - 2022.11.12-10:02:00:GMT - 0.8.17
* FIXED: CAN Error for CAN HKG cars that do not have navigation from the factory
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-11-11)
========================
* UPDATED: Synced with commaai's master branch - 2022.11.11-21:22:00:GMT - 0.8.17
* commaai: AGNOS 6.2 (commaai/openpilot#26441)
* NEW❗: Speed Limit Control - HKG - add speed limit from car's navigation head unit
    * Compatible with certain models, trims, and model years
* DISABLED: FCA: RAM HD - steer down to 0
* FIXED: UI: End-to-end longitudinal button on driving screen synchronization
* FIXED: Honda: Longitudinal status with set cruise speed now displays properly in the car's dashboard
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-11-08)
========================
* ADDED: New Zealand offline OpenStreetMap database

sunnypilot - Version Latest (2022-11-04)
========================
* UPDATED: Synced with commaai's master branch - 2022.11.05-01:44:00:GMT - 0.8.17
* RE-ENABLED: Dynamic Lane Profile - preserves lanelines
    * Can be found in "SP - Controls" menu
* NEW❗: DLP: switch to laneless for current/future curves thanks to @twilsonco!
    * Can be found in "SP - Controls" menu
* NEW❗: UI: Road Camera Selector
    * Enable this will display a button on the driving screen to select the driving camera
    * Can be found in "SP - Visuals" menu
* NEW❗: Controls: Camera & Path Custom Offsets
    * Only applicable to laneline mode when using Dynamic Lane Profile
* NEW❗: Buttons on driving screen are now sorted based on priority and availability
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-28)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.28-03:53:00:GMT - 0.8.17
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-26)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.26-06:20:00:GMT - 0.8.17
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-25)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.25-23:53:00:GMT - 0.8.17
* Pre-Global Subaru support thanks to @martinl!
* NEW❗: Speed Limit values turn red when current speed is higher than posted speed limit
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-23)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.22-23:15:00:GMT - 0.8.17
* IMPROVED: Custom Stock Longitudinal Control - HKG - only allow engagement on user button press
* IMPROVED: Custom Stock Longitudinal Control - Volkswagen MQB & PQ - more consistent set speed change
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-21)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.21-17:33:00:GMT - 0.8.17
* IMPROVED: Custom Stock Longitudinal Control - Volkswagen MQB & PQ - more predictable button send logic
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-20)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.20-20:25:00:GMT - 0.8.17
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-19)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.19-08:31:00:GMT - 0.8.17
* IMPROVED: Controls: Speed Limit Control - accelerator press only disengage if "Disengage on Accelerator Pedal" is enabled
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-18)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.18-04:44:00:GMT - 0.8.17
* RE-ENABLED: Volkswagen MQB & PQ with Custom Stock Longitudinal Control
* NEW❗: Steering Rate Cost Live Tune
    * Enables live tune for Steering Rate Cost. Lower value allows steering wheel to move more freely at low speed
    * Can be found in "SP - Controls" menu
* FIXED: MADS: GM - include Regen Paddle logic thanks to @twilsonco!
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-17)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.17-23:54:00:GMT+1 - 0.8.17
* ENABLED: "Custom Stock Longitudinal Control" toggle for CAN-FD cars
* FIXED: HKG CAN-FD: Could not engage when openpilot longitudinal is enabled
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-13)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.13-19:43:00:GMT+1 - 0.8.17
* ADDED: Live Tmux toggle
    * Can be found in "SP - General" menu
* IMPROVED: OpenStreetMap Database Update - only check for database update with explicit user decision
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-11)
========================
* ADDED: Hyundai openpilot longitudinal improvements - huge thanks to @aragon7777!
* ADDED: Check for OpenStreetMap Database Update button
* UPDATED: commaai: Low speed lateral control improvements (commaai:openpilot#26022, bbcd448) - pending PR
* FIXED: MUTCD speed limit spacing adjusts dynamically when no subtext is shown (i.e., speed limit offset, distance to next speed limit)
* FIXED: MADS: Intermittent CAN Error when engaging for Toyota Prius TSS-P
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-09)
========================
* ADDED: commaai: Low speed lateral control improvements (commaai:openpilot#26022, bca288bb) - pending PR
* FIXED: MADS: Intermittent CAN Error when engaging for Toyota Prius TSS-P
* IMPROVED: mapd: stop signs and other supported traffic_calming tags are now slowing/stopping as expected
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-08)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.08-12:07:00:GMT+1 - 0.8.17
* FIXED: MADS: Intermittent CAN Error when engaging for Toyota Prius TSS-P
* IMPROVED: mapd: Speed Humps are now set at 20 MPH or 32 km/h
* IMPROVED: OpenStreetMap Offline Database download experience
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-10-07)
========================
* UPDATED: Synced with commaai's master branch - 2022.10.07-08:16:00:GMT - 0.8.17
* NEW❗: OpenStreetMap database can now be downloaded locally for offline use
    * Now offering US South, US West, US Northeast, US Florida, Taiwan, and South Africa
    * Databases updated - 2022.10.05-03:30:00:GMT
* NEW❗: mapd: Stop Sign, Yield, Speed Bump, Speed Hump, Sharp Curve support - huge thanks to @move-fast and @dragonpilot-community!
    * Go to https://openstreetmap.org and start mapping out your area!
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-09-30)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.30-22:43:00:GMT - 0.8.17
* RE-ADDED: Torque Lateral Controller Live Tune Menu
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-09-23)
========================
* ADDED: Developer UI: latAccelFactorFiltered & frictionCoefficientFiltered values displays in green if Torque is using live params
* Bug fixes and performance improvements

sunnypilot - Version Latest (2022-09-22)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.19-22:19:00:GMT - 0.8.17
* NEW❗: Toggle to explicitly enable Custom Stock Longitudinal Control
    * Applicable cars only: Honda, Hyundai/Kia/Genesis
    * Settings -> Toggles menu

sunnypilot - Version Latest (2022-09-21)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.19-22:19:00:GMT - 0.8.17
* ADDED: Toggle to enable Live Torque (self/auto tune) with Torque lateral controller
    * To enable, first enable "Enforce Torque Lateral Controller" toggle
* UPDATED: New metrics in Developer UI (when Live Torque is enabled)
    * REMOVED: latAccelFactorRaw & frictionCoefficientRaw from torqued
    * ADDED: latAccelFactorFiltered & frictionCoefficientFiltered from torqued
* REMOVED: Temporary remove Torque Lateral Controller Live Tune Menu

sunnypilot - Version Latest (2022-09-20)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.19-22:19:00:GMT - 0.8.17
* ADDED: Toggle to enable Live Torque (self/auto tune) with Torque lateral controller
    * To enable, first enable "Enforce Torque Lateral Controller" toggle
* REMOVED: Temporary remove Torque Lateral Controller Live Tune Menu

sunnypilot - Version Latest (2022-09-18)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.17-11:23:00:GMT - 0.8.17
* ADDED: Kia Forte Non-SCC 2019 support for @askalice
* FIXED: Torque Lateral Control Live Tune now syncs with commaai:openpilot#25822
* FIXED: mapd dependencies no longer need to be re-downloaded after unknown reboots

sunnypilot - Version Latest (2022-09-17)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.17-11:23:00:GMT - 0.8.17
* NEW❗: Non SCC HKG support
    * Custom Stock Longitudinal Control
    * ❗No❗ openpilot longitudinal control
* FIXED: Honda Bosch random low-value set speed changes

sunnypilot - Version Latest (2022-09-16)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.16-20:23:00:GMT - 0.8.17

sunnypilot - Version Latest (2022-09-15)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.16-02:00:00:GMT - 0.8.17
* FIXED: Block additional auto lane change actions if blinker stays on after the first lane change
* REVERTED: Some Toyota with LKAS button no longer requires double press to engage/disengage M.A.D.S.

sunnypilot - Version Latest (2022-09-14)u
========================
* UPDATED: Synced with commaai's master branch - 2022.09.11-02:47:00:GMT - 0.8.17
* NEW❗: GM models supported in Force Car Recognition (FCR)
    * Under "SP - Vehicles"
* NEW❗: Prompt to select car in "SP - Vehicles" if car unrecognized on startup
* FIXED: Some Toyota with LKAS button no longer requires double press to engage/disengage M.A.D.S.
* UPDATED: ESCC: Use radar tracks from radar if available

sunnypilot - Version Latest (2022-09-13)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.11-02:47:00:GMT - 0.8.17
* NEW❗: New metric in Developer UI
    * Actual Lateral Acceleration (Roll Compensated)

sunnypilot - Version Latest (2022-09-12)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.11-02:47:00:GMT - 0.8.17
* FIXED: Honda Nidec models not gaining speed when longitudinal engaged

sunnypilot - Version Latest (2022-09-11)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.11-02:47:00:GMT - 0.8.17
* NEW❗: Hyundai Enhanced SCC now forwards FCW and AEB signals and commands from radar to car
* RE-ENABLED: MADS Status Icon toggle

sunnypilot - Version Latest (2022-09-10)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.11-02:47:00:GMT - 0.8.17
* NEW❗: RAM improvement implementation thanks to realfast!
* DISABLED: Chrysler/Jeep/Ram with Custom Stock Longitudinal Control
* DISABLED: Volkswagen MQB & PQ with Custom Stock Longitudinal Control

sunnypilot - Version Latest (2022-09-09)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.09-07:35:00:GMT - 0.8.17
* NEW❗: MADS now supporting General Motors (GM)
* ADDED: Custom Stock Longitudinal Control - Volkswagen
    * MQB & PQ
* ADDED: Reverse ACC Change
    * ACC +/-: Short=5, Long=1
* ADDED: Custom Stock Longitudinal Control
    * Hyundai/Kia/Genesis
    * Honda Bosch
* ADDED: Hyundai: 2015-16 Genesis resume from standstill fix (commaai:openpilot#25579) - pending PR
* Vision Turn Speed Control re-enabled
* Disable Onroad Uploads toggle re-enabled

sunnypilot - Version Latest (2022-09-08)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.08-04:05:00:GMT - 0.8.17
* NEW❗: Block lane change initiation while brake is pressed

sunnypilot - Version Latest (2022-09-07)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.08-04:05:00:GMT - 0.8.17
* NEW❗: Display End-to-end longitudinal 🌮 on screen
    * NEW❗: Hold DISTANCE button on the steering wheel for 1 second to switch between E2E Long and ACC mode
    * Enable toggle on the driving screen to switch between modes with End-to-end longitudinal
    * Only applicable to cars with openpilot longitudinal control
* NEW❗: Block lane change initiation while brake is pressed
* REMOVED: Dynamic Lane Profile - upstream laneless model is now on by default
* REMOVED: hyundai: consistent start from stop (commaai:openpilot#25672) - pending PR

sunnypilot - Version Latest (2022-09-06)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.06 - 0.8.17
* NEW❗: Display useful metrics above the chevron that tracks the lead car
    * Under "SP - Visuals" menu
    * Only applicable to cars with openpilot longitudinal control
* ADDED: hyundai: consistent start from stop (commaai:openpilot#25672) - pending PR
* FIXED: Vienna speed limit interface now scales properly with the outer box
* REMOVED: Hyundai long improvements (commaai:openpilot#25604) - closed PR

sunnypilot - Version Latest (2022-09-05)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.03 - 0.8.17
* NEW❗: Speed Limit Control (SLC) interface integrated with upstream
* NEW❗: Speed limit from active navigation is now prioritized for Speed Limit Control
* NEW❗: MUTCD (U.S.) or Vienna (E.U.) speed limit interfaces can now be selected under "SP - Controls"

sunnypilot - Version Latest (2022-09-04)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.03 - 0.8.17
* FIXED: Gap Adjust Cruise status now displays properly on screen
* FIXED: mapd - missing index in list caused mapd to crash
* REMOVED: Temporary removed Vision Turn Speed Control

sunnypilot - Version Latest (2022-09-03)
========================
* UPDATED: Synced with commaai's master branch - 2022.09.03 - 0.8.17
* ADDED: New border colors for different operation engagements
* ADDED: UI: Show barrier when car detected in blind spot
    * Only applicable to cars that have BSM detection with openpilot
* FIXED: Cruise Cancel button no longer display prompt if cruise not engaged
* TWEAKED: Update changelogs on startup in Settings -> Software -> Version
* REMOVED: Upload Raw Logs and Full Resolution Videos toggles

sunnypilot - Version Latest (2022-08-31)
========================
* UPDATED: Synced with commaai's master branch - 2022.08.31 - 0.8.17
* ADDED: New border colors for different operation engagements
* ADDED: UI: Show barrier when car detected in blind spot
    * Only applicable to cars that have BSM detection with openpilot
* FIXED: Cruise Cancel button no longer display prompt if cruise not engaged
* REMOVED: Upload Raw Logs and Full Resolution Videos toggles

sunnypilot - Version 0.8.16 (2022-07-16)
========================
* Sync with commaai's master branches
* NEW❗: Add toggle to pause lateral actuation below 30 MPH / 50 KM/H
* IMPROVED: Better controls mismatch handling
* IMPROVED: Less frequent Low Memory alert
* IMPROVED: Only allow lateral control when in forward gears
* IMPROVED: Better alerts handling on gear changes

sunnypilot - Version 0.8.14-1.3 (2022-06-29)
========================
* Hyundai/Kia/Genesis
    * NEW❗: MADS: Add GAP/Distance button on the steering wheel to engage/disengage
        * To engage/disengage MADS: Hold the button for 0.5 second
* NEW❗: Dynamic Lane Profile: Add toggle to enable "Laneless for Curves in Auto Lane"
* HOTFIX🛠: Improve Torque lateral control and reduce ping pong for some Toyota cars
    * Torque control: higher low speed gains and better steering angle deadzone logic
* Developer UI: Remove Distance Traveled, replace with Memory Usage %
    * This may have a potential to fix the Low Memory alert that may appear

sunnypilot - Version 0.8.14-1 (2022-06-27)
========================
* HOTFIX🛠: Honda, Toyota, Volkswagen now initialized correctly with Torque Lateral Live Tune

sunnypilot - Version 0.8.14-1 (2022-06-27)
========================
* NEW❗: Added toggle to enable updates for sunnypilot
* HOTFIX🛠: Volkswagen car list now displays properly in Force Car Recognition menu
* REVERTED: Honda - temporary removes CRUISE (MAIN) for MADS engagement
    * LKAS button continues to be used for MADS engagement/disengagement

sunnypilot - Version 0.8.14-1 (2022-06-26)
========================
Visit https://bit.ly/sunnyreadme for more details
* sunnypilot 0.8.14 release - based on openpilot 0.8.14 devel
* "0.8.14-prod-c3" branch only supports comma three
    * If you have a comma two, EON, or other devices than a comma three, visit sunnyhaibin's discord server for more details: https://discord.gg/wRW3meAgtx
* Mono-branch support
    * Honda/Acura
    * Hyundai/Kia/Genesis
    * Toyota/Lexus
    * Volkswagen MQB
* Modified Assistive Driving Safety (MADS) Mode
    * NEW❗: CRUISE (MAIN) now engages MADS for all supported car makes
    * NEW❗: Added toggle to disable disengaging Automatic Lane Centering (ALC) on the brake pedal
* Dynamic Lane Profile (DLP)
* NEW❗: Gap Adjust Cruise (GAC)
    * openpilot longitudinal cars can now adjust between the lead car's following distance gap via 3 modes:
        * Steering Wheel (SW) | User Interface (UI) | Steering Wheel + User Interface (SW+UI)
* NEW❗: Custom Camera & Path Offsets
* NEW❗: Torque Lateral Control from openpilot 0.8.15 master (as of 2022-06-15)
* NEW❗: Torque Lateral Control Live Tune Menu
* NEW❗: Speed Limit Sign from openpilot 0.8.15 master (as of 2022-06-22)
* NEW❗: Mapbox Speed Limit data will now be utilized in Speed Limit Control (SLC)
    * Speed limit data will be utilized in the following availability:
        * Mapbox (active navigation) -> OpenStreetMap -> Car Interface (Toyota's TSR)
* Custom Stock Longitudinal Control
    * NEW❗: Volkswagen MQB
    * Honda
    * Hyundai/Kia/Genesis
* NEW❗: Mapbox navigation support for non-Prime users
    * Visit sunnyhaibin's discord server for more details: https://discord.gg/wRW3meAgtx
* Hyundai/Kia/Genesis
    * NEW❗: Enhanced SCC (ESCC) Support
        * Requires hardware modification. Visit sunnyhaibin's discord server for more details: https://discord.gg/wRW3meAgtx
    * NEW❗: Smart MDPS (SMDPS) Support - Auto-detection
        * Requires hardware modification and custom firmware for the SMDPS. Visit sunnyhaibin's discord server for more details: https://discord.gg/wRW3meAgtx
* Toyota/Lexus
    * NEW❗: Added toggle to enforce stock longitudinal control

sunnypilot - Version 0.8.12-4
========================
* NEW❗: Custom Stock Longitudinal Control by setting the target speed via openpilot's "MAX" speed thanks to multikyd!
    * Speed Limit Control
    * Vision-based Turn Control
    * Map-based Turn Control
* NEW❗: HDA status integration with Custom Stock Longitudinal Control on applicable HKG cars only
* NEW❗: Roll Compensation and SteerRatio fix from comma's 0.8.13
* NEW❗: Dev UI to display different metrics on screen
    * Click on the "MAX" box on the top left of the openpilot display to toggle different metrics display
    * Lead car relative distance; Lead car relative speed; Actual steering degree; Desired steering degree; Engine RPM; Longitudinal acceleration; Lead car actual speed; EPS torque; Current altitude; Compass direction
* NEW❗: Stand Still Timer to display time spent at a stop with M.A.D.S engaged (i.e., stop lights, stop signs, traffic congestions)
* NEW❗: Current car speed text turns red when the car is braking
* NEW❗: Export GPS tracks into GPX files and upload to OSM thanks to eFini!
* NEW❗: Enable ACC and M.A.D.S with a single press of the RES+/SET- button
* NEW❗: ACC +/-: Short=5, Long=1
    * Change the ACC +/- buttons behavior with cruise speed change in openpilot
    * Disabled (Stock):  Short=1, Long=5
    * Enabled:  Short=5, Long=1
* NEW❗: Speed Limit Value Offset (not %)*
    * Set speed limit higher or lower than actual speed limit for a more personalized drive.
    * *To use this feature, turn off "Enable Speed Limit % Offset"*
* NEW❗: Dedicated icon to show the status of M.A.D.S.
* NEW❗: No Offroad Fix for non-official devices that cannot shut down after the car is turned off
* NEW❗: Stop N' Go Resume Alternative
    * Offer alternative behavior to auto resume when stopped behind a lead car using stock SCC/ACC. This feature removes the repeating prompt chime when stopped and/or allows some cars to use auto resume (i.e., Genesis)
* IMPROVED: Show the lead car icon in the car's dashboard when a lead car is detected by openpilot's camera vision
* FIXED: MADS button unintentionally set MAX when using stock longitudinal control thanks to Spektor56!

sunnypilot - Version 0.8.12-3
========================
* NEW❗: Bypass "System Malfunction" alert toggle
    * Prevent openpilot from returning the "System Malfunction" alert that hinders the ability use openpilot
* FIXED: Hyundai/Kia/Genesis Brake Hold Active now outputs the correct events on screen with M.A.D.S. engaged

sunnypilot - Version 0.8.12-2
========================
* NEW❗: Disable M.A.D.S. toggle to disable the beloved M.A.D.S. feature
    * Enable Stock openpilot engagement/disengagement
* ADJUST: Initialize Driving Screen Off Brightness at 50%

sunnypilot - Version 0.8.12-1
========================
* sunnypilot 0.8.12 release - based on openpilot 0.8.12 devel
* Dedicated Hyundai/Kia/Genesis branch support
* NEW❗: OpenStreetMap integration thanks to the Move Fast team!
    * NEW❗: Vision-based Turn Control
    * NEW❗: Map-Data-based Turn Control
    * NEW❗: Speed Limit Control w/ optional Speed Limit Offset
    * NEW❗: OpenStreetMap integration debug UI
    * Only available to openpilot longitudinal enabled cars
* NEW❗: Hands on Wheel Monitoring according to EU r079r4e regulation
* NEW❗: Disable Onroad Uploads for data-limited Wi-Fi hotspots when using OpenStreetMap related features
* NEW❗: Fast Boot (Prebuilt)
* NEW❗: Auto Lane Change Timer
* NEW❗: Screen Brightness Control (Global)
* NEW❗: Driving Screen Off Timer
* NEW❗: Driving Screen Off Brightness (%)
* NEW❗: Max Time Offroad
* Improved user feedback with M.A.D.S. operations thanks to Spektor56!
    * Lane Path
        * Green🟢 (Laneful), Red🔴 (Laneless): M.A.D.S. engaged
        * White⚪: M.A.D.S. suspended or disengaged
        * Black⚫: M.A.D.S. engaged, steering is being manually override by user
    * Screen border now only illuminates Green when SCC/ACC is engaged

sunnypilot - Version 0.8.10-1 (Unreleased)
========================
* sunnypilot 0.8.10 release - based on openpilot 0.8.10 `devel`
* Add Toyota cars to Force Car Recognition

sunnypilot - Version 0.8.9-4
========================
* Hyundai: Fix Ioniq Hybrid signals

sunnypilot - Version 0.8.9-3
========================
* Update home screen brand and version structure

sunnypilot - Version 0.8.9-2
========================
* Added additional Sonata Hybrid Firmware Versions
* Features
    * Modified Assistive Driving Safety (MADS) Mode
    * Dynamic Lane Profile (DLP)
    * Quiet Drive 🤫
    * Force Car Recognition (FCR)
    * PID Controller: add kd into the stock PID controller

sunnypilot - Version 0.8.9-1
========================
* First changelog!
* Features
    * Modified Assistive Driving Safety (MADS) Mode
    * Dynamic Lane Profile (DLP)
    * Quiet Drive 🤫
    * Force Car Recognition (FCR)
    * PID Controller: add kd into the stock PID controller
