# 주행 모델 교체 검토 — 커브 안쪽 쏠림 (t186, 2026-12-08)

기준 트리 h2 06e4bce73. 부호: k + = 오른쪽 회전, fcam + = 오른쪽, fo = −(fcam_l + fcam_r)/2(+ = 차로 중앙 오른쪽), 안쪽 = sign(k)·fo > 0, 바깥 차선 여유 = |바깥 선| − 0.94 m.

문제: 30–85 km/h 커브에서 안쪽 12–21 cm, R < 167 m 에서 약 33 cm 안쪽에 붙는다. 원인은 모델 계획(§156, §160, §161)이고, op 쪽 사후 보정은 모두 기각됐다(§149–§161). 남은 수단은 모델 자체를 바꾸는 것이다.

---

## 1. 현재 모델

| 항목 | 값 |
|---|---|
| 모델 | **OP Model 10 V3 (April 19, 2026)**, 약칭 OPM10V3 |
| ref | 7d4c295c27bc3f72727c49ec73b98e45745b588d (models_v21.json 항목과 같은 컴파일 파일) |
| 세대 / 러너 | gen 12, tinygrad 러너 → `modeld_tinygrad`(sunnypilot/modeld_v2), 20 Hz |
| overrides | 폴더 '2026 World Models', lat .0(곡률 평활 없음), long .3 |
| 함께 쓰는 값 | CameraOffset 0.0, LagdToggle 1, LagdValueCache 0.298–0.311 s |

근거:
- b0(4240b263), c4(aa7d1aa0), cd(6c9de897) 세그먼트 0 rlog 의 initData.params 를 직접 확인했다. 세 주행 모두 `ModelManager_ActiveBundle` = OPM10V3, `ModelRunnerTypeCache` = 1(tinygrad)이다.
- 보고서 기록: 2e–38, 39/3a, 5d–7f 는 OPM10V3, 3b/3c 와 3d–42 는 CD210(기본값, stock 러너)이다(§35, §37+).
- b0 와 cd 사이 주행은 직접 열어 보지 않았지만 같은 모델로 본다.

기존 npz(n3, VERSION 12)에는 모델 필드가 없다. 새 추출기(VERSION 13, 6절)는 initData 에서 모델 이름, ref, 러너, 선택기 버전을 꺼낸다.

## 2. 차에서 모델 바꾸는 법 (정차·오프로드에서만)

1. 설정 → **Models** 화면 → **Small Model** 의 SELECT 를 누른다.
2. 폴더별 목록(최신 순)이 뜬다. 맨 위에 즐겨찾기와 **Default** 가 있다. Default 는 빌드에 들어 있는 CD210(stock modeld, onnx)이다.
3. 모델을 고르면 내려받기 → sha256 검증 → `ModelManager_ActiveBundle` 기록 순서로 진행된다. 화면에 내려받기 완료와 모델 이름이 보일 때까지 기다린다(Wi-Fi 권장).
4. 다음 시동(온로드 전환) 때 러너가 정해진다(`ModelRunnerTypeCache` 는 시동마다 다시 계산됨).
5. 목록이 오래됐으면 **Refresh Model List** 를 누른다(캐시는 1 시간).

주의:
- 바꾸지 않는 값: 캘리브레이션(CalibrationParams), LiveParameters, LiveTorqueParameters, lagd 값, CameraOffset 은 그대로 남는다. 캘리브레이션 초기화는 하지 않는다.
- **주행 중에는 바꾸지 않는다.** 한 주행(route) 안에 재부팅이 끼어 모델이 바뀌면 분석에서 그 주행은 빠진다(“mixed models”).
- 자동 되돌림: 카탈로그의 ref, 선택기 버전, 러너, 파일이 맞지 않거나 해시 검사에 실패하면 Default(CD210)로 되돌아간다. 이 경우 로그에는 ActiveBundle 이 없으므로 `default(CD210)` 로 분류된다.
- 선택기 버전: 이 빌드의 REQUIRED_JSON_VERSION 은 18 이고 v21 카탈로그 77 개 모두 18 이다. upstream 병합으로 19 가 되면 선택이 CD210 으로 지워진다(보고서 1083 행). A/B 기간에는 빌드를 바꾸지 않는다.
- 부팅 시간: tinygrad 러너는 장치 탐색 때문에 stock modeld 보다 첫 modelV2 가 6–11 s 늦다(§35 46-1). 모델 성능과는 무관하다.
- PlanPlus: `PlanplusControl` 파라미터(기본 1.0, 화면 메뉴 없음)는 planplus 출력이 있는 모델에서만 계획에 섞이는 강도다. A/B 동안 건드리지 않는다.

## 3. 고를 수 있는 모델 (models_v21.json, 77 개)

공통 사항:
- **77 개 모두 이 빌드에서 불러올 수 있다(✓).** 선택기 18, 러너 tinygrad, tinygrad 컴파일 ref 66ee3cfb 가 h2 서브모듈과 같고, big(eGPU 전용) 모델은 없다.
- **lat** 은 `LAT_SMOOTH_SECONDS` 다. lat .1 모델은 원하는 곡률을 0.1 s 평활하고, 모델에 넣는 지연도 +0.1 s 늘어난다. 현재 모델(lat .0)과 비교할 때 이 차이가 섞인다.
- 계보는 이름, 폴더, CHANGELOG 로 추정한 것이며 확인된 사실이 아니다.
- 특성 출처: `/t/N` = community.sunnypilot.ai 토론 글, `wiki` = sunnylink.wiki(신뢰도 낮음), `dg` = 주간 요약 /t/1509(기계 요약이라 모델이 섞이기도 함), §N = 이 보고서. **[각]** 은 각도 조향 차(Rivian 각도 하네스, GV60 CCNC, EV9, 2026 Ioniq 5)의 보고로, 이 차에 가장 가깝다.
- 모든 웹 보고는 일화이고 숫자 근거는 없다. 원문은 `/home/user/dl/z/t186/web_traits.md` 에 있다.

### 3.1 옛 모델 (압축)

| 묶음 | 모델 (약칭) | 세대 | lat | 로드 | 커브 관련 |
|---|---|---|---|---|---|
| 옛 supercombo, 20 Hz 아님 (2024) | LAV2, CHV2(옛 sunnypilot 기본), RH, DA, WD40, NDV2, ND(과거 곡률 입력, 0.9.7.1) | 3–5 | .0 | ✓ | 자료 거의 없음. WD40 은 Crosstrek 고속도로 순위 2 위(/t/7273). 후보 아님 |
| vision/policy 분리 (2025) | FOF, KD, LCD, VFOF | 10 | .0 | ✓ | 자료 없음. 후보 아님 |
| mlsim gen 11 (2025) | SPVM(lat .2), TR7, SGO, TR13, ATR, TR14, DTRV5, TR15, LTR14, SL2 | 11 | .1 (SPVM .2) | ✓ | TR 계열은 저속 핑퐁(/t/762). 후보 아님 |
| mlsim gen 11 | **TR16** (2025-07-21) | 11 | .1 | ✓ | 커브에서 무난하다는 보고(web_traits §2). 참고용 |

### 3.2 2025 gen 12 (모두 lat .1)

| 모델 | 날짜 | 폴더 | 계보 | 로드 | 커브·횡 특성 (출처) |
|---|---|---|---|---|---|
| SPD | 2025-07-07 | Pre World | 개발 | ✓ | 자료 없음 |
| SL3 | 08-08 | Master | comma master | ✓ | 자료 없음 |
| DTRV6 | 08-12 | Master | DTR 계열 | ✓ | 고속도로 코너 자름(dg) — **피함** |
| UVDTRM | 08-13 | World | 개발 | ✓ | 자료 없음 |
| SPM | 08-16 | Master | comma master | ✓ | 차로 변경 관련만(/t/1552) |
| GMV3 | 08-22 | World | gWM | ✓ | 자료 없음 |
| FM (Firehose) | 08-31 | Master | comma master | ✓ | “턴에서 안쪽 선을 끼고 자주 넘음”(/t/1012 #5), 반대 보고도 있음(dg) — **피함** |
| FBW | 09-04 | World | 개발 | ✓ | 자료 없음 |
| NM | 09-07 | Master | comma master | ✓ | ‘중립 기준’ 정도 |
| GWMV5 / GWMV6 / GWMV8 | 09-09 / 09-20 / 09-28 | World | gWM | ✓ | 자료 거의 없음 |
| TCPM / TCPMV2 | 10-03 / 10-09 | World | TCPM | ✓ | 자료 적음 |
| NNM | 10-07 | World | comma World Model | ✓ | 중립 기준 |
| NNMV2 | 10-08 | Release | upstream v0.10.x 릴리스(추정) | ✓ | “턴을 너무 조여 끼고 돎” — **피함** |
| NID | 10-09 | World | 개발 | ✓ | 자료 없음 |
| TCPMV3 | 10-10 | Release | TCPM 릴리스 | ✓ | “hug turns way too tight” — **피함** |
| GWMV9 | 10-21 | World | gWM | ✓ | 자료 적음(/t/308) |
| CGWM | 10-24 | World | TCPM×gWM | ✓ | 자료 적음(/t/460) |
| NDM / NDMV2 | 11-12 | World | 개발 | ✓ | 자료 적음(/t/986) |
| PM (Planplus Model) | 11-28 | World | planplus | ✓ | PlanPlus 강도로 중앙 유지를 조절(/t/1371) |
| DSM | 12-03 | Master | comma master | ✓ | **[각]** 공격적이고 핑퐁(web_traits §3) |
| PLANPLUS (v2) | 12-11 | World | planplus | ✓ | /t/1650, 자료 적음 |
| DSMV2 | 12-11 | Master | comma master | ✓ | 오른쪽 커브에서 안쪽, 55 mph 커브 불안정(/t/1657) — **피함** |

### 3.3 2026 gen 12

| 모델 | 날짜 | 폴더 | 계보 | lat | 로드 | 커브·횡 특성 (출처) |
|---|---|---|---|---|---|---|
| MACROSTI (Macrostiff) | 01-01 | World | 개발, ‘딱딱한 조향’ 조정 | .1 | ✓ | 커브를 잘 돎, 2026 투표 최고(/t/2145, /t/3747). 2024 Ioniq 5 에서 턴을 크게 지나침(dg #25). 차로 폭에 따라 좌우 치우침 |
| WMIV9 | 01-07 | World | WMI | .1 | ✓ | v11 과 같고 평활만 다름. 커브 자료 없음 |
| SCM (SC Model) | 01-08 | World | 개발 | .0 | ✓ | “커브에서 거의 완벽히 중앙”(/t/2305 #8). 진입 때는 안쪽 선에 붙음(#22), 낮과 밤에 차이가 남 |
| WMIV12 | 01-13 | Master | WMI, CD210 과 같은 가중치(/t/2704 #2) | .0 | ✓ | 안쪽에 붙는다는 보고와 안 붙는다는 보고가 섞임. **Ioniq 6 조향이 부자연스럽다는 보고**(/t/2368 #42) |
| **C210M** (CD210) | 02-03 | Release | upstream CD210, 이 빌드 기본값의 tinygrad 판 | .0 | ✓ | **§35 자체 비교: OPM10V3 보다 안쪽 3 cm 적음**(+5.5 대 +8.5), 계획이 더 매끄러움, 60–80 km/h 잡음 11.8 대 6.9 /분, 커브 표본 0.3 분. 웹: 일부는 코너를 자른다(/t/6569, /t/7723), 턴에서 과조향 후 늦게 풀림(/t/2704) |
| OPM (off policy) | 02-04 | World | off-policy 시작 | .0 | ✓ | 턴 과조향(/t/2819) |
| OMV2 | 02-20 | World | off-policy | .0 | ✓ | 110 km/h 이상 고속도로 커브에서 “덜 붙음”(/t/3162 #10), 종방향 퇴보 |
| OPMV3 | 02-26 | World | off-policy, planplus 시작 | .0 | ✓ | “횡은 CD210 보다 낫다”(/t/3297 #6), 시골길·우회전 문제 |
| OMV4 | 02-27 | World | off-policy | .0 | ✓ | 고속도로 커브에서 안쪽 선을 탐(/t/3331 #8) — **피함** |
| OMV5 | 03-14 | World | off-policy | .0 | ✓ | **턴을 더 넓게 돌고 연석을 피함**(dg #18). 저속에서 약하고, 105 km/h 이상에서 흔들림(/t/3756) |
| PM (Pop) | 03-20 | World | 개발(약칭이 Planplus Model 과 겹침, ref 6f71783a) | .0 | ✓ | 중앙 유지는 좋음, 턴을 조금 조여 돎(/t/3921 #15), 일부 차에서 핑퐁 |
| PMV2 | 03-24 | World | 개발 | .0 | ✓ | 코너 진입·이탈이 이르고, 커브 안에서 진동이 커짐(/t/4019) |
| OPM (OP Model) | 04-01 | Master | OP Model(약칭이 off policy 와 겹침, ref cb327933) | .0 | ✓ | 자료 없음 |
| OPM7 | 04-03 | Master | OP Model | .0 | ✓ | **[각]** 고속 핑퐁, “각도 조향 차에 불안정할 가능성”(/t/4317, dg #21) |
| OPM8 | 04-07 | World | OP Model | .0 | ✓ | 커브에서 중앙선 침범(dg #22) — **피함** |
| OPMV10 | 04-17 | World | OP Model 10 | .0 | ✓ | 차선을 자주 벗어남(dg #23) — **피함** |
| OPM10V2 | 04-18 | World | OP Model 10 | .0 | ✓ | 왼쪽에 붙음, 급턴 뒤 펴짐이 느림 |
| **OPM10V3** (현재) | 04-19 | World | OP Model 10 | .0 | ✓ | 이 차: 안쪽 12–21 cm, R < 167 m 약 33 cm(§149–§161). **[각]** Rivian 90 km/h 에서 ‘레이싱 라인’으로 연석을 거의 스침(/t/4690 #9), 직선에서 좌우로 떠돎(dg #38) |
| OPM16D | 06-03 | Master | OP Model 16 Deep | .1 | ✓ | **[각]** Rivian 에서 “소형 모델 중 가장 자신 있는 회전, CD210 이 못 도는 90° 턴도 돎”, 대신 직선에서 오른쪽 가장자리로 떠돌아 카메라 보정이 필요(/t/6557 #5) |
| MRLV2 | 07-18 | Deep RL | 딥 RL | .1 | ✓ | 오른쪽에 붙음(wiki) |
| RLM (Rebel Legion) | 07-22 | Master | 딥 RL | .1 | ✓ | 왼쪽 선을 탐, 진동(wiki) |
| GYHUM | 07-25 | Deep RL | 딥 RL | .1 | ✓ | 커브 좋음, 일찍 꺾어 들어감(/t/6761, wiki) |
| RHM (Rebellious Hope) | 07-27 | Master | 딥 RL | .1 | ✓ | 토크 한계에서도 차로 유지(/t/6560 #3), Ioniq 6 칭찬(wiki, 확인 불가). Ioniq 5 RWD 고속 진동(#4) |
| **RDFM** | 08-05 | Deep RL | 딥 RL | .1 | ✓ | **“CD210 처럼 코너를 자르지 않음”**(/t/6569 #29, #26 Ioniq 5 HDA2, #21), 투표 16/20/12/0/1. **[각]** Rivian 에서 90° 턴 중간에 포기(#10), 약한 흔들림 |
| RDFMV2 | 08-11 | Deep RL | 딥 RL | .1 | ✓ | 안쪽 붙음이 심하다는 강한 보고 1 건(/t/6763 #21), 진동. **[각]** GV60 CCNC 무난하나 저속 커브에서 ‘take control’(#24). v1 대비 퇴보 의심(dg #40) |
| TSFM | 08-12 | Deep RL | 딥 RL | .1 | ✓ | 안정적인 차로 유지(wiki) |
| KV / FP | 08-14 | Custom Merge | 커뮤니티 병합 | .1 | ✓ | 커브 자료 없음. FP 는 도로 이탈 공포 언급 |
| TSFDOM | 08-15 | Deep RL | TSFM 재작업(최신) | .1 | ✓ | 코너 안쪽 붙음과 완만한 커브에서 바깥으로 밀림이 함께 보고됨(/t/6765). 8 월 20–27 일 개발 브랜치 버그 영향 — **피함** |

## 4. A/B 후보 (커브 안쪽 쏠림 기준)

| 순위 | 모델 | 고른 이유 | 위험 |
|---|---|---|---|
| 1 | **C210M** (CD210, tinygrad 번들) | 이 차에서 측정한 자료가 있는 유일한 대안(§35: 안쪽 −3 cm, 계획이 매끄러움). lat .0 이라 지연·평활 조건이 현재와 같아 비교가 깨끗함. 웹 비교의 기준 모델 | 60–80 km/h 잡음 11.8 /분(1.5 분 표본), 차선 확률 p50 0.88 대 0.96 → Lane Lines Lost(Phase 49) 경고가 늘 수 있음. 웹에서는 코너를 자르고 늦게 풀린다는 보고. Default(stock modeld)가 아니라 **C210M 번들**을 고른다(러너·로그 경로를 OPM10V3 과 같게) |
| 2 | **RDFM** | 웹에서 가장 일관된 “CD210 보다 덜 자름” 신호, Ioniq 5 HDA2 보고 포함, 2026 투표 최고 | lat .1(평활 0.1 s, 모델 지연 +0.1 s)이 차이에 섞임. **[각]** 90° 턴 중간 포기 → 급커브·루프에서 **바깥 이탈** 확인 필요 |
| 3 | **SCM** | lat .0, “커브에서 중앙” 평가 | 커브 진입 때 안쪽, 낮과 밤에 차이가 남 → 시간대를 맞춰야 함, 종방향 느림 |
| 4 | **OMV5** | lat .0, “턴을 넓게 돎” | 저속에서 차로를 잡지 못함, 105 km/h 이상 흔들림 |
| 예비 | MACROSTI 또는 OPM16D | Macrostiff 투표 최고 / OPM16D **[각]** 급커브 회전력 | Ioniq 5 에서 크게 지나침 / 직선 떠돎, lat .1 |

피할 것: OMV4, FM, DSMV2, NNMV2, TCPMV3, DTRV6, OPMV10, OPM8, OPM10V2, RDFMV2, TSFDOM, OPM7(각도 조향 불안정).

**모델을 바꾸면 다시 점검할 op 쪽 조정.** 모두 OPM10V3 로그로 맞춘 것이다.
- **Phase 90 급커브 트림**(MODEL_K_TRIM 0.07, 20–30 km/h 속도 조건)과 ctrl/model 0.892: 새 모델이 덜 안쪽이면 바깥 이탈로 넘어갈 수 있다. 첫 점검 항목은 바깥 > 10/> 20 cm 와 바깥 여유 < 0.30 m.
- **차선 중앙 항**(30 km/h 부터, 30–45 km/h 가중 0.34–0.51)과 차선 맞춤 적분: 모델 차선 확률과 위치 품질에 달려 있다(CD210 은 확률이 낮음).
- **107a 코너 예비 조향**과 §153 되감김: 계획이 매끄러운지에 따라 달라진다. 코너당 되감김을 비교한다.
- **lagd 0.30 s + LAT_SMOOTH**: lat .1 모델은 모델에 넣는 지연이 0.40 s 가 된다. §160 의 ‘모델이 지연을 이미 보상한다’는 결론을 다시 확인해야 한다.
- **Phase 49 Lane Lines Lost**, 6g 블렌드(yStd), 저확신 반대 파지(Phase 41/45): 모델 확률에 기대는 판정이다. 경고·해제 횟수를 비교한다.
- **roadsim 평면 이득**(12.5–50 cm/1e-3)과 §157/§160 반사실: 모델별로 다시 재야 할 수 있다.
- 모델과 무관한 것: 손 판정(strict/hold), Phase 120/121/124 대기, MDPS 쪽 처리.

## 5. 주행 계획

**단계 0 — 안전 선별** (후보마다 1 회, 약 30 분)
- 평소 출퇴근 한쪽 방향을 손을 언제든 잡을 준비로 달린다.
- 탈락 기준: 바깥 선 접촉, 핑퐁 또는 진동, ‘take control’·Turn Too Sharp 경고 증가, 차선 상실 경고 빈발.
- 통과한 모델 1–2 개만 본 비교로 넘긴다. 순서는 C210M → RDFM → SCM → OMV5.

**단계 1 — 본 비교** (OPM10V3 대 후보, 후보는 한 번에 하나)
- **도로:** 두 모델이 같은 길을 달린다. 분석은 같은 50 m 격자 × 진행 방향 칸만 쓴다.
  - c0/c3 출퇴근 왕복(30–85 km/h 커브가 가장 많음).
  - c7/c8 밤 헤어핀 길과 c8 루프 램프(37.297, 127.060), c7 00:56 루프(37.282, 127.099): R < 167 m 표본용.
  - b5 형 램프와 85 km/h 이상 고속도로 커브 1 구간.
- **손 뗌:** 커브에서는 손을 핸들 바로 옆에 두되 닿지 않게 한다(손 뗌 판정은 |토크| < 60 Nm 이고 HOD 꺼짐). 위험하면 바로 잡는다. 잡은 구간은 손 얹음으로 따로 집계된다.
- **횟수:**
  - 모델마다 출퇴근 왕복 4 회 이상.
  - 헤어핀·루프 손 뗌 통과 3 회 이상.
  - 목표: 손 뗌 커브 20 분 이상, R < 167 m 3 분 이상, 공통 격자 150 개 이상.
  - 참고: b/c 비교는 손 뗌 커브 35/19 분에 90 % 신뢰구간 폭이 약 ±4.5 cm 였다. 3 cm 차이를 보려면 이보다 많이 달려야 한다.
- **순서:** ABAB 로 날짜를 번갈아 달린다(예: 월 A, 화 B, 수 A, 목 B). 같은 요일·시간대에 두 모델이 모두 들어가게 한다. 한 모델을 며칠 몰아 달리지 않는다(교통·노면·날씨가 모델과 겹침).
- **같게 유지할 것:**
  - 마른 노면(와이퍼 꺼짐, cc/cd 같은 빗길은 따로 분류).
  - 낮과 밤은 섞지 않고 따로 비교한다(SCM 은 특히).
  - ACC/MADS 비율과 설정 속도, 차간 거리, 주행 모드.
  - 빌드(커밋)는 A/B 동안 고정한다. 모델 외 설정(CameraOffset 0, PlanplusControl, 토크 조정 등)도 바꾸지 않는다.
  - 타이어 압력, 짐과 동승자.
- **기록:**
  - 모델은 주행 전 정차 상태에서만 바꾼다. 바꾼 뒤 첫 시동에서 Models 화면 이름을 확인한다.
  - 주행 목록에 모델을 메모해 둔다. 로그로도 확인되므로 이중 확인용이다.
  - 이상한 장면은 시각과 위치를 적어 둔다.

## 6. 분석 방법

도구는 `tools/i6nv3_bench/` 에 있다.
- `route_extract.py` VERSION 13: 모델 필드를 추가했다.
- `model_ab.py`는 중앙 편차에 cen183 기준을, 되감김에 §153 기준을 쓴다. 차선까지의 여유는 아래 기준으로 따로 집계한다.
- 빌드에 반영됨(ext3.sh 도 이 추출기를 쓰므로 새 주행은 자동으로 VERSION 13).

**① 새 주행 추출 (VERSION 13, 모델 필드 포함)**
```bash
# ext3.sh 와 같음
r=000000ce; L=/home/user/dl/logs/$r; O=/home/user/dl/n3/$r.npz; mkdir -p $L; cd /home/user/dl/repo
git ls-tree -r origin/ccnc-drivelog | grep -E "_${r}--.*rlog.zst" > /home/user/dl/$r.lst     # -l 을 쓰지 말 것(blob 전부 받음)
awk '{print $3}' /home/user/dl/$r.lst | git -c fetch.negotiationAlgorithm=noop fetch -q origin --no-tags --no-write-fetch-head --filter=blob:none --stdin
while read m t s n; do git cat-file blob $s > $L/$(basename $n); done < /home/user/dl/$r.lst
cd /home/user/dl/w/h2 && PYTHONPATH=/home/user/dl/w/h2:/home/user/dl/w/h2/opendbc_repo PYTHONDONTWRITEBYTECODE=1 \
  python3 /home/user/dl/w/h2/tools/i6nv3_bench/route_extract.py $r $O $L | tail -3   # 요약 줄에 모델 표시
rm -rf $L
```
- 디스크 여유는 약 4.5 GB 다. 주행 하나씩 처리하고 원본은 지운다.
- 기존 npz 를 VERSION 13 으로 다시 뽑을 필요는 없다. ③ 의 `--tag` 로 모델을 붙인다.

**② 실행 환경 (공통)**
```bash
cd /home/user/dl/n3
export PYTHONPATH=/home/user/dl/w/h2:/home/user/dl/w/h2/opendbc_repo PYTHONDONTWRITEBYTECODE=1
AB=/home/user/dl/w/h2/tools/i6nv3_bench/model_ab.py
```

**③ 비교 실행**
```bash
# (a) 자동 묶음: VERSION 13 npz 의 model_name 으로 나눔(C210M, OPM10V3, default(CD210) …)
python3 $AB /home/user/dl/n3/*.npz --pair OPM10V3 C210M --boot 1000 \
  --out-md /home/user/dl/z/t186/out/ab_opm_c210m.md --out-json /home/user/dl/z/t186/out/ab_opm_c210m.json

# (b) 주행을 직접 지정(A/B 기간만 쓰고 싶을 때)
python3 $AB --a 000000ce.npz 000000d0.npz --b 000000cf.npz 000000d1.npz --label-a OPM10V3 --label-b RDFM --boot 1000

# (c) 모델 필드가 없는 옛 npz(VERSION 12)에 모델 붙이기. 기존 b0–cd 는 모두 OPM10V3 이므로 --tag 000000b0=OPM10V3 … 식으로 붙인다.
#     §35 재현 예(39–3c 는 n3 에 없으므로 ① 로 먼저 추출. VERSION 13 으로 뽑으면 tag 불필요)
python3 $AB 00000039.npz 0000003a.npz 0000003b.npz 0000003c.npz \
  --tag 00000039=OPM10V3 --tag 0000003a=OPM10V3 --tag 0000003b='default(CD210)' --tag 0000003c='default(CD210)' \
  --pair OPM10V3 'default(CD210)'

# 시험
cd /home/user/dl/w/h2 && python3 -m pytest -q -p no:cacheprovider phase_tests/test_model_ab.py phase_tests/test_phase75_extract.py
```
- 순정 LFA 주행(97/99/9b/9f)과 사본 파일(*.v11.npz, *.truncated.npz)은 자동으로 빠진다.
- 선택기 버전이 맞지 않는 번들은 `default(CD210)` 로 다시 분류되고 경고가 나온다.

**④ 판정 지표와 기준** (같은 도로 = 공통 격자, 노출 최소값 가중, 주행 단위 부트스트랩 90 % 신뢰구간)
- **주 지표:** 손 뗌 커브 평균 안쪽(30–85 km/h, R 60–167 / 167–500 따로)과 안쪽 > 10/> 20 cm 사건 /분. 목표는 **−3 cm 이상, 신뢰구간이 0 을 넘지 않음.**
- **안전 지표(나빠지면 안 됨):** 바깥 > 10/> 20 cm 사건, 바깥 여유 < 0.30/< 0.15 m, 선 넘음.
  - 기준선은 b/c 손 뗌 o10 3.2–3.6 /분, m30 1.3–2.1 /분.
- **부 지표:**
  - 운전자 잡음 /활성 분(전체, 56–85 km/h). b/c 기준 2.9–3.6 /분.
  - 코너당 되감김. 기준 0.27–0.41.
  - 직선 편향과 p10–p90 폭, 계획 횡저크 RMS, 핸들 각속도 RMS.
  - 차선 확률, steerSaturated, Turn Too Sharp, Lane Lines Lost 경고 수.
- **보고서 확인 순서:**
  - 주행 표: 모델, 번들, 러너, 선택기 열.
  - 경고 목록.
  - 공통 격자 수(150 미만이면 결론 보류).
  - 손 뗌 R < 167 분(3 분 미만이면 급커브 결론 보류).

### 차선 거리 필터와 결과 해석

순정 카메라가 먼 쪽 차선을 약 2.025 m로 보고할 때 가까운 선까지 버리면 차선 근접 시간을 과소평가한다.
각 선은 품질이 2 이상이고, 거리의 부호가 맞으며(왼쪽 음수, 오른쪽 양수), 거리의 절댓값이 0 초과 2 m 미만일 때만 쓴다.
포화된 선의 위치나 차로 폭을 추정해 채우지 않는다.

| 지표 | 관측 시간에 포함하는 조건 | 같은 도로 비교 시 JSON의 `paired` 키 예시 |
|---|---|---|
| 중앙 편차, 직선 편향 | 양쪽 모두 유효 | `curve hands-off`, `straight hands-off` |
| 안쪽 여유 | 안쪽 선 유효 | `curve inner hands-off`, `tight inner hands-off` |
| 바깥쪽 여유 | 바깥쪽 선 유효 | `curve outer hands-off`, `tight outer hands-off` |
| 어느 한쪽의 여유가 음수인 사건 | 한쪽 이상 유효 | `either line` |

여유는 선까지의 거리에서 차체 반폭 0.94 m를 뺀 추정치다. 음수만으로 실제 바퀴가 선을 넘었다고 단정할 수 없다.
`tight`는 20 km/h 이상 45 km/h 미만, 반경 125 m 이하인 구간이다. 기존 커브 전체에서 뽑은 사건과 별도로 이 구간에서 사건을 찾는다.
`im15_s`와 `m15_s`는 각각 안쪽과 바깥쪽 여유가 15 cm 미만인 시간을 10 Hz로 합산하므로 짧은 근접도 포함한다.
사건 수는 100 Hz에서 짧은 공백을 합친 뒤 0.5초 이상 이어지는 경우에만 센다. 관측 시간이 없으면 비율을 산출하지 않는다.

기존 JSON을 읽는 도구는 `paired`에서 여유 지표를 위의 차선별 키로, `x0_per_min`을 `either line`으로 옮겨 읽어야 한다.
같은 도로의 공통 격자와 가중치도 관측 조건별로 다시 계산한다. 수정 전 결과와 비교할 때는 두 모델 모두 다시 집계한다.
같은 영상을 두 모델에 입력하면 실제 차체 위치는 한 번만 관측된다. 이때 비교할 수 있는 것은 경로와 조향 요청이다.
