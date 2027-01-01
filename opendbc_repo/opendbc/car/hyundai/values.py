import re
from dataclasses import dataclass, field

import numpy as np
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts, SupportType
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16

from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

Ecu = CarParams.Ecu


class CarControllerParams:
  ACCEL_MIN = -3.5 # m/s^2
  ACCEL_MAX = 2.0 # m/s^2

  # CCNC angle-control platform: VM-based jerk/accel limits.
  # The path activates automatically for any Hyundai/Kia car whose `flags`
  # contains BOTH `HyundaiFlags.CCNC` AND `HyundaiFlags.CANFD_LKA_STEER_MSG_ALT`
  # — Ioniq 6 N 2026 is the first member. Limits below mirror panda safety
  # (`HYUNDAI_CANFD_ANGLE_STEERING_LIMITS` in hyundai_canfd.h).
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    360,
    MAX_LATERAL_ACCEL=3.0 + (9.81 * 0.06),  # ~3.59 m/s² (matches panda safety)
    MAX_LATERAL_JERK=3.0 + (9.81 * 0.06),   # ~3.59 m/s³ (matches panda safety)
    MAX_ANGLE_RATE=5.0,                       # deg/frame — sunnypilot default
  )

  # Phase 10a (low-speed grab fix): below ~30 km/h the VM jerk limit (∝ 1/v²) is
  # very loose, so the fixed MAX_ANGLE_RATE (5°/frame) is the only thing bounding
  # per-frame angle change. ccnc-drivelog 0x07-0x0a (162 seg) measured command
  # steps up to 4.1°/frame at ~20 km/h on override-recovery — 100% of the >2°/frame
  # steps were <30 km/h — felt as a sudden wheel "grab". Taper the per-frame step
  # down at low speed so op returns to lane-keep smoothly. Applied as an extra clamp
  # AFTER the VM limiter in carcontroller. Kill switch: set _V = [5.0, 5.0].
  MAX_ANGLE_RATE_LOWSPEED_BP = [2.8, 8.3]     # m/s (~10, ~30 km/h)
  MAX_ANGLE_RATE_LOWSPEED_V  = [2.5, 5.0]     # deg/frame (5.0 == MAX_ANGLE_RATE)

  # Low-speed angle smoothing (sp_smooth_angle): EMA on commanded angle where
  # alpha is interpolated from v_ego_raw: 0.3 up to 8.5 m/s, 1.0 (no smoothing)
  # at/above 18 m/s. (The sunnypilot reference uses alpha 0.05 at low speed.)
  SMOOTHING_ANGLE_VEGO_MATRIX = [0, 8.5, 11, 13.8, 18]
  # Phase 6h-1: the angle-domain EMA shrinks to a light linear filter (the controlsd
  # low-pass it was paired with then is not used on the solo path and was deleted in Phase 89):
  # re-sim on real 6g-1 desired-angle streams (0x40/0x42, op-active <40 km/h)
  # measured |out-in| p95 0.748->0.302 deg (-60%), |bias| 0.081->0.029 (-64%),
  # at only +4% 2-8 Hz RMS (recovered 3.2x upstream). Kill switch: restore
  # [0.05, 0.05, 0.15, 0.4, 1] / 0.4 / 1.0(LO)/4.0(HI).
  # (history: Phase 6c-3 heavy matrix [0.05, 0.05, 0.15, 0.4, 1] absorbed model
  # curvature jitter measured on drivelog 0000001f at 2.0-2.5 deg/frame.)
  SMOOTHING_ANGLE_ALPHA_MATRIX = [0.3, 0.3, 0.5, 0.7, 1]
  SMOOTHING_ANGLE_MAX_VEGO = SMOOTHING_ANGLE_VEGO_MATRIX[-1]
  # Phase 6g-1: make the EMA slew/maneuver-aware so it suppresses jitter WITHOUT
  # eating corner-entry response. ccnc-drivelog 0x40 seg5 (KST 07:27:43-49, ~40 km/h)
  # showed op going near-straight (commanded ~0.002 1/m vs lane ~0.0038) into a
  # left bend, running wide to the right line (clearance 1.4 m -> 0.77 m) until the
  # driver grabbed (+40°, ~1500 Nm). Root cause: this EMA (alpha 0.05-0.16 at city
  # speed) lags a building corner command with no lead compensation.
  # Fix: release the EMA toward alpha=1 as the gap |desired - apply_last| grows past
  # a jitter floor, so small (<=LO) oscillations keep the heavy low-speed smoothing
  # (저속 떨림 absorption preserved) while a real corner (>=HI) passes through.
  # Kill switch: set SMOOTHING_ANGLE_RELEASE_HI_DEG huge -> pure speed-EMA (pre-6g-1).
  SMOOTHING_ANGLE_RELEASE_LO_DEG = 1.0   # |gap| at/below this = jitter, keep speed-alpha
  SMOOTHING_ANGLE_RELEASE_HI_DEG = 1.0e6  # Phase 6h-1: release OFF. With alpha>=0.3
                                          # linear, the gap-release nonlinearity (the
                                          # alpha 0.05->1, ~14x gain jump that was the
                                          # transfer mechanism of the 0x42 seg4 "휙")
                                          # is obsolete. Re-enable: 4.0 (= 6g-2).
  # Phase 6g-2: the 6g-1 release went all the way to alpha=1, so a command overshoot
  # (0x42 seg4 S-curve: desiredCurvature spiked 2.6x, wheel slammed to -35°, driver
  # grabbed) hit the wheel undamped. Cap the released alpha so a fast catch-up keeps
  # ~30% damping (firm, not a "휙"). Kill switch: RELEASE_MAX = 1.0 (= 6g-1).
  SMOOTHING_ANGLE_RELEASE_MAX = 0.7

  # Phase 5: driver-override thresholds for CANFD_LKA_STEER_MSG_ALT angle-control.
  # Problem observed in routes 42/43: at ~30 km/h, driver turning wheel >90°
  # applies only 60-80 Nm torque, never reaching the old fixed 150 Nm
  # FULL_OVERRIDE threshold → MADS kept fighting back (user-reported "tic
  # tic"). Fix: speed-dependent full-override torque.
  #   - below LOW_V_SPEED  (~29 km/h): FULL at 60 Nm  (responsive at low speed)
  #   - above HIGH_V_SPEED (~54 km/h): FULL at 120 Nm (stable at high speed)
  #   - between: linear interpolation
  # DEADZONE also reduced 30 → 25 Nm for earlier onset of override ramp.
  DRIVER_TORQUE_DEADZONE = 25.0
  DRIVER_TORQUE_FULL_OVERRIDE_LOW_V  = 60.0
  DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V = 120.0
  DRIVER_TORQUE_LOW_V_SPEED  = 8.0    # m/s ≈ 29 km/h
  DRIVER_TORQUE_HIGH_V_SPEED = 15.0   # m/s ≈ 54 km/h

  # Angle-control MDPS (Ioniq 6 N CCNC + CANFD_LKA_STEER_MSG_ALT) reports
  # STEERING_COL_TORQUE that INCLUDES EPS reaction force during angle tracking,
  # not just driver input like torque-control cars. Route 0x49 evidence on
  # ~210k latActive frames:
  #   - Light hand grip (steeringPressed=False): p50=36, p75=92, p90=184 Nm
  #   - Active driver steering (steeringPressed=True): p50=381, p75=488, p90=619 Nm
  #
  # 2026-05-12 (drivelog 0000000d, 22,309 op-active samples): the prior
  # thresholds (DEADZONE=200, FULL=450/600) made override_factor sit at
  # ~0.20 even at 250 Nm — desired_angle_deg blend (carcontroller.py:746)
  # only pulled 20% toward the wheel, and op kept commanding the lane-keep
  # angle. Result: 32.9% of latActive frames had op commanding >1° opposite
  # to the driver's torque direction; 78.2% under blinker; 69.8% under
  # <8 m/s. ACIGain (lowered in v2/v3) reduced MDPS authority, but the
  # commanded angle itself was still toward the lane — the residual
  # fraction reached the wheel as resistance.
  #
  # Revised thresholds tighten the override ramp so the driver-intent
  # zone blends desired_angle_deg linearly toward the actual wheel:
  #   - DEADZONE 200 -> 100: starts blending just above light-grip p75
  #     (92). Light grip (<100 Nm) still gets override_factor=0 —
  #     preserves hands-off stability for cruising.
  #   - FULL_OVERRIDE_LOW_V  450 -> 200: full wheel-tracking at active-
  #     steering p25 (250) range; reaches 0.50 by 150 Nm.
  #   - FULL_OVERRIDE_HIGH_V 600 -> 350: same shape at highway, where
  #     EPS reaction adds more to the reading.
  # DRIVER_TORQUE_LOW_V_SPEED=8.0 / HIGH_V_SPEED=15.0 unchanged.
  #
  # 2026-05-12 (Phase 6 driver-torque retune): drivelog 0000000f+10
  # showed only a 51% snap-entry rate in the 150-200 Nm band — the
  # transition zone where the driver clearly intends to override but
  # the snap-entry trip (190 Nm at the time) sat just above. Lowered
  # FULL_OVERRIDE_LOW_V 200→180 so the snap trip falls to 172 Nm,
  # still safely above the light-grip p90 (184 Nm) and absorbed by
  # the Phase 5 30 ms steer_torque LPF against ±5 Nm CAN noise.
  DRIVER_TORQUE_DEADZONE_ANGLE              = 100.0
  DRIVER_TORQUE_FULL_OVERRIDE_LOW_V_ANGLE   = 180.0
  DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V_ANGLE  = 350.0
  # Phase 5b (B2) blinker variant: driver light grip (~92 Nm light-grip
  # p90, measured in drivelog 0000000e where the non-blinker 100 Nm
  # deadzone left override_factor=0 during 50% of lane-change frames)
  # should immediately start the override blend. Lowered deadzone +
  # full-override thresholds keep the blend curve meaningful in the
  # light-grip range so op yields the wheel as soon as the driver
  # signals intent. Combined with the Phase 5d (A2) blinker ceiling
  # cap of 0.45 in compute_torque_reduction_gain, both the command-
  # and authority-side of the actuator stop pulling against the driver.
  # Phase 10b (blinker yield strengthening): ccnc-drivelog 0x07-0x0a (162 seg)
  # measured driver |torque| during blinker-on op-active at p50=253 / p95=499 Nm
  # versus p50=104 / p95=370 without blinker — the driver applied ~2.4x the force
  # to finish a lane change because op kept resisting until the 130-220 Nm
  # full-override point. Lower the blinker deadzone + full-override thresholds so a
  # light lane-change input yields op with much less effort. Kill: restore 70/130/220.
  # Phase 10c review: low-V full-override raised 85 -> 100. 85 sat below the
  # measured resting-grip p50 (~104 Nm), so merely holding the wheel with the
  # blinker on was already a FULL override; 100 keeps the yield cheap for a real
  # lane-change input while resting hands stay inside the blend zone.
  DRIVER_TORQUE_DEADZONE_ANGLE_BLINKER       = 45.0
  DRIVER_TORQUE_FULL_OVERRIDE_LOW_V_BLINKER  = 100.0
  DRIVER_TORQUE_FULL_OVERRIDE_HIGH_V_BLINKER = 150.0
  # Phase 10d: undebounced heavy-grip-anchor torque floor while the blinker is on.
  # steeringPressed (the anchor's normal gate) needs |tq| > 350 Nm for 5 frames on
  # angle-control cars, which kept the driver fighting op through the start of every
  # signaled lane change (routes 0x00-0x0b: per-episode peak |tq| p50 = 519-562).
  # 220 clears the +90..180 Nm column-torque sensor offset with margin, so a
  # hands-off blinker (10c hands-off authority) can never false-fire the anchor.
  # Kill switch: 1e9 (anchor reverts to steeringPressed-only).
  # Phase 26: DRIVER-TORQUE DOMAIN (raw 220 -> 120; the carcontroller now
  # feeds driver_tq = |raw| - hold_comp, and the straight-line hold baseline
  # is ~98 Nm, so 120 here == the old raw 220 in a straight). Phase 22 showed
  # the "+90..180 offset" is actually op's own holding torque, which RISES
  # with curvature — the raw 220 test that "can never false-fire" hands-off
  # is crossed on 25-50% of hands-off curve frames (0x36-0x3d), firing the
  # anchor with no driver input. Raw-domain revert: 220/180.
  BLINKER_ANCHOR_TORQUE_NM = 120.0
  # Phase 14-2: stateful anchor. The single-threshold test flapped 3.84x/s in
  # low-speed blinker waits (0x2e-0x2f) — fire after FIRE_FRAMES sustained
  # >= TORQUE_NM, hold while >= RELEASE_NM (40 Nm band) with a minimum hold.
  BLINKER_ANCHOR_RELEASE_NM      = 80.0   # Phase 26: driver-domain (was raw 180)
  BLINKER_ANCHOR_FIRE_FRAMES     = 3
  BLINKER_ANCHOR_MIN_HOLD_FRAMES = 30     # 0.3 s
  # Phase 14-2b: sustained let-go before release (was a single sub-180 frame,
  # which flapped 2-3x/s against the 3-frame fire debounce under offset-band
  # noise). 0.5 s matches the 13a-standard release counters
  # (LOW_SPEED_GRIP_RELEASE_FRAMES / ANGLE_PASSIVE_EXIT_FRAMES).
  BLINKER_ANCHOR_RELEASE_FRAMES  = 50     # 0.5 s
  # Phase 12c (10c fix): torque breakpoints for the blinker ACIGain ceiling taper
  # (0.45 -> 0.28). 10c reused [DEADZONE_BLINKER=45, FULL_OVERRIDE_LOW_V_BLINKER=100]
  # which sit BELOW the +90..180 Nm column-torque sensor offset, so a hands-off
  # blinker already read as "real force" and the ceiling collapsed to ~0.28 —
  # routes 0x10-0x28 measured hands-off-blinker gain p50 = 0.260 against 10c's
  # stated intent of 0.45. Start the taper at the 10d blinker-intent threshold
  # (220 clears the offset with margin) so true hands-off keeps 0.45 and the
  # 0.28 yield engages only on real force. Sim on 0x10-0x28: hands-off blinker
  # gain p50 0.260 -> 0.364 (true hands-off frames 0.45), grip-episode min gain
  # unchanged at 0.100. Kill switch: restore [45.0, 100.0].
  ACIGAIN_BLINKER_GATE_START_NM = 100.0   # Phase 22: driver-torque domain (was raw 220)
  ACIGAIN_BLINKER_GATE_FULL_NM  = 180.0   # Phase 22: driver-torque domain (was raw 300)
  # Phase 12b (P2): hysteresis deadband on the desired angle. Model replan churn
  # reverses the command direction 6.5-7.7x/10s in sustained curves and the wheel
  # follows 4.3-5.8 of those (routes 0x10-0x28). A +/-0.15° backlash band absorbs
  # micro-reversals with ZERO added lag for any move larger than the band
  # (0.15° is ~2% of a typical 9° curve command). Kill switch: 0.0.
  CMD_HYSTERESIS_DEG = 0.15   # legacy flat value (kept for reference/kill)
  # Phase 32 (0x4a-0x4b 저속 떨림 복귀): speed-scheduled band. Measured
  # low-speed plan churn ~0.5° RMS at 0.8-2.5 Hz; the flat 0.15 band passed
  # nearly all of it to TX, and Phase 31 raised delivery (mean low-speed
  # authority +10%, transmission wheel/TX 0.48->0.56). 0.5° below ~25 km/h
  # absorbs the churn at the SOURCE (harness closed-loop: 79-94% wheel-band
  # cut alone) with bounded lag (deadband lateral cost peaks 0.012 m/s2
  # mid-taper — negligible); tapers to legacy 0.15 by ~43 km/h. m/s bkpts.
  # OPEN ITEM (review): source(+5%) x transmission(+17%) predicts only
  # ~+23% of the measured +47% RMS rise — a second contributor is
  # uncharacterized. This hysteresis-only ship isolates it: residual shake
  # on the next drive = the missing half, and the measured-but-reserved
  # ceiling step (see base_ceiling comment) is the next lever.
  # Kill: V = [0.15, 0.15] (legacy flat).
  # Phase 100 (report §136): with the plan-window action (drive_helpers PLAN_WIN_HALF_S, same 70 -> 80 km/h ramp)
  # removing most replan noise at the source, the high-speed band narrows 0.15 -> 0.10 deg. Below 70 km/h unchanged.
  # Kill: SPEEDS [7.0, 12.0], V [0.50, 0.15].
  CMD_HYSTERESIS_SPEEDS_MS = np.array([7.0, 12.0, 19.44, 22.22])
  CMD_HYSTERESIS_V         = np.array([0.50, 0.15, 0.15, 0.10])
  # Phase 162 (report §199): 추세 따라잡기 - 버스 각도에 0.1 deg 한 칸.
  # 위 밴드(Phase 12b / 32 / 100)는 조향 중심의 불감대가 아니라 "마지막으로 보낸 값" 둘레의 백래시다. 요청이 한 방향으로
  # 계속 움직이면 보낸 값은 요청보다 밴드 폭만큼 뒤에서 따라간다(지연 = 밴드 폭 / 요청 속도). 직선에서는 이 뒤처짐이
  # 계획 흔들림을 걸러 주지만 코너 진입 / 탈출에서는 그만큼 늦다.
  # 밴드 상태(cmd_hyst)와 그 뒤의 제어 사슬 전체(평활, 손 간격 상한, LFA 밴드, 속도 제한, TX governor, 모든 이득 경로)는
  # 그대로 둔다. 밴드 출력이 한 방향으로 CMD_CATCHUP_D0_DEG 넘게, 그 방향이 된 지 CMD_CATCHUP_MIN_FRAMES (0.3 s) 넘게
  # 움직였으면 "확인된 추세"로 보고 앞섬 cmd_lead (deg) 를 CMD_CATCHUP_UP_DPS 로 키운다(목표 = CMD_CATCHUP_KAPPA x
  # (움직인 거리 - D0), 밴드 폭까지). 밴드 출력이 방향을 바꾸면 거리와 목표가 0 으로 돌아가고 CMD_CATCHUP_DOWN_DPS 로
  # 내려온다 -> 0.3 s 안에 방향을 바꾸는 흔들림(약 1.7 Hz 이상)과 반 주기에 밴드 출력이 D0 보다 적게 움직이는 흔들림
  # (1 Hz 면 약 +-0.2 deg 이하)은 지금처럼 밴드가 흡수한다. 그보다 느리고 큰 흔들림(1 Hz +-0.5 deg, 0.5 Hz +-0.4 deg 등)은
  # 반 주기 끝마다 추세로 확인되어 한 칸이 얹힌다: 보낸 각도의 폭이 요청의 폭까지(최대 +0.2 deg) 커지고, 1 Hz 에서는
  # 위상이 4-9 ms 늦고 0.7 Hz 아래에서는 4-53 ms 빠르다(test_phase162 가 고정, 보고서 §199-6).
  # |cmd_lead| >= CMD_CATCHUP_Q_ON_DEG 이면 메시지의 버스 각도만 추세 방향으로 0.1 deg 한 칸 옮긴다(q = -1 / 0 / +1).
  # 사슬이 끝난 뒤, MDPS 영점 보정(_mdps_zero_comp) 다음 단계다(뒤에는 Phase 172 의 송신 창 대기 단계만): 그 앞까지는 스위치를 끈 빌드와 프레임마다
  # 같은 계산이므로 "끈 빌드가 보냈을 이득과 버스 각도"가 그 자리에 있고, 한 칸은 그 위에만 얹힌다.
  #  - 속도: CMD_CATCHUP_SPEEDS_MS[0] (45 km/h) 아래는 0, [1] (50.4 km/h) 부터 전부 -> 저속은 그대로.
  #  - 중심 영역: 밴드 출력 각도를 횡가속으로 환산해 CMD_CATCHUP_CENTRE_ALAT[0] 아래는 0, [1] 위는 전부(m/s2).
  #    손 뗀 직선의 p95 0.16-0.21, p99 0.23-0.29 -> 직선의 중심 영역은 오늘과 같다.
  #  - 손(약): 원시 |토크| >= CMD_CATCHUP_SOFT_NM, EPS 누름 플래그, driver_pressed -> 목표 0, 그 뒤
  #    CMD_CATCHUP_QUIET_FRAMES (0.3 s) 조용해야 다시 허용. 원시 토크가 그보다 낮은 얹은 손(60-90 Nm 포함)은 손으로
  #    보지 않는다: 그 프레임에는 한 칸이 버스에 있고 이득 x |버스 - 휠| 이 끈 빌드보다 최대 0.1 deg x 이득 클 수 있다.
  #  - 손(강): 원시 |토크| >= CMD_CATCHUP_HARD_NM (FAST_RETURN_NM 120 보다 낮게: 엄격 프레임은 빠짐없이 여기에 든다),
  #    EPS 누름 플래그, driver_pressed -> 그 프레임에 q 를 "휠 쪽으로만, 휠을 지나치지 않게"(steeringAngleDeg 와
  #    STEERING_ANGLE_2 둘 다) 범위로 넣는다. panda 창 때문에 그 프레임에 못 빼면 메시지 이득을 힘 비율만큼 내린다
  #    -> 엄격 프레임의 이득과 이득 x |버스 - 휠| 은 스위치를 끈 빌드보다 크지 않다. 누름 임계(350 / 280 / 5)와 HOD 는
  #    쓰지 않는다.
  #  - 깜빡이 / 차선 변경 유지(Phase 112), 비 모드, 순정 LFA 추종 밴드, STEERING_ANGLE_2 없음, 거부된 에코,
  #    governor 재동기: 목표 0 (다시 0 에서 시작). 수동 프레임: q = 0.
  #  - 한 프레임 이동: 한 칸을 얹거나 뺄 때 '송신 각도 + 한 칸' 은 한 프레임에 송신 각도 자체가 움직인 만큼(또는
  #    0.1 deg)보다 더 움직이지 않는다. 손(강) 프레임에 그 때문에 못 빼면 위의 이득 내림이 맡고, 내린 이득은 37a 상승
  #    한도로 돌아온다.
  #  - 조용히 빼기(CMD_CATCHUP_HOLD_FRAMES): 송신 각도가 서 있는 프레임에 한 칸을 빼면 버스 각도가 방금 움직인 방향의
  #    반대로 0.1 deg 물러난다(끈 빌드에는 없는 방향 바뀜; 추세가 이어지면 두 번). 그래서 밴드 출력이 아직 한 칸과 같은
  #    방향을 가리키는데 앞섬만 사라진 경우(손(약), 조용한 시간, 앞섬이 줄어듦)에는, 손(강)도 위 조건(깜빡이 등)도
  #    아니고 중심 영역 밖(가중 1)이면, 송신 각도가 한 칸의 방향으로 스스로 움직이는 프레임(버스 각도는 그대로 =
  #    흡수)이나 송신 각도가 반대로 돈 다음 프레임(가던 방향으로 빠짐)까지 기다린다. 최대 HOLD_FRAMES (0.3 s)
  #    - 다만 손(강) 프레임이 핸들 쪽 한 칸을 그대로 두면 셈이 다시 시작되어, 간헐적으로 누르는 동안에는 더 남을 수
  #    있다(그 한 칸은 핸들 쪽이라 힘은 끈 빌드 이하).
  #    밴드 출력이 스스로 방향을 바꾼 경우(요청이 돌아섬)는 기다리지 않는다: 한 칸이 송신 각도보다 먼저 물러난다
  #    (기다리게 하면 코너 안 1 Hz 수정이 1-2 ms 늦어졌다). 손(강) 프레임도 기다리지 않는다(그 프레임에 범위로).
  #    손(약, 90-115 Nm)은 기다린다: 한 칸이 최대 0.3 s 더 남을 수 있다.
  #  - MDPS 영점 보정과 함께: 한 칸의 판단은 영점 보정을 읽지 않는다(송신 각도 기준 = 영점 보정을 끈 빌드가 보내는
  #    값). 버스에서 합칠 때 영점 보정이 손으로 센 프레임(원시 MDPS_ZERO_COMP_HAND_NM 이상, 디바운스 뒤)은 한 칸이
  #    보정된 버스 각도를 휠 너머로 넘기지 않고, 이득 x |버스 - 휠| 이 송신 각도 기준(영점 보정이 없을 때의 값)을
  #    넘지 않게 이득을 내린다. 영점 보정을 끈 빌드가 자기 이득 내림에서 돌아오는 중인 프레임은 이 기준이 그 빌드보다
  #    조금 높다: 무작위 시험에서 손 프레임 43,727 가운데 6, 최대 +0.008 deg x 이득. 엄격 프레임의 '끈 빌드 이하' 와는
  #    별개다(그쪽은 예외가 없다).
  #  - 거부된 에코는 판다가 기준 각도를 측정 각도로 되돌렸다는 뜻으로 읽는다(트리의 규약): 한 칸은 0 에서 다시 시작하고
  #    창은 STEERING_ANGLE_2 에서 잡는다.
  #  - Phase 145 클론은 이 단계를 돌리지 않는다.
  # Kill: CMD_CATCHUP = False (이 빌드에서 Phase 162 만 뺀 것과 메시지 / 제어기 상태가 프레임마다 같다;
  #       TX_ENVELOPE_PASSIVE = False, ACCEL_YIELD_CURVE_KEEP = False 도 함께 끄면 Phase 168 빌드와 같다).
  CMD_CATCHUP              = True
  CMD_CATCHUP_D0_DEG       = 0.3            # 밴드 출력이 한 방향으로 이만큼 움직인 뒤부터(밴드 폭의 2-3 배)
  CMD_CATCHUP_MIN_FRAMES   = 30             # 같은 방향 0.3 s: 그 안에 방향을 바꾸는 흔들림(약 1.7 Hz 이상)을 거른다
  CMD_CATCHUP_KAPPA        = 1.0            # 앞섬 = D0 를 넘은 거리, 밴드 폭까지
  CMD_CATCHUP_UP_DPS       = 1.0            # deg/s (5.0: 1 ms 빠르고 코너 안 1-5 Hz RMS +1-2 %)
  CMD_CATCHUP_DOWN_DPS     = 2.0            # deg/s: 밴드 출력이 되돌면 50-75 ms 안에 0
  CMD_CATCHUP_SPEEDS_MS    = (12.5, 14.0)   # 45 km/h 아래 0, 50.4 km/h 부터 전부
  CMD_CATCHUP_CENTRE_ALAT  = (0.15, 0.35)   # m/s2 (밴드 출력 각도의 횡가속 환산)
  CMD_CATCHUP_SOFT_NM      = 90.0           # 원시 |토크|: 목표 0 (60 으로 낮추면 효과가 절반)
  CMD_CATCHUP_QUIET_FRAMES = 30             # 손(약 / 강)이 끝난 뒤 0.3 s
  CMD_CATCHUP_HARD_NM      = 115.0          # 원시 |토크|: 그 프레임에 휠 쪽 범위로 (FAST_RETURN_NM 보다 낮아야 한다)
  CMD_CATCHUP_Q_ON_DEG     = 0.05           # 격자 반 칸
  CMD_CATCHUP_HOLD_FRAMES  = 30             # 조용히 빼기: 송신 각도가 흡수하거나 돌 때까지 기다리는 최대 프레임 (0 = 바로 뺀다)
  # Phase 33: blindspot-gated large-correction softening. A pending swing
  # of >= BLIND_CORR_ERR_DEG toward a side whose BSM radar reports occupied
  # (held BLIND_HOLD_FRAMES past the last active frame) recovers at the
  # tapered rate with the error boost off — never a snap toward an occupied
  # lane, never a refusal to correct (rate floor = reference 0.004).
  # Kill: BLIND_CORR_ERR_DEG = 1e9.
  BLIND_CORR_ERR_DEG         = 3.0
  BLIND_CORR_ERR_RELEASE_DEG = 2.0   # hysteresis: engage 3.0, hold to 2.0
  BLIND_HOLD_FRAMES          = 100
  # Phase 37b: no blinker CONCESSION toward an occupied side. With the blinker
  # on, the driver-override thresholds drop (DEADZONE 45 / FULL 100-150), the
  # ACIGain ceiling falls to 0.28-0.45 and the blinker anchor hands the wheel
  # over at 120 Nm — a resting hand then drifts the car across. When the BSM
  # radar reports the blinker side occupied (BLIND_HOLD debounce), all three
  # stay at their non-blinker values: op keeps the lane unless the driver
  # really grips (DRIVER_PRESSED / non-blinker override). 0x58-0x5d: 4 of 51
  # same-side blinker+BSM episodes, all resolved by the driver waiting for the
  # radar to clear — so this costs nothing on the corpus. If the anchor is
  # already ACTIVE when the side becomes occupied, its effect stops in one
  # frame (heavy_grip_anchor needs override_factor >= 0.9, computed from the
  # concession-selected thresholds); the flag itself lingers inert for the
  # release debounce, and the re-assert runs under the 37a recovery caps
  # (frames_since_apply_anchor == 0, gain <= 0.012/frame). Exempt while op's
  # own lane change (CC blinker = model direction) points at that side, so
  # the driver can still push op aside (37b-2 review). Kill: False.
  BSM_BLINKER_NO_CONCESSION  = True
  # Phase 80c (routes a8 / a9, report 111): blinker concession ends once the driver has released during op's own lane
  # change. Released = no debounced press and driver-domain torque below LC_RELEASE_NM for LC_RELEASE_FRAMES. The level
  # is above the 150-300 Nm the column still reads after the hands come off (replay of the 12 lane changes of a8 / a9:
  # hands-off authority 0.00-0.35 -> 0.7-1.0 in 6, unchanged in the rest; at 100 Nm only 3 improved); from there the
  # normal thresholds (100 / 180 / 350 Nm) yield to a hand exactly as without a blinker. Kill: LC_RELEASE_FRAMES = 0.
  LC_RELEASE_FRAMES = 30
  LC_RELEASE_NM = 260.0
  # Phase 80a: BLINKERS_ALT (0x400) byte 4 bits 0-2 are one state, not two lamp bits: 1 / 2 / 3 = left (first 4 s /
  # after 4 s / standstill), 4 / 5 / 6 = right (same), checked against the body controller's lamp bits (0x3E3) on every
  # blinker of a8 / a9. Read as bits, a right blinker became left + right after 4.0 s and a left blinker vanished after
  # 4.5 s. The state is steady (no flashing), so no lamp hold either: off 0.5 s sooner. Kill: False (bits + 50-frame hold).
  BLINKERS_ALT_STATE = True
  # Phase 13a: low-speed (<20 km/h) scenario gate + offset-proof grip signal.
  # Routes 0x2a-0x2d (first build with Phase 11): below 20 km/h the passthrough
  # latch keyed on `hands_off` (override_factor <= 0.5), whose low-V full-override
  # point (180 Nm) sits inside the +90..180 Nm column-torque offset — the latch
  # flapped plan<->wheel 1.1-2.2x/s for 99% of low-speed hands-off time, which IS
  # the reported strong/frequent wheel shaking. Additionally the user finds
  # model-planned steering at low speed uncomfortable in free maneuvers
  # (intersection turns / alleys, |cmd| 100°+) while wanting it in traffic
  # crawl and gentle lane keeping. Below 20 km/h steering is therefore allowed
  # only when: traffic-following (lead within TRAFFIC_FOLLOW_* in carcontroller,
  # widened 3/5 -> 8/12 m) OR gentle path (|cmd| under the 45/35 hysteresis pair).
  # Transitions carry asymmetric dwell (fast to-passive, slow to-active) so the
  # gate cannot flap. The grip latch: 0x2a-0x2d measured hands-off |tq| at
  # 5-20 km/h of p50=156 / p90=284 / p99=367 Nm (offset + road load), so NO
  # fixed threshold below ~350 separates grip from hands-off — a 220 Nm gate
  # flapped 3.5x/s in replay, no better than the override_factor it replaced.
  # Latch therefore ENTERS on the debounced steeringPressed flag (350 Nm x
  # 5 frames — real grip only) and RELEASES on sustained sub-260 Nm
  # (= ACIGAIN_GRIP_FULL_NM) for LOW_SPEED_GRIP_RELEASE_FRAMES. Flap-free by
  # construction: entry needs real grip, release needs a sustained let-go.
  # Parking mode remains the higher-priority passive latch, unchanged.
  # Kill switch: both LOW_SPEED_CMD_*_DEG = 1e9 (scenario gate always open).
  # Phase 26: enter keys on the hold-compensated driver_pressed. The RELEASE
  # threshold stays at the raw-domain 260: release tests only ever run while
  # the latch holds op passive, where Phase 26b gates hold_comp to 0 (op
  # contributes nothing to the bar) — driver_tq == raw there, so 260 keeps
  # the weeks-validated 14-1 release semantics bit-identical. G1 measurement
  # (608 passive-signature windows, 855 s): rolling-passive hands-off |tq|
  # p50 = 147-233 by speed band, sustained floor p50 = 158 — a 160 threshold
  # would leave only 50.5% of windows releasable vs 87.8% at 260 (rolling
  # bar friction/caster load is NOT the parked ~0 Nm).
  LOW_SPEED_GRIP_RELEASE_NM        = 260.0
  LOW_SPEED_GRIP_RELEASE_FRAMES    = 50     # 0.5 s sustained let-go to resume
  # Phase 124 (report t172; c5 21:18:15-35, 6-13 km/h, lead 3-13 m): THE GRIP LATCH NO LONGER CHATTERS UNDER A RESTING
  # HAND. The release above counts 0.5 s below 260 Nm, so a hand holding 120-260 Nm steady released the latch and op took
  # the wheel back against it (c5 +12.6..+14.1 s: 256-329 Nm, gain 0.15-0.20, |wire - wheel| 12-16 deg) until the next
  # 350 Nm press re-entered it, about once a second. Logs (HEAD): of 44 PR_LOWSPEED_GRIP -> 0 releases below 20 km/h on
  # c0 / c3 / c4-c9 / bc / bf, 19 had the hand >= 120 Nm with gain on for >= 0.3 s in the next 1 s and 16 re-entered
  # within 2 s (b0-bb: 18 / 70, 22 / 70). (a) LOW_SPEED_GRIP_HOLD: a release frame must also be a Phase 104 let-go frame
  # (raw |torque| < FAST_RETURN_NM, or falling below FAST_RETURN_TOP_NM), so a hand at 120-260 Nm steady or rising keeps
  # the latch and a let-go still releases 0.5 s after the torque is gone (hands-off |torque| below 20 km/h: p90 28-44 Nm
  # with HOD 0, 98-100 % under 120). (b) LOW_SPEED_GRIP_REGRAB_*: for REGRAB_FRAMES after a let-go release, raw |torque|
  # >= LOW_SPEED_GRIP_RELEASE_NM not falling for REGRAB_ON_FRAMES re-enters the latch (a hand pushing back below the
  # 350 flag). Both only keep op passive longer. (c) Aftermath: from the first frame the latch differs from HEAD's (held
  # past HEAD's release, or re-entered by (b)) until LOW_SPEED_GRIP_AFTER_FRAMES after it ends, a hand frame (EPS flag,
  # driver_pressed, raw >= FAST_RETURN_NM not falling) carries gain 0 on the message and the gain climbs back at the 37a
  # rise cap (as Phase 121), so under a hand the force is never above HEAD's whatever HEAD's state.
  # Open-loop replay c0 / c3 / c4-c9 / bc / bf (t172, the real CarController; off = HEAD, latch identity 98.7-99.9 %):
  # latch releases below 25 km/h 411 -> 240, re-entries within 2 s 243 -> 119, releases with the hand >= 120 Nm steady /
  # rising over the last 0.3 s 112 -> 0, frames below 20 km/h with >= 200 Nm, gain > 0.05 and |wire - wheel| >= 5 deg
  # 2833 -> 1609, gain x |wire - wheel| under >= 120 Nm 216 -> 152 deg-s; c5 21:18:15-35 latch edges 12 -> 3, 12.6 ->
  # 1.2 deg-s. 464181 strict frames: 0 with more gain or more gain x |wire - wheel| than HEAD; 624 non-strict frames
  # above HEAD (let-go frames, |torque| < 120 but one falling 149 Nm frame, gain <= +0.24). Release after the last hand
  # frame (real let-gos) p50 0.25 -> 0.49 s, p90 0.49 -> 0.49 s (HEAD's faster median is the release under the hand).
  # Above 30 km/h only the aftermath tail after the 25 km/h exit differs (852 frames, gain lower, wire within 0.3 deg).
  # Cost: op passive 316 s longer over 10 routes (2286 -> 2602 s) where the hand stays at >= 120 Nm.
  # Kill: LOW_SPEED_GRIP_HOLD = False and LOW_SPEED_GRIP_REGRAB_FRAMES = 0 (both: HEAD bit for bit, the aftermath never
  # arms).
  LOW_SPEED_GRIP_HOLD              = True
  LOW_SPEED_GRIP_REGRAB_FRAMES     = 200    # re-grab window after a let-go release (2 s)
  LOW_SPEED_GRIP_REGRAB_ON_FRAMES  = 10     # raw >= LOW_SPEED_GRIP_RELEASE_NM not falling this long re-enters
  LOW_SPEED_GRIP_AFTER_FRAMES      = 300    # aftermath: hand frames gain 0 until 3 s after the latch ends
  # Phase 14-3: single 40° boundary -> 45/35 hysteresis pair (lane-keep scale;
  # intersection turns are 100°+). ~10% of residual low-speed flips on
  # 0x2e-0x2f clustered at the old single threshold.
  LOW_SPEED_CMD_PASSIVE_DEG        = 45.0   # exceed while steering -> go passive
  LOW_SPEED_CMD_ACTIVE_DEG         = 35.0   # fall below while passive -> re-engage
  LOW_SPEED_SCEN_TO_PASSIVE_FRAMES = 30     # 0.3 s to yield
  LOW_SPEED_SCEN_TO_ACTIVE_FRAMES  = 100    # 1.0 s to (re)engage
  # Phase 18 creep gate (see carcontroller): under ENTER the scenario gate
  # requires traffic-following AND blinker-off — the model command itself
  # oscillates near standstill (0x36-0x37: cmd RMS 1.2-2.4°, wheel shake at
  # ~1 Hz in 27% of creep steering time) and only lead-anchored queue crawl
  # measured quiet. Kill switch: CREEP_GATE_ENTER_MS = 0.0.
  CREEP_GATE_ENTER_MS = 10.0 / 3.6
  CREEP_GATE_EXIT_MS  = 12.0 / 3.6

  # Phase 9: yield-by-authority. The driver yield is done entirely on the ACIGain
  # authority axis (reduce how hard MDPS follows op, not WHERE op points), NOT a
  # command-side wheel-blend. §1.K element-isolation proved the old grip-blend was
  # the SOLE input->TX 2-8 Hz injector (it mixed the noisy measured wheel into the
  # angle command and false-fired on the +90..180 Nm column-torque sensor offset);
  # authority reduction injects nothing — it just lets the driver win, and op
  # keeps commanding its own clean trajectory. Gated on the DEBOUNCED
  # steeringPressed flag (not the offset-corrupted torque) so hands-off ACIGain is
  # the legacy curve (full authority + §5c drift recovery); only real grip drops
  # authority to the floor over [deadzone, GRIP_FULL] to provide the yield.
  # Safety-neutral: only reshapes the op-side ACIGain; panda's VM angle-limit +
  # ACIGain bound are unchanged.
  # (Pruned dead experiments — restore from git / POST_6F2_AUDIT if ever needed:
  #  Phase 8 column-torque offset estimation, ineffective on real CAN §1.J;
  #  Phase 8b grip-blend wheel-LP, superseded by this; Phase 10 sunnypilot shelf,
  #  net-negative under our pressed-gate §1.O.)
  ACIGAIN_GRIP_FULL_NM = 110.0    # Phase 22: DRIVER-torque domain (was raw 220); kill: 220.0 + HOLD_SCALE=0
  ACIGAIN_GRIP_FLOOR   = 0.08     # Phase 21: 0.10 -> 0.08; kill: 0.10
  # Phase 22: op holding-torque baseline (subtracted before the yield curve;
  # see carcontroller). Parked measurement: true sensor offset p99 = 3 Nm —
  # the 90-180 Nm 'offset' was the MDPS's own effort. Fit (n=31k hands-off):
  # hold = 122 + 132*lat_acc; applied at 80%, capped. Kill: SCALE = 0.0
  # (together with restoring the raw-domain breakpoints — see carcontroller).
  # Phase 23: hands-off band constants (the caller used to hard-code legacy
  # 350/0.19 literals, dead-coding every hands-off change since Phase 21) +
  # speed-scheduled floors. Past full-yield the felt residual force IS the
  # floor, so highway relief for firm-grip spirited driving goes there;
  # city floors keep tracking authority. Kill: FLOOR_V tables flat at
  # [0.15,0.15]/[0.08,0.08], HANDSOFF_FULL 140 -> 350 + HOLD_BASE_V/
  # LAGAIN_V all-zero (raw domain).
  # Phase 25: full-yield points speed-scheduled — at speed the taper completes
  # earlier so a given driver push yields proportionally MORE than in town
  # (city calibration at/below 40 km/h unchanged; floors keep the Phase 23
  # schedule). General principle: driver input must win more decisively as
  # speed rises. Kill: flat [140,140]/[110,110].
  ACIGAIN_FULL_SPEEDS_KPH   = [40.0, 120.0]
  ACIGAIN_HANDSOFF_FULL_V   = [140.0, 100.0]   # driver-torque domain
  ACIGAIN_GRIP_FULL_V       = [110.0, 80.0]
  ACIGAIN_HANDSOFF_FULL_NM  = 140.0   # low-speed anchor (kept for reference/kill)
  ACIGAIN_FLOOR_SPEEDS_KPH  = [80.0, 140.0]
  ACIGAIN_HANDSOFF_FLOOR_V  = [0.15, 0.10]
  ACIGAIN_GRIP_FLOOR_V      = [0.08, 0.05]   # superseded for GRIP by the Phase 35a tables below (kept for kill)
  # Phase 35a: "at speed, when I hold the wheel, assist must get out of the
  # way" (field request; calibration point = the driver's strongest everyday
  # grip, Yongsan tunnel section 0x5a seg11 at 89-107 km/h: |tq| p50 750 /
  # peak 1100 Nm; everyday pressed p50 421 Nm — all already past the 350
  # override point, so the felt residual is the FLOOR and the DROP LATENCY).
  # Replayed 0x58/0x5a (v >= 43 km/h): grip-onset gain<0.2 latency p50 0.40 s,
  # p90 1.50 s; mean gain during grip 0.239. Three grip-side changes, all
  # scheduled to start at 60 km/h so city behaviour (<= 40 km/h) is untouched:
  #   floor 0.08 -> 0.03 (60 km/h+), full-yield point 110 -> 80 driver-Nm
  #   (60 km/h+; the Phase 25 schedule gave 102.5 at 60 km/h), and a rate_dn floor
  #   of 0.03/frame for a real push (see GATE_NM below) so 1.0 -> floor ~0.3 s.
  # Phase 159: both curves are flat from 60 km/h. Interpolation holds the last
  # value above that speed. To replay Phase 23/25, restore both axes and values:
  #   kill FLOOR35 [40,60,80,140] -> [0.08,0.08,0.08,0.05]
  #   kill FULL35  [40,60,120]    -> [110.0,102.5,80.0]
  #   kill RATE_DN_FLOOR_V = [0.0, 0.0]
  ACIGAIN_GRIP_SPEEDS_KPH         = (40.0, 60.0)
  ACIGAIN_GRIP_FLOOR35_SPEEDS_KPH = ACIGAIN_GRIP_SPEEDS_KPH
  ACIGAIN_GRIP_FLOOR35_V          = [0.08, 0.03]
  ACIGAIN_GRIP_FULL35_SPEEDS_KPH  = ACIGAIN_GRIP_SPEEDS_KPH
  ACIGAIN_GRIP_FULL35_V           = [110.0, 80.0]
  ACIGAIN_GRIP_RATE_DN_SPEEDS_KPH = ACIGAIN_GRIP_SPEEDS_KPH
  # Phase 42a (i6nv3 0x25 Euljiro left turn, report §25): 35a's fast descent was scoped to >= 60 km/h ("city untouched")
  # — a scope decision, not a measured harm. City-speed press onsets (20-45 km/h, >= 400 Nm, gain >= 0.4, n=287) took
  # p50 0.80 s to fall below 0.20 (36 % never within 2 s) vs p50 0.16 s at >= 60 km/h (n=115); in the Euljiro turn-in
  # op held a straight request at 0.79 -> 0.15 for 0.6 s while the driver pushed to 1684 Nm and the wheel jumped
  # 12.9 -> 5.3 -> 16 deg. Same gate as 35a (debounced press or driver_tq >= GATE_NM 160), so a resting hand
  # (60-180 raw) never trips it. Sim (harness, 35 km/h, 450 Nm press): floor reached 0.49 -> 0.14 s. Kill: [0.0, 0.03].
  ACIGAIN_GRIP_RATE_DN_FLOOR_V    = [0.03, 0.03]
  # Phase 42b: a real shove (driver_tq >= SHOVE_NM) drops authority to the floor within ~0.1 s. The rate_dn table
  # [0,300,700]->[0.004,0.01,0.04] already gives 0.04/frame at 700; this caps the residual resistance above it.
  # Kill: ACIGAIN_SHOVE_RATE_DN = 0.0.
  # Phase 43a (i6nv3 0x26-0x2c, report §27): 42a regressed city-speed wheel shake. The fast-descent floor fires on
  # real_grip OR driver_tq >= GATE_NM 160; at city speed a RESTING hand crosses 160 driver-Nm (hold_comp is small
  # there), so the floor pumped authority down/up: hands-off authority windows with fast-descent frames 0 % -> 31 %
  # at 20-40 km/h, and those windows shake (1.5-4 Hz wheel RMS >= 0.3 deg) 32 % vs 7 % without — overall 9-12 % ->
  # 14 % (5-60 km/h all rose). Split the arms: a debounced press keeps the 42a table (the Euljiro case), the torque
  # arm goes back to the 35a schedule exactly (no floor below 40, ramp to 0.03 at 60). Kill: = RATE_DN_FLOOR_V.
  ACIGAIN_GRIP_RATE_DN_TQ_ARM_FLOOR_V = [0.0, 0.03]
  # Phase 44a (i6nv3 0x2e-0x38, report §29): lane changes started by steering before the blinker (136, ~27 /h) met
  # op at gain 0.77 and took p50 0.39 s (0.47 s for < 400 Nm pushes) to fall to 0.20 — a 350-400 Nm push trips the
  # EPS pressed flag but not the hold-compensated driver_pressed (driver_tq > 250), so the 42a floor never applied.
  # The EPS flag is not the resting-hand signal 43a removed: at >= 20 km/h its < 0.1 s flickers are 0.49 /min and all
  # real pushes (peak 393-406 Nm). Kill: False.
  GRIP_FLOOR_EPS_PRESSED = True
  # Phase 97 (report 134.3 / 135): while the EPS pressed flag is up the gain fell 0.03/frame from the hands-off level:
  # first 0.3 s of a press p50 0.15 / p90 0.58 in the b0-b6 replay (factory LFA logs 0.06 / 0.12). With the flag up the
  # descent is at least this many gain units per frame, at every speed. Only the descent toward the unchanged yield
  # target is faster: no target, threshold or hands-on input changes, and nothing changes before the flag. After the
  # release the gain climbs back to the gain it would have had without this phase (carcontroller aci_gain_ref) at the
  # unchanged rise cap, never above it. The Phase 85 driver evidence (WHEEL_OUTRUN_DRIVER_GAIN) reads aci_gain_ref, so
  # a lower gain left over after a short press is not taken as the driver (a road impact is judged as before).
  # On at 0.10 (= the Phase 42b shove rate) by the owner's choice. Kill: 0.0 = bit-identical.
  ACIGAIN_PRESS_RATE_DN = 0.10
  # Phase 98 (report §135.8): the EPS flag stands 5 frames after the raw column torque passes 350, and the
  # MDPS gets the gain 3-5 frames after we send it, so Phase 97 starts while the driver already pushes 430 Nm at gain
  # 0.6-0.8. With this on, the Phase 97 descent also runs while the RAW column torque has been >= ACIGAIN_PRESS_RAW_NM
  # (the EPS flag level, not changed) for ACIGAIN_PRESS_RAW_FRAMES frames. steeringPressed itself is untouched; the
  # target, the reference gain (aci_gain_ref, Phase 85 evidence) and the release climb are as in Phase 97.
  # On at 2 frames by the owner's choice. Kill: ACIGAIN_PRESS_RAW_FRAMES = 0 (bit-identical).
  ACIGAIN_PRESS_RAW_NM = 350.0
  ACIGAIN_PRESS_RAW_FRAMES = 2
  # Phase 319 (report §255): THE GAIN GOES DOWN AT THE GRAB, NOT AT THE FLAG. Of the effort (gain x deg x s) op still puts
  # against a sudden grab, 86 % lies before the EPS flag: between raw 180 and 350 the gain falls 0.004-0.01 a frame.
  # The last step on the message (gain only): from raw GRAB_GAIN_FALL_NM, not falling, against op's side in both wheel
  # frames for GRAB_GAIN_FALL_FRAMES frames, the sent gain goes to the yield target of the gain block (the same curve, not
  # a new one) by GRAB_GAIN_FALL_RATE a frame (= the Phase 97 / 42b rate), not below GRAB_GAIN_FALL_FLOOR. It is only
  # ever min(message, cap): never more gain or effort than with the switch off, and the gain path does not know of it.
  # Why this is not Phase 42a again (a fast fall from a torque level, undone in 43a because a resting hand pumped the gain
  # at 20-40 km/h): below GRAB_GAIN_FALL_CITY_KPH it takes GRAB_GAIN_FALL_FRAMES_CITY frames, so the 30 ms bumps of a
  # resting hand (the case Phase 43a pins) do not start it; the torque has to stand against op; the cap does not rise while
  # that hand stays at 180 or above; and the torque must have been on that side with GRAB_GAIN_FALL_SIDE_NM or more for
  # GRAB_GAIN_FALL_SIDE_FRAMES frames before: road shocks reach 180-430 for a few frames with changing sign, and that test
  # leaves out four of five of them.
  # The way back keeps the rules of Phase 150 / 154: after the let-go (HOLD_CLIMB_RELEASE_*, here by the torque on the side
  # of the hand that set the cap: a shock that swings over is no hand) the message is the one of the switch off within
  # HOLD_CLIMB_RETURN_FRAMES. A hand that only eases off below 180 gets HOLD_CLIMB_RATCHET_FLOOR x the gain before the grab,
  # GRAB_GAIN_FALL_WAIT_FRAMES later (GRAB_GAIN_FALL_WAIT_RUN such frames in a row = a hand). A shorter knock gets it all
  # back at once.
  # A blinker or lane change ends it (the hand-over below) and for GRAB_GAIN_FALL_BLINKER_FRAMES after there is no new one.
  # The press thresholds 350/280/5 are not read or changed.
  # Kill: GRAB_GAIN_FALL = False (messages and controller state as before).
  GRAB_GAIN_FALL                = True
  GRAB_GAIN_FALL_NM             = 180.0
  GRAB_GAIN_FALL_FRAMES         = 2
  GRAB_GAIN_FALL_FRAMES_CITY    = 4
  GRAB_GAIN_FALL_CITY_KPH       = 60.0
  GRAB_GAIN_FALL_SIDE_NM        = 60.0
  GRAB_GAIN_FALL_SIDE_FRAMES    = 4
  GRAB_GAIN_FALL_RATE           = 0.10
  GRAB_GAIN_FALL_FLOOR          = 0.08
  GRAB_GAIN_FALL_WAIT_RUN       = 6
  GRAB_GAIN_FALL_WAIT_FRAMES    = 10
  GRAB_GAIN_FALL_BLINKER_FRAMES = 25
  # Phase 326 (report §259): THE CAP OF PHASE 319 IS HANDED OVER WHEN A BLINKER OR LANE CHANGE STARTS, NOT DROPPED. Dropped,
  # the gain jumped in that one frame (0.120 -> 0.468 at 116 km/h) under a hand that still pushed against op. Now it climbs
  # by 0.04 a frame (ACIGAIN_RATE_UP_CAP_V, the let-go law of Phase 150: a gap that is larger, or grows, is spread over the
  # frames left). A hand that pushes toward the blinker gets that climb at once: its push starts op's lane change, and held
  # down longer the start came later. Away from the blinker, or without one side, the cap stays while the hand holds
  # GRAB_GAIN_FALL_NM against op, but is gone within GRAB_GAIN_FALL_BLINKER_FRAMES of the start in any case. Only a cap
  # that stood at the start is concerned; the gain is on no frame above the one with either switch off.
  # Kill: GRAB_GAIN_TURN_HANDOVER = False (the cap is dropped in the first frame, as Phase 319 shipped).
  GRAB_GAIN_TURN_HANDOVER       = True
  # Phase 330 (report §266): A PAUSE OF OP DOES NOT END THE CAP OF PHASE 319 WHILE THE HAND GOES ON. A passive frame or one
  # with gain 0 deleted it, and the gain climbed over the lost cap under the same hand (0.08 -> 0.00 -> 0.20 at 200-300 Nm,
  # mostly below 45 km/h). Now it is held over the pause, by the let-go rule of the step, and applies when op is back.
  # GRAB_GAIN_PAUSE_FRAMES: a longer pause ends it (recorded with the hand still on: 9 of 10 are 22 frames or shorter).
  # Kill: GRAB_GAIN_PAUSE_KEEP = False (messages and controller state as before).
  GRAB_GAIN_PAUSE_KEEP          = True
  GRAB_GAIN_PAUSE_FRAMES        = 25
  ACIGAIN_SHOVE_NM                = 700.0    # driver-torque domain
  ACIGAIN_SHOVE_RATE_DN           = 0.10     # gain quanta per frame (0.65 -> 0.08 in 6 frames)
  # The fast-descent floor must NOT engage on a resting hand: hands-off
  # driver_tq at speed is p90 ~119 / p95 ~147 and crosses 100 about 3x per
  # second, so a gate at the arm level (100) ran a 7.5x asymmetric ratchet
  # hands-off (verification: hands-off mean gain -8%, diverged-low-gain
  # exposure 1.2% -> 5.5%). Gate = driver_pressed OR driver_tq >= this level
  # (hands-off p95 is ~147; a real grip, pressed p50 raw 421 = driver ~359,
  # blows through it in its first frames). Measured on the same replay
  # (0x58/0x5a, >= 60 km/h, hands-off = EPS-unpressed):
  #   config        HO mean g  HO div>2&g<0.5  rest-band g  GRIP g  onset p50/p90
  #   pre-35a          0.813       11.7%          0.537      0.195   0.38 / 1.50 s
  #   gate 100 (v1)    0.778       15.4%          0.344      0.089   0.00 / 0.15 s
  #   gate 160 (SHIP)  0.803       13.0%          0.498      0.097   0.01 / 0.18 s
  #   pressed-only     0.821       11.3%          0.542      0.138   0.22 / 1.50 s
  # 160 keeps the grip-side gain (onset p90 1.50 -> 0.18 s) at a ~1% hands-off
  # cost; pressed-only preserves hands-off fully but sub-230 grips never get
  # the fast descent (p90 back at 1.50 s). The +1.3pp diverged-low-gain
  # exposure is the "driver wins at speed" trade the field request asked for.
  ACIGAIN_GRIP_RATE_DN_GATE_NM    = 160.0
  # Phase 51 (i6nv3 45 Namsan tunnel, report §48): the CCNC hands-on-detection warning is silenced with a 0.05-0.09 s
  # touch of 98-142 raw Nm (up to 251), EPS pressed never set. The yield curve starts at 50-60 driver-Nm, so each touch
  # still dipped the authority (1.00 -> 0.92-0.95, once 0.84 with a 2 s recovery). A touch that short is not a grip:
  # the torque-only yield path (everything below the EPS press / debounced driver_pressed and below HOD_TOUCH_MAX_NM)
  # is DEBOUNCED — the gain function sees 0 driver torque until the torque has lasted HOD_TOUCH_DEBOUNCE_FRAMES.
  # Review (§48): the exemption stops at the 35a torque arm (HOD_TOUCH_MAX_NM = ACIGAIN_GRIP_RATE_DN_GATE_NM, 160
  # driver-Nm; the measured touches are 25-80 driver-Nm) so a push that arms the highway fast descent still yields at
  # once, and a new exemption needs HOD_TOUCH_REFRACTORY_FRAMES of torque below the yield start first — periodic
  # sawing (2 Hz, 30-on/5-off) cannot ride the exemption; HOD touches are seconds apart. A press (EPS raw >= 350 /
  # driver_pressed) is untouched (42/44a fast yield); a resting hand (continuous torque) is unchanged after 0.3 s.
  # Side effect, documented: the blinker ceiling taper and torque_suppress also see 0 during an exempt touch.
  # Kill: HOD_TOUCH_DEBOUNCE_FRAMES = 0.
  HOD_TOUCH_DEBOUNCE_FRAMES       = 30       # 0.3 s of continuous torque above the yield start before yielding
  HOD_TOUCH_MAX_NM                = 160.0    # = ACIGAIN_GRIP_RATE_DN_GATE_NM; a brief touch above this yields at once
  HOD_TOUCH_REFRACTORY_FRAMES     = 100      # 1 s below the yield start before a new touch may be exempt
  # Phase 58 (i6nv3 routes 50-73, report §62): hand-on GAP CAP. The ACI pulls the wheel toward the request roughly in
  # proportion to the gap (MDPS torque p50 2 at a 5-8 deg gap, 11 at >= 12 deg), so in curves the wheel sits 5-20 deg
  # behind the request (44 episodes/h at gain >= 0.7). When the resting hand changes force — mostly a small push the
  # same way — the stored gap is released at once: 8.3 snaps/h at >= 40 deg/s (up to 211 deg/s), 33 of 35 followed by
  # a firm grab; snap odds 7 % (gap 5-8 deg), 24 % (8-12), 48 % (>= 12). While a hand rests on the wheel (hold-
  # compensated driver torque >= ON_NM; off after OFF_FRAMES below OFF_NM) the request is kept within CAP_DEG of the
  # measured wheel, so at most CAP_DEG can be released. The cap starts at the current gap and tightens at DOWN_DPS (no
  # step toward the wheel); after the hand leaves it widens at UP_DPS and switches off at RELEASE_DEG (the request
  # returns to the plan as a ramp, not a step). Applied to the desired angle before the VM / panda limiters.
  # Cost: with a hand resting in a sharp curve op pulls with at most a CAP_DEG gap (73 of 134 gain >= 0.7 op-minutes
  # had a resting hand; 4.7 of those had a gap > 6 deg).
  # Kill: HAND_GAP_CAP_DEG = 0.
  HAND_GAP_CAP_DEG          = 6.0
  HAND_GAP_ON_NM            = 60.0     # driver-domain (hold-compensated) torque
  HAND_GAP_OFF_NM           = 40.0
  HAND_GAP_OFF_FRAMES       = 50       # 0.5 s below OFF_NM -> hand gone
  HAND_GAP_DOWN_DPS         = 20.0     # cap tightening rate from the current gap
  HAND_GAP_UP_DPS           = 10.0     # cap widening rate after the hand leaves
  HAND_GAP_RELEASE_DEG      = 30.0     # cap at/above this = inactive
  HAND_GAP_MIN_KPH          = 15.0
  # Phase 104 (report t152): FAST RETURN after a clean let-go. After a press (EPS flag or driver_pressed) the request
  # came back through the anchor hold, the release re-anchor, the driver engage taper (10 -> 30 deg/s), the hand-gap
  # cap and the post-grip gain tail: the wire left the wheel at 13-16 deg/s (bf 293.3). Once FAST_RETURN_FRAMES
  # consecutive frames have no EPS flag, no driver_pressed and raw |steeringTorque| < FAST_RETURN_NM (a clean let-go), a
  # second request (the "lead") chases the same request from the last transmitted angle at <= FAST_RETURN_DPS with a
  # FAST_RETURN_DPS2 acceleration limit (plus every VM / low-speed / recovery-jerk limit of the normal path), and the
  # sent ACI gain rises at FAST_RETURN_GAIN_RATE per frame toward the hands-off level. It is an OVERLAY: none of the
  # normal state (anchors, re-anchor, hand gap, taper, gain ramp, latches) is touched, so the gain of every frame
  # without the lead is the normal gain. One lead per press episode; an EPS flag, driver_pressed or raw torque at
  # FAST_RETURN_NM, a blinker, the factory-LFA band or a passive request ends it in the same frame: the normal gain at
  # once, and the wire HOLDS where the lead left it (no advance, no step back toward a request the wheel has already
  # left) until the normal request pins to the wheel (press anchor / passive) or catches up. It ends by itself once
  # the normal request and gain have caught up with it. Kill: FAST_RETURN = False.
  # Aftermath (after a lead ends): until the wire is back on the normal path (the governor run on the normal request)
  # the gain is 0 in every frame that is not a let-go; then the cap ramps out at the 37a rise cap (0.04 / frame).
  # Open-loop replay b0-bf (t152 v12): in 547132 strict frames (flag, driver_pressed, or >= FAST_RETURN_NM not falling)
  # 0 frames with more gain or more gain * |wire - wheel| than HEAD. Shipped OFF pending the owner's switch-on.
  FAST_RETURN               = True
  # Phase 138 (audit cc1-1): a press while lateral is off (MADS brake-pause, standstill, disengaged) arms no lead /
  # handover, and the episode state is cleared while lateral is off, so the next engage goes through the 75d/73b/92
  # taper instead of a let-go lead. Authority only goes down. Kill: FAST_RETURN_ARM_LAT_ONLY = False (= HEAD).
  FAST_RETURN_ARM_LAT_ONLY  = True
  # Phase 145 (report §173/§174): the cc1-1 rule above sends the re-engage through the taper, which in a few hand frames
  # right after lateral comes back (MADS re-activation, parking-latch release) carried MORE gain / wire offset than the
  # pre-138 path (cc 07:51:14: 0.08 -> 0.84-1.0 at 125-149 Nm; cd 20:22:25: wire 17.7 deg apart at 6 km/h). Pre-138
  # shadow: while lateral is off the three armed values (fr_episode, mh_armed, fr_restarts) the pre-138 rule would
  # hold are tracked (they are the only state the rule changes while lateral is off); at the first lateral-on frame
  # where they differ, the controller is cloned with those values and the clone runs the pre-138 rule alongside, on the
  # same inputs, until its state equals the controller's (or P138_SHADOW_MAX_FRAMES). In a hand frame (EPS flag,
  # driver_pressed, raw |torque| >= FAST_RETURN_NM) the sent wire is not further from the wheel than the clone's and the
  # sent gain and gain x |wire - wheel| are not above the clone's; after a lowered frame the gain climbs back at the
  # 37a rise cap. Let-go frames keep the cc1-1 taper. If the clone is dropped at P138_SHADOW_MAX_FRAMES (or a run of
  # it fails) on a lateral-off frame, its three armed values carry on in the tracking, so the next re-engage still gets
  # a pre-138 clone. Not gated on TX_GOVERNOR: with that kill the gain caps still apply (the wire bound needs the
  # governor's window). Telemetry: carStateSP.steerGuardFlags (carcontroller.py GF_*). Only lowers authority.
  # Kill: P138_SHADOW = False (= Phase 144).
  P138_SHADOW               = True
  P138_SHADOW_MAX_FRAMES    = 6000     # 60 s: the clone is dropped after this even if its state never re-converged
  FAST_RETURN_NM            = 120.0    # raw column torque: below = let go (full lead gain)
  FAST_RETURN_TOP_NM        = 280.0    # below this a FALLING torque is a let-go too (the EPS flag's release level)
  FAST_RETURN_FALL_NM       = 30.0     # falling: the |torque| EMA (alpha 0.3) at least this much lower than ...
  FAST_RETURN_FALL_FRAMES   = 10       # ... this many frames ago (>= 300 Nm/s over 0.1 s)
  FAST_RETURN_FALL_RUN      = 5      # falling for 5 frames in a row (raw 3-frame drop >= 10 Nm): a step onto a resting hand is not a let-go
  FAST_RETURN_FRAMES        = 3        # consecutive let-go frames before the lead starts
  FAST_RETURN_RESTARTS      = 2        # lead restarts per press after an end by torque alone (no flag / press)
  # Phase 220 (report §245): on the way back into a bend the column torque swings to 120-160 Nm without a hand (the wheel's
  # own motion). Each swing ended the lead, the two restarts were gone within half a second, and the bus angle then stood
  # still until the slower normal request had caught up - for 0.4-0.6 s while the request ran 6-22 deg ahead (all three
  # "turn exceeds limit" alerts of the drives of 12-25). Once the restarts are used up and the last end was a torque below
  # FREE_NM (no grip), the lead starts again while the bus angle is held and the request is FREE_DEG or more from it. A grip
  # (raw >= RAW_PRESS_NM) that comes before the message is the normal path's again gets gain 0. Kill: FREE_NM = 0.0.
  FAST_RETURN_RESTART_FREE_NM = 180.0  # raw |torque|; = HAND_GRIP_NM
  FAST_RETURN_RESTART_FREE_DEG = 3.0
  FAST_RETURN_DPS           = 50.0     # lead slew bound (deg/s)
  FAST_RETURN_DPS2          = 500.0    # lead slew acceleration bound (deg/s^2): 0 -> 50 deg/s in 0.1 s
  FAST_RETURN_GAIN_RATE     = 0.02     # sent gain rise per frame (0.08 -> 0.9 in ~0.4 s; <= the 37a rise cap 0.04)
  # Phase 108 (report t155): MATCHED HANDOVER at a let-go in a corner. When the driver lets go (Phase 104 let-go frames:
  # no EPS flag, no driver_pressed, no blinker, raw |torque| < FAST_RETURN_NM or falling below FAST_RETURN_TOP_NM, for
  # FAST_RETURN_FRAMES frames) holding the wheel where op's request is (|request - wheel| and |wire - wheel| within
  # MATCH_HANDOVER_DEG_V by speed) in a real corner (|request| >= MATCH_HANDOVER_MIN_DEG), the gain on the message rises
  # to the hands-off level (the level the normal ramp is heading for, the Phase 104 ceiling) at up to
  # MATCH_HANDOVER_RATE per frame, easing in (a third of the remaining gap per frame), instead of the normal ramp that
  # rises at 0.004 / frame while the error is under 0.5 deg (so it only firmed up once the wheel had unwound). The wire
  # sits on the wheel, so the force against the hands-off wheel is ~0 and there is nothing to jolt. Overlay on the
  # message gain only (no state of the normal path changes): any frame that is not a let-go (flag, driver_pressed,
  # torque >= FAST_RETURN_NM not falling, blinker), lateral / wire passive, factory LFA band or a rejected echo ends it
  # in that frame (the normal gain at once); it ends by itself once the normal gain has caught up. Torque map as
  # Phase 104 (full below FAST_RETURN_NM, the normal gain at FAST_RETURN_TOP_NM). One handover per press (EPS flag or
  # driver_pressed); a torque-only end does not re-arm it. The match uses the wheel in the last hand frame (the angle the
  # driver was steering), the wheel now within twice the band. If the target drops the gain follows at 0.04 / frame.
  # Open-loop replay b0-bf (t155 v3): 582496 strict frames, 0 with more gain or gain * |wire - wheel| than HEAD (the
  # +-0.1 deg request null: 23892 / 28270), wire identical in every frame; 142 handovers, gain >= 0.6 p50 0.175 -> 0.04 s.
  # Needs FAST_RETURN (its let-go detector). Kill: MATCH_HANDOVER = False.
  MATCH_HANDOVER            = True
  MATCH_HANDOVER_SPEEDS_KPH = [40.0, 100.0]
  MATCH_HANDOVER_DEG_V      = [2.5, 1.5]   # |request - wheel| and |wire - wheel| at the let-go
  MATCH_HANDOVER_MIN_DEG    = 3.0          # |request|: a real corner, not near straight
  MATCH_HANDOVER_MIN_KPH    = 15.0
  MATCH_HANDOVER_RATE       = 0.12         # message gain rise per frame (vs the 37a cap 0.04 ... 0.012)
  # Phase 133 (report §159, t181 / t182; rain routes cc 12-07 07:44, cd 12-07 19:59 KST): RAIN-SCALED CLIMB-BACKS. The
  # Phase 37a rain mode tightens the normal gain ramp (ACIGAIN_RATE_UP_CAP_RAIN_V, blended by the wiper weight rain_w),
  # but the overlay climb-backs - Phase 104 lead / aftermath / climb back, 106 press-fade climb back, 108 handover, 111 /
  # 129 early-yield release, 112 / 114 / 122 lane-change hold returns, 121 / 124 aftermaths - climb at the fixed
  # ACIGAIN_RATE_UP_CAP_V[0] (0.04 / frame), FAST_RETURN_GAIN_RATE and MATCH_HANDOVER_RATE, so in rain 22-26 % of the
  # message-gain rise (50 ms windows) came back above the rain cap (cd 20:15:00, 64 km/h: logged 0.11 -> 0.59 in 0.12 s
  # under a 210-380 Nm hand). Now, with rain_w >= RAIN_CLIMB_MIN_W, the message gain rises per frame no more than: in a
  # Phase 108 handover frame MATCH_HANDOVER_RATE + rain_w x (MATCH_HANDOVER_RATE_RAIN - it); in a Phase 104 lead frame
  # FAST_RETURN_GAIN_RATE + rain_w x (min(it, rain table at v) - it); otherwise climb_cap = 0.04 + rain_w x (interp(v,
  # ACIGAIN_RATE_UP_CAP_SPEEDS_KPH, ACIGAIN_RATE_UP_CAP_RAIN_V) - 0.04) - never below the normal path's own rain-blended
  # 37a cap (that ramp is not slowed). It is one limit on the message gain after every overlay, not a rate change inside
  # each one: changing the rates inside the machines moved their end decisions (a Phase 104 lead caught up earlier, a
  # Phase 129 peak hold restarted later) and in replay gave a hand more gain than HEAD in 63 strict frames (cc 11, cd 52);
  # as a final min() the gain is never above HEAD's in any frame and every phase machine, the wire and the Phase 108
  # arming run exactly as before. Descents pass unchanged. The step is rounded to the 0.004 grid as the normal path rounds
  # its own (a rate just under a grid step keeps that step), so in the rain_w decay after rain mode ends (tau 10 s) it no
  # longer acts below rain_w ~0.06-0.1 (~25 s); below RAIN_CLIMB_MIN_W (~70 s; the decay never reaches 0 exactly) it is
  # off. Dry (rain_w < RAIN_CLIMB_MIN_W) is bit-identical to before.
  # Replay (t182, real CarController open loop): cc / cd gain rise above the rain cap 25.5 / 26.0 % -> 2.2 / 3.4 % (the
  # rest is the Phase 108 handover at its rain rate 0.06; 0.0 % without it); strict frames 137245, 0 with more gain or
  # gain x |wire - wheel| than HEAD, 0 frames above HEAD at all, wire identical; Phase 108 arms 17 / 32 = HEAD; time to
  # gain 0.9 after a let-go in rain p50 / p90 cc 0.18 / 1.28 -> 0.20 / 3.12 s, cd 0.43 / 2.02 -> 0.49 / 2.04 s; cc 0
  # frames differ at rain_w < 0.1; dry routes ca, cb, c4, c7 bit-identical. (Note, unchanged here: dry at >= 60 km/h the
  # same climb-backs bypass the speed-tapered dry cap 0.04 -> 0.012 in the same way.) Kill: RAIN_CLIMB_SCALE = False.
  RAIN_CLIMB_SCALE          = True
  MATCH_HANDOVER_RATE_RAIN  = 0.06
  RAIN_CLIMB_MIN_W          = 1e-3         # rain_w below this counts as dry for the limit (the decay never reaches 0)
  # Phase 121 (report t169; c6 22:30:36 / 22:32:26, c8 01:45:54): END THE ANGLE-PASSIVE LATCH EARLY ON A CLEAN CORNER
  # LET-GO. The Phase 6d / 14-1 latch (entered at |wheel| >= 40 deg with driver_pressed, or a <= 30 km/h opposing push)
  # exits only after ANGLE_PASSIVE_EXIT_FRAMES with no driver_pressed and < 260 Nm, so for >= 0.5 s after a clean let-go
  # the gain was 0 and the wheel free-unwound in the corner, away from op's request (c6 22:30:36 +33 -> +2 deg in 0.5 s,
  # re-grab 639 Nm, lane prob 0.11; c8 01:45:54 drift 42 cm outward); Phase 104 / 108 could not act while passive.
  # While the latch is held, at >= ANGLE_PASSIVE_EARLY_MIN_KPH, once the Phase 104 let-go frames have passed (no EPS flag,
  # no driver_pressed, no blinker, raw |torque| < FAST_RETURN_NM or falling, for FAST_RETURN_FRAMES) its passivity is
  # lifted when (a) the wheel unwinds AWAY from op's request: it moved >= ANGLE_PASSIVE_EARLY_AWAY_DEG from where the hand
  # left it, in the direction away from the request (request more than the Phase 108 band and at most
  # ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG from that wheel: further off, the driver was steering another path), or (b) the
  # hand left the wheel on op's request (Phase 108 match: within MATCH_HANDOVER_DEG_V, |request| >=
  # MATCH_HANDOVER_MIN_DEG, the wheel now within twice the band). Phase 104 / 108 then take over (their gain rises only
  # in let-go frames). The latch and its 50-frame exit run on unchanged underneath: any frame that is not a let-go puts
  # op passive again in that frame (gain 0, the HEAD state). A wheel unwinding TOWARD the request (self-centring), low
  # speed (junction / parking turns, 14-20 km/h, 40-260 deg; the floor holds every frame, not only at the early end), a
  # request beyond the vehicle-model limit (Phase 5e rejection) and every other case keep the 50-frame exit.
  # Aftermath: the early end leaves the gain ramp / Phase 104 lead / wire ahead of HEAD's (which left the latch only at the
  # 50-frame exit), so from the early end until ANGLE_PASSIVE_EARLY_AFTER_FRAMES after the latch has ended a hand frame
  # (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM not falling) carries gain 0 on the message, then the gain
  # climbs back at the 37a rise cap: never more than HEAD under a hand whatever HEAD's state (a 1 s window, or closing it
  # after 1 s of let-go frames, left 10-120 frames above HEAD on c4 / c8 and in the scripted drives).
  # Open-loop replay (t169) b4-b6 / bc / bf / c0 / c3 / c4-c9: 613310 strict frames, 0 with more gain or gain x |wire -
  # wheel| than HEAD; 63 early ends in 388 latch episodes (51 matched, 12 away; none below 30 km/h, none toward the
  # request), t(gain 0.6) after the let-go p50 0.85 -> 0.31 s, passive after the let-go p50 0.47 -> 0.17 s. Cost: the
  # aftermath gives 39 s of hand frames less gain than HEAD (12.6 gain-s). c6 22:30:36 (28 km/h) stays as before.
  # Kill: ANGLE_PASSIVE_EARLY = False. Needs FAST_RETURN (its let-go detector).
  ANGLE_PASSIVE_EARLY          = True
  ANGLE_PASSIVE_EARLY_MIN_KPH  = 30.0
  ANGLE_PASSIVE_EARLY_AWAY_DEG = 2.0       # wheel travel away from the request since the hand left it
  ANGLE_PASSIVE_EARLY_AWAY_MAX_DEG = 20.0  # |request - wheel| where the hand left it: beyond, the driver steered another path
  ANGLE_PASSIVE_EARLY_AFTER_FRAMES = 300   # hand frames carry gain 0 from the early end until 3 s after the latch ends
  # Phase 264: LIFT THE LET-GO LATCHES FROM THE PRESENT WHEEL. The angle-passive latch and the low-speed grip latch keep op
  # passive for a fixed 0.5 s after a clean let-go. A free wheel loses 3-4.5 times its angle a second, so in a bend op
  # wants to keep, a median 15 % of the wheel angle was left when op came back (71 % where op was active at once). Phase
  # 121 measures from the wheel the hand left and starts at 30 km/h, so it misses most of these.
  # Here the PRESENT wheel decides: from LETGO_LIFT_MIN_KPH to below LETGO_LIFT_MAX_KPH, after the Phase 104 let-go frames
  # and with raw |torque| < LETGO_LIFT_NM, only the passivity is lifted when |request| >= LETGO_LIFT_MIN_DEG, the wheel is
  # on the request's side (at most LETGO_LIFT_CROSS_DEG past straight) and the request lies between LETGO_LIFT_BEHIND_DEG
  # behind the wheel and LETGO_LIFT_AHEAD_V (over speed) ahead of it. The latches and their counters run on underneath; a
  # frame that is not a let-go is passive in that frame and the held latch gets its own state back. op starts from the
  # present wheel (engage taper, Phase 104 lead, the gain's own rise).
  # Not in parking mode, reverse, the low-speed scenario gate, the lane-change hold, with a vehicle-model reject or without the
  # lateral grant. A hand that turns the wheel away without a press: faster than LETGO_LIFT_RUN_PER_S x |wheel| +
  # LETGO_LIFT_RUN_DPS (a free wheel does not reach it) for LETGO_LIFT_RUN_FRAMES ends the lift until the next hand frame.
  # Force gain x |bus - wheel|: at most + LETGO_LIFT_FORCE_STEP a frame, within LETGO_LIFT_FORCE_MAX while a latch is held,
  # + LETGO_LIFT_TURN_STEP from twice that on; a blinker (up to LETGO_LIFT_BLINKER_FRAMES ago) with a cut lead out: from
  # LETGO_LIFT_FORCE_TURN by that step. These steps bind upward only: the limits below take force off faster.
  # The bus angle follows a request falling back toward straight in that let-go (LETGO_LIFT_BACK_DPS). The latches count on
  # raw torque, as when passive. Aftermath: the Phase 121 window to LETGO_LIFT_AFTER_FRAMES after both latches, anew after a
  # lateral drop. Kill: False.
  LETGO_LIFT                = True
  LETGO_LIFT_MIN_KPH        = 15.0
  LETGO_LIFT_MAX_KPH        = 60.0
  LETGO_LIFT_NM             = 180.0        # raw |torque|; = RAW_PRESS_NM
  LETGO_LIFT_MIN_DEG        = 3.0          # |request|: a bend
  LETGO_LIFT_BEHIND_DEG     = 2.5
  LETGO_LIFT_SPEEDS_KPH     = [15.0, 20.0, 30.0, 60.0]
  LETGO_LIFT_AHEAD_V        = [10.0, 12.0, 20.0, 15.0]
  LETGO_LIFT_CROSS_DEG      = 2.0
  LETGO_LIFT_BLINKER_FRAMES = 25
  LETGO_LIFT_RATE_FRAMES    = 5            # the wheel rate is taken over this many frames
  LETGO_LIFT_RUN_PER_S      = 5.0
  LETGO_LIFT_RUN_DPS        = 45.0
  LETGO_LIFT_RUN_FRAMES     = 3
  LETGO_LIFT_BACK_DPS       = 250.0
  LETGO_LIFT_FORCE_STEP     = 0.3          # gain-deg a frame
  LETGO_LIFT_FORCE_MAX      = 3.0          # gain-deg
  LETGO_LIFT_FORCE_TURN     = 1.0          # gain-deg where a blinker / lane change inside the aftermath window starts
  LETGO_LIFT_TURN_STEP      = 0.1          # gain-deg a frame from there
  # A request that falls back toward straight in that let-go (a bend that ends): the wheel follows a force 0.1-0.3 s late
  # and stood outside it. The bus angle leads the request toward straight by its rate (over LETGO_LIFT_REQ_FRAMES; it moves in
  # steps, so the rate counts at once and fades by LETGO_LIFT_LEAD_FADE a frame) above LETGO_LIFT_LEAD_DPS x LETGO_LIFT_LEAD_S,
  # within LETGO_LIFT_LEAD_DEG, by LETGO_LIFT_LEAD_STEP a frame, never past straight. It depends on the request alone: an
  # answer to the wheel's own distance swung the wheel. Where the wheel stands outside the request and is pulled back, the
  # force may grow by LETGO_LIFT_PULL_STEP to LETGO_LIFT_PULL_MAX. The press floor aims at the led angle, too.
  LETGO_LIFT_REQ_FRAMES     = 14
  LETGO_LIFT_LEAD_S         = 0.15         # 0: no lead and none of the two limits below
  LETGO_LIFT_LEAD_DPS       = 8.0
  LETGO_LIFT_LEAD_FADE      = 0.96
  LETGO_LIFT_LEAD_DEG       = 8.0
  LETGO_LIFT_LEAD_STEP      = 0.8
  LETGO_LIFT_PULL_STEP      = 0.6          # gain-deg a frame
  LETGO_LIFT_PULL_MAX       = 6.0          # gain-deg
  # From about 30 km/h up the bus angle may move 40-50 deg/s only (panda window): a faster fall leaves it outside. op's gain
  # then stops the wheel's own return (from about 0.3). While there is a lead and the wheel (+ its outward rate x
  # LETGO_LIFT_YIELD_RUN_S) stands LETGO_LIFT_YIELD_DEG outside the led angle, the gain goes down to 0 - the less, the more the
  # bus angle itself pulls it back (gain x distance over the wheel angle, LETGO_LIFT_YIELD_PULL) - by LETGO_LIFT_YIELD_DN a
  # frame, up by LETGO_LIFT_YIELD_UP. No press floor meanwhile. A bus angle that pulls away from straight beyond the led angle
  # does so with no more than the force of that angle's own place (+ LETGO_LIFT_AIM_DEG); while a latch is held the place is
  # LETGO_LIFT_AIM_LEADS leads (over the wheel angle at the lift) further in: no pull outward to a request that comes back before the
  # wheel gets there; a big wheel angle returns fast by itself and is held.
  LETGO_LIFT_YIELD_RUN_S    = 0.14
  LETGO_LIFT_YIELD_DEG      = [2.0, 5.0]
  LETGO_LIFT_YIELD_PULL     = [0.3, 0.45]
  LETGO_LIFT_YIELD_DN       = 0.4
  LETGO_LIFT_YIELD_UP       = [0.1, 0.3]
  LETGO_LIFT_AIM_DEG        = 1.0
  LETGO_LIFT_AIM_WHEEL_DEG  = [35.0, 45.0]
  LETGO_LIFT_AIM_LEADS      = [2.0, 0.3]
  # A blinker is no hand: on at the let-go or later, it does not stop the lead (due within LETGO_LIFT_DUE_FRAMES of the hand) or
  # the lift. Without them the wheel fell out of the bend and met a larger force than the same let-go without a blinker. The
  # blinker's own gain ceiling (0.45, reached in about 1 s from full gain) makes op softer; a blinker away from the held side takes
  # the outward gain on to LETGO_LIFT_AWAY_GAIN (a lift under it starts there). Its force stays within twice
  # LETGO_LIFT_FORCE_MAX. Not in the lane-change hold.
  LETGO_LIFT_DUE_FRAMES     = 10
  LETGO_LIFT_AWAY_GAIN      = 0.3
  LETGO_LIFT_AWAY_STEP      = 0.01         # a frame, down and up
  LETGO_LIFT_AFTER_FRAMES   = 600          # hand frames carry gain 0 until 6 s after both latches (0.5 s after the last hand / blinker)
  # Phase 325 (LSR-RETURN / LSR-UNWIND): the first stage of the let-go window above, on the finished message - after a let-go
  # in a bend the gain of the message comes first, the bus angle second.
  # What holds a free wheel is the gain (the share of its own return speed left: 0.9 at gain 0.06, 0.5 at 0.15, 0.05 at 0.57);
  # Phase 264 keeps gain x |bus - wheel| small by lowering the gain, most of all where the wheel falls away and that distance
  # grows. One window, one state: the stage has no let-go test of its own. It reads Phase 264's kept requests and their fall
  # (the same measure the lead of a lift uses), its frames since the last strict hand frame, its lead and yield, the clean
  # let-go frames of Phase 104, its blinker age, its speeds and its force limit; its own state is the shift of the bus angle,
  # the gain sent, its force step and the way back. What Phase 264 does to the gain inside the chain stays where it is (the
  # steps after it read that gain); this stage is the last but one step on the message, before Phase 319, and nothing of the
  # chain reads it.
  # It starts at most LETGO_HOLD_START_FRAMES after the last strict hand frame, from LETGO_LIFT_MIN_KPH to below
  # LETGO_LIFT_MAX_KPH, with the gain below LETGO_HOLD_GAIN and the wheel short of the request on its side; below
  # LETGO_LIFT_MIN_KPH a running one ends (as a lift: above LETGO_LIFT_MAX_KPH it goes on). "Short": less Phase 264's lead,
  # or less the way a falling request goes in LETGO_HOLD_AHEAD_S (the part of its rate above LETGO_HOLD_FALL_DPS), and never
  # while the request falls faster than LETGO_HOLD_FALL_SHARE of the panda's rate (the bus angle could not take the wheel
  # back in time): not held inside op's own path where a bend ends.
  # The gain goes to LETGO_HOLD_GAIN by LETGO_HOLD_RATE a frame; the bus angle stays so near to the wheel that the force grows
  # by LETGO_HOLD_FORCE_STEP a frame and stays within LETGO_LIFT_FORCE_MAX (or the force of the message without the stage).
  # Force is taken off with the bus angle first and with the gain only for what the panda's window leaves:
  #  - a bus angle that still stands beyond a request that fell goes back to the request's own place + LETGO_HOLD_CUT_DEG
  #    (a request that only dips does not let the wheel fall: the gain stays); the gain goes down only while the window
  #    keeps the angle beyond that place, and comes back up by LETGO_HOLD_RATE (a step the gain of the message without
  #    the stage makes itself goes through); once the wheel itself stands past the request that pull is away from the
  #    request and has the force of the message without the stage at most;
  #  - a bus angle that pulls the wheel away from the request (it stands on the far side of the wheel, where Phase 203
  #    keeps the gain near 0) never has more force than the message without the stage.
  # Once the wheel is not short any more, or LETGO_HOLD_FRAMES after the hand, angle and gain go back to that message by
  # LETGO_HOLD_BACK_DEG (outward; toward straight as fast as the panda allows) and LETGO_HOLD_BACK_RATE a frame.
  # A hand (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM, falling or not), a blinker, rain or a frame of the
  # press floor ends it: that message at once, or, where the panda window does not reach its angle in one frame, no more
  # gain and no more force than it has (a hand after a cut: the gain up by LETGO_HOLD_RATE a frame, no jump). After
  # FAST_RETURN_FRAMES quiet frames it may start again within the same time. A hand below those levels (raw torque under
  # FAST_RETURN_NM) that pushes against it can meet more force than before: the gain is up earlier.
  # Kill: LETGO_HOLD_FIRST = False (messages and controller state as before; LETGO_LIFT = False takes it along).
  LETGO_HOLD_FIRST          = True
  LETGO_HOLD_GAIN           = 0.5
  LETGO_HOLD_RATE           = 0.12         # a frame; = MATCH_HANDOVER_RATE
  LETGO_HOLD_FORCE_STEP     = 0.6          # gain-deg a frame
  LETGO_HOLD_START_FRAMES   = 60
  LETGO_HOLD_FRAMES         = 100
  LETGO_HOLD_AHEAD_S        = 0.3
  LETGO_HOLD_FALL_DPS       = 10.0
  LETGO_HOLD_FALL_SHARE     = 0.4
  LETGO_HOLD_CUT_DEG        = 2.0
  LETGO_HOLD_BACK_DEG       = 0.5
  LETGO_HOLD_BACK_RATE      = 0.1
  # Phase 109: MDPS angle-interface fault. Upstream (opendbc 498a75e2 carstate.py:261) ORs MDPS_ADAS_AciFltSig_Lv2 != 0
  # (MDPS 0xEA bits 148-150, "MDPS fault status for the LV2 angle control function") into steerFaultTemporary on CCNC
  # angle-steering cars; the i6n port only read LKA_FAULT (MDPS_LkaFailSta, the torque interface). Read here only while
  # moving (not standstill, wheel speed >= ACI_FAULT_MIN_MS) and only after ACI_FAULT_FRAMES consecutive MDPS frames, so
  # boot, parking and standstill never raise it. Logs: 0 nonzero frames in every segment checked (t158 / t160).
  # A real fault raises the existing steerTempUnavailable alert (soft disable), as upstream. Kill: ACI_FAULT_READ = False.
  ACI_FAULT_READ            = True
  ACI_FAULT_FRAMES          = 5            # consecutive 100 Hz carState frames (50 ms)
  ACI_FAULT_MIN_MS          = 1.0          # wheel speed (vEgoRaw, m/s)
  # Phase 111 (report t161; t159 c8 / c11b): STOCK-LIKE EARLY YIELD in the hand band. Stock LFA yields from ~80 Nm raw on
  # straights (gain 0.91 / 0.75 / 0.71 / 0.65 / 0.63 at 80-120 / -160 / -200 / -250 / -300 Nm, 0.12 at the EPS flag); op
  # stayed at 0.98 to ~250 Nm and dropped only at the flag (0.73 there). A cap on the MESSAGE gain only (min with the
  # normal gain: never more authority than without it; no state of the normal path changes). Target
  # interp(raw |torque|, EARLY_YIELD_NM, EARLY_YIELD_GAIN); the cap falls toward it at EARLY_YIELD_RATE_DN per frame and,
  # while the hand is in the band, rises at EARLY_YIELD_RATE_UP only after EARLY_YIELD_HOLD_FRAMES with the target above
  # it (peak hold: a resting hand with road torque sits on its low envelope instead of pumping). Raw torque, not the
  # Phase 31 driver domain: on ACC straights a hands-off column reads p99 79 Nm (HOD 0, b4 / b7 / ba / bb) and the 62-102 Nm
  # baseline would move the start to 140-180 raw. Gates: ACC on, >= EARLY_YIELD_MIN_KPH, no blinker, op's request near
  # straight (|curvature| <= EARLY_YIELD_STRAIGHT_K; stock holds to ~160 Nm in curves). After EARLY_YIELD_QUIET_FRAMES
  # below the start (hand gone), or at a let-go after an EPS flag / driver_pressed (raw < FAST_RETURN_NM or falling: the
  # release stays Phase 104 / 108's), the cap rises at EARLY_YIELD_RATE_FAST; otherwise (a hand staying heavy after a
  # press, or out of the gate with the hand still on) at the slow rise (no pumping against a hand hovering at the flag).
  # Kill: EARLY_YIELD = False.
  EARLY_YIELD               = True
  EARLY_YIELD_NM            = [80.0, 400.0]   # raw |steeringTorque|
  EARLY_YIELD_GAIN          = [1.0, 0.2]
  EARLY_YIELD_RATE_DN       = 0.014           # per frame (stock / commaai ev6-2025 fit)
  EARLY_YIELD_RATE_UP       = 0.004           # per frame, hand in the band
  EARLY_YIELD_HOLD_FRAMES   = 70              # target above the cap this long before it rises (> a 1.5 Hz road cycle)
  EARLY_YIELD_QUIET_FRAMES  = 20              # raw torque below the start this long: the hand is gone
  EARLY_YIELD_RATE_FAST     = 0.04            # per frame: out of the gate / hand gone / after a press (37a rise cap)
  EARLY_YIELD_MIN_KPH       = 30.0
  EARLY_YIELD_STRAIGHT_K    = 0.8e-3          # 1/m, op's request (straights: p99 0.7-1.1e-3; ~2 deg at the wheel)
  # Phase 129 (t173 hands lens + verify; report t174): THE PHASE 111 CAP IN MADS-ONLY TOO (lateral on, cruise off). Phase
  # 111 was gated on ACC, so MADS-only never got the stock-like yield. c4-c9 HEAD replay: the strict frames where op's
  # wire pulls against a hand (|tq| >= 120 not falling or a press, gain >= 0.3, >= 1 deg the other way) are 126 deg*s per
  # hour in MADS-only (mostly straights under a sub-flag hand, e.g. c5 21:12:40 85 km/h 347 Nm gain 0.85) vs 8.5 in ACC.
  # Stock LFA without SCC (9b / 9f) yields on straights: median 0xCB gain 0.63 / 0.49 / 0.41 at 80-120 / 120-160 /
  # 160-200 Nm, op MADS 0.89 / 0.84 / 0.81. A second copy of the Phase 111 machine (same gates, rates, hold and release,
  # carcontroller _ey_step), run with cruise off from EARLY_YIELD_MADS_MIN_KPH and applied in MADS-only frames only, so
  # the Phase 111 machine and every ACC frame are exactly as before (also right after a MADS -> ACC handover). Only the
  # start differs: a MADS hands-off column (HOD 0) on straights reads p99 107 Nm (ACC 82; c0 c3 c4-c9 bc bf), so the
  # target is interp(raw |torque|, EARLY_YIELD_MADS_NM, EARLY_YIELD_GAIN) and the 'hand gone' quiet count uses the same
  # start (the 80 Nm ACC start lowered the gain in 7 % of MADS hands-off straight time). A cap on the message gain only
  # (min with the normal gain): never more authority. Press thresholds untouched. EARLY_YIELD = False turns it off too.
  # Replay t174 (c4-c9; c0 c3 bc bf alike): MADS fight 126 -> 112 deg*s / h (the 80 Nm start: 110), modelled 0xCB median on
  # MADS straights 0.94 / 0.92 / 0.92 / 0.71 -> 0.90 / 0.80 / 0.74 / 0.51 at 80-120 / -160 / -200 / -300 Nm, 0 frames
  # with more gain or force, 0 ACC frames changed, 0 s lowered with HOD 0 and raw < 110 for 1 s (80 Nm start: 8.8 s).
  # Kill: EARLY_YIELD_MADS = False (= Phase 111, ACC only).
  EARLY_YIELD_MADS          = True
  EARLY_YIELD_MADS_NM       = [110.0, 400.0]  # raw |steeringTorque| (MADS hands-off straight p99 107)
  EARLY_YIELD_MADS_MIN_KPH  = 30.0
  # Phase 144 (t193 / t196): CURVE-SIDE EARLY YIELD. In op's curves (|k_req| 0.8e-3..4e-3 1/m, where the Phase 111 / 129
  # gates are closed) a hand pushing OUT of the curve (unwinding) met gain 0.94-0.70 at 200-350 Nm (stock 0.24-0.47). A
  # third copy of the Phase 111 machine (carcontroller _ey_step: same rates, hold, quiet and let-go release), ACC and MADS,
  # fed only by raw |torque| when it pushes against op's requested curve (tq * k_req < 0; both left+); an into-curve push
  # counts as no hand. Target interp(|torque|, CURVE_YIELD_NM, EARLY_YIELD_GAIN). A cap on the message gain only (min with
  # the normal gain): never more authority; wire untouched. Press thresholds untouched. EARLY_YIELD = False turns it off.
  # t196: the onset needs the outward push at or above the start for CURVE_YIELD_ONSET_FRAMES frames in a row (hands-off
  # outward spikes in curves are <= 5 frames on every HOD route; 0 = the t193 prototype CY130). (The milder fallback
  # CURVE_YIELD_CY160, start 160 Nm, never shipped and was removed in Phase 170.) Kill: CURVE_YIELD = False (= Phase 143
  # exactly).
  CURVE_YIELD               = True
  CURVE_YIELD_NM            = [130.0, 400.0]  # raw |steeringTorque| pushing out of op's curve (CY130)
  CURVE_YIELD_ONSET_FRAMES  = 8               # frames (10 ms) of a held outward push before the machine sees it
  CURVE_YIELD_K             = [0.8e-3, 4e-3]  # 1/m, |k_req| band (above EARLY_YIELD_STRAIGHT_K)
  CURVE_YIELD_MIN_KPH       = 30.0
  # Phase 112 (report t161; t159 c6): HOLD THE YIELD THROUGH A BLINKER LANE CHANGE. Stock keeps the gain ~0 for the whole
  # driver lane change (~4.5 s) and then rises ~0.25 / s; op was back at 0.6-0.9 1.5-2 s after the push, before the
  # crossing. Armed by a push (EPS flag or driver_pressed) while a blinker is on or up to LC_HOLD_PRE_FRAMES before it
  # comes on (the push leads the blinker by 0.24-1.0 s, p90 1.5 s), at >= LC_HOLD_MIN_KPH. While armed and the blinker is
  # on, a cap on the message gain falls to LC_HOLD_GAIN at LC_HOLD_RATE_DN per frame; when the blinker goes off (or after
  # LC_HOLD_MAX_FRAMES) it rises at LC_HOLD_RATE_UP. A let-go (raw |torque| < LC_HOLD_LETGO_NM for LC_HOLD_LETGO_FRAMES,
  # the Phase 80c case) ends the hold and the cap rises at the 37a rise cap, so op finishes / settles the change. Message
  # gain only, min with the normal gain (Phase 104 / 108 run underneath as before). Kill: LC_HOLD = False.
  LC_HOLD                   = True
  LC_HOLD_GAIN              = 0.0
  LC_HOLD_RATE_DN           = 0.05            # per frame
  LC_HOLD_RATE_UP           = 0.0025          # per frame (0.25 / s, stock)
  LC_HOLD_PRE_FRAMES        = 200             # push up to 2 s before the blinker
  LC_HOLD_MAX_FRAMES        = 600             # hold at most 6 s from the arm
  LC_HOLD_LETGO_NM          = 60.0            # raw |steeringTorque| (stock lane changes: < 60 for 0.5 s in 5 / 56 before the
  LC_HOLD_LETGO_FRAMES      = 50              # blinker ends, < 80 for 0.2 s in 31 / 56 - the counter-steer zero crossing)
  LC_HOLD_MIN_KPH           = 30.0
  # Phase 114 (report t165; t164 c3 19:14:39): NO HOLD ON A JUNCTION TURN. 41 / 237 Phase 112 arms were turns (blinker
  # on at junction speed, wheel 100+ deg); the hold then kept the gain ~0.1-0.5 into the next bend. The hold arms only if
  # the blinker came on at >= LC_HOLD_TURN_EDGE_KPH and |wheel| stayed below LC_HOLD_TURN_DEG for LC_HOLD_TURN_FRAMES.
  # In strict frames (EPS flag / driver_pressed / raw |torque| >= 120 Nm not falling) the gain is capped at the ungated
  # (Phase 112 as before) machine's cap, so under a hand it is never above HEAD; out of them that cap rises at the 37a
  # rise cap. (Its switch LC_HOLD_TURN_GATE was removed in Phase 170; the family's kill is LC_HOLD = False.)
  LC_HOLD_TURN_EDGE_KPH     = 30.0
  LC_HOLD_TURN_DEG          = 30.0
  LC_HOLD_TURN_FRAMES       = 300             # 3 s
  LC_HOLD_TURN_STRICT_NM    = 120.0           # strict frame: raw |torque| at/above this, not falling (Phase 104 fr_falling)
  # Phase 215 (report §240; owner's decision of 12-24: "raise the reference point from 120 - the factory LFA holds at a
  # higher level"): THE RAW-TORQUE LEG OF THE STRICT FRAME STARTS AT RAW_PRESS_NM. A strict frame (the driver is
  # pressing) is the EPS press flag, driver_pressed, or raw |torque| at or above a level with no flag and not falling.
  # That level was 120 Nm (FAST_RETURN_NM / LC_HOLD_TURN_STRICT_NM); it is RAW_PRESS_NM in the two places where the
  # strict frame lowers the gain: the three aftermath caps of Phase 121 / 140 / 124 (gain 0 on a strict frame for 3 s
  # after a latch ended; also the Phase 140 hand frame and the curve hand of the accel yield, which read the same
  # predicate) and the lane-change hold's strict cap (Phase 114). The two flag legs and their thresholds are not
  # touched; the let-go detector of the fast return, the message steps (zero offset, catch-up, lane share, pre-turn,
  # pull-away), the Phase 145 guard and the hold-climb freeze keep 120 / 115 Nm. No new controller state.
  # Level: the factory LFA steering alone (the 4 capture drives, 1.3 h above 30 km/h with no flag and no blinker; no
  # factory drive newer than these is in the archive) keeps a settled gain of 0.61 / 0.53 / 0.44 / 0.37 / 0.35 / 0.30
  # at a 1 s mean raw torque of 100-120 / -140 / -160 / -180 / -200 / -220 Nm and starts its drops at a median 141 Nm
  # (quartiles 96 / 206). 4 drives replayed (0.85 h, 660,090 frames): light hand (60-119 Nm, no flag) mean gain 0.581
  # -> 0.587 / 0.594 / 0.600 / 0.605 / 0.607 at 140 / 160 / 180 / 200 / 220; flag and driver_pressed frames with more
  # gain or more gain x |bus - wheel| 0 up to 200 (4 at 220); the bus angle never differs and the gain is never lower;
  # first flag frame to half gain unchanged. Of 253 manoeuvres the first raw-only strict frame moves > 0.1 s later in
  # 27 / 33 / 49 at 160 / 180 / 200. 180: above the factory's median onset, below its upper quartile.
  # Kill: RAW_PRESS_NM = 120.0 (the build before exactly: every message and state output of the 4 drives).
  # Phase 220 (owner's decision of 12-25): the three hand levels in one place (raw column torque). LIGHT: a hand that rests;
  # GRIP: a hand that holds against the car (the strict frame's raw leg); PRESS: the EPS flag, 350 Nm for 5 frames, off below
  # 280 - never lowered. FAST_RETURN_NM (120) is no hand level but the let-go level: below it nobody holds the wheel back.
  # Every other torque constant in this file states what it is for next to it.
  HAND_LIGHT_NM             = 60.0
  RAW_PRESS_NM              = 180.0           # strict frame: raw |torque| at/above this with no flag, not falling
  HAND_GRIP_NM              = RAW_PRESS_NM
  # Phase 122 (report §149, t169; owner request, c4-c9 / t168 lanechange): THE LANE-CHANGE HOLD LETS GO QUICKLY.
  # (B) When the Phase 112 hold ends at blinker off, the cap rises linearly from the hold gain to 1.0 in LC_HOLD_RETURN_S
  # (0 -> 1 in 0.8 s, never above the 37a rise cap), not at 0.25 / s; strict frames keep the Phase 112 cap, so a hand
  # still pressing gets no more than HEAD. (D1) A blinker gap shorter than LC_HOLD_GAP_DEBOUNCE_FRAMES does not end the
  # hold: the return runs from blinker off, and the same side coming back inside the gap resumes the hold (with its own
  # LC_HOLD_MAX_FRAMES) - the stalk passes through off in a double change (c4 08:08:50; c7 00:14:21, 00:59:18, 01:02:19;
  # c8 01:45:15, 01:55:48). (D2) A hold ended by LC_HOLD_MAX_FRAMES takes the same return (c8
  # 02:18:35: the 0.25 / s rise bound the gain ~1.9 s with no press). (A) LC_HOLD_FLOOR_FRAC would hold that fraction of
  # the gain before the push instead of LC_HOLD_GAIN during the hold (an exception to "no more authority while
  # pressing"); the owner chose to keep the hold at 0, so it ships at 0.0. Kill: LC_HOLD_RETURN_S = 0.0 (0.25 / s return,
  # D2 off too), LC_HOLD_GAP_DEBOUNCE_FRAMES = 0; all off (with the floor 0) = Phase 114. (The D2 switch
  # LC_HOLD_TIMEOUT_RAMP was removed in Phase 170.)
  LC_HOLD_FLOOR_FRAC        = 0.0             # owner: keep the hold at LC_HOLD_GAIN (0)
  LC_HOLD_RETURN_S          = 0.8
  LC_HOLD_GAP_DEBOUNCE_FRAMES = 50            # 0.5 s (gaps seen 0.03-0.46 s)
  # Phase 127 (report §152, t174; t173 laneloss A, c7 00:56:10 / 00:58:50): A SOFT PUSH ARMS THE LANE-CHANGE HOLD TOO.
  # The Phase 112 hold arms only on a press (EPS flag / driver_pressed). A driver who crosses with 150-349 Nm toward the
  # blinker side never got it: c7 00:58:50 (57 km/h, right, -229..-352 Nm, no EPS flag) and c7 00:56:10 (98 km/h, right,
  # -260..-317 Nm) kept the message gain at 0.2-0.45 against the crossing for 2.5-3 s. A SEPARATE copy of the gated
  # machine (Phase 114 turn gate, let-go, 6 s limit, Phase 122 return and gap debounce as the gated one) is armed when a
  # blinker is on and raw torque (+ = left) toward the blinker side is >= LC_HOLD_SOFT_ARM_NM for LC_HOLD_SOFT_ARM_FRAMES
  # in a row (the Phase 86 "driver involved" rule), at >= LC_HOLD_SOFT_ARM_MIN_KPH and |wheel| < LC_HOLD_SOFT_ARM_MAX_DEG
  # on that frame (the t173 prototype armed on a 38 km/h right junction turn, c6 23:00:08, wheel 221 deg after it), and
  # only once per blinker episode (a hand resting over the threshold cannot re-arm it: no gain chatter, and no re-arm
  # after the 6 s limit; an episode ends only after the blinker was off for LC_HOLD_GAP_DEBOUNCE_FRAMES, so a 0.03-0.46 s
  # lamp gap is no new episode, c7 00:14:24.92). Its cap only enters the final min() with the Phase 111 / 112 / 114 caps: the gain can only go
  # down, in strict frames too; the press-armed machines, Phase 111 and every other path are untouched.
  # Kill: LC_HOLD_SOFT_ARM_NM = 0.0 (= Phase 124).
  LC_HOLD_SOFT_ARM_NM       = 150.0           # raw |steeringTorque| toward the blinker side
  LC_HOLD_SOFT_ARM_FRAMES   = 8
  LC_HOLD_SOFT_ARM_MIN_KPH  = 45.0
  LC_HOLD_SOFT_ARM_MAX_DEG  = 15.0
  # Phase 107c: FIRM-UP before a corner. While controlsd reports a corner ahead (CarControlSP.cornerAhead w, 0..1, only
  # set hands-off while it pre-turns) the hands-off gain is raised toward its OWN error-boost ceiling: the boost
  # multiplier is at least 1 + w (the value a hands-off drift of 2 x error_start already gets; full at 2x, so never above
  # what hands-off steering uses, and never above 1.0 or under the blinker / accel-yield ceilings), and the rise is at
  # least ANT_FIRM_RATE_UP x w per frame (under the 37a rise cap). Only with: no EPS flag, no driver_pressed, hold-
  # compensated driver torque below the yield start (light-hand level), raw column torque below ANT_FIRM_RAW_NM,
  # ANT_FIRM_QUIET_FRAMES since the last of those,
  # no post-grip / Phase 104 lead / hold / aftermath, no blinker, no BSM caution, >= ANT_FIRM_MIN_KPH. Whenever it is
  # not in use the gain is capped to the same gain path run without it (shadow), so a raised gain never carries over
  # into a hand. Kill: ANT_FIRM = False.
  ANT_FIRM                  = True
  ANT_FIRM_RATE_UP          = 0.01
  ANT_FIRM_QUIET_FRAMES     = 100
  ANT_FIRM_MIN_KPH          = 30.0
  ANT_FIRM_RAW_NM           = 120.0    # raw column torque at/above this is a hand (= FAST_RETURN_NM, the let-go level)
  # Phase 107 HEAD-EQUIVALENT GAIN: the shadow gain path above runs on the steering error WITHOUT the anticipation add
  # (CarControlSP.cornerAheadAddDeg), so whenever the firm-up is not in use the gain is never above what the request
  # without the add would get (the add's own error boost does not carry into a press). In a hand frame (EPS flag,
  # driver_pressed, raw >= ANT_FIRM_RAW_NM) the SENT gain is also capped to shadow x (gap - A) / gap, A = the recent
  # peak |add| (a slew-limited wire stays within it of the wire without the add). Kill: ANT_GAIN_SHADOW = False (then
  # the shadow runs only with ANT_FIRM, on the error as is).
  ANT_GAIN_SHADOW           = True
  ANT_ADD_HOLD_FRAMES       = 200      # recent peak |add| held 2 s ...
  ANT_ADD_DECAY_DPS         = 1.0      # ... then let down at 1 deg/s
  # Phase 120 (report t169; t168 c6 22:27:46.39 gain 1.000 -> 0.496 on one -146 Nm frame): THE HAND-FRAME GUARANTEE ON
  # THE WIRE. The Phase 107 cap shadow x (gap - A) / gap collapses the sent gain in one frame wherever the wire-wheel
  # gap is small next to the held peak A (c4-c9 287 one-frame drops >= 0.2 / h, 98 % on raw |torque| >= 120, which in a
  # curve is often op's own hold torque; the MDPS receives them). Now in a hand frame (EPS flag, driver_pressed, raw >=
  # ANT_FIRM_RAW_NM) the anticipation add itself is taken out of the WIRE (Phase 106 path: toward the wheel only, never
  # past it, within the panda governor from the angle sent last; with a press fade, never less of a shift than the fade
  # alone). In a real press (EPS flag or driver_pressed) the sent gain also stays <= the Phase 107 gain chain, run
  # alongside with its own climb back (= the kill-switch gain), so there gain and gain x |wire - wheel| are <= HEAD. In
  # raw-only frames (raw >= ANT_FIRM_RAW_NM, no flag, no driver_pressed) the gain stays at the shadow (no-add) gain:
  # gain <= shadow and gain x |wire - wheel| <= shadow x (|wire without the add - wheel| + ANT_WIRE_TOL_DEG). Where the
  # governor keeps the wire from getting there in one frame the message gain is lowered to that force, and not below the
  # Phase 107 cap only while the wire lies between the normal wire and the wheel (climbs back at the 37a rise cap).
  # OWNER-APPROVED EXCEPTION TO THE STRICT-FRAME RULE (12-05, report §149): in
  # raw-only frames the gain, and the force within the no-add reference + 0.1 deg, are above HEAD (Phase 107) - that
  # is the drop being removed (replay c0, c3-c9: one-frame drops 1466 -> 433, no-add floor 373). After the hand
  # the add returns to the wire over ANT_WIRE_RELEASE_FRAMES: in that 0.5 s window hands-off frames differ from HEAD
  # (part of the add off the wire; also after op's own >= 120 Nm hold torque in a curve). Without a usable governor /
  # wheel angle the Phase 107 gain cap applies as before. Kill: ANT_WIRE_SHADOW = False (= Phase 107 gain cap).
  ANT_WIRE_SHADOW           = True
  ANT_WIRE_RELEASE_FRAMES   = 50       # 0.5 s
  ANT_WIRE_TOL_DEG          = 0.1      # the force reference's slack: one CAN unit of the wire (its own resolution)
  # Phase 72 (report §96-97): the MDPS is not commanded by our LKAS_ALT but by the vehicle's ADAS controller
  # (ADAS_CMD_35_10ms, 0xCB on the ECAN). That controller relays our request 1:1 (30 ms later) only while the factory LFA
  # is NOT active (LFAHDA_CLUSTER.LFA_ICON != 2); with the factory LFA active it sends its own request and ours is
  # dropped (standing difference 0, changes under 5 deg/s 0, faster ones x 0.23-0.30). Up to Phase 71 the 'MADS <->
  # cluster sync pulse' switched the factory LFA ON with every MADS-on edge, so 84-95 % of the "openpilot steering" time
  # above 55 km/h was the factory LFA steering - and what Phases 59-69 identified as the MDPS (delivery 0.44-0.78, request
  # rate floor, 0.9 s start delay) was that arbitration. The MDPS itself follows a relayed request in 180 ms at 0.95.
  # 72a  LFA HOLD-OFF: the LFA button bit of LKAS_ALT toggles the factory LFA ~0.1 s later (ours as well as the camera's).
  #      While openpilot is in charge the factory LFA is kept switched off: icon 1 / 2 (on) for LFA_HOLD_OFF_CONFIRM_FRAMES
  #      -> one pulse, then wait LFA_HOLD_OFF_WAIT_FRAMES[tries - 1] (the release takes ~1.1 s; a pulse can be ignored,
  #      e.g. at standstill) before the next; icon 3 (releasing) and an unknown state never pulse. More than
  #      LFA_HOLD_OFF_MAX_PULSES within LFA_HOLD_OFF_WINDOW_FRAMES (the car keeps switching it back on) -> stop for
  #      LFA_HOLD_OFF_GIVE_UP_FRAMES. The camera's own button bit is not forwarded to the controller any more (the press
  #      still toggles MADS through carstate).
  # 72b  DIRECT PROFILE: the request is the commanded angle through the hysteresis band, the low-speed smoothing, the
  #      hand-gap cap and the VM limits. (The stages built for a wheel that did not follow - curve trim 12a / 63a / 63c /
  #      69c, stall kick 40, entry boost 63b, exit lead 69b, compensator 59 - were removed in Phase 89.)
  # 72c  FOLLOW: while the factory LFA is active or releasing (icon 2 / 3) our request has no authority, so it is kept
  #      within GW_FOLLOW_BAND_DEG of the wheel - nothing is stored that could be released as a step when the controller
  #      switches over to relaying (logs: 266 switch-overs, 32 % with >= 3 deg stored, up to 11 deg hands off).
  #      Kill: GW_FOLLOW_BAND_DEG = 0.
  # Phase 89: this is the only mode. The pre-72 behaviour (factory LFA switched on together with MADS and steering along,
  # selected by CarControlSP.stockLfaWithOp or LFA_HOLD_OFF = False) and with it the kill switch of Phase 72 as a whole
  # were removed; 72c and the later phases keep their own switches. Telemetry: carStateSP.gatewayFlags (GW_* bits).
  LFA_HOLD_OFF_CONFIRM_FRAMES = 30                      # 0.3 s of 'on' before a pulse
  LFA_HOLD_OFF_WAIT_FRAMES    = [150, 300, 600, 1000]   # after the 1st / 2nd / 3rd / later pulse without reaching 'off'
  LFA_HOLD_OFF_MAX_PULSES     = 8
  LFA_HOLD_OFF_WINDOW_FRAMES  = 6000                    # 60 s
  LFA_HOLD_OFF_GIVE_UP_FRAMES = 12000                   # 120 s
  GW_FOLLOW_BAND_DEG          = 1.0
  GW_RELAY_TOL_DEG            = 0.5                     # |ADAS request - one of our last GW_RELAY_HIST angles| = relayed
  GW_RELAY_HIST               = 8
  GW_STALE_NS                 = int(0.5e9)              # LFAHDA_CLUSTER (20 Hz) / ADAS_CMD_35_10ms older than this = unknown
  # Phase 140 (audit can-5, option a): CCNC_0x162 (FAULT_LFA, 20 Hz, normal max gap 63 ms) older than this is flagged
  # (carstate.ccnc_162_stale) and logged once per episode. Log only, no control change. Kill: CCNC_162_STALE_LOG = False.
  CCNC_162_STALE_LOG          = True
  CCNC_162_STALE_NS           = int(0.5e9)
  # Phase 148 (report §179 8.4 / §180, A3: e0 20:14:34 3.2 s, e4 17:56:51 0.9 s): the cruise main "blip" (cruiseState.
  # available fell while driving, MADS / ACC dropped) could not be explained: the route extracts had no button events.
  # On a falling edge of cruiseState.available (CAN FD; on this car SCC_CONTROL.MainMode_ACC, set by the MADS carstate
  # update - not TCS.ACCEnable, which stayed 0 through the e0 blip) carstate logs (carlog -> cloudlog, one line)
  # SCC_CONTROL MainMode_ACC / ACCMode / VSetDis, TCS ACCEnable / ACC_REQ / DriverBraking and the raw CRUISE_BUTTONS_ALT
  # frames of the same update (CRUISE_BUTTONS, ADAPTIVE / NORMAL_CRUISE_MAIN_BTN, LDA_BTN, COUNTER of every frame, and
  # the last 8 button samples), and one line when it comes back (with the frames it was off; only after a falling edge
  # that was logged). At most one falling-edge line per CRUISE_AVAIL_DROP_LOG_GAP_FRAMES (the rest are counted, not
  # formatted). LOG ONLY: available, the MADS rule 'main off = steering off' and every control path unchanged.
  # Kill: CRUISE_AVAIL_DROP_LOG = False.
  CRUISE_AVAIL_DROP_LOG          = True
  CRUISE_AVAIL_DROP_LOG_GAP_FRAMES = 100
  # Phase 99 (t143): read the car's capacitive hands-on detection, HOD_FD_01_200ms (0x208, ECAN, 200 ms) HOD_Dir_Status
  # (0 hands off, 1 / 2 touch soft / strong, 3 / 4 grip soft / strong, 7 invalid), into CarState.hod_state (-1 = not
  # parsed / not received for HOD_STALE_NS). INPUT ONLY: nothing transmits, fakes or answers it, it never gates canValid
  # (alive / counter ignored, checksum checked). Its one consumer: card.py mirrors HOD 1-4 into carStateSP.handFlags, which
  # controlsd uses only to hold its learning states (Phase 105, LEARN_FREEZE_HOD). Kill: HOD_PARSE = False (no parser entry).
  HOD_PARSE = True
  HOD_STALE_NS = int(1.5e9)   # the factory receive timeout of HOD_Dir_Status (STD DB GenSigTimeoutTime 1500 ms)
  # Phase 117 (route c7, 12-05 00:16:00 / 00:16:49): the drive-mode controller's state, ICSC_02 (0x205, ECAN, 100 ms).
  # N1 sets DMIC_DrvModSta 2 -> 0 (MDPS / ECS / VCU modes change, ESC stays 2) and the cruise stays on; N2 also sets
  # DMIC_EscModSta 2 -> 5 and the factory SCC cancels the cruise in the same 10 ms (main stays on, espDisabled stays 0).
  # CarState.esc_mode = DMIC_EscModSta (-1 = not parsed / not received for ESC_MODE_STALE_NS). INPUT ONLY: nothing
  # transmits or answers it, it never gates canValid (alive / counter ignored; its 12-bit CRC is not the CAN-FD one).
  # Consumer: none since Phase 137 (12-08, owner request: the MADS-off reaction was removed); logged via carStateSP only.
  # Kill: ESC_MODE_PARSE = False (no parser entry, esc_mode always -1).
  ESC_MODE_PARSE = True
  ESC_MODE_STALE_NS = int(1.0e9)
  # Phase 130 (report §152, t173 lens r2_lineswap gate F; c7 12-05 00:49:12-21): read the factory camera's own lane lines,
  # FR_CMR_03_50ms (0x1B5, 50 ms). On this HDA2-ALT CCNC car the message is published natively on the ECAN (bus 1), not
  # forwarded on the camera bus - that is why the CCNC re-publication capture in carstate.py skips it on cp_cam; here it
  # is read from cp (the ECAN parser). CarState.fcam_lines = (left y, right y, left quality, right quality):
  # Info_LftLnPosVal / Info_RtLnPosVal (m, + = right, as the route extractor's fcam_l / fcam_r since v7) and
  # Info_LftLnQualSta / Info_RtLnQualSta (0-7); qualities -1 = not parsed / never received / older than
  # FCAM_LINES_STALE_NS against the 100 Hz MDPS timestamp (unknown). INPUT ONLY: nothing transmits or answers it, it never
  # gates canValid (alive / counter ignored; its CRC signal is not named CHECKSUM, so the parser checks none). card.py
  # mirrors it into carStateSP.fcamLane*; controlsd derives the one-sided mismatch flag from it for the log (controlsd.py
  # LANE_ONESIDE_*; its steering use is shipped off). Kill: FCAM_LINES_PARSE = False (no parser entry, qualities -1).
  FCAM_LINES_PARSE = True
  # Phase 332: read the factory unit's object list (front_objects.py) for controlsd SIDE_ROOM. Kill: False (not read, no shift).
  FRONT_OBJ_PARSE = True
  FCAM_LINES_STALE_NS = int(0.5e9)
  # Phase 131 (report §152, t173 lens chain; verifier: b per ignition -0.50..+0.36 deg over 22 drives, straight
  # curvature error k_yaw - k_ctrl = +0.26e-3 per deg of b, r 0.97): THE MDPS ZERO OFFSET b IS LEARNED AND LOGGED. The
  # MDPS closes on its own angle (STEERING_ANGLE_2) while op builds the request from the steering-angle sensor, so a
  # per-ignition offset between the two sensors becomes a straight-road curvature bias. b = median of (STEERING_ANGLE_2
  # - steeringAngleDeg + MDPS_ZERO_TWIST_DEG_PER_NM x steeringTorque) over the frames where the wheel is near straight
  # and still and nobody holds it: speed >= MDPS_ZERO_MIN_MS, |angle| <= MDPS_ZERO_MAX_ANGLE_DEG, |rate| <=
  # MDPS_ZERO_MAX_RATE_DPS (STEERING_RATE comes in 4 deg/s steps: the rate reads 0), |driver torque| <= MDPS_ZERO_MAX_TQ
  # and no EPS press for MDPS_ZERO_QUIET_FRAMES (torque under MAX_TQ that long too), HOD not 1-4 (touch / grip; unknown
  # counts as off), |aEgo| <= MDPS_ZERO_MAX_ACCEL, |sample| <= MDPS_ZERO_RANGE_DEG. The median is the grouped median of
  # a histogram with MDPS_ZERO_BIN_DEG bins centred on the 0.1-deg steps both angles come in (interpolated inside the
  # median bin, so b resolves below the 0.1-deg step), recomputed every MDPS_ZERO_UPDATE_FRAMES samples and valid from
  # MDPS_ZERO_MIN_N samples; per ignition (a CarState lives one drive). The twist term is the column torsion between the
  # two sensors (logs: 0.0035-0.0056 deg per torque unit). Logs (t174, this estimator over the 26 route extracts): b
  # -0.37 (c3) .. +0.34 (bc) on the current car (9f +0.64), valid after 2-25 min of driving on 20 of the 24 routes with
  # MDPS data, 5-min blocks within 0.01-0.13 deg of each other (b4 0.28), straight curvature error at >= 45 km/h
  # +0.29e-3 per deg of b (r 0.97, 8 drives). LOG ONLY: card.py mirrors CarState.mdps_zero (b, n, valid) into
  # carStateSP.mdpsZeroOffsetDeg / mdpsZeroOffsetN / mdpsZeroOffsetValid; nothing reads it back and the sent angle is
  # unchanged. Kill: MDPS_ZERO_LEARN = False (never updated: b 0, n 0, not valid).
  MDPS_ZERO_LEARN = True
  MDPS_ZERO_TWIST_DEG_PER_NM = 0.004
  MDPS_ZERO_MIN_MS = 10.0 / 3.6
  MDPS_ZERO_MAX_ANGLE_DEG = 15.0
  MDPS_ZERO_MAX_RATE_DPS = 2.0
  MDPS_ZERO_MAX_TQ = 40.0
  MDPS_ZERO_QUIET_FRAMES = 100
  MDPS_ZERO_MAX_ACCEL = 2.5
  MDPS_ZERO_RANGE_DEG = 3.0
  MDPS_ZERO_BIN_DEG = 0.1
  MDPS_ZERO_UPDATE_FRAMES = 100
  MDPS_ZERO_MIN_N = 3000   # 30 s of qualifying frames
  # Phase 155 (report §191, t216; owner 12-17): THE LEARNED MDPS ZERO OFFSET IS COMPENSATED ON THE WIRE. Route e5 (b
  # +0.98) drifted ~17 cm right 20-60 s after each engagement: the MDPS closes on STEERING_ANGLE_2 = SAS + b, so the
  # wheels sat ~b right of op's request (45 ignitions: wire - SAS = 0.97 b, r 0.93; k_yaw - k_ctrl = +0.33e-3 / deg of
  # b toward the right). SIGN: the bus angle = the normal wire + c with c ~ +b (+ = left; b = STEERING_ANGLE_2 -
  # steeringAngleDeg + twist x torque), so that the MDPS-frame angle equals op's SAS-frame request.
  # (1) Fast learner (mdps_zero.py MdpsZeroFast; Phase 131 MdpsZeroOffset stays and still logs): sample y = SA2 - SAS
  # + MDPS_ZERO_TWIST_DEG_PER_NM x tq - MDPS_ZERO_FAST_MOTOR_DEG_PER_NM x STEERING_OUT_TORQUE + MDPS_ZERO_FAST_OFFSET_DEG
  # (the motor-torque term flattens mild curves), gate: v >= MDPS_ZERO_FAST_MIN_KPH, |aEgo| <= MDPS_ZERO_MAX_ACCEL,
  # |rate| <= MDPS_ZERO_FAST_MAX_RATE_DPS, |angle| <= MDPS_ZERO_FAST_MAX_ANGLE_DEG, |ay = v^2 tan(rad(angle) /
  # steerRatio) / wheelbase| <= MDPS_ZERO_FAST_MAX_LAT_ACCEL, |tq| <= MDPS_ZERO_FAST_MAX_TQ and no EPS press for MDPS_ZERO_FAST_QUIET_FRAMES, HOD not
  # 3-4 (MDPS_ZERO_FAST_HOD_GRIP_GATE; learning only), |y| <= MDPS_ZERO_RANGE_DEG. Grouped median of an
  # MDPS_ZERO_FAST_BIN_DEG histogram. Confidence nb = 1-s blocks (MDPS_ZERO_FAST_BLOCK_FRAMES aligned frames) with >=
  # MDPS_ZERO_FAST_BLOCK_MIN samples; nothing below MDPS_ZERO_FAST_MIN_BLOCKS; applied shrunk toward 0 by the margin
  # table (MDPS_ZERO_FAST_MARGIN_*). A1: a second histogram over MDPS-active frames (0xEA LKA_ANGLE_ACTIVE == 2: the MDPS
  # follows the wire) takes over with weight clip((n - W0) / (W1 - W0), 0, 1), W = MDPS_ZERO_FAST_ACT_W_N (the all-frame
  # estimate carries a per-drive mode bias, sd 0.13 deg). Per ignition only (state in the CarState instance; never Params).
  # Logs (40 ignitions): usable after a median of 98 s of driving (Phase 131: 528 s), before the first hands-off op frame
  # >= 30 km/h on 36 / 40; mean residual over sustained hands-off op frames 0.187 -> 0.023 deg. Kill of the learner:
  # MDPS_ZERO_FAST_LEARN = False (target 0; controlsd's b feed-forward 0 too). MDPS_ZERO_FAST_ACT = False: all-frame only.
  # (2) Wire (carcontroller._mdps_zero_comp, the last step before the message): bus = wire + shift, the shift on the 0.1
  # grid toward the target (one step per MDPS_ZERO_COMP_STEP_FRAMES when |target - shift| >= MDPS_ZERO_COMP_HYST_DEG =
  # MDPS_ZERO_COMP_UP_DPS) after MDPS_ZERO_COMP_QUIET_FRAMES without a hand, clipped to +-MDPS_ZERO_COMP_MAX_DEG and to
  # the panda window from the bus angle sent last. HAND (EPS flag, driver_pressed, raw |tq| >= MDPS_ZERO_COMP_HAND_NM, or
  # strict): only the part of the shift that moves the bus toward the wheel in BOTH frames (SAS and STEERING_ANGLE_2),
  # never past it, is kept - |bus - wheel| and gain x |bus - wheel| never above the wire without the shift; review r1:
  # the rest comes off AT ONCE in every hand frame (was 0.1 deg / frame below strict: 9-12 % of 60-120 Nm frames on the
  # large-b routes had more force than HEAD), within the panda window; a hand frame the window cannot clear lowers the
  # message gain by the force ratio and the gain climbs back at the 37a rise cap, never above HEAD's gain of the frame.
  # MDPS_ZERO_COMP_PREFADE_NM .. HAND_NM: the part outside the allowed range comes off at MDPS_ZERO_COMP_DOWN_DEG / frame
  # (fewer gain cuts at 60). Review r1: no internal frame any more - the controller runs exactly as HEAD (measured angle,
  # governor, every gain path, aci_gain_wire) and the shift is a post-step on the message only, so "the wire without the
  # shift" IS HEAD's wire of the frame (the r0 internal frame SA2 - shift let the gain ramps drift from HEAD: e5 f81285
  # gain 0.040 vs 0.032 under a strict hand). After an engagement, a rejected echo or a governor resync the window starts
  # from STEERING_ANGLE_2 and the shift restarts from what it allows. Kill: MDPS_ZERO_COMP = False (= Phase 153 exactly).
  # Review r1 (t216): DEFAULT OFF. Made safe (every hand frame: force and gain <= HEAD, 0 frames over on e5 / de / d9 full
  # routes), but not clearly effective: at the brief's hand line (raw |torque| >= 60, 40-50 % of those frames read HOD 0)
  # the shift a hand does not allow must leave within the panda window, and every frame the window cannot clear cuts the
  # message gain - 380-590 gain dips / h on e5 / de with MDPS_ZERO_COMP_PREFADE_NM = 60; the pre-fade (35) brings that
  # back to the earlier ~60 / h but takes the shift off most hands-off frames there (35-60 Nm is 70-75 % HOD 0), leaving
  # e5 +19.3 -> +18.6 cm 20-60 s after engagement (PREFADE 60: +15.8; |b| >= 0.4 routes +5.9 -> +2.7 cm). The owner
  # chooses: off, on with PREFADE 35 (few gain dips, small effect) or 60 (the effect, 6-10 gain dips / min).
  # Phase 156 (owner 12-18: 'verified, turn it on'): ON with PREFADE 60 (the verified effect), and controlsd's
  # LANE_CENTER_I_CAP_WIDEN / LANE_CENTER_I_TRANSFER off, so controlsd stays exactly HEAD (the chained check's
  # 0-violation configuration; t216 cf216b row '(1) wire only').
  MDPS_ZERO_COMP = True
  MDPS_ZERO_COMP_MAX_DEG = 1.5
  MDPS_ZERO_COMP_HYST_DEG = 0.07       # a step back toward 0
  MDPS_ZERO_COMP_HYST_OUT_DEG = 0.10   # review r1: a step away from 0 (one full grid step; b ~ 0: no 0.1 shift for 0.07)
  MDPS_ZERO_COMP_UP_DPS = 1.0          # 0.1 deg per MDPS_ZERO_COMP_STEP_FRAMES
  MDPS_ZERO_COMP_STEP_FRAMES = 10
  MDPS_ZERO_COMP_DOWN_DEG = 0.1        # per frame in the pre-fade band (MDPS_ZERO_COMP_PREFADE_NM .. HAND_NM)
  # (raw |torque|, op's hold torque included. The same number as HAND_ON_NM, but that one is tested on the
  # hold-compensated driver torque: two different thresholds - Phase 165 comment correction)
  MDPS_ZERO_COMP_HAND_NM = 60.0        # raw: at and above it the shift a hand does not allow comes off at once
  MDPS_ZERO_COMP_PREFADE_NM = 60.0     # Phase 156: = HAND_NM (no pre-fade; review r1 offered 35 = fewer gain dips, small effect)
  MDPS_ZERO_COMP_QUIET_FRAMES = 30
  # Phase 158 (t226, report §198): the raw-torque part of the shift's hand test (|tq| >= MDPS_ZERO_COMP_HAND_NM) counts
  # only after this many consecutive frames; until then the shift is held (no step, no take-off, no gain cut). Strict
  # (EPS flag, driver_pressed, >= FAST_RETURN_NM steady) stays instant. 45-65 % of raw >= 60 frames near the lane edge are
  # no hand (3-4 frame wheel-motion spikes). Kill: 0 (or 1) = Phase 156 exactly.
  MDPS_ZERO_COMP_HAND_DEBOUNCE = 5
  # Phase 184 (report §214): one place for the climb back after a gain cut of either post-step - the zero-offset shift's
  # (mzc_gain_cap, Phase 156) and the trend catch-up step's (cc_gain_cap, Phase 162), both 0.04 / frame. Both steps and
  # both climb-backs still run exactly as in the base build (6629c4257b); carcontroller._post_cut_rise only lifts the
  # message gain that comes out of them, on a frame with no hand by any test of the chain (no EPS flag, no driver_pressed,
  # raw |torque| below MDPS_ZERO_COMP_HAND_NM / PREFADE_NM / CMD_CATCHUP_SOFT_NM / HARD_NM / FAST_RETURN_NM, i.e. < 60 Nm,
  # STEERING_ANGLE_2 present) from the POST_STEP_CUT_QUIET_FRAMES-th such frame in a row, while one of the two climb-backs
  # is engaged, no hold freeze and no rain: toward the gain the two steps received (the controller's gain), at most this
  # much per frame above the gain sent last frame. Every hand frame - so every strict frame - carries the base build's
  # message exactly. The two angle steps after it (Phase 183 avoidance add, Phase 182 pre-turn removal) lower the gain on
  # a hand frame their window cannot clear and climb back at the 37a rise cap: on the same frames (_post_cut_up) that climb
  # ends at once too, never above the gain they received. Kill: 0.0 = 6629c4257b exactly (with 182 / 183 off).
  POST_STEP_CUT_RISE = 1.0
  # Phase 184: frames in a row with no hand by any test before the lift acts (1 = from the first one). A hand that comes
  # and goes (raw torque around 60 Nm, a re-grab a few frames after a spike) then keeps the base's climb, instead of a
  # message gain that flips between the base's and the full gain; 3 frames = the gateway's delay to the MDPS (0xCB).
  POST_STEP_CUT_QUIET_FRAMES = 3
  # Phase 213 (report 238): the zero-offset shift's gain cut reaches the message only through hard frames. The shift's
  # hand test (raw |torque| >= MDPS_ZERO_COMP_HAND_NM for MDPS_ZERO_COMP_HAND_DEBOUNCE frames, no press flag needed) is
  # met by a road ripple with nobody on the wheel as much as by a light hand; with a learned offset of several 0.1 deg
  # the shift it does not allow cannot leave the bus in one frame (the panda window is one 0.1 step a frame from
  # 91 km/h), so the message gain went to 0 and climbed back at 0.04 a frame - steering force lost with no press flag
  # (road, one drive with an offset of -0.67 deg: 15 such cuts with a quiet torque record around them, 4 to 0.000, at
  # 50-102 km/h; the capacitive hands label, read for this count only, is off for the whole second around 11 of them,
  # all at 50-76 km/h, 2 to 0.000 - the two at 101-102 km/h had a hand on the wheel or brushing it).
  # carcontroller._zero_cut_hard_only, right after the Phase 184 lift and with its contract: the shift, the catch-up
  # step and both climb-backs run exactly as before (their state is unchanged in every frame, the bus angle too); a hard
  # frame - EPS flag, driver_pressed, raw |torque| >= MDPS_ZERO_CUT_HARD_NM, no STEERING_ANGLE_2 - sends the message of
  # the build with the switch off, as does a frame on which the catch-up step lowered the gain itself, a hold-freeze
  # frame and a rain frame; every other frame sends the gain the message would have if only those frames had lowered
  # it (the controller's gain, or the 0.04 / frame climb from the gain of the last such frame). MDPS_ZERO_CUT_HARD_NM is
  # not above CMD_CATCHUP_HARD_NM (the catch-up step's own hard line), so below FAST_RETURN_NM: every strict frame is a
  # hard frame. What it costs: a real hand of 60 to under MDPS_ZERO_CUT_HARD_NM with no press flag that the shift moves
  # the bus against meets the full gain while the window takes the shift off (at most |shift| / window frames: 7 frames
  # for 0.7 deg from 91 km/h, the excess falling 0.1 deg a frame) where it met a gain near 0 for those frames and a
  # 0.04 / frame climb after them. That is the Phase 155 review rule for every frame from 60 Nm (force never above the
  # wire without the shift) given up below MDPS_ZERO_CUT_HARD_NM on frames with no press flag while the shift leaves.
  # ON by the owner's decision of 12-24 ("with a light hand resting on the wheel the car should hold more, not less";
  # "switch 213 on and ship it"): that decision replaced the Phase 155 rule below MDPS_ZERO_CUT_HARD_NM for frames
  # with no press flag; rule 1 on strict frames (EPS flag, driver_pressed, raw torque >= FAST_RETURN_NM) is unchanged -
  # every one of them sends the message of the build with the switch off. The older tests that pin the replaced rule
  # on frames that are not strict, or a digest of a build that kept it, hold the switch off with the fixture
  # _before_phase213 (phase_tests/conftest.py); phase_tests/test_phase213.py pins the rule as shipped. What the owner
  # was told: with the hands label as the judge (evaluation only) the hands-off benefit is small - one drive with a
  # large offset, 11 cuts with nobody on the wheel, all at 50-76 km/h, of which the step removes 4 and shortens the
  # rest (72 rows to 41); none at 90 km/h and above - and 34 of the 88 rows it changes there had a light hand on the
  # wheel, which now meets the full gain. A single raw sample of MDPS_ZERO_CUT_HARD_NM or more still lowers the gain.
  # Kill: False = the build before exactly (the step is not called, no state is made).
  MDPS_ZERO_CUT_HARD_ONLY = True
  MDPS_ZERO_CUT_HARD_NM = 115.0
  # Phase 220 (report §245): the way back after the car's own factory LFA. When cruise comes on where the car offers HDA, the
  # car switches its factory LFA on; for 0.2-0.3 s its ADAS controller steers with its own request, our gain is 0 on purpose
  # (Phase 75e, ACI_HOLD_ZERO_UNRELAYED) and our pulse switches it off. Our gain then climbed by 0.004 a frame: 0.5-2.2 s
  # until 0.8 (9 of the 38 cruise-on edges of two drives of 12-25; the same since Phase 75). Now the message gain climbs by
  # LFA_RETURN_RISE a frame, at most to the gain sent before, on frames without a hand (no flag, raw < LFA_RETURN_HAND_NM),
  # without a blinker and not in rain, for LFA_RETURN_MAX_FRAMES at most. The controller's own chain is untouched: on a hand
  # frame the message is the build's before in that frame. Kill: LFA_RETURN_RISE = 0.0.
  LFA_RETURN_RISE = 0.02
  LFA_RETURN_HAND_NM = 115.0
  LFA_RETURN_MAX_FRAMES = 300
  # Phase 207 (report 233, log only): carStateSP.mdpsZeroFlags bit 5 = one of the three aftermath caps (Phase 121
  # ANGLE_PASSIVE_EARLY_AFTER_FRAMES, Phase 140 VM_REJECT_AFTER_FRAMES, Phase 124 LOW_SPEED_GRIP_AFTER_FRAMES) holds the
  # message gain below the gain that entered them this frame: the cut to 0 on a strict hand frame inside the 3 s window
  # and its climb back at ACIGAIN_RATE_UP_CAP_V[0] a frame, which the Phase 205 gain stages show as a fall of the first
  # stage with no cause bit (road f5, 684.05 s: one frame of -140 Nm with nobody on the wheel). Changes no message.
  # Kill: False = the flags and the controller state of the build before.
  AFTERMATH_CUT_LOG = True
  # Phase 214 (report 239, log only): a hand confidence with memory and the gain one authority law driven by it would
  # send, recorded next to the gain really sent (carStateSP.handConfidence / handShadowGain / handTorqueEma /
  # handHoldGain; carcontroller _hand_conf_step). No message and no other controller state changes. Per 10 ms frame:
  #   ema += (raw column torque - ema) / HAND_CONF_EMA_FRAMES
  #   evidence = clip((|ema| - HAND_CONF_LO_NM) / (HAND_CONF_HI_NM - HAND_CONF_LO_NM), 0, 1) on a strict frame (EPS press
  #              flag, driver_pressed, raw |torque| >= FAST_RETURN_NM), 0 on every other frame: torque below the strict
  #              threshold never raises the confidence (owner, 12-24: a light resting hand is to hold more, not less)
  #   memory  += evidence - memory / HAND_CONF_MEM_TAU             (how long a hand has been there)
  #   decay    = HAND_CONF_DECAY_FAST + (HAND_CONF_DECAY_SLOW - HAND_CONF_DECAY_FAST) x min(1, memory / HAND_CONF_MEM_FULL),
  #              and HAND_CONF_DECAY_FAST once |ema| has been below HAND_CONF_QUIET_NM for HAND_CONF_QUIET_FRAMES frames
  #   confidence = max(evidence, confidence - decay)               (up at once; down slowly after a long hand, fast
  #                                                                 after a short pulse)
  #   shadow gain = min(the gain sent, 1 - confidence)             (never above the gain sent: rule 1 holds by itself)
  # The confidence is 0, and the shadow gain is the gain sent, on every frame with no strict frame in the last
  # 1 / HAND_CONF_DECAY_SLOW = 100 frames.
  # handHoldGain, the second shadow ("hold more under a light hand"). What holds the gain of a light resting hand
  # (60-119 Nm, no press) down today is not a law acting on that torque: 96 % of those rows stand within a second of
  # a strict frame, and the gain is on its climb back from that frame's cut (report 239). So: on a strict frame the gain
  # sent (rule 1 holds by itself); on a sending frame within HAND_CONF_HOLD_AFTER_FRAMES of one,
  # max(gain sent, min(level x (1 - confidence), last hold gain + HAND_CONF_HOLD_RISE)), level = the largest gain sent
  # in the last HAND_CONF_HOLD_BLOCKS blocks of HAND_CONF_HOLD_BLOCK_FRAMES frames (2.5-3 s; the car's own recent
  # level); after that back to the gain sent by HAND_CONF_HOLD_RISE a frame (0 and a fresh level on a frame that does
  # not send). After a strict
  # frame the gain comes back at once toward the recent level unless the confidence says a firm hand was just there.
  # What it costs (gain against the hand between strict frames, reversals) is read in the same table.
  # Constants from the offline study (six drives through replay_cc.py; the band moved from 100-200 to 120-220 Nm and
  # the evidence tied to strict frames for the owner's decision).
  # Kill: False = no state (the controller has no hand_log), the four fields read 0.
  HAND_CONF_LOG = True
  HAND_CONF_EMA_FRAMES = 3.0           # low-pass of the raw torque (a third of the new sample a frame)
  HAND_CONF_LO_NM = 120.0              # the band's start = the strict threshold (FAST_RETURN_NM)
  HAND_CONF_HI_NM = 220.0              # full confidence
  HAND_CONF_DECAY_FAST = 0.12          # per frame after a short pulse (9 frames from 1 to 0)
  HAND_CONF_DECAY_SLOW = 0.01          # per frame after a long hand (1 s from 1 to 0)
  HAND_CONF_MEM_TAU = 100.0            # frames: the memory's leak
  HAND_CONF_MEM_FULL = 30.0            # memory at which the decay is the slow one (0.3 s of full evidence)
  HAND_CONF_QUIET_NM = 40.0            # |ema| below it ...
  HAND_CONF_QUIET_FRAMES = 12          # ... for this many frames: the fast decay whatever the memory
  HAND_CONF_HOLD_BLOCK_FRAMES = 50     # handHoldGain: the level is the largest gain sent over ...
  HAND_CONF_HOLD_BLOCKS = 6            # ... this many blocks of that many frames (the current one included)
  HAND_CONF_HOLD_RISE = 0.04           # ... and it rises by this much a frame at most
  HAND_CONF_HOLD_AFTER_FRAMES = 100    # ... on the frames within this many of a strict frame (the confidence's memory)
  # Phase 201 (reports 224 / 226): the avoidance add (Phase 183 / 189: the lane share on the bus) leads the wheel by no
  # more than a hand frame can take back. On a hand frame (every strict frame) the two angle steps bring the angle sent
  # into the range between the build's angle and the wheel at once, inside the panda window from the angle sent last (the
  # governor's step d in 0.1 deg: 12 at 30 km/h, 5 at 50, 4 at 57-60, 3 at 62-71, 2 from 71.7, 1 from 90.9); where the
  # window is too small the gain goes to 0 across the wheel. A single frame of raw torque >= 120 Nm from the road did that
  # with no hand (drive f4 of 12-22, 1004.80 s, 70 km/h: the add stood 0.2 deg beyond STEERING_ANGLE_2 - Phase 190 allows
  # 0.3 -, the wheel went 0.2 deg more in the frame of the pulse, the window was 0.3: gain 0, the wheel then ran 3.3 deg
  # in 0.2 s; the pre-turn removal was 0 there). Now, on frames without a hand, the add stands at most
  # clip(d - POST_STEP_BEYOND_MARGIN, POST_STEP_BEYOND_MIN, LANE_AVOID_OFF_WIRE_AHEAD) steps beyond the range between
  # the incoming angle and the wheel (both angle frames): 3 / 2 / 1 / 1 steps for d >= 5 / 4 / 3 / <= 2 (up to Phase
  # 190's LANE_AVOID_OFF_WIRE_AHEAD while the pre-turn removal stands the other way, see POST_STEP_BEYOND_SUM). A limit
  # on the lead, not on the size: an add the wheel has followed needs none. The pre-turn removal (Phase 182) is NOT
  # limited: that step runs as without this phase in every state (the corner pre-turn stays off the bus), so its own
  # lead is what it was.
  # POST_STEP_BEYOND_SUM: where the removal's shift stands the other way than the add, holding the add back
  # alone would leave the angle sent farther beyond the wheel on the removal's side than without the limit (80 km/h,
  # the removal of 0.8 deg and a share the other way, a pulse of 125 Nm: gain 0 where the build before keeps its gain;
  # test_phase201); there the add keeps Phase 190's lead on its own side as far as both shifts together stay within
  # the lead on that side. False: the add is limited on its own in every state. As shipped the angle sent is never left
  # farther beyond the range than without the limit or than the lead (same state, same inputs: 0 of the frames without
  # a hand in the drives of test_phase201; with POST_STEP_BEYOND_SUM off about a tenth of them at 70 km/h and above).
  # POST_STEP_BEYOND_SUM is measured on test drives only: on the road the two stand on opposite sides on 25 frames of
  # drive f4, and the switch changes no message there.
  # Drive f4 through this version: 375 of 162,198 frames differ from the build before with Phase 202 off (386 with it
  # on, as shipped), the cut of 1004.80 s is gone, the add on the bus is 93 % of before (sum of steps), the removal is
  # the same on every frame.
  # What it covers: a lead of the add alone (f4 1004.80 s). Replay of the 45 earlier drives: of the torque onsets that
  # find the gain cut, 72 of 80 stay (road shocks: 41 of 45). Most of those come with the removal's own lead (3 to 10
  # steps standing on the bus at the onset), which nothing limits: the open item of this phase.
  # MARGIN 2: what the wheel and the build's own angle move in the frame of the pulse (that drive, 865 first hand frames:
  # the wheel-side end of the range moved 0 steps in 64 %, 1 in 19 %, 2 in 10 %, more in 7 %); the frames of 1004.80 s are
  # still cut with margin 0 or 1 and not with 2 (test_phase201). MIN 1: with lead 0 the bus is parked exactly on a
  # sensor's value and follows that sensor frame by frame; one step is kept at any speed, so from 71.7 km/h the lead is
  # the window less 1 (d 2) and from 90.9 the whole window (d 1) - the margin is not kept there.
  # POST_STEP_BEYOND_RISE_FRAMES: d follows the raw speed, so the lead of the frame changes at 46.14 / 50.00 / 54.56 /
  # 61.29 km/h (and 71.67 with MIN 0) and toggled there with the speed noise. The lead used falls at once and rises by
  # one step only after this many frames in a row above it (0: the lead of the frame). On the frame the step first falls
  # the add still stands at the old lead: the frames of 1004.80 s with d 4, 4, 3 are still cut (test_phase201).
  # Hand frames run exactly as before. Kill: POST_STEP_BEYOND_LIMIT = False (= 49635d9d2f's message and controller state;
  # the held lead's two attributes are then never written).
  POST_STEP_BEYOND_LIMIT  = True
  POST_STEP_BEYOND_MARGIN = 2      # 0.1 deg steps of the window kept free for the wheel's and the build's own move
  POST_STEP_BEYOND_MIN    = 1      # 0.1 deg steps of lead allowed whatever the window (0: none where d <= MARGIN)
  POST_STEP_BEYOND_RISE_FRAMES = 50   # frames in a row above the lead held before it rises one step (0: no hold)
  POST_STEP_BEYOND_SUM    = True   # the add keeps Phase 190's lead against a pre-turn removal that stands the other way
  # Phase 202: an angle that stands ON a wheel sensor's value is not across that wheel. On a hand frame the two angle steps
  # put the angle sent into the range between the build's angle and the wheel - which ends exactly on a sensor's value -
  # and where the window cannot get it there they lower the gain with _cc_force_gain: by the force ratio, and to 0 when
  # the angle is on the other side of the wheel than the build's. That side test compared the floats as they arrive:
  # STEERING_ANGLE_2 is CAN count x 0.1 (-24 -> -2.4000000000000004), steeringAngleDeg the same carried by carState as a
  # float32 (-13 -> -1.2999999523162842), the angle sent is count / 10.0 (-2.4) - not the same float for 2026 of the 6001
  # counts within +-300 deg, always the larger one (the float32: 4800 of 6001, either way). So an angle inside the range,
  # exactly on STEERING_ANGLE_2, with no force at all in that sensor's frame, was read as across the wheel for a third of
  # the counts whenever the build's angle was the one farther from 0: gain 0, then the climb back (drive f4 of 12-22:
  # 666.65 s at 77 km/h, a road shock, sent -2.4 on STEERING_ANGLE_2 count -24: gain 0.816 -> 0; 844.03 s, a hand, sent
  # 4.8 on count 48: 0.108 -> 0). Now an angle within POST_STEP_ON_WHEEL_DEG of a sensor's value stands on that wheel:
  # no side cut from that sensor's frame; the force bound (gain x |angle - wheel| not above the build's, both frames) and
  # the other sensor's frame are judged as before. 1e-4 deg: 1000 times below the 0.1 deg step of both sensors and of the
  # message (a wheel that is really across is a whole step across), above a float32's rounding over the signals' whole
  # range (9.8e-5 at 3276.7 deg, 1.2e-5 within 300; a float64's is 6e-14); the force it can let through the wrong way
  # is gain x 1e-4 deg. The angle sent is never changed.
  # Kill: POST_STEP_ON_WHEEL = False (= the message and controller state without this phase, Phase 201 on or off).
  # POST_STEP_ON_WHEEL_CATCHUP: the same for the trend catch-up step's calls (Phase 162). Off: the comparison build
  # 6629c4257b has that step with the old test, so a kept gain there is a strict frame above that build (the owner's
  # rule 1). While it is off that step still reads an angle on a sensor's value as across the wheel (gain 0): not seen
  # on drive f4, seen on test drives at 105 km/h. Tested by direct call and on one test drive, no replay of road
  # drives with it on - switched on only with the owner's decision. It needs POST_STEP_ON_WHEEL.
  POST_STEP_ON_WHEEL         = True
  POST_STEP_ON_WHEEL_CATCHUP = False
  POST_STEP_ON_WHEEL_DEG     = 1e-4
  # Phase 203: no pull away from the request under a hand. Drive f4 of 12-22, 648.2 - 649.1 s of the archive (49 km/h):
  # the driver swerved and unwound the wheel at 40 - 90 deg/s. The anchor hold ended by its torque-only test at the torque
  # zero crossing of the reversal, the internal request was left at +17.7 deg, the wheel-outrun passive ended 13 frames
  # later and the governor headed for that stale value at its full rate: the bus angle went +8.0 -> +14.2 deg while the
  # wheel went +7.8 -> -1.1 and the upper request stood at -13 .. -16, the gain re-ramped 0.012 / frame to 0.156 - gain x
  # (bus - wheel) reached 2.36 deg AGAINST the driver's motion and against the car's own request; then, under the press,
  # the request was anchored on the wheel while the bus angle needed 60 frames to come back to it (press-floor gain x
  # 16 deg).
  # The last step on the message (carcontroller.py _pull_away_cut), on the GAIN only. Two conditions, both needed:
  #  - armed: the EPS press flag or driver_pressed, or a wheel-outrun passive frame, on this frame or within the last
  #    PULL_AWAY_CUT_ARM_FRAMES frames (raw torque alone - a road shock with no press in that time - never arms it);
  #  - a hand frame of the chain's own test (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM: every strict
  #    frame) on this frame or within the last PULL_AWAY_CUT_BRIDGE_FRAMES frames. The bridge carries the step over the
  #    torque zero crossing of a reversal: in that event the flags are off for 34 frames and the raw torque is under
  #    FAST_RETURN_NM for 11 and for 8 frames in a row while it changes sign.
  # Not in rain: while the rain weight is up (RAIN_CLIMB_MIN_W or more) or the Phase 133 limit is on, no cut starts and
  # the message is the chain's. On a wet road every frame's rise of the gain stays within the rain rise cap (Phase 133),
  # and that cap is the rate the chain's own gain climbs at - so a cap of this step, once under the chain's gain, never
  # catches up with it after a let-go: drive e4, 2275.0 s (49 km/h, rain), 49 frames under the chain's gain with nobody
  # on the wheel and the bus angle on the request's side, 0.372 deg s of pull toward the request taken away. The pull
  # away from the request under a hand is therefore NOT removed on a wet road (as before this phase).
  # On a dry road the gain is 0 on a frame where the chain's own bus angle (before the avoidance share and the pre-turn
  # removal) AND the angle sent both stand PULL_AWAY_CUT_DEG_C x 0.1 deg or more from the wheel, on one side of it, in both angle
  # frames (0.1 deg counts), and (A) the upper request is PULL_AWAY_CUT_DEG_C counts or more on the other side of the
  # wheel in both frames, or (B) the request is anchored on the wheel (heavy_grip_anchor and its hold).
  # A hand frame by the raw torque alone is not proof of a hand: a freed wheel's column torque can ring at that size (the
  # capacitive sensor read hands-off with 127 / -355 / 196 Nm within 20 frames at 1004.8 s of that drive). So test (B) in
  # the anchor's hold, without a press flag on the frame, does not cut where the upper request is on the bus angle's side
  # of the wheel in a frame (a let-go in a bend, the freed wheel running away from an angle that pulls it toward the
  # request: drive bb, 697 s, 38 km/h, where half of that pull was lost for 0.16 s). "A hand" here is therefore: a press
  # flag, or raw torque at FAST_RETURN_NM or more, within the bridge - not a proof that somebody holds the wheel.
  # The way back after a cut is one rule on the quantity the wheel feels, gain x D (D: the larger of |angle sent - wheel|
  # over the two angle frames, in 0.1 deg counts, 1 at least), with no test of a hand, a flag or the side the angle is on
  # - none of those signals can tell a hand from a ringing freed wheel, and every boundary between "at once" and "capped"
  # was a place where the gain jumped with the bus angle far from the wheel (the controller on prescribed wheels: gain 0
  # -> 0.324 past the bridge with the angle 5.2 deg beyond the wheel away from the request, 1.6 gain x deg in a frame and
  # 0 again two frames later; 1.4 - 1.7 gain x deg at each edge of a flickering press flag). The step keeps a cap on the
  # message gain; each frame the cap rises by the largest step on the 0.004 grid that
  #  - adds PULL_AWAY_CUT_FORCE_STEP_C to gain x D at most (step x D), and
  #  - is PULL_AWAY_CUT_GAIN_STEP at most (the chain's own rate at a let-go handover, MATCH_HANDOVER_RATE);
  # never above the chain's gain. One floor under that step, the chain's own 37a rise cap of the speed - only on a frame
  # where the angle sent pulls toward the request (the upper request on the angle's side of the wheel in both angle
  # frames, the angle sent less than PULL_AWAY_CUT_DEG_C counts beyond the request, and the frame not one of test (A) /
  # (B)'s geometry): a wheel let go is pulled back as fast as without the step. On every other frame the floor is one 0.004 step: with the rise cap as the floor there, a cut that ended with
  # the bus angle still far beyond the wheel (the arming or the bridge ran out, the wheel came within a degree of the
  # request or passed it) gave 0.04 x 15 .. 19 deg = 0.6 - 0.9 gain x deg a frame away from the request under a hand (a prescribed
  # wheel at 50 and 60 km/h); now 0.2 there. Rain beginning while a cap is in force: nothing is cut any more and the way
  # back that is on rises by the rain rise cap at most, to the chain's gain. With the angle sent near the wheel the
  # chain's gain is back within a few frames (1188.9 s of
  # that drive: 0.120 a frame, five frames under the chain's 0.476 .. 0.604); with it far from the wheel the gain comes
  # back gradually, toward the request or away from it, inside the bridge or past it. Past the bridge nothing is cut any
  # more (no hand frame for more than PULL_AWAY_CUT_BRIDGE_FRAMES): only a way back that is on goes on.
  # The force step counts what the gain's rise adds, not what the angle's own motion adds at the gain already sent (that
  # gain is not above the chain's, so the build without the step makes at least that rise on the same frame): with the
  # motion counted, a bus angle running ahead of a freed wheel toward the request held the gain at the rise cap for 12
  # frames at 1188.9 s.
  # PULL_AWAY_CUT_FORCE_STEP_C = 2 (0.2 gain x deg a frame), chosen from 0.5 / 1 / 2 by replay and by let-goes on a
  # prescribed wheel: with 2 a wheel held 10 deg tighter than the request and let go at 100 km/h with its torque ringing
  # has the chain's gain again 4 frames after the last cut frame, before it passes the request - 0.000 and 0.001 of 1.1 and
  # 1.5 gain x deg x s of pull toward the request taken away (with 1: 0.03 and 0.30; with 0.5: 0.37 and 0.74; these
  # three before the gain step was added). The same let-go at 40 km/h: 0.06 of 1.07.
  # NOT covered: a reversal whose torque stays under FAST_RETURN_NM with no flag for more than the bridge (434.3 - 434.7 s
  # of that drive, 79 km/h: 36 frames, gain x (bus - wheel) 1.44 deg, 0.34 deg s, sent as without the step - a cut held
  # past the bridge would also put the gain to 0 for 11 - 27 frames with nobody on a wheel let go from a tighter hold at
  # 100 - 120 km/h, and what the freed wheel does without the trailing bus angle is not measured). A hand frame only
  # every N frames (N of 22 or more) gives 0 for 21 frames, then N - 21 frames of the way back and 0 again at the next
  # hand frame: a ripple. Each of those frames adds one force step at most through the gain's rise, so with N of 22 or
  # 23 the ripple is two force steps at most (0.4 gain x deg, plus the angle's own motion). With a longer period it is
  # NOT bounded by that: the gain climbs on for N - 21 frames, up to the chain's gain (on prescribed wheels with N of 26
  # - 40, at 80 and 120 km/h, the drop at the next hand frame was 0.8 - 3.8 gain x deg, the chain's own level).
  # The bound of the way back: the gain's rise adds PULL_AWAY_CUT_FORCE_STEP_C to gain x D at most, counted in the 0.1
  # deg counts of the angle sent and the two sensors as the controller has them (in logged sensor values: 0.2 gain x deg
  # plus rounding, up to 0.006). Above that only: toward the request by the chain's own rise cap (0.04 a frame up to 60
  # km/h) with the angle sent more than 5 deg from the wheel - what the build without the step does on every re-ramp;
  # and by the one grid step with the angle more than 50 deg from the wheel. The gain's own rise on the way back is up
  # to PULL_AWAY_CUT_GAIN_STEP a frame, above the 37a rise cap.
  # The bus angle and every state of the chain are untouched, so neither the gain nor gain x |bus - wheel| is above the
  # message without it on any frame. The avoidance share and the pre-turn removal standing beyond the wheel on their
  # own are never cut (the chain's own angle must be there too), a let-go in a curve with the bus angle on the
  # request's side of the wheel (that drive, 977 s) is sent as before, and so is a bus angle beyond the wheel with the
  # request less than a degree across it (that drive, 248.40 s: 0.4 deg across, the chain's gain 1.000).
  # Replay of two drives through the controller, switch on against off (the bus angle differs on 0 frames, the gain is
  # above on 0): f4 - gain lower on 974 of 67237 active frames (891 at 0, 83 on the way back; 394 with a press flag, 375
  # with raw torque >= 120 Nm only, 205 inside the bridge with no hand on that frame, 0 past it); the 648 s event's gain
  # x degrees against the driver: peak 2.36 -> 0.06, integral 0.654 -> 0.001 deg s; gain x degrees toward the request
  # taken away on frames without a press flag 0.011 deg s. f1 of 12-22 - 278 of 83017 (234 at 0, 44; 113 / 116 / 49 /
  # 0), 0.029 deg s. On the frames of the way back the gain's rise adds 0.20 gain x deg at most on f4 and on f1 (f1
  # 471.2 s, the bus angle 5 deg from the wheel and beyond a request 0.4 deg from it: the force step, no longer the
  # rise cap's 0.04 x 5.4 deg), the gain rises by 0.120 at most; gain x D with the angle's motion rises by 0.38 at most
  # (1188.9 s, where the build without the step rises by 0.33) and 0.25; the build without the step makes one-frame
  # rises up to 1.30 and 1.46 on these drives. Neither drive has a frame in rain.
  # Log: carStateSP.mdpsZeroFlags bit 4.
  # Kill: PULL_AWAY_CUT = False (= the message and controller state without this phase).
  PULL_AWAY_CUT            = True
  PULL_AWAY_CUT_DEG_C      = 10     # 0.1 deg steps both angles stand from the wheel, and the request across it in (A) (both angle frames)
  PULL_AWAY_CUT_ARM_FRAMES = 200    # frames after the last press frame / wheel-outrun passive frame the step stays armed (2 s)
  PULL_AWAY_CUT_BRIDGE_FRAMES = 20  # frames after the last hand frame (EPS flag, driver_pressed, raw >= FAST_RETURN_NM) a hand counts as there
  PULL_AWAY_CUT_FORCE_STEP_C = 2.0  # the way back: what the gain's rise may add a frame to gain x (0.1 deg steps the angle sent stands from the wheel)
  PULL_AWAY_CUT_GAIN_STEP  = 0.12   # the way back: the gain itself may rise by this a frame (MATCH_HANDOVER_RATE)
  # Phase 217 (report §242; owner's decisions of 12-25: "like the factory LFA, do not take it all the way to 0; keep a
  # similar level", and "check how low the factory fell at the minimum in each case and set the floor about there"):
  # THE PRESS FLOOR - AN EXCEPTION TO RULE 1. Under a press the build sent gain 0 with the bus angle riding the wheel
  # (or the wheel-outrun passive frame): a free wheel, and after a let-go in a bend the wheel could unwind through the
  # request before the gain came back (f4 982.5 s, f7 710.7 s, f5 447.7 s). The factory LFA has no free-wheel phase.
  # The last step on the message: within PRESS_FLOOR_ARM_FRAMES of a press frame (EPS flag, driver_pressed), a frame
  # whose gain is below the floor goes out active with the floor gain and a bus angle that leans from the wheel toward
  # the request - between each wheel angle and the request, never past either - by at most F / gain degrees and the
  # lean limit over speed. The chain above runs as with the switch off; the press thresholds 350 / 280 / 5 and the
  # flags are not read differently; the hands-on-detection value is not read.
  # Levels: the factory LFA steering alone on the 4 capture drives (frames with the factory system active for 0.5 s
  # either side, no blinker within 3 s, 30 km/h up; 9,063 press-flag frames, 71 press episodes). Lowest sustained gain
  # (1st percentile of frames; the minimum in brackets) under the flag by raw torque: below 300 Nm 0.040 (0.032),
  # 300-400 Nm 0.032 (0.024), 400-500 Nm 0.012 (0), 500-700 Nm 0 (36 % of frames at 0), from 700 Nm 0 (94 %); the
  # lowest per-episode minimum of the 58 episodes that stay below 500 Nm is 0.024 (5th percentile 0.031). After the
  # flag ends: 0-0.5 s 1st percentile 0.075, minimum 0.056 (per-episode minimum 0.057); 0.5-2 s 0.108 / 0.056
  # (per-episode 0.104). Gain x |bus - wheel| at those low gains (frames at or below the 5th percentile): press below
  # 500 Nm median 0.06, in a bend (wheel 5-20 deg) 0.15, near straight 0.38; after the release 0.32; all frames 0-0.5 s
  # after a release median 0.72. |bus - wheel| under the flag: median 6.3 / 2.2 / 1.9 deg at 30-60 / 60-90 / 90+ km/h.
  # Floor under a press-bound frame (flag, driver_pressed, raw >= RAW_PRESS_NM): 0.032 up to 400 Nm, 0.012 from 500 Nm
  # (the factory is at 0 there; the owner's "never 0" keeps three steps of the gain's grid). After the press: 0.056,
  # rising to 0.104 by 0.5 s; the context ends PRESS_FLOOR_ARM_FRAMES after the last press frame and the floor then
  # goes down by PRESS_FLOOR_RISE a frame.
  # Bounds on every press-bound frame (pinned in test_phase217.py): gain <= max(the build's, 0.032), gain x |bus -
  # wheel| <= max(the build's, PRESS_FLOOR_F_PRESS) on both wheel angles, the bus never across a wheel from the request.
  # Not: blinker / lane change and PRESS_FLOOR_BLINKER_FRAMES after, below PRESS_FLOOR_MIN_KPH, wheel beyond
  # PRESS_FLOOR_MAX_WHEEL_DEG, rain (the rain rules allow no more authority than dry and limit every climb: the build's
  # message there), every lat-inactive frame (parking, low-speed grip, scenario gate, reverse, camera fault, VM reject,
  # grant wait, and the angle latch - its frame is a lat-inactive frame), a Phase 172 passive frame.
  # Log: no bit of its own - gainStageSent above gainStageLast (nothing else raises the gain after the last steps).
  # Kill: PRESS_FLOOR = False (= the message and controller state without this phase).
  PRESS_FLOOR                  = True
  # Phase 218 (report §243; owner's decision of 12-25): like the factory, the floor under a press goes on down to 0 -
  # 0.012 at 500 Nm, 0 from 700 Nm (factory: 36 % of the frames at 0 and a median of 0.008 at 500-700 Nm, 94 % at 0 from
  # 700 Nm). Where the floor is 0 the step sends the build's own message (the free wheel of the build before Phase 217);
  # after the press the release floor starts from there. Kill: PRESS_FLOOR_NM_BP = [400.0, 500.0] and
  # PRESS_FLOOR_V = [0.032, 0.012] (= the build before).
  PRESS_FLOOR_NM_BP            = [400.0, 500.0, 700.0]   # raw |torque| of a press-bound frame
  PRESS_FLOOR_V                = [0.032, 0.012, 0.0]     # the floor there (factory: 1st percentile 300-400 / 400-500 Nm, 0 from 700 Nm)
  PRESS_FLOOR_RELEASE_FRAMES_BP = [0, 50]         # frames since the last press frame
  PRESS_FLOOR_RELEASE_V        = [0.056, 0.104]   # the floor there (factory: lowest 0-0.5 s / lowest per episode 0.5-2 s)
  PRESS_FLOOR_RISE             = 0.012            # the floor's step a frame (factory: its rise after a release)
  PRESS_FLOOR_F_PRESS          = 0.15             # gain x deg on a press-bound frame (factory at its low gains, in a bend)
  PRESS_FLOOR_F_RELEASE        = 0.32             # ... the lean after the press (factory at its low gains after a release)
  PRESS_FLOOR_F_HOLD           = 0.72             # ... a bus angle that stays while the wheel leaves it (factory median 0-0.5 s)
  PRESS_FLOOR_LEAN_KPH_BP      = [60.0, 90.0]
  PRESS_FLOOR_LEAN_DEG_V       = [5.0, 2.0]       # the lean's limit in degrees (factory |bus - wheel| median 6.3 / 2.2 / 1.9)
  PRESS_FLOOR_ARM_FRAMES       = 200              # frames after the last press frame the floor is kept (2 s)
  PRESS_FLOOR_APPROACH_C       = 30               # 0.1 deg steps: how far from its range the bus angle still travels toward it at gain 0
  PRESS_FLOOR_BLINKER_FRAMES   = 300              # frames after a blinker / lane-change frame with no floor (3 s)
  PRESS_FLOOR_MIN_KPH          = 30.0
  PRESS_FLOOR_MAX_WHEEL_DEG    = 40.0
  # Phase 219 (report §244; owner's decision of 12-25: "the floor also in the angle latch"): the press floor on frames
  # that are passive because of the angle latch alone (a hand held the wheel at 40 deg or more, until 0.5 s after it).
  # First drives with the floor: the latch held 38 % / 16 % of the press frames within 40 deg and 13 of 27 let-go's in a
  # bend began in it, with the largest unwinds. Same floor, bounds and exclusions as on every other frame (30 km/h up,
  # wheel within 40 deg, no blinker, no rain); the frame is packed as an ordinary lat-active frame, so no combination of
  # fields is new to the car. The latch itself and its indication are unchanged. Kill: PRESS_FLOOR_LATCH = False.
  PRESS_FLOOR_LATCH            = True
  # Phase 219: no floor without a press. Past the 2 s context the floor started from the build's own last gain when that
  # gain was cut (a 120-180 Nm frame): up to 8 frames of 0.092, 0.080 ... with no press. Only a floor that is on the
  # message goes down past the context. Kill: PRESS_FLOOR_CONTEXT_ONLY = False.
  PRESS_FLOOR_CONTEXT_ONLY     = True
  MDPS_ZERO_FAST_LEARN = True
  MDPS_ZERO_FAST_MIN_KPH = 20.0
  MDPS_ZERO_FAST_MAX_TQ = 120.0
  MDPS_ZERO_FAST_QUIET_FRAMES = 20
  MDPS_ZERO_FAST_MAX_RATE_DPS = 4.5
  MDPS_ZERO_FAST_MAX_ANGLE_DEG = 30.0
  MDPS_ZERO_FAST_MAX_LAT_ACCEL = 1.5
  MDPS_ZERO_FAST_MOTOR_DEG_PER_NM = 0.0515
  MDPS_ZERO_FAST_OFFSET_DEG = 0.03
  MDPS_ZERO_FAST_HOD_GRIP_GATE = True
  MDPS_ZERO_FAST_BIN_DEG = 0.02
  MDPS_ZERO_FAST_UPDATE_SAMPLES = 20
  MDPS_ZERO_FAST_BLOCK_FRAMES = 100
  MDPS_ZERO_FAST_BLOCK_MIN = 30
  MDPS_ZERO_FAST_MIN_BLOCKS = 5
  MDPS_ZERO_FAST_MARGIN_BLOCKS = [5, 10, 20, 30, 60, 120]
  MDPS_ZERO_FAST_MARGIN_DEG = [0.13, 0.08, 0.08, 0.06, 0.055, 0.05]
  MDPS_ZERO_FAST_ACT = True            # A1 (False = all-frame only)
  MDPS_ZERO_FAST_ACT_W_N = (100, 600)
  # Phase 105 (report 140): the car controller tells controlsd that a hand is on the wheel (carStateSP.handFlags):
  # the EPS flag or driver_pressed (HF_PRESS), or the hold-compensated driver torque at or above HAND_ON_NM (HF_TORQUE).
  # Output only: nothing in the car controller reads it. The kill switches are in controlsd.py.
  HAND_ON_NM = 60.0   # hands-off (HOD 0) frames at or above it: 0.08 % (bc) / 0.25 % (bf); see report 140
  # Phase 106 (report 140): the wire may move off the request by CarControlSP.pressFadeDeg (controlsd's lane-term fade
  # while the driver presses), toward the wheel only and within the panda governor; nothing else reads it - the gain
  # and every other path keep the request without the fade. Kill: PRESS_FADE_WIRE = False (controlsd: PRESS_MODEL_ONLY).
  PRESS_FADE_WIRE = True
  # Phase 263 (report 252): the hand-lane gap (controlsd HAND_LANE_GAP, Phase 115) on the bus angle itself. controlsd takes
  # the part of the RAW request beyond the allowed gap; the wire took it off an angle that is already limited and much
  # nearer the wheel, so it ended ON the wheel at full gain (a slip road: request -14 to -65, wire -10.5, wheel -10.5, no
  # hand). And one road shock of 1-3 frames is enough to start it. The last step on the message (_hand_lane_gap_wire)
  # corrects both, only while nobody pushes against the request; everything before it is the build without it:
  #  - ON_WIRE: the bus stands no farther from the wheel than the allowed gap (CarControlSP.handGapCdeg), instead of the
  #    chain's angle minus the part of the raw request.
  #  - RELIEF: the allowed gap opens by OPEN_DPS (up to OPEN_MAX, the gap at which Phase 115 lets go anyway).
  #  - Opposed: the raw torque against the request's side, each frame limited to TQ_CLIP, smoothed (TQ_ALPHA, about 0.1 s),
  #    at or above RELIEF_NM: the build's message at once (at the panda's rate), the opening goes back at CLOSE_DPS. With
  #    the limit it takes a hand of 150 Nm 5 frames, of 80 Nm 14; a shock of up to 4 frames never gets there from rest.
  #    That is the decision only: after it the shift comes off at the panda's rate (12 deg in 0.1 s at 30 km/h, 0.6 s at
  #    72); on a strict frame the gain takes the force off at once. The smoothing starts at the torque of the frame the gap
  #    comes, so the hand that started it opposes from the first frame (a shock there costs 9 frames at most).
  #  - Strict frame (EPS flag, driver_pressed, raw >= STRICT_NM = RAW_PRESS_NM, falling or not) and press floor: gain and
  #    gain x |bus - wheel| not above the build's, in both angle frames. A run of up to SHOCK_FRAMES frames without a flag keeps the angle and lowers the
  #    gain by the force ratio, and the gain is back on the next frame; a longer one goes back to the build's angle.
  #  - Not with a blinker / lane change and BLINKER_FRAMES after, in rain, in the factory-LFA follow band, and not while a
  #    Phase 106 press fade is in pressFadeDeg. HOD is not read.
  # Kill: HAND_LANE_GAP_ON_WIRE = False, HAND_LANE_GAP_RELIEF = False (each alone; both: the build before, bit for bit).
  HAND_LANE_GAP_ON_WIRE        = True
  HAND_LANE_GAP_RELIEF         = True
  HAND_LANE_GAP_STRICT_NM      = 180.0
  HAND_LANE_GAP_RELIEF_NM      = 60.0
  HAND_LANE_GAP_TQ_CLIP        = 150.0
  HAND_LANE_GAP_TQ_ALPHA       = 0.1
  HAND_LANE_GAP_OPEN_DPS       = 30.0
  HAND_LANE_GAP_CLOSE_DPS      = 100.0
  HAND_LANE_GAP_OPEN_MAX       = 30.0
  HAND_LANE_GAP_SHOCK_FRAMES   = 4
  HAND_LANE_GAP_BLINKER_FRAMES = 25
  # Phase 73 (report §101, first solo drive a1). Both apply in the solo profile only.
  # 73a  ROAD STOP IS NOT A PARKING LOT: the lead-less creep signature (10 s under 25 km/h with a dip under 8 km/h) armed
  #      the parking latch at EVERY traffic-light stop as first car, and the latch then held the request passive until
  #      33 km/h for 2 s (the marked-road release needs lane lines, and there are none across the junction): 7 of the 9
  #      latch episodes of a1, 4-6 s unsteered above 15 km/h each, releasing at 33-46 km/h. Up to Phase 71 the factory
  #      LFA covered those launches. Once the car has been on the road (above the latch's exit speed for its sustain
  #      time) the creep signature no longer arms the latch; a real parking signature (wheel >= 270 deg at low speed,
  #      reverse, park, door / belt at standstill) clears that again. Kill: ROAD_STOP_NO_PARKING = False.
  # 73b  ENGAGE TAPER: when a passive state ends the request starts at the wheel and ran to the command at the VM rate -
  #      and the MDPS now follows it at once: a1 had 6.3 / 3.6 / 3.4 deg of wheel in 0.2 s at 42 / 33 / 55 km/h, hands
  #      off. For ENGAGE_TAPER_FRAMES after the request was last anchored to the wheel its rate is capped, from
  #      ENGAGE_TAPER_RATE_DPS[0] rising linearly to [1]. Kill: ENGAGE_TAPER_FRAMES = 0.
  ROAD_STOP_NO_PARKING        = True
  ENGAGE_TAPER_FRAMES         = 150                     # 1.5 s
  ENGAGE_TAPER_RATE_DPS       = [4.0, 30.0]
  # Phase 77: after the driver's own hand held the request on the wheel (grip anchor / angle-passive) the taper starts
  # at 10 deg/s - the wheel is already moving with the driver, and the gain ramp limits the authority anyway
  # (a7: 2.3 deg median gap at release). Kill: ENGAGE_TAPER_DRIVER_START_DPS = 4.0.
  ENGAGE_TAPER_DRIVER_START_DPS = 10.0
  # Phase 92: ENGAGE TAPER TAIL. At the end of the taper the cap went from 30 deg/s to none in one frame: with the
  # request still far away the transmitted angle jumped to the VM / low-speed rate at once (b2 11:27 = 683.9 s of the
  # extract, 7 km/h, request 79 deg away: 30 -> 250 deg/s in one frame, the wire 85 deg ahead of the wheel 0.8 s later).
  # If the cap still binds when the taper ends, it now keeps rising linearly from ENGAGE_TAPER_RATE_DPS[1] towards
  # ENGAGE_TAPER_TAIL_END_DPS (reached after ENGAGE_TAPER_TAIL_FRAMES; = ANGLE_LIMITS.MAX_ANGLE_RATE per frame, the
  # largest step any frame may make) and ends for good on the first frame it does not bind - the request has caught up.
  # A request that had caught up inside the taper gets no tail, so a turn-in that starts later is not slowed (one frame
  # of exception: a turn-in whose first binding frame is the first frame after the taper). The tail also ends on the
  # first step toward straight on the same side and on a debounced steeringPressed (11-30). It only
  # ever lowers a rate, has no speed gate (above 65 km/h the VM rate limit is below the taper's 30 deg/s, so it never
  # starts there), and does not act while the factory-LFA follow band is on (Phase 75g). Kill: ENGAGE_TAPER_TAIL_FRAMES = 0.
  ENGAGE_TAPER_TAIL_FRAMES    = 450                     # slope (500 - 30) / 4.5 s = 104 deg/s per second
  ENGAGE_TAPER_TAIL_END_DPS   = 500.0
  # Phase 75 (report §103, audit of who commands the MDPS), car-controller side.
  # 75a  TX GOVERNOR = THE PANDA'S LIMIT, ONE UNIT INSIDE: the governor allowed int(delta(v) * 10) - 1 CAN units per
  #      frame, the panda int(delta(v - 1 m/s) * 10) + 1 - two units apart, which left 10 deg/s from 67 km/h (panda
  #      30-40; a1: 22 s saturated, the wire up to 17.7 deg behind). From TX_GOVERNOR_MIRROR_MIN_KPH the allowance is
  #      int(delta(v - 1 m/s) * 10) (40 / 30 / 20 / 20 / 10 deg/s at 60 / 70 / 80 / 90 / 100 km/h); below it the old
  #      formula stays (the VM chain binds there and the panda's speed fudge is kept as margin). The wheel-outrun
  #      threshold keeps sitting on the panda's own allowance: margin 2 -> WHEEL_OUTRUN_MARGIN_MIRROR_CAN with the new
  #      formula. Kill: TX_GOVERNOR_MIRROR = False.
  # 75b  HOLD-OFF RETRY WAIT: the wait left from the last pulse kept running after the factory LFA was seen off, so a
  #      new switch-on was answered 1.0-9.5 s late. Icon 0 for LFA_HOLD_OFF_CLEAR_FRAMES clears it - at most
  #      LFA_HOLD_OFF_CLEAR_MAX times per rate window: a car that keeps switching it back on gets the old spacing after
  #      that, so the 8-in-60 s pause comes at most two short waits sooner. An icon that is stale or unknown clears
  #      nothing (the wait is what keeps a pulse off an LFA that is already off). Kill: LFA_HOLD_OFF_CLEAR_FRAMES = 0.
  # 75c  STALE PARKING SIGNATURE: above the latch's exit speed for its sustain time a signature that never armed the
  #      latch is dropped (it armed it at a later stop). Kill: PARKING_STALE_SIGNATURE_CLEAR = False.
  # 75d  FIRST FRAME: a controller that starts with lateral already on anchors the request (and the wire reference) to
  #      the wheel instead of 0 deg and starts the engage taper. Kill: FIRST_FRAME_ANCHOR = False.
  # 75e  GAIN STAYS 0 WHILE NOBODY RECEIVES IT: with the factory LFA active (icon 2), after a run of
  #      ACI_HOLD_ZERO_REJECT_FRAMES frames the panda rejected (0 = never; one or two rejects, e.g. the 38-2 resync
  #      frame, leave the gain alone), and while lateral is not granted, the internal gain is held at 0 (as the
  #      wheel-outrun path does) so it re-ramps under its rate cap once the request is relayed.
  #      Kill: ACI_HOLD_ZERO_UNRELAYED = False.
  #      LATERAL GRANT (CarControlSP.latGranted, absent = True): False with latActive -> passive frames, the request on
  #      the wheel, the engage taper starts when it turns True. Kill: LAT_GRANT_GATE = False.
  # 75f  FAST CONFIRM AFTER A CRUISE EDGE: the car switches the factory LFA on 50-90 ms after cruise is engaged in an
  #      HDA zone. For LFA_HOLD_OFF_FAST_WINDOW_FRAMES after a rising edge of cruiseState.enabled the confirm time is
  #      LFA_HOLD_OFF_FAST_CONFIRM_FRAMES (two 20 Hz icon samples), for one pulse, never in the controller's first
  #      LFA_HOLD_OFF_FAST_GUARD_FRAMES (its first frames are rejected). Kill: LFA_HOLD_OFF_FAST_WINDOW_FRAMES = 0.
  # 75g  FOLLOW BAND IN THE MDPS FRAME: the 72c band is taken around the MDPS's own angle (the one passive frames
  #      carry) and the engage taper is restarted once when a binding band ends. Kill: GW_FOLLOW_MDPS_REF = False /
  #      GW_FOLLOW_EXIT_TAPER = False.
  # 75h  LOW SPEED: the scenario gate re-opens after LOW_SPEED_SCEN_CREEP_EXIT_FRAMES (instead of 1.0 s) when it opens
  #      because the creep zone was left with the blinker off (first-car launches: first steering 16-22 -> 14-15 km/h).
  #      Kill: = LOW_SPEED_SCEN_TO_ACTIVE_FRAMES. Hands-off gain ceiling at least ACIGAIN_LOWSPEED_RAISE_V below
  #      ~33 km/h (was 0.18-0.30 below 20 km/h where the factory LFA sends 0.95; delivery 0.6-0.7 at 10-20 km/h); not
  #      with a blinker; yield breakpoints / floors / rates unchanged. Kill: ACIGAIN_LOWSPEED_RAISE_V = [0.0, 0.0, 0.0].
  # 75i  INDICATION: camera stale / LFA fault count as 'request passive' for the device (PASSIVE_INDICATE_CAM_FAULT);
  #      carStateSP.lateralPausedReason carries the cause in both profiles (carcontroller.py PR_*, telemetry).
  TX_GOVERNOR_MIRROR             = True
  TX_GOVERNOR_MIRROR_MIN_KPH     = 50.0
  WHEEL_OUTRUN_MARGIN_MIRROR_CAN = 1
  LFA_HOLD_OFF_CLEAR_FRAMES      = 20                   # 0.2 s of icon 0 (4 cluster samples)
  LFA_HOLD_OFF_CLEAR_MAX         = 2
  PARKING_STALE_SIGNATURE_CLEAR  = True
  # Phase 76 (route a7 + 14 departures / arrivals, report 105) - parking mode, solo profile. Kill: PARKING_V2 = False.
  #   enter  below 30 km/h for 3 s with a signature: |wheel| >= 300 deg, reverse, park, or no GPS fix yet since start
  #          (one-shot: gone after the first fix or the first release). The creep, door / belt and boot signatures are
  #          dropped - they armed the latch at traffic lights and held it on slow roads.
  #   exit   30 km/h or more for 3 s; or lane lines >= 0.5 with |wheel| < 30 deg at >= 15 km/h for 3 s (was 0.8: median
  #          time on the road until release 27 -> 10 s, no early release in 12 departures); or the driver's cruise
  #          engaged for 1 s at >= 15 km/h with |wheel| < 30 deg and the request within 10 deg of the wheel.
  # Phase 81a (routes a7-a9, report 112): cruise engagement no longer releases. One press turns main and cruise on
  # together on this car and on 3 of 3 departures it came inside the car park: on a9 the release was followed by 26 s
  # of openpilot steering on unmarked ground. Release is by 30 km/h for 3 s or lane lines. Phase 81c: 3 s on the road
  # without a latch spends the 'no GPS fix yet' signature.
  # Phase 170 (D2): the sub-switches of this family were removed - PARKING_V2_GPS_SIGNATURE, PARKING_V2_GPS_CLEAR_ON_ROAD
  # (both shipped True), PARKING_V2_CRUISE_FRAMES (0 since Phase 81a, with its release code) and the kill values 0 of
  # PARKING_V2_GPS_SIG_MAX_M, PARKING_V2_ENGAGE_ROAD_FRAMES and PARKING_V2_ENGAGED_FRAMES. Kills that stay: PARKING_V2 =
  # False (the whole parking mode) and PARKING_V2_STALE_FRAMES = 0 (Phase 116).
  PARKING_V2                   = True
  PARKING_V2_WHEEL_DEG         = 300.0
  PARKING_V2_EXIT_MS           = 30.0 / 3.6
  PARKING_V2_EXIT_FRAMES       = 300
  PARKING_V2_LANE_PROB         = 0.5
  # Phase 101 (report §137, routes b0-b7: the latch held steering off 15-551 s after the driver's engagement on 3 of 3
  # departures from P, and 175-239 s on 4 cold starts where only 'no GPS fix yet' armed it):
  #   101a  'no GPS fix yet' is a parking sign only for the first PARKING_V2_GPS_SIG_MAX_M driven since start; a latch it
  #         armed alone (no P / R / 300 deg) is released once that distance is passed.
  #   101b  the driver's engagement (cruise or MADS switched on) while latched opens a PARKING_V2_ENGAGE_WINDOW_FRAMES
  #         window in which the marked-road release needs PARKING_V2_ENGAGE_ROAD_FRAMES instead of 3 s (same lane >= 0.5,
  #         >= 15 km/h, |wheel| < 30 deg, request within 10 deg). The window outlives a brake cancel.
  PARKING_V2_GPS_SIG_MAX_M         = 300.0
  PARKING_V2_ENGAGE_WINDOW_FRAMES  = 1000   # 10 s
  PARKING_V2_ENGAGE_ROAD_FRAMES    = 30     # 0.3 s
  # Phase 103 (routes bc/bf 12-01, owner video: bc 07:38-07:44 was a queued junction and a rail crossing with no lane
  # lines - 363 s passive after the driver's engagement): a latch the driver has engaged on (cruise or MADS switched on
  # while latched, or up to PARKING_V2_ENGAGE_PRE_FRAMES before it armed) is released by a faint-lane road: lane
  # >= PARKING_V2_ENGAGED_LANE_PROB at PARKING_V2_ENGAGED_MIN_MS-30 km/h, |wheel| < 30 deg, request within 10 deg, for
  # PARKING_V2_ENGAGED_FRAMES. Log emulation: bc 536.7 -> 453 s, bf garage ramp held (lane <= 0.08 at >= 10 km/h),
  # released 211.9 s at the exit (was 214).
  PARKING_V2_ENGAGED_LANE_PROB     = 0.3
  PARKING_V2_ENGAGED_MIN_MS        = 10.0 / 3.6
  PARKING_V2_ENGAGED_FRAMES        = 100    # 1 s
  PARKING_V2_ENGAGE_PRE_FRAMES     = 1000   # 10 s
  # Phase 116 (route c0 12-02, report t167): a stale road latch is released by a straight drive at road speed. A latch
  # armed after the car had been on the road (mid-route / arrival, not a departure) whose wheel has stayed below
  # PARKING_V2_STALE_QUIET_DEG for PARKING_V2_STALE_QUIET_FRAMES is released by PARKING_V2_STALE_FRAMES at
  # >= PARKING_V2_STALE_MIN_MS with |wheel| < 30 deg and the request within 10 deg - no lane condition. c0: a 330 deg
  # turn in a queue (lead 2-5 m) at 07:36:59 armed it with MADS already on; after 6 min stopped the car drove an
  # unmarked road (lane <= 0.38, 20-28 km/h) and steering stayed paused 12.8 s + 5.5 s. Log emulation (b0-bf, c0, c3):
  # c0 released 617.1 s (07:43:24, was 678.9), b2 2544.5 (was 2545.0), no other latch changed; the longest quiet before
  # a 3 s straight >= 20 km/h inside any car park was 19 s. Kill: PARKING_V2_STALE_FRAMES = 0.
  PARKING_V2_STALE_FRAMES          = 300    # 3 s
  PARKING_V2_STALE_MIN_MS          = 20.0 / 3.6
  PARKING_V2_STALE_QUIET_DEG       = 90.0
  PARKING_V2_STALE_QUIET_FRAMES    = 6000   # 60 s
  FIRST_FRAME_ANCHOR             = True
  ACI_HOLD_ZERO_UNRELAYED        = True
  ACI_HOLD_ZERO_REJECT_FRAMES    = 3                    # consecutive rejected frames before the gain is zeroed
  # Phase 138 (audit cc2-2): the camera-fault passives (cam_stale_tripped / FAULT_LFA) anchor the request to the wheel
  # and hold the internal ACI gain at 0 like every other passive, so the resume goes through the 73b taper and the
  # 37a rate cap instead of a 0 -> ~0.7 gain step. Kill: FAULT_PASSIVE_ANCHOR = False.
  FAULT_PASSIVE_ANCHOR           = True
  # Phase 140 (audit cc2-1): the VM-reject passive (Phase 5e, PR_VM_REJECT) anchors the request to the wheel too, so
  # after a slow hands-off unwind it ends once the wheel is inside the lateral-accel envelope and op resumes through the
  # 73b taper (HEAD: apply_angle_last stayed on the old angle, the limiter rejected every frame, the passive never
  # ended). Where that anchor was the only one, hand frames carry message gain 0 while HEAD would still be stuck (no
  # time limit: cleared only by HEAD's own anchor or lat off, carcontroller vmr_head_stuck) and for
  # VM_REJECT_AFTER_FRAMES after that anchor / the passive's exit / the last hand frame, then the gain climbs at the 37a
  # rise cap. Strict frames (gain, gain*|wire-wheel|) never exceed HEAD's (gain 0 in the stuck state).
  # Kill: VM_REJECT_ANCHOR = False.
  VM_REJECT_ANCHOR               = True
  VM_REJECT_AFTER_FRAMES         = 300                  # 3 s, as Phase 121 / 124
  LAT_GRANT_GATE                 = True
  LFA_HOLD_OFF_FAST_CONFIRM_FRAMES = 10                 # 0.1 s
  LFA_HOLD_OFF_FAST_WINDOW_FRAMES  = 150                # 1.5 s after the cruise edge
  LFA_HOLD_OFF_FAST_GUARD_FRAMES   = 50                 # the controller's first 0.5 s
  GW_FOLLOW_MDPS_REF             = True
  GW_FOLLOW_EXIT_TAPER           = True
  # Phase 96 (report §135, low-speed handoff to the factory LFA) was switched off after route bb and removed in
  # Phase 170 (report §202).
  LOW_SPEED_SCEN_CREEP_EXIT_FRAMES = 30                 # 0.3 s
  ACIGAIN_LOWSPEED_RAISE_SPEEDS_KPH = [0.0, 10.0, 20.0]
  ACIGAIN_LOWSPEED_RAISE_V          = [0.45, 0.45, 0.60]
  PASSIVE_INDICATE_CAM_FAULT     = True
  # Phase 36: low-speed CURVE-conditional ceiling with a continuous ramp.
  # The 24a hands-off ceiling (0.18 @0 -> 0.30 @20 -> 0.75 @40 km/h) is the
  # measured shake/authority balance on STRAIGHTS, where model churn lives;
  # in real low-speed curves it starves delivery: 0x58-0x5b hands-off curve
  # windows (|plan| >= 8 deg) follow only wheel/plan p50 0.33 at 10-20 km/h
  # (0.52 at 20-30, 0.64 at 30-40); the three 16 km/h S-curve misses were TX
  # 11-16 deg with the wheel at 1.6-3 deg under a ~0.28 ceiling. Phase 33's
  # GLOBAL step was rolled back (33b) — this raises authority only as the
  # plan is actually curving, so straights keep the 24a rung.
  #   ceiling = base + w * (curve - base),  w = interp(curve_deg, [3, 12], [0, 1])
  # curve_deg = asymmetric EMA of |commanded angle|: rise tau 0.15 s, fall
  # tau 0.5 s. Real curve entries on the corpus ramp the plan 3 -> 8 deg in
  # p50 0.28 s (p10 0.08 s), so a symmetric 0.5 s EMA left w at p50 0.16 at
  # the 8 deg point and 35% of entries with w < 0.1 — the raise arrived
  # after the curve (verifier measurement); 0.15 s rise gives w p50 0.36 and
  # 7% below 0.1 at the same point. The slow fall keeps the exit clean
  # (w >= 0.3 lingers p90 0.34 s after |plan| < 3 deg, no overshoot).
  # What bounds the ceiling modulation is NOT frequency attenuation (a
  # first-order LP at 0.5 s is only -9 dB at 0.8 Hz) but the ramp-input
  # slew: dw/frame p99 = 0.019 on the corpus -> ceiling moves <= ~0.005 per
  # frame, an order of magnitude under the 0.04 rate_up cap, so the gain
  # cannot step. The rise is additionally slew-capped (MAX_RISE_DPS, above
  # the corpus p99 so it is a bound, not a filter): an instantaneous plan
  # step — not seen on the corpus but possible on a lane-change plan flip —
  # would otherwise move the ceiling 0.02/frame; with the cap w moves
  # <= 0.03/frame -> ceiling <= ~0.008/frame at 20 km/h (two gain quanta).
  # No threshold anywhere (field requirement: no step response).
  # Above 40 km/h curve == base (no change). Shake population caveat: ~30%
  # of the Phase 32/33b shake windows (<8 deg wheel excursion) sit in gentle
  # curves with w > 0.2 and DO get a raise, so the next-drive shake metric
  # must be split by w (<0.1 / 0.1-0.5 / >0.5) to be interpretable.
  # Kill: CURVE_CEILING_V = [0.18, 0.30, 0.75, 0.95] (== base) -> identical.
  ACIGAIN_CURVE_CEILING_SPEEDS_KPH = [0.0, 20.0, 40.0, 120.0]
  ACIGAIN_CURVE_CEILING_V          = [0.30, 0.55, 0.75, 0.95]
  ACIGAIN_CURVE_RAMP_DEG           = [3.0, 12.0]
  ACIGAIN_CURVE_MEAS_TAU_RISE_S    = 0.15
  ACIGAIN_CURVE_MEAS_TAU_FALL_S    = 0.5
  ACIGAIN_CURVE_MEAS_MAX_RISE_DPS  = 27.0    # ramp-input rise slew cap (deg/s)
  # Phase 38: WIRE governor — the transmitted LKAS_ALT angle mirrors the panda
  # safety's VM angle checks (lateral.h steer_angle_cmd_checks_vm: per-frame
  # delta from the last TRANSMITTED value <= jerk-limited rate, |angle| <=
  # accel-limited max, both from the model-11 baseline params; passive frames
  # reset the reference to the measured angle). Internally op still anchors
  # apply_angle_last := wheel (one-shot dumps, passthrough) — those jumps are
  # what the panda dropped: i6nv3 route 00000003 (source-built firmware), seg
  # 13 with the driver holding the wheel 41% of the time, 2532/5214 active
  # frames rejected (src 192) -> the car lost the LKAS stream (cluster ADAS
  # warning) and the EPS kept the LAST ACCEPTED, pre-yield gain ("wheel held
  # too hard, then lets go"). The i6nv2 device's committed firmware evidently
  # did not enforce this (0.2 Hz rejections on the same manoeuvres). The
  # governor ramps the wire value at the panda rate (0.5 deg/frame @53 km/h)
  # instead of jumping; with the gain yielded the EPS is not following the
  # wire value anyway, so control is unchanged. Kill: TX_GOVERNOR = False.
  TX_GOVERNOR            = True
  # clipping is done in integer CAN units (0.1 deg) against the already-quantized
  # last sent value: allowed = int(panda_delta*10) - 1 units, so the packer's
  # +/-0.05 rounding cannot eat the margin (review). Watchdog: the panda resets
  # its reference to the measured angle on ANY rejection (or when its own
  # lateral allowance drops) while ours keeps walking; if the governor has been
  # saturated (|internal - wire| > 1 deg) for RESYNC_FRAMES, send one frame at
  # the measured angle and reset the reference — deterministic realignment
  # instead of a rejection cascade. Follow-up: count src-192 echoes in carstate.
  TX_GOVERNOR_RESYNC_FRAMES = 100   # 38-2 backup only: the rejected-echo detector (carstate, bus ACAN+192 — rlog-confirmed src 192) realigns exactly; each blind resync costs one dropped frame
  TX_GOVERNOR_RESYNC_DEG    = 1.0
  # Phase 327: THE OUTPUT CHECK. Every step guards its own values, nothing looked at the two numbers of an active frame
  # once more before the packer: a NaN or inf there raises in the packer (the car process ends, steering is gone until
  # the next ignition), an angle of 900 deg goes out as -738.4 and a gain of 1.5 as 0.476 (the signals wrap). No step
  # produces such a value today. With the check, an active frame whose bus angle is not finite or beyond
  # ANGLE_LIMITS.STEER_ANGLE_MAX, or whose gain is not finite or outside 0..1, is sent as the passive frame instead (the
  # wheel angle, gain 0, LKAS_ANGLE_ACTIVE 1) - never more authority than the frame it replaces. The frames are counted
  # (CarController.oc_faults), the first one is logged, and that step reports lateralPausedReason 11 (PR_OUTPUT) with the
  # paused flag, so the device shows 'Steering Paused' while it lasts. The controller's state is not touched: a later
  # good frame is sent as it is, under the panda's usual reference rules. The wire fade's window (Phase 106) is left
  # as it is: with the wheel beyond 360 deg at the first active frame it can ask for an angle past the limit, and those
  # frames are held back by this check (clipping them to the limit instead would keep them active with more force than
  # the build before). Messages and state are the same while every value is in range. Kill: OUTPUT_CHECK = False (the
  # build before).
  OUTPUT_CHECK              = True
  # Phase 172 (ROUTE8_REPORT 204): the reject loop at the lateral-acceleration envelope. When the panda's reference is
  # the wheel (after a rejected frame, a passive frame or an engagement) and the wheel is outside op's envelope by more
  # than the per-frame window, no active frame meets both: the governor clips to the window, then to the envelope, the
  # panda drops the frame and resets its reference to the wheel, and the next frame is the same - every active frame
  # dropped until the wheel is back inside (665 in a row with a hand holding the wheel at 27 deg at 80 km/h). Never seen
  # on a drive. Now, in that case only (the governor's window and envelope do not meet), a frame the panda has to drop -
  # judged with the widest window and envelope the panda can use: its lowest speed of the last frames less 1 m/s (less
  # V_MARGIN while the speed falls) - goes out passive (LKAS_ANGLE_ACTIVE=1, gain 0, angle = STEERING_ANGLE_2, the Phase 38-3 passive frame),
  # and the controller reads the next frame as after a rejected frame (what it read there before): only frames the
  # panda would have dropped change. Kill: TX_ENVELOPE_PASSIVE = False.
  TX_ENVELOPE_PASSIVE          = True
  TX_ENVELOPE_PASSIVE_V_FRAMES = 8      # the lowest speed of the last 8-15 frames (the panda keeps 6 samples)
  TX_ENVELOPE_PASSIVE_V_MARGIN = 0.1    # m/s below that while the speed falls (the panda may hold a newer sample)
  # Phase 182 (ROUTE8_REPORT 212; owner 12-22: "the pre-turn was for reassurance - remove it; lane following at its own
  # timing is the reference"): the corner pre-turn add (107a, CarControlSP.cornerAheadAddDeg, up to 1 deg of wheel) off
  # the bus angle on every frame that is not a hand frame. controlsd is unchanged (it still computes and publishes the
  # add; the 107c firm-up weight and the flags read it as before) and the car controller's chain runs exactly as with
  # the switch off - the Phase 107 / 120 hand-frame cap keyed on the add included - so the step after Phase 172 gets that
  # build's message: hands-off frames go to its bus angle minus the share of the add its wire still carries (what Phase
  # 120's shift really dropped, at most ant_wire_w of the add, is not taken off twice: all of it in a held hand, back over ANT_WIRE_RELEASE_FRAMES after it), at no larger step than the
  # build's own bus angle (or 0.1 deg) and inside the panda window and envelope from the angle really sent last. A hand
  # frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM - every strict frame -, no STEERING_ANGLE_2) carries
  # that build's message; where the window cannot reach its angle in one frame, the nearest angle between it and the
  # wheel (gain and gain x |bus - wheel| not above it in both angle frames), else the nearest angle with the gain lowered
  # by the force ratio, climbing back at the 37a rise cap. Rain mode too (after the Phase 151 output stage; a slip hold
  # keeps the shift from changing toward the held side). Not while the factory-LFA follow band binds or without
  # STEERING_ANGLE_2 (the shift goes back to 0). With the avoidance add on the bus (Phase 183) that message includes it, and
  # a hand frame is judged once, here, on the angle really sent, against the message before both angle steps. The
  # window is never narrower than the build's own move of the frame, so a governor resync is an ordinary frame. After a cut the gain climbs back to the incoming one at the 37a rate, also while the Phase 148 hold freeze is on
  # (the incoming gain carries the freeze). Telemetry: carStateSP.mdpsZeroBusDeg includes it, mdpsZeroFlags bit 2.
  # Kill: CORNER_PRETURN_OFF_WIRE = False (= 6629c4257b).
  CORNER_PRETURN_OFF_WIRE      = True
  # Phase 38-3 (route 00000005 seg 18, 91 km/h ALC with the driver pushing 190 Nm, wheel
  # 35 deg/s): the panda lets an ACTIVE command move <= its VM delta per frame (0.2 deg at
  # 91 km/h) from its last accepted value, and on a violation resets that reference to
  # the wheel — but our copy of the wheel is 1-2 frames stale, so while the driver moves
  # the wheel faster than that allowance every other active frame is rejected (6 echoes,
  # cluster ADAS chime). A PASSIVE frame (LKAS_ANGLE_ACTIVE=1, gain 0, angle = the wheel)
  # is judged against the panda's 6-sample wheel window instead and always lands. While
  # the wheel steps more than the allowance (+margin) per frame the frame goes passive;
  # active resumes after EXIT_FRAMES quiet frames from the measured angle (the panda's
  # reference too). ACIGain has already yielded in this state, so nothing is lost.
  # Kill: WHEEL_OUTRUN_PASSIVE = False.
  WHEEL_OUTRUN_PASSIVE      = True
  WHEEL_OUTRUN_MARGIN_CAN   = 2      # CAN units (0.1 deg) above the panda per-frame allowance
  WHEEL_OUTRUN_ENTRY_FRAMES = 2      # consecutive over-allowance frames before going passive (review: no single-frame trigger)
  WHEEL_OUTRUN_EXIT_FRAMES  = 5      # consecutive frames within the allowance before going active again
  WHEEL_OUTRUN_MAX_FRAMES   = 100    # passive dwell cap (1 s): then active resumes from the wheel and must re-qualify
  # Phase 85 (routes b4 1463 s / b6 4981 s, report 118): hands off in a curve at 75 km/h, a road impact moved the MDPS
  # angle 0.3 deg per sample for two samples -> passive frame -> no torque -> the wheel ran from 17 deg to 0 in 0.25 s
  # (which is itself 'fast', so the passive state held 0.4-0.75 s) and the car left its line by 30-80 cm. The passive
  # frame exists for a wheel the driver moves: it is now entered only if the driver had a part in the last
  # DRIVER_RECENT_FRAMES - debounced grip, EPS pressed flag, authority already below DRIVER_GAIN (a clear yield,
  # blinker concession or ramp), or column torque above DRIVER_NM with one sign for DRIVER_NM_FRAMES (the impacts alternate
  # sign within 2-3 samples: +233 +428 +336 -25 -331 -351). 73 routes: 99 of 1432 entries (21 of them with the wheel running to centre) had none of these
  # and no panda rejection near them; the other 1333 are unchanged. Kill: WHEEL_OUTRUN_NEEDS_DRIVER = False.
  WHEEL_OUTRUN_NEEDS_DRIVER = True
  WHEEL_OUTRUN_DRIVER_GAIN  = 0.5     # hands-off authority itself sits below 0.85 for 8-21 % of the time (routes b4 / b6)
  WHEEL_OUTRUN_DRIVER_RECENT_FRAMES = 10
  WHEEL_OUTRUN_DRIVER_NM    = 150.0
  WHEEL_OUTRUN_DRIVER_NM_FRAMES = 8
  # the step is measured per MDPS CAN SAMPLE (carstate mdps_angle_2_step_can), not per control frame: card's
  # loop and the 100 Hz MDPS drift and a frame that swallows two samples would double a frame-differenced step
  # Phase 37a: high-speed RECOVERY softening ("correct the error over a longer
  # time at speed"). Two levers, both inert on planned driving:
  # (1) ACIGain rise-rate cap tapered with speed. The 0.04/frame rise (full
  #     authority in 0.25 s) is what lets a post-release correction snap at
  #     highway speed; 0x58-0x5d clean releases >= 60 km/h: gain 0.2 -> 0.8 in
  #     p50 0.4 s, wheel jerk p50 2.6 m/s^3 (n=6), 105 km/h case 15 deg/s.
  #     Cap 0.04 @60 -> 0.012 @100 km/h stretches the recovery to ~1 s. The
  #     35b anchored tail (0.012) sits under the cap everywhere.
  # (2) command lateral-jerk cap inside the recovery window (<= 3 s after an
  #     anchor): 3.59 (panda) @60 -> 2.5 m/s^3 @80+ km/h. Corpus: recovery
  #     frames sat AT the panda cap 41% of the time at 100+ km/h (0x58-0x5b),
  #     planned (op-driven) frames would be clipped 0.8% @80-100 by 2.5.
  #     100 km/h: 16 -> 11 deg/s.
  # RAIN tables (blended by the wiper-derived rain weight, see RAIN_*): one
  # step tighter, plus the yield start pinned at the city value (37c).
  # Kill: RATE_UP_CAP_V = [0.04, 0.04]; RECOVERY_JERK_CAP_V = [3.59, 3.59].
  ACIGAIN_RATE_UP_CAP_SPEEDS_KPH = [60.0, 100.0]
  ACIGAIN_RATE_UP_CAP_V          = [0.04, 0.012]
  ACIGAIN_RATE_UP_CAP_RAIN_V     = [0.02, 0.008]
  RECOVERY_JERK_CAP_SPEEDS_KPH   = [60.0, 80.0]
  RECOVERY_JERK_CAP_V            = [3.59, 2.5]    # m/s^3 (3.59 == panda limit -> no-op)
  RECOVERY_JERK_CAP_RAIN_V       = [2.5, 1.5]
  RECOVERY_JERK_CAP_FRAMES       = 300            # recovery window after an apply anchor
  # Phase 37c: yield-curve START moved up at speed so a RESTING hand does not
  # trim the assist. Replay 0x58-0x5d, >= 60 km/h, start 30 -> 50 Nm: hands-off
  # frames in the 30-50 Nm band (7.8% of hands-off time) mean gain 0.784 ->
  # 0.819, 50-80 band 0.714 -> 0.764; grip onset (gain < 0.2 after pressed)
  # p50 0.05 -> 0.06 s, p90 0.38 -> 0.80 s — the firm-grip path (GATE_NM 160 /
  # DRIVER_PRESSED) is untouched, only slow crossings of 50-80 Nm yield later.
  # Grip path at >= 60 km/h spans 50 -> 80 (was 30 -> 80, 1.7x steeper) but
  # only runs on driver_pressed, which crosses it in a fraction of a second
  # under the 35a rate_dn floor; hands-off dither measured on the corpus
  # (gain reversals/s, all bands) fell 18% with the new start, bounded by
  # rate_dn ~0.005/frame at 60-70 Nm, not by the slope.
  # Speed table keeps the city value (30) below 40 km/h. Rain: 30 at all
  # speeds (field decision: 30, not 20). Kill: GRIP_START_V = [30, 30].
  # Phase 39b (i6nv3 routes e/f, 09-11): the city value 30 -> 60 Nm. At 30-45 km/h
  # 71-75 % of the hands-off frames with |cmd-wheel| > 3 deg carried >= 100 Nm on the
  # column (a hand below the 350 Nm pressed line) and 45-54 % had the sent gain < 0.5:
  # the wheel was not "ignored by the EPS", op had yielded to a resting hand from 30 Nm
  # up. 60 keeps ~full authority under a 50-100 Nm hand (8-12 % of those frames); the
  # 100 Nm+ hold still yields on the same slope to ho_full 140, and driver_pressed
  # (230 driver-domain) still yields fully. >= 60 km/h unchanged (50). Rain still pins
  # to ACIGAIN_GRIP_START_RAIN_NM. Kill: GRIP_START_V = [30.0, 50.0] (= 37c).
  ACIGAIN_GRIP_START_SPEEDS_KPH  = ACIGAIN_GRIP_SPEEDS_KPH
  ACIGAIN_GRIP_START_V           = [60.0, 50.0]
  ACIGAIN_GRIP_START_RAIN_NM     = 30.0
  # Rain mode input: front-wiper switch POSITION AUTO from ECAN 0x35c byte 18 bit 0 (CCNC_WIPER.FRONT_WIPER_ON);
  # since Phase 147 the whole lever position (bits 0-1, AUTO / LOW / HIGH; see Phase 147 below).
  # t197 wiper test (report §173): the bit is 1 exactly while the stalk is in AUTO (on the switch, +0.32-0.39 s before
  # the first AUTO wipe, 11 of 11), whether or not the rain sensor is asking for wipes; the wipes themselves are on
  # 0x3D7. So rain mode = lever in AUTO (Phase 145) / AUTO, LOW or HIGH (Phase 147): debounced
  # ON 5 s / OFF 60 s after it leaves them,
  # message stale > 1 s counts as OFF input (same 60 s OFF debounce), and the weight RAMPS (no step): up tau 3 s,
  # down tau 10 s.
  # Kill: RAIN_WIPER_ON_FRAMES = 10**9.
  RAIN_WIPER_ON_FRAMES   = 500
  RAIN_WIPER_OFF_FRAMES  = 6000
  RAIN_STALE_NS          = int(1.0e9)
  RAIN_RAMP_UP_TAU_S     = 3.0
  RAIN_RAMP_DN_TAU_S     = 10.0
  # (The Phase 143 rain latch, off since Phase 145, was removed in Phase 170, report §202.)
  # Phase 147 (report §179, e4 12-16 owner wiper test with a bookmark in LOW): 0x35c byte 18 bits 0-1 together are the
  # front-wiper LEVER POSITION (CCNC_WIPER.FRONT_WIPER_MODE: 0 OFF, 1 AUTO, 2 LOW, 3 HIGH); bit 0 alone (FRONT_WIPER_ON)
  # is 1 in AUTO and HIGH but 0 in LOW, so a drive in LOW never turned rain mode on (e4: rain mode 9 s late at 17:57,
  # 4.9 s of LOW). MIST (the stalk pushed the other way, one wipe) is bit 6 alone (0x40) with the position field 0, so it
  # can never turn rain mode on; bit 3 (WIPER_AUX_BIT3, latched for whole drives on da/d9/dc) is not read. Owner rule:
  # rain mode ON after the lever has been in AUTO, LOW or HIGH for RAIN_WIPER_ON_FRAMES (5 s; also absorbs the 0.1-0.6 s
  # pass-through positions while moving the lever), OFF RAIN_WIPER_OFF_FRAMES (60 s) after it left all three (or the
  # message went stale). (Its kill RAIN_WIPER_MODE = False, bit 0 only as Phase 145, was removed in Phase 170; a CarState
  # without the field still reads bit 0.)
  # Phase 145 (report §173/§174): rain mode must never give MORE authority against a hand than the dry path. Rain mode
  # only lowers the normal path's rates and grip start (and Phase 133 is min-only), but the slower ramps leave the
  # controller in other states, from which a later hand frame can carry more (replay, latch off, rain vs dry input: cc
  # 77 / cd 277 / d9 61 / db 102 hand frames, max +0.68 at cd 20:07:49). Dry clone: from the first frame in which rain
  # mode can act, the controller is cloned and the clone runs with the rain input forced off, on the same inputs; in a
  # hand frame (EPS flag, driver_pressed, raw |torque| >= FAST_RETURN_NM) the sent wire is not further from the wheel
  # than the clone's and the sent gain and gain x |wire - wheel| are not above the clone's (the Phase 145 P138_SHADOW
  # guard; with both clones running, the smaller of the two); after a lowered frame the gain climbs back at the 37a
  # rise cap. Once rain mode is off and the weight is below RAIN_CLIMB_MIN_W (~70 s), the clone is dropped when its
  # state equals the controller's (apart from the weight's residual) or RAIN_DRY_TAIL_FRAMES after that; a new one is
  # made only when rain mode can act again (one clone per rain period: the weight never reaches 0). Only lowers
  # authority. Kill: RAIN_DRY_SHADOW = False (= rain mode as Phase 37a / 133, no clone).
  RAIN_DRY_SHADOW        = True
  RAIN_DRY_TAIL_FRAMES   = 6000
  # Phase 148 (report §179 8.1 / §180, t204): a hand HOLDING against op below the press threshold. df-e4: sustained
  # 150-349 Nm opposing holds (no EPS flag, op's wire >= 1 deg the other way, gain >= 0.3) 87-350 s/h, 161 episodes of
  # >= 0.5 s, gain median 0.46-0.59 during them, 26 % grew into a >= 350 Nm press within 1 s; the gain still ROSE during
  # the hold 39-145 s/h (no SHOVE / HEAVY / DRVPR flag ever stands there). Freeze: once raw |torque| >= HOLD_CLIMB_NM
  # has pushed against sign(op's request - wheel) (the normal wire, before the Phase 106 fade) for HOLD_CLIMB_FRAMES
  # frames in a row with no EPS press flag (HOD 0 = the car reads hands off: HOLD_CLIMB_FRAMES_HOD0 instead; HOD only
  # stretches the onset, it never starts or ends a freeze), the
  # message gain may not rise above the gain sent on the frame before (the cap follows the gain down, never up: no rise
  # for as long as the hold lasts); after HOLD_CLIMB_DECAY_FRAMES of the freeze the
  # cap falls at HOLD_CLIMB_DECAY_RATE / frame to HOLD_CLIMB_FLOOR (never raised to it). Release: raw |torque| below
  # HOLD_CLIMB_RELEASE_NM (= FAST_RETURN_NM, a let-go) or lateral / wire off; then the cap climbs back at the 37a rise
  # cap, in rain no faster than the Phase 133 rate (no step). A cap on the message gain only, the final min (after the
  # Phase 145 guards and the Phase 133 rain limit, whose state runs as without it; the Phase 145 clones do not run it):
  # never more authority; press thresholds 350 / 280 / 5 and every phase machine untouched. Kill: HOLD_CLIMB_FREEZE =
  # False (= Phase 147 exactly).
  # HOLD_CLIMB_RELEASE_RAMP (owner decision pending, §180 1): the climb-back after a let-go runs in hands-off frames -
  # a deliberate deviation from 'hands-off frames untouched': for up to 0.91 s after a let-go the message gain is below
  # the gain without the freeze (72 routes, 19.8 h: 22,672 frames, median short 0.124, at most 0.93; 7.0 s short by more
  # than 0.5; 9,437 of the frames in rain, where the ramp is no faster than the Phase 133 rate). Chosen so the gain does
  # not step up on the let-go frame (the yank Phase 28 / 35b guard against): with False the cap is dropped on the
  # let-go frame and hands-off frames equal the gain without the freeze, but 781 of 5,192 let-go frames step up by more
  # than 0.3 (204 by more than 0.5, at most 0.97; without the freeze at most 0.128).
  HOLD_CLIMB_FREEZE       = True
  HOLD_CLIMB_RELEASE_RAMP = True
  HOLD_CLIMB_NM           = 150.0
  HOLD_CLIMB_RELEASE_NM   = 120.0
  HOLD_CLIMB_FRAMES       = 10       # 0.1 s
  # Phase 220 (report §245; owner's decision of 12-25): the hands-on detection no longer delays the yield. It was 30 (0.3 s
  # while the capacitive HOD reads 0): a sensor that misses a hand made the car give way 0.2 s later. Kill: 30.
  HOLD_CLIMB_FRAMES_HOD0  = 10       # = HOLD_CLIMB_FRAMES whatever the HOD reads
  HOLD_CLIMB_MIN_DEG      = 0.5      # |wire - wheel| below this: no direction to oppose (the run restarts)
  HOLD_CLIMB_DECAY_FRAMES = 50       # 0.5 s
  HOLD_CLIMB_DECAY_RATE   = 0.008    # / frame
  HOLD_CLIMB_FLOOR        = 0.3
  # Phase 150 (report §184, t208; owner 12-17: 'the reduction is too strong - only about 20 %, so the driver feels it
  # easing, and back to the original level within 0.2 s after letting go'). HOLD_CLIMB_SOFT (same onset / release
  # conditions as above): while the freeze is on the message gain = min(gain without it, cap), the cap starting at the
  # gain sent the frame before the onset and moving at HOLD_CLIMB_DROP_RATE / frame toward HOLD_CLIMB_SCALE x this
  # frame's gain without the freeze (the 20 % drop takes at most 0.1 s), then tracking it (up and down: never more than
  # 20 % + one 0.004 grid step below the gain without it, never above it); no 0.3 floor, no long decay. Release (raw
  # |torque| < HOLD_CLIMB_RELEASE_NM): the cap climbs back by max(0.04, gap / frames left of
  # HOLD_CLIMB_RETURN_FRAMES - 2) per frame (gap = gain without it - cap; not slowed by the Phase 133 rain rate - the
  # step is at most 20 %), never below HOLD_CLIMB_SCALE x the gain without it, and is dropped once the gain is under
  # it or HOLD_CLIMB_RETURN_FRAMES after the release frame at the latest: every frame later than 0.2 s after a
  # let-go is the gain without the freeze bit for bit. Kill: HOLD_CLIMB_SOFT = False (= Phase 148 exactly: no rise,
  # 0.3 floor, 37a climb-back).
  HOLD_CLIMB_SOFT          = True
  HOLD_CLIMB_SCALE         = 0.8
  HOLD_CLIMB_DROP_RATE     = 0.02    # / frame
  HOLD_CLIMB_RETURN_FRAMES = 20      # 0.2 s
  # Phase 152 (report §186, t210; owner 12-17: 'at onset lower to 80 % and keep it fixed while holding'). With Phase 150
  # the cap tracks 0.8 x THIS frame's gain without the freeze, so the gain still rose during a hold whenever the gain
  # without it rose. HOLD_CLIMB_SOFT_FLAT: at the onset the level = floor(HOLD_CLIMB_SCALE x the gain sent the frame
  # before the onset) is stored once; while the freeze is on the cap moves down at HOLD_CLIMB_DROP_RATE / frame to that
  # level and never rises (the message gain = min(gain without it, cap): it still follows that gain down, and back up
  # only to the cap). Release as Phase 150 (back to the gain without the freeze within HOLD_CLIMB_RETURN_FRAMES of the
  # release frame, max(0.04, gap / frames left) per frame, not slowed by rain, the cap dropped after it) without the
  # 0.8 x gain floor on the climb-back (with a fixed level that floor would step up on the let-go frame). The reduction
  # vs the gain without the freeze is 20 % at the onset and grows while that gain rises during the hold. Kill:
  # HOLD_CLIMB_SOFT_FLAT = False (= Phase 150 exactly).
  HOLD_CLIMB_SOFT_FLAT     = True
  # Phase 153 (report §187, t211; owner 12-17: 'when it goes lower, that becomes the new cap'). With Phase 152 the message
  # gain followed the gain without the freeze down and back up to the fixed level, so it still rose during a hold
  # (14.9 s/h of the climb while held, all of it such a dip and return). HOLD_CLIMB_RATCHET: while the freeze is on, every
  # frame (also during the 0.02 / frame drop to the level) the cap also follows the gain sent this frame down: cap =
  # min(cap, floor(gain sent)); it never rises until the release, so the message gain never rises while the freeze is
  # on. The onset level, the drop and the release (back to the gain without the freeze within HOLD_CLIMB_RETURN_FRAMES,
  # max(0.04, gap / frames left) per frame, not slowed by rain) are unchanged; the gap at the release can be larger.
  # Kill: HOLD_CLIMB_RATCHET = False (= Phase 152 exactly).
  HOLD_CLIMB_RATCHET       = True
  # Phase 151 (report §185, t209; owner 12-17: 'rain mode = compute exactly the normal way, then only make it slower /
  # softer at the end'). RAIN_POSTFILTER: the controller's internal rain behaviour is off - the 37a rain rise-cap table
  # (gain ramp), the 37a recovery jerk table, the 37c 30 Nm yield start and the Phase 104 post-release rain jerk table all
  # read rain weight 0 (_rain_w_int), so every internal state machine, the normal wire and the normal gain are the dry
  # ones on every frame. Rain acts only at the output, after the Phase 145 (P138) guard, each stage only slower / smaller:
  #   (A) wire slew (_rain_wire_filter): motion of the sent wire AWAY from the wheel at most RAIN_SLEW_JERK (lateral-jerk
  #       equivalent, VM conversion; blended from MAX_LATERAL_JERK by rain_w; off while that blend is >= RAIN_SLEW_OFF_JERK).
  #       Motion toward the wheel is never slowed; with no hand on (no EPS flag / driver_pressed, HOD not 1-4, driver
  #       torque below the dry yield start, raw below FAST_RETURN_NM) a step that keeps the wire on its side and reduces
  #       |wire| (unwinding toward straight) is not slowed either. The sent wire always lies between the wheel and the
  #       normal wire (never further out, never across), inside the panda window from the angle really sent; where that
  #       window cannot reach the segment the nearest allowed angle is sent and the message gain is lowered so that
  #       gain x |wire - wheel| is not above the normal one (0 across the wheel), as the final min. The normal chain
  #       (wire_sent_last / wire_fade_on, Phase 106) is never written by it: it runs as dry.
  #   (B) gain rise: the Phase 133 limiter (RAIN_CLIMB_SCALE, unchanged) - now the only place the gain rises more slowly.
  #   (1) slip hold: with CarControlSP.slipHoldSide (controlsd rain_guard.py, yaw vs wheel-angle curvature) the wire does
  #       not move further out on that side (RAIN_SLIP_HOLD; rain only).
  # The Phase 145 dry clone (RAIN_DRY_SHADOW) is not created (nothing internal differs from dry any more); the P138
  # clone runs unchanged and skips the output stages (its convergence check skips their state, _P151_POST). Telemetry:
  # steerGuardFlags bit 5 slew bound, 6 slip hold bound, 7 Phase 133 bound. Dry (rain_w < RAIN_CLIMB_MIN_W, no hold, the
  # sent wire back on the normal one) is bit-identical. Kill: RAIN_POSTFILTER = False (= Phase 153 exactly: internal rain
  # tables, dry clone, no output filter). Per item: RAIN_CLIMB_SCALE = False, RAIN_SLIP_HOLD = False (the wire slew's
  # own kill RAIN_SLEW_JERK = 0.0 was removed in Phase 170).
  RAIN_POSTFILTER          = True
  RAIN_SLEW_JERK           = 2.0     # m/s^3 at rain_w = 1 (off: 10.0; 0.0 is NOT off - it blocks motion away from the wheel)
  RAIN_SLEW_OFF_JERK       = 3.4     # blended jerk at or above this: the slew is off (the rain_w decay tail)
  RAIN_SLIP_HOLD           = True
  # (review round 1) during a slip hold with no hand on, an outward step on the held side rounds the wheel bound to the
  # inside and never goes further out than the angle sent last frame (no 0.1 deg creep outward); after a frame whose gain
  # the filter limited (panda-window fallback, the hold rounding), that limit climbs back at ACIGAIN_RATE_UP_CAP_V[0] /
  # frame (no step from 0 to the normal gain). (Their kill switches RAIN_SLIP_HOLD_ROUND_IN / RAIN_FB_CLIMB were removed
  # in Phase 170.)
  # (review round 2) RAIN_HOLD_RATCHET: the Phase 148/152/153 freeze also on the real output in rain: from a hold frame
  # with rain_w >= RAIN_CLIMB_MIN_W the message gain is capped at the final gain sent the frame before, dropping to 0.8 x
  # it (as Phase 152) and following the gain down (as Phase 153), so it never rises during a hold even while the Phase
  # 133 rain limit is still climbing; kept to the let-go, then the cap climbs back as the Phase 150 release (0.2 s).
  # Only a min; dry never arms it. Kill: False.
  RAIN_HOLD_RATCHET        = True
  # Phase 154 (report §190, t215; owner 12-17: items 1 and 3 of §188, the 0.2 s return kept). On e8 the ratchet went deep
  # (late-hold gain median 0.35 of the onset peak; a momentary 0 gain without the freeze pinned the cap at 0) and the
  # release fired on one frame below 120 Nm with the hand still there (median 108-111 Nm), so the 0.2 s return jumped the
  # gain 0 -> ~0.9 under the hand (10 cases), with a re-press within 1 s in 60 %. With the Phase 153 freeze (flat level +
  # ratchet) only:
  # (1) HOLD_CLIMB_RELEASE_FRAMES / _HARD_NM: the freeze ends only when raw |torque| < HOLD_CLIMB_RELEASE_NM for
  #     HOLD_CLIMB_RELEASE_FRAMES frames in a row, or < HOLD_CLIMB_RELEASE_HARD_NM on one frame; otherwise it stays on
  #     (72 + 3 routes: 15 frames keep 3,001 of 6,011 Phase 153 releases where the hand came back >= 120 Nm first, 20
  #     only 15 more). The return after the release is Phase 153's (0.2 s).
  # (3) HOLD_CLIMB_RATCHET_FLOOR: the ratchet never takes the cap below this x the gain sent the frame before the onset
  #     (the message gain still = min(gain without the freeze, cap): it follows a lower gain, the cap stays >= the floor;
  #     still never rises while on). HOLD_CLIMB_REGRAB_FRAMES: an opposing hold (>= HOLD_CLIMB_NM against op, no EPS
  #     flag) pushing the same way as the hold before, during the climb-back or within this many frames after the
  #     release, re-enters the freeze on that frame (no 0.1 s onset) from the current cap (the gain sent the frame
  #     before, not above the climb-back cap, not below the floor), with the level and floor of the hold before (not
  #     reset); a hold the other way starts afresh (the 0.1 s onset, a new level and floor).
  # Kill: HOLD_CLIMB_RELEASE_FRAMES = 1 and HOLD_CLIMB_RELEASE_HARD_NM = 0 (Phase 153 release), HOLD_CLIMB_RATCHET_FLOOR =
  # 0 (Phase 153 ratchet), HOLD_CLIMB_REGRAB_FRAMES = 0 (no re-grab); all four = Phase 153 exactly.
  HOLD_CLIMB_RELEASE_FRAMES  = 15      # 0.15 s
  HOLD_CLIMB_RELEASE_HARD_NM = 80.0
  HOLD_CLIMB_RATCHET_FLOOR   = 0.5
  HOLD_CLIMB_REGRAB_FRAMES   = 100     # 1 s
  # Phase 204: the freeze's run decided on 0.1 deg counts. The run above counts a frame when |normal wire - wheel| >=
  # HOLD_CLIMB_MIN_DEG, computed in floating point: the wire is counts / 10.0, the wheel sensor arrives as a float32 of
  # counts x 0.1 (-4.2 is -4.19999981), so a gap of exactly 5 counts reads 0.4999998 on some wheel values and 0.5000002
  # on others. Where it reads short the frame is not counted and the run restarts: the freeze starts late or misses the
  # hold, and the gain climbs against a hand that holds. Open-loop replay of two drives through this controller: f4, 49
  # frames decided by the residue (40 % of the frames at exactly 5 counts), 7 onsets 1-5 frames late and 2 holds missed
  # (frames 104,781-104,782: wire -3.7, wheel -4.2, the run restarts; onset 2 frames late, 104,792 instead of 104,790;
  # frame 104,791: message gain 0.804 instead of 0.696 at -315 Nm); f1, driven by the comparison build 6629c4257b,
  # which has the same test: 52 frames, 10 onsets 1-13 frames late and 2 holds missed (frame 139,711: the first hold
  # missed, so the re-grab 0.6 s later has nothing to re-enter - 0.764 instead of 0.396 at -227 Nm, 74 km/h).
  # HOLD_CLIMB_COUNTS: a second instance of the same freeze (same code, same constants: run length, 80 % level held,
  # 50 % floor, release, re-grab) runs beside the one above with one difference - its run counts a frame when the gap
  # rounded to 0.1 deg counts is >= HOLD_CLIMB_MIN_DEG in counts (5), with the side taken from the same counts (both
  # angles are grid values on the car; off the grid the rounding counts a gap from 0.45 deg). Its cap is one more min
  # on the message gain, the last step before the message is packed; the freeze above and every other state run
  # exactly as with the switch off and nothing reads the second instance back. So on every frame the bus angle is the
  # one sent with the switch off and the message gain is min(that gain, the count-form cap): never above the build
  # without it on the same inputs, by construction (open-loop replay: f4 lower on 442 frames, 352 of them strict, by
  # at most 0.108; f1: 271 frames, 195 strict, at most 0.508; higher on none; bus angle different on none).
  # This holds frame by frame for identical inputs, not in the car: once the lower gain lets the wheel give way the
  # inputs differ. The level is 0.8 x the gain sent before the onset, and under a firm hand that gain is falling, so a
  # timely onset can hold a higher level than the late onset it replaces (spring-hand model with a wheel per build:
  # above on part of some holds by 0.04-0.15 at 120 Nm or more, more gain x frames removed than added; not measured
  # on the road). That is the 80 % rule applied at the timely onset, as the freeze above already does on the wheel
  # values that read long. Replacing the comparison in place is not monotone even on the same inputs: an earlier onset
  # sets the level (0.8 x the gain sent before it) at another moment, and the gain was also higher on 612 strict
  # frames of f1 (up to +0.032) when that was tried.
  # Where the float form starts later at a lower gain its lower level still applies (the min), so a hold can sit below
  # the count form's own level; the count-form instance takes 'the gain sent the frame before' from its own
  # normal-path output, as the freeze above does. The capacitive hand state stretches its onset exactly as it does
  # above (HOLD_CLIMB_FRAMES_HOD0); nothing new reads it. Cost: one more pass of the freeze step and two 12-value
  # swaps per frame, 1.1 us measured on the step alone (replay step time 227.2 -> 227.3 us on f4, 229.0 -> 229.6 us on
  # f1). Kill: HOLD_CLIMB_COUNTS = False (message and controller state bit-identical to the build before Phase 204).
  HOLD_CLIMB_COUNTS          = True
  # Phase 35b: anchored post-release recovery. Hannam bridge merge (0x5a seg5,
  # 43 -> 60 km/h): after the driver released, gain climbed at the reference
  # 0.004/frame (post-grip taper region, |apply-wheel| 2.5-3.2 deg) for 1.1 s
  # while the plan moved fast; the wheel lagged the plan 5-6 deg and the
  # driver had to grab. Corpus (v >= 43 km/h, 29 clean releases): recovery to
  # gain >= 0.6 p50 0.34 s / p90 2.13 s, max plan-wheel divergence p90 8.9 deg,
  # while the released-wheel delivery rate stayed p90 41 deg/s — the VM jerk
  # limit, not the gain ramp, is what bounds delivery once apply starts AT the
  # wheel (anchor / one-shot). So within ANCHORED_RECOVERY_FRAMES after apply
  # was last pinned to the wheel, at >= 40 km/h, the post-grip taper floor
  # beyond 2 deg is 0.012 instead of 0.004 (3x): a "fresh chase" of the live
  # plan from the wheel is not the stale-command slam the taper was built for.
  # Kill: ANCHORED_RECOVERY_FRAMES = 0.
  ANCHORED_RECOVERY_FRAMES     = 150   # 1.5 s
  ANCHORED_RECOVERY_SPEED_KPH  = 40.0
  ANCHORED_RECOVERY_RATE_UP    = 0.012
  # Phase 39a (i6nv3 routes e/f, 09-11): city-speed post-release recovery. At 30-45 km/h
  # 61-71 % of the driver grabs came within 3 s of the previous release (median gap
  # 1.4-2.5 s): after a release the sent gain sat at p50 0.28-0.41 for 0-2 s and 0.75 at
  # 2-3 s (|cmd-wheel| > 3 deg on 52-63 % / 29-45 % of those frames) because the post-grip
  # regime recovers beyond 2 deg at the reference 0.004/frame (2.5 s) with the boost held
  # off, so the wheel did not follow and the driver grabbed again. Below
  # CITY_RELEASE_SPEED_KPH, with the driver-domain torque under CITY_RELEASE_HANDS_OFF_NM
  # (hands really off) and no real grip, the post-grip tail beyond 2 deg recovers at
  # CITY_RELEASE_RATE_UP (0.8 s) instead. Phase 29's stale-command slam was a >= 60 km/h
  # finding; at city speed delivery is bounded by the VM angle-rate limits (2.5-5 deg/
  # frame), and the 0.25 s boost hold-off is unchanged. Kill: CITY_RELEASE_SPEED_KPH = 0.
  CITY_RELEASE_SPEED_KPH       = 45.0
  CITY_RELEASE_HANDS_OFF_NM    = 30.0   # driver-domain
  CITY_RELEASE_RATE_UP         = 0.012  # per frame, post-grip tail beyond 2 deg (was 0.004)
  # Phase 31: hold-torque model refit. The Phase 22 linear fit
  # (0.8*(122 + 132*lat_acc), cap 240) had no speed term and a slope the
  # binned corpus contradicts — settling measurement (1.1M hands-off
  # frames): the STRAIGHT-line baseline is speed-dependent (p50 raw 140 at
  # 11-29 km/h down to ~81 at 54-90) and the lat_acc term SATURATES by
  # ~0.3 m/s2 with a speed-dependent gain (EPS assist mapping). The old
  # under-compensation at low speed is the measured root of the hands-off
  # driver_tq inflation (p50 40.6 / p75 111) behind three review cycles of
  # threshold defects (Phase 26 premise, 29 taper premise, 30 timeout).
  # New form: comp(v, la) = B(v) + G(v) * S(la), fitted on the p45 of the
  # !pressed population per (v, la) cell (p45 splits the light-touch
  # contamination above from the true hands-off mass below). Residuals:
  # most populated cells within +/-20 Nm, but NOT all — review-measured
  # outliers: (8-15 m/s, la>=1.2) -97; (30-42, la 0.2-0.3) -71; (3-8,
  # la>=2.0) -69; (30-42, la 0.1-0.2) -66; (22-30, straight) +31 — and six
  # cells where this model is worse than the old linear one. Net corpus
  # |comp error| still drops 34.8 -> 14.6 Nm (58%). The p45 choice is a
  # DELIBERATE direction trade: over-compensating frames (masking real
  # light input) rise 26% -> 58% while phantom torque halves — acceptable
  # only because the EPS raw-350 arm is the anchor backstop, so the
  # safety-critical consumer does not depend on driver_pressed.
  # B(v) below 5.5 m/s is anchored on the 11-29 km/h straight cell and held
  # flat; there is no data below ~3 m/s (crawl
  # is dominated by passive states where 26b gates comp to 0; parked true
  # hold is ~0) — collect a lot-drive data point before trusting it.
  # B(36) is set to 62 (the 130 km/h STRAIGHT cell p45 = 72), not the
  # joint-fit 38 which the sparse mid-la cells dragged down — measured
  # effect: 25-45 m/s hands-off blinker-fire false rate 12.5% -> 10.7%
  # (old model 11.7%). DRIVER-DOMAIN THRESHOLDS
  # ARE UNCHANGED by design: they were always defined against the true
  # driver contribution — this makes them read closer to it. Raw-torque
  # equivalence points shift with speed as a consequence (e.g. pressed
  # 230 == raw ~303 at 54 km/h vs ~370 at 20 km/h) — verified against the
  # corpus for false-fire rates in the Phase 31 replay.
  # Kill: BASE_V and LAGAIN_V all-zero (comp 0 -> raw domain everywhere).
  # NOTE units: these speed breakpoints are m/s (= 20/38/59/90/130 km/h) —
  # unlike every other ACIGAIN_* speed table in this class, which is KPH.
  # np.array (31b): avoids a list->ndarray coercion on every 100 Hz frame.
  ACIGAIN_HOLD_BASE_SPEEDS_MS = np.array([5.5, 10.5, 16.5, 25.0, 36.0])
  ACIGAIN_HOLD_BASE_V         = np.array([140.0, 102.0, 64.0, 62.0,
                                          62.0])  # <- hand-set (fit said 38); see note above
  ACIGAIN_HOLD_LAGAIN_V       = np.array([53.0, 86.0, 133.0, 123.0, 87.0])
  ACIGAIN_HOLD_LA_BP          = np.array([0.0, 0.1, 0.3])
  ACIGAIN_HOLD_LA_S           = np.array([0.0, 0.5, 1.0])
  # 31b (review): guard only — the tables' structural maximum is 197 Nm
  # (max over knots of B+G), so this cap CANNOT bind today. It exists to
  # catch a future table edit that would silently start clipping; a unit
  # test pins model-max < cap so that edit becomes a conscious decision.
  ACIGAIN_HOLD_MAX_NM     = 220.0
  # Phase 34: still-straight crawl override. The fitted tables have no data
  # below ~3 m/s, so B extrapolated flat at 140. Measurement history matters
  # here: a dedicated garage run (0x55-0x57) FIRST suggested this fix, but
  # carStateSP.lateralControlPaused showed 100% of its free-crawl frames were
  # PASSTHROUGH (Phase 18 creep gate: no lead below ~10 km/h) — op never
  # actuated, so that table described a RELEASED wheel, not op hold torque.
  # The domain where this comp actually applies is TRAFFIC-FOLLOWING
  # stop-and-go creep, and the commute corpus (0x51-0x54) has it: 27.5k
  # eff-active (!paused) & !EPS-pressed & !standstill & v<3 frames:
  #   still-straight (|ang|<5, |rate|<10; 72%)   p45 = 28 Nm   <- B says 140
  #   straight, wheel moving (dry friction)      p45 = 117
  #   5-30 deg (still / moving)                  p45 = 125 / 148
  #   >= 30 deg                                  p45 = 198
  # i.e. crawl hold torque is MOTION/ANGLE-modal, and flat 140 is right for
  # every state EXCEPT still-straight, where it over-compensates by ~112 and
  # pushes the pressed raw equivalent to 370 — BEHIND the EPS hardware flag
  # (~350). Override only that state. The still-straight tq distribution has
  # a heavy tail (p45 28 / p75 104 / p95 226) — sub-350 LIGHT HANDS resting
  # on the wheel in stop-and-go contaminate the "hands-off" population — so
  # the override value is a sensitivity/false-pressed trade, measured on the
  # 19.7k still-straight frames (single-frame >=230 / >=100 rates):
  #   comp 140 (old):  0.04% / 4.0%   pressed raw equiv 370 (behind EPS)
  #   comp  70 (SHIP): 0.83% / 10.1%  pressed raw equiv 300  <- user-set point
  #   comp  28 (p45):  2.66% / 19.2%  pressed raw equiv 258 (reads resting
  #                                   hands as grips ~2.3% of creep time)
  # 70 is deliberately ABOVE the 28 p45 fit point: the +42 headroom absorbs
  # most of the light-touch band while still moving grip recognition ahead
  # of the EPS hardware flag (300 < 350). The gate only LOWERS comp (raises
  # sensitivity), so per the asymmetry design rule its cost lands on the
  # hands-off side; the 4 Nm/frame slew absorbs both edges (140<->70 ~0.2 s).
  # Adjacent band 3.0-5.5 m/s is intentionally NOT gated: the same
  # over-compensation exists there (still-straight raw p45 = 39 vs comp 140,
  # pressed raw equiv 370 > EPS 350 — the 31b defect-3 dead band stays open
  # in that band), and it is acceptable NOT because the user's setpoint was
  # crawl-only but because the EPS arms carry the safety-critical consumers
  # there (verified gate-by-gate, not asserted): at v < 8 m/s the
  # heavy_grip_anchor EPS arm needs override>=0.9 == raw >= 172, far below
  # the EPS-350 flag, so the arm is live (no repeat of the 31b highway
  # inversion); and 31b fix 3 put the EPS OR directly on the low-speed
  # latch entry. Uncovered residue: real_grip yield depth — minor.
  # Arm-chain note (verification round): the +3.4pp arm-sustained time is
  # harmless ALONE (anchor_recent arms only on pressed), but driver_pressed
  # is ITSELF a pressed arm and rose 12x (0.05 -> 0.63% machine ON-time).
  # Accepted because the one-shot additionally needs div > 2 deg plus a
  # release edge, and the crawl consequence (apply := wheel at <5 deg) is
  # bounded.
  # Rate gate hysteresis (verification round, MANDATORY): the derived wheel
  # rate at 100 Hz with 0.1 deg resolution is quantized in 10 deg/s steps
  # and its still-straight p90 sits exactly ON 10.0 — a single-threshold
  # gate measured p50 4.2 toggles/s with mean dwell ~24 frames > the 17.5
  # the slew needs for a full 140<->70 swing, i.e. a NEW 2-4 Hz authority
  # modulation in the exact band Phases 32/33b cleaned. Enter below 10,
  # exit above 14 (off the quantization levels).
  # Kill switch: CRAWL_STILL_SPEED_MS = 0.0 (gate never true -> Phase 31).
  ACIGAIN_CRAWL_STILL_COMP_NM = 70.0
  CRAWL_STILL_SPEED_MS        = 3.0    # m/s (NOT kph — matches HOLD tables)
  CRAWL_STILL_ANG_DEG         = 5.0
  CRAWL_STILL_RATE_DPS        = 10.0   # enter below
  CRAWL_STILL_RATE_EXIT_DPS   = 14.0   # exit above (hysteresis, see note)
  # Phase 26: slew guard on hold_comp (per 10 ms frame). A single-frame
  # angle/speed sensor spike would otherwise jump the compensation by up to
  # +142 Nm and mask a real driver input for that window; genuine curve
  # entries measure ~1 Nm/frame. 4 Nm/frame = 400 Nm/s.
  ACIGAIN_HOLD_SLEW_NM    = 4.0
  # Phase 26: hold-compensated equivalent of the EPS steeringPressed flag,
  # used by every carcontroller latch (the EPS flag itself — raw 350 enter /
  # 280 exit, 5-frame counter, carstate.py R4 — is untouched for core
  # openpilot override/alert semantics). 250 driver-domain == raw ~350 in a
  # straight (hold baseline ~98 Nm); in curves the raw requirement rises
  # with the hold estimate instead of the flag tripping on op's own effort
  # (41% of raw pressed frames sat at hold-model >= 300 Nm on 0x36-0x3d).
  # The 0.8 exit-hysteresis factor and 5-frame debounce mirror the EPS flag.
  # High-lat_acc note (2026-08-12 review): the linear fit extrapolated past
  # ~1.5 m/s2 would predict hands-off torque above every threshold here, but
  # MEASURED hands-off |tq| saturates instead of following the fit (p50 by
  # lat_acc bin: 0.3-1.2 -> ~222, 1.2-1.6 -> 187, 1.6-2.2 -> 204, 2.2-5.0 ->
  # 133 Nm; >=350 tail flat at ~5% across all bins), so the capped model
  # slightly OVER-compensates there and self-fire risk does not grow with la.
  # The >1.5 m/s2 band is thin in the replay set (~7.3k frames) — verify
  # hands-off driver_pressed episodes at high lat_acc on future spirited logs.
  # Phase 31: 250 -> 230. The refit raises low-speed compensation (98 ->
  # 140 at the straight baseline), which pushed marginal real grips
  # (episode peaks 250-290 driver-domain under the old comp) below the
  # threshold: corpus real-grip retention 87.7% -> 75.9% at 250. 230
  # restores 83.9%; the 6-frame machine's hands-off false rate measured
  # 0.00% on the comp-on population (instantaneous >=230 tail 0.52%,
  # debounced away). Review upper bound WITHOUT modeling the 26b passive
  # gate: 0.108%, clustered at crawl speeds in passive states where comp
  # is correctly 0 and raw>=230 IS a grip — i.e. the residual is the
  # gated population, not a false fire.
  # The EPS raw-350 arm remains the anchor backstop either way.
  DRIVER_PRESSED_NM     = 230.0
  # 31b (review): raw-domain threshold used when the 26b gate has comp OFF
  # (passive states) — there driver_tq == raw and 230/184 sat inside the
  # measured rolling-passive band (p50 147-233); 250/200 is the
  # weeks-validated raw operating point.
  DRIVER_PRESSED_RAW_NM = 250.0
  DRIVER_PRESSED_FRAMES = 5
  # Phase 28 (0x41 yank fix). Field failure at 86 km/h (route 0x41 seg 16-17,
  # build 126c0ca): a 430-500 Nm grip in an 8° curve put hold_comp at its
  # 240 cap, so driver_pressed needed raw ~490 and the heavy-grip anchor
  # DISENGAGED (the Phase 26 review's accepted "350-490 raw band" residual —
  # the EPS raw-350 pressed flag was True through the whole hold). With no
  # anchor, apply_angle_last tracked the plan to 5-6° away from the held
  # wheel; on release driver_tq collapsed to ~0 -> ACIGain recovered at full
  # rate WITH the error boost active (real_grip False) -> the MDPS slammed
  # the wheel toward the stale apply (-0.3° -> +8.8° in 0.3 s at 86 km/h).
  # Corpus fact that shapes this design (adversarial review, 508k hands-off
  # frames): hands-off driver_tq is NOT small — p50 40.6 / p75 111 /
  # p90 162.5 / p99 250 (the hold fit under-compensates below ~1.2 m/s2) —
  # so NO driver_tq magnitude threshold below driver_pressed itself can
  # separate a sub-pressed grip from hands-off. The fix therefore keys on
  # the weeks-validated EPS flag and on divergence evidence instead:
  # 1) heavy_grip_anchor regains CS.out.steeringPressed as an OR-arm (the
  #    pre-Phase-26 operating point: it anchored 153/274 frames of the
  #    field event's divergence window and ran for weeks without a yank;
  #    its consequence — apply := wheel — is benign, unlike the STEER_REQ=0
  #    latches Phase 26 converted).
  # 2) release re-anchor: only AFTER a recent real anchor episode
  #    (heavy_grip_anchor within REANCHOR_RECENT_FRAMES), when the driver
  #    lets go (driver_tq < 30) with a stored divergence > 2°, snap apply
  #    to the wheel. Covers the anchor's dropout gaps (pressed hysteresis /
  #    override_factor dips while still holding) where divergence builds.
  #    Fires keep the episode memory (F1 review fix) and are rate-limited
  #    by a refractory instead of a disarm.
  #    The anchor_recent gate makes hands-off firing structurally rare:
  #    hands-off anchor engagement needs the EPS flag AND override >= 0.9
  #    simultaneously (hard-curve tail only).
  # 3) error-boost hold-off while anchor_recent: recovery from a just-
  #    released grip starts unboosted; hands-off drift recovery elsewhere
  #    keeps its boost (the arm-based v1 gate suppressed 14.6% of hands-off
  #    boost frames — rejected in review).
  # Phase 42c (0x25 Euljiro t=3457.10): the EPS pressed flag and the debounced driver_pressed both dropped for ~10
  # frames mid turn-in (raw torque 20 Nm for one sample, then 338/481), the pressed anchor released and the request
  # snapped from the wheel (+6) back to the plan (+2.6) with gain 0.19 — resistance again, before the anchor
  # re-engaged. After a PRESSED-arm anchor ends, keep apply anchored to the wheel for up to ANCHOR_HOLD_FRAMES; the
  # hold ends early once driver_tq has been below ANCHOR_HOLD_NM for ANCHOR_HOLD_LOW_FRAMES consecutive frames (a
  # real let-go), so the Phase 28 release re-anchor still sees a clean release. Kill: ANCHOR_HOLD_FRAMES = 0.
  ANCHOR_HOLD_FRAMES       = 30       # 0.3 s
  # Phase 43b (0x26-0x2c, report §27): hard acceleration by the driver. At >= 20 km/h with the accelerator pressed
  # and aEgo >= 1.5 m/s^2 the driver press rate was 16-37 /min vs 2-11 /min cruising (70 onsets >= 30 km/h: 93 %
  # with the pedal down, 69 % with a blinker, wheel excursion p50 6.6 vs 3.2 deg), while hands-off authority stayed
  # at 0.5-0.72 — the driver is overtaking / merging and op's lane-keep torque is in the way. Scale the authority
  # ceiling by ACCEL_YIELD_SCALE_V over ACCEL_YIELD_A_V while the pedal is down (the normal gain slew rates apply, so
  # it fades in/out over ~0.5-1 s). Blinker/grip yields still apply on top. Kill: ACCEL_YIELD_SCALE_V = [1.0, 1.0].
  ACCEL_YIELD_MIN_KPH      = 20.0
  ACCEL_YIELD_A_V          = [1.5, 3.0]     # m/s^2
  ACCEL_YIELD_SCALE_V      = [1.0, 0.5]
  # Phase 176 (report §208): the 43b yield also fired in hands-off curves (f0 T 463.3: gain 1.00 -> 0.48 in a left curve
  # under hard throttle, the car ran ~25 cm wide and the driver grabbed into the corner). On 9 drives, hands-off curve
  # frames at >= 40 km/h and >= 0.3 m/s^2 lateral were followed by a press INTO the curve within 1 s on 16-58 % of yield
  # frames vs 2-4 % without the yield; below 40 km/h the yield preceded presses OUT of the turn as often. So the message
  # gain is not yielded while |k_req| >= ACCEL_YIELD_CURVE_K and v^2 |k_req| >= ACCEL_YIELD_CURVE_ALAT at >= MIN_KPH (held
  # HOLD_FRAMES after the last such frame), no blinker / lane change for BLINKER_FRAMES, and no hand for QUIET_FRAMES. A
  # hand frame: a strict frame (EPS flag, driver_pressed, raw >= FAST_RETURN_NM not falling) or raw |torque| >=
  # ACCEL_YIELD_CURVE_NM for HAND_FRAMES frames in a row (the Phase 158 light-hand test; hands-off curves at >= 0.6 m/s^2
  # have raw >= 60 Nm on 12-16 % of frames in short spikes). The controller's gain path and every other state stay the
  # build's (with the 43b scale); a copy of the gain path without the scale (gain, Phase 97 reference, Phase 107c shadow:
  # four scalars) runs alongside, and as the last step on the message gain - not on a hand frame, and not while a cap or
  # climb-back of the chain is engaged or changed the gain this frame - the message carries max(gain, that copy). A hand
  # frame sends the build's message exactly. The lift is refused while any cap / climb-back of the chain is engaged
  # (Phase 162's cc_gain_cap included) and never rises faster than the gain path's own rise cap from the last message.
  # Kill: ACCEL_YIELD_CURVE_KEEP = False (= this build without Phase 176; with CMD_CATCHUP and TX_ENVELOPE_PASSIVE off too,
  # d2e16f2463).
  ACCEL_YIELD_CURVE_KEEP           = True
  ACCEL_YIELD_CURVE_K              = 1.0e-3   # 1/m, op's request (the command angle)
  ACCEL_YIELD_CURVE_ALAT           = 0.3      # m/s^2, v^2 |k_req|
  ACCEL_YIELD_CURVE_MIN_KPH        = 40.0
  ACCEL_YIELD_CURVE_HOLD_FRAMES    = 50       # 0.5 s
  ACCEL_YIELD_CURVE_BLINKER_FRAMES = 100      # 1 s since the last blinker / lane-change frame
  ACCEL_YIELD_CURVE_NM             = 60.0     # raw column torque
  ACCEL_YIELD_CURVE_HAND_FRAMES    = 5
  ACCEL_YIELD_CURVE_QUIET_FRAMES   = 50       # 0.5 s since the last hand frame
  # Phase 183 (report 213): the Phase 83 avoidance release off the wire, car side. controlsd keeps the release in its request
  # and publishes what it withholds (CarControlSP.laneAvoidWithheldDeg: the lane terms with the release weight at 1 minus
  # the lane terms sent, wheel deg). On a frame without a hand the bus angle carries it (q = round(w x add / 0.1 deg),
  # |add| <= LANE_AVOID_OFF_WIRE_MAX_DEG), so a hands-off car is held by the lane terms as without the release (corner
  # entries where the release took the plan's corner cut for an avoidance - report 206 / 211). The last step on the bus
  # angle before Phase 172's: after the zero-offset shift (155 / 156), the trend catch-up (162) and the Phase 176 gain lift,
  # so everything before it is the build with the switch off and (gain, bus) arriving there IS that build's message.
  #  - Hand frame (hard: EPS flag, driver_pressed, raw |torque| >= LANE_AVOID_OFF_WIRE_HARD_NM (< FAST_RETURN_NM: every
  #    strict frame), no STEERING_ANGLE_2; or a held hand): q goes at once into the range that only moves the bus toward
  #    the wheel in BOTH angle frames (steeringAngleDeg, STEERING_ANGLE_2), never past either (Phase 162's hand range), so
  #    the incoming gain x |bus - wheel| is not above the incoming message's. Where the panda window cannot get it there
  #    in that frame the message gain is lowered by the force ratio (0 across the wheel) and climbs back at the 37a rise
  #    cap - with the pre-turn removal on (Phase 182) once, in that last step, on the angle really sent. So a strict frame never carries more gain or force than the build with the switch off. HOD is not read.
  #  - Held hand (EPS flag, driver_pressed, raw >= SOFT_NM for SOFT_FRAMES or >= LIGHT_NM for LIGHT_FRAMES in a row): the
  #    weight w goes to 0 over FADE_OUT_FRAMES (Phase 190, below; the whole add comes off: a hand-held avoidance keeps the
  #    build's behaviour); after QUIET_FRAMES without one, w back to 1 over FADE_IN_FRAMES. A one-frame torque spike in a
  #    hands-off curve is a hard frame (hand range for that frame) but not a held hand.
  #  - w = 0 as well: a blinker, the Phase 112 lane-change hold, rain mode, the factory-LFA follow band, a rejected echo; a
  #    passive frame (no add; it restarts from 0 inside the window). A Phase 151 slip hold: never further out on the held
  #    side.
  #  - Panda window: the bus stays within the governor's window from this step's bus angle of last frame (STEERING_ANGLE_2
  #    after a rejected echo). At the lateral-acceleration envelope, where the window holds neither last frame's add nor
  #    the one asked for, the add shrinks toward 0 only as far as the window needs (never past 0; a drop to 0 in one
  #    frame would move the bus back by the whole add, beyond the panda's rate window); where the incoming bus itself
  #    left that window (the build's own resync jump) the add nearest to the window between 0 and last frame's: the bus
  #    never moves farther in one frame than the incoming one.
  #  - With the add at 0 the incoming message goes out untouched (after a cut: the climb-back only).
  # Kill: LANE_AVOID_RELEASE_OFF_WIRE = False (= 6629c4257b's message and controller state; controlsd's field is then
  # telemetry only. controlsd LANE_AVOID_WITHHELD = False publishes 0 and has the same effect on the car).
  # Phase 190 (report 221): the add leaves the bus gently. In a hands-off curve the road alone brings raw torque over the
  # held-hand limits, and the wheel has followed the add: taking all of it off at the panda rate turned the wheel 1 - 3 deg
  # to the inside within 0.05 s (in 45 drives 88 % of these with HOD 0), and pulled against a hand that had just arrived.
  # Now w goes to 0 over FADE_OUT_FRAMES while a hand holds, and q moves at most STEPS x 0.1 deg per frame, whatever takes
  # the add off (hand, blinker, lane change, controlsd's cut to 0). A hard frame (every strict frame) still puts q at once
  # into the hand range, and the panda window goes first: gain and force on a strict frame stay at or below the message
  # before both angle steps (this one and the pre-turn removal of Phase 182).
  #  - A play on the SUM (PLAY): the incoming angle comes in 0.1 deg steps and the add in 0.1 deg steps, in a curve mostly
  #    the other way and at other frames: the bus turned back at every pair of them, however smooth both are (turns of 0.1
  #    deg +65 % while an add was on). The bus now stays where it was last frame as long as an add of up to PLAY steps less
  #    than the one asked for holds it there: never more than the add asked for, never the other side, 0 stays 0. Not on a
  #    hard frame.
  #  - A limit against the wheel (AHEAD): on a frame without a hand the add stands at most AHEAD steps beyond the wheel (in
  #    both angle frames). The add lets the wheel come out, it does not push it out; and a one-frame torque pulse of the
  #    road finds nothing beyond the wheel that would have to come off or cost gain. It goes before the play and the steps.
  # Kill: LANE_AVOID_OFF_WIRE_GENTLE = False (= 692ba1d39c's message and controller state); PLAY = 0, AHEAD = 1000 (alone).
  LANE_AVOID_OFF_WIRE_GENTLE         = True
  LANE_AVOID_OFF_WIRE_FADE_OUT_FRAMES = 50    # w 1 -> 0 over 0.5 s under a held hand
  LANE_AVOID_OFF_WIRE_STEPS          = 1      # 0.1 deg per frame (10 deg/s) at most, on and off
  LANE_AVOID_OFF_WIRE_PLAY           = 1      # 0.1 deg steps of play on incoming angle + add (0: none)
  LANE_AVOID_OFF_WIRE_AHEAD          = 3      # 0.1 deg steps the add may stand beyond the wheel without a hand (1000: no limit)
  # Phase 191 (report 222): without a hand an add that turns the wheel less falls one step every FALL_FRAMES frames (3.3 deg/s;
  # one that turns it more, after an S-bend has changed side, still leaves at the step limit): rain mode, a blinker
  # or lost lane lines took up to 2.5 deg off within 0.25 s, a wheel movement the build without the add does not have. And a
  # hand that pushes the way the add points keeps the add, inside the hand range: taking it off turned the bus against a
  # driver who nudges to the outside of a curve (force over 0.5 s 1.07 against 0.60 without the add). 1 / False: Phase 190.
  LANE_AVOID_OFF_WIRE_FALL_FRAMES    = 3
  LANE_AVOID_OFF_WIRE_FALL_MIN       = 3      # 0.1 deg steps still to go before the slow fall applies
  LANE_AVOID_OFF_WIRE_KEEP_WITH_HAND = True
  LANE_AVOID_RELEASE_OFF_WIRE        = True
  LANE_AVOID_OFF_WIRE_MAX_DEG        = 3.0    # |add| on the bus at most (wheel deg)
  LANE_AVOID_OFF_WIRE_HARD_NM        = 115.0  # raw column torque: hand range that frame (below FAST_RETURN_NM: every strict frame)
  LANE_AVOID_OFF_WIRE_SOFT_NM        = 90.0   # raw: a held hand after SOFT_FRAMES in a row
  LANE_AVOID_OFF_WIRE_SOFT_FRAMES    = 3
  LANE_AVOID_OFF_WIRE_LIGHT_NM       = 60.0   # raw: a held hand after LIGHT_FRAMES in a row (the Phase 158 / 176 light hand)
  LANE_AVOID_OFF_WIRE_LIGHT_FRAMES   = 5
  LANE_AVOID_OFF_WIRE_QUIET_FRAMES   = 30     # 0.3 s without a held hand before the add comes back
  LANE_AVOID_OFF_WIRE_FADE_IN_FRAMES = 50     # then w 0 -> 1 over 0.5 s
  ANCHOR_HOLD_NM           = 150.0    # driver-torque domain
  ANCHOR_HOLD_LOW_FRAMES   = 10       # 0.1 s below ANCHOR_HOLD_NM ends the hold
  REANCHOR_ARM_NM          = 100.0
  REANCHOR_ARM_FRAMES      = 30
  REANCHOR_ARM_CAP_FRAMES  = 100
  REANCHOR_FIRE_NM         = 30.0
  # Phase 30: the one-shot fires only AT the release edge (within 3 frames
  # of the torque falling below FIRE). Divergence stored during the grip is
  # by definition present at that instant; anything that appears later is
  # op's OWN post-release approach progress (VM builds 2° in ~0.1 s), and
  # dumping that re-anchored the handover once per release (harness: a
  # -1.9° wrong-direction step at frame 11 with a 20-frame window).
  REANCHOR_EDGE_FRAMES     = 3
  REANCHOR_MIN_DIV_DEG     = 2.0
  # 2 s anchor-episode memory for the re-anchor gate. Set by the PRESSED
  # anchor arms only (a blinker-arm anchor is not grip evidence — G3 review:
  # including it produced 129 context-free hands-off fires). Measured
  # anchor->release gap (n=440): p50 0.30 / p90 1.86 / p95 3.00 s — the 2 s
  # window covers ~91%; the 9.1% slower-easing tail is an accepted residual.
  REANCHOR_RECENT_FRAMES   = 200
  # Boost hold-off window: only the first 0.25 s after an anchor frame — the
  # recovery transient. Reusing the full 2 s memory suppressed the boost on
  # 26.1% of hands-off frames (G1 review, worse than the rejected v1 gate);
  # 20-30 frames lands at ~7-9%.
  BOOST_HOLDOFF_FRAMES     = 25
  # Phase 30: the Phase 29/29b divergence LEASH (REANCHOR_LEASH_DEG 2.0 +
  # LEASH_WHEEL_LP/SNAP) was REMOVED — torque cannot distinguish a resting
  # hand from a released one (hands-off driver_tq p50 40.6 / p75 111), so
  # the clamp equally pinned apply to a free, caster-unwinding wheel:
  # corpus audit measured 36 urgent-regrab windows in the pinned state,
  # including a field lane-departure (0x47 seg15, Namsan-3 tunnel
  # approach). Its target class (rigid slow-ease slam) was model-only and
  # stays covered by the one-shot dump + recovery taper + VM rate limits.
  # Torque-gated rescues capped out at 50-53% coverage (silence-timeout /
  # arm-budget, both defeated by hands-off torque noise). See the Phase 30
  # commit for the full audit.

  # Phase 6d angle-aware passive thresholds. Drivelog 0000002[01]
  # (94.7k frames, Phase 6c build b6e5842) showed sustained-grip
  # self-centering fight: at |wheel| 190-200° with 307-348 Nm grip,
  # mean B1 blend reached 0.88-0.94 (op committed to wheel-follow)
  # while the caster naturally returned the wheel — MDPS therefore
  # held an active torque target on every new frame. Driving STEER_REQ
  # to 0 in this regime lets the wheel coast freely on the caster.
  #   - ENTER_WHEEL_DEG = 40°: clearly above gentle-curve wheel range
  #     (highway typically <30°, lane changes <20°), so the latch
  #     never trips during ordinary lane-keeping.
  #   - ENTER_TORQUE_NM = 60: above the light-grip p90 (~92 Nm) so
  #     resting hands do not arm the latch, but well below the
  #     active-driver p25 (~250 Nm) range.
  #   - EXIT_TORQUE_NM  = 30: 30 Nm hysteresis band; sits comfortably
  #     above the ±5 Nm CAN noise floor so noise does not chatter.
  # Phase 14-1: the original 60/30 Nm thresholds sit inside the +90..180 Nm
  # column-torque offset band (hands-off |tq| p50=156/p90=284 on 0x2a-0x2d):
  # exit <30 Nm was near-impossible while moving (sticky passive, 69% of
  # gentle low-speed time) and the 30 Nm boundary flapped. Entry now keys on
  # debounced steeringPressed at the 40° geometry gate; exit is a sustained
  # let-go (!pressed & <260 Nm for EXIT_FRAMES), mirroring the 13a latch.
  # Phase 26: entry keys on the hold-compensated driver_pressed — the raw
  # pairing self-triggered in hands-off curves: a >= 40° curve at speed
  # generates hold torque past the raw pressed threshold (202 geo-entry
  # candidate episodes on 0x36-0x3d), dropping op passive mid-curve with
  # nobody on the wheel. The EXIT threshold stays at the raw 260: the exit
  # test only runs while angle-passive holds op passive, where Phase 26b
  # gates hold_comp to 0 — driver_tq == raw, and G1 measured the rolling-
  # passive hands-off bar at p50 147-233 Nm (sustained floor p50 158), so a
  # 160 exit would stick the latch in half the measured windows. 260 keeps
  # the validated 14-1 exit semantics unchanged.
  ANGLE_PASSIVE_ENTER_WHEEL_DEG = 40.0
  ANGLE_PASSIVE_EXIT_TORQUE_NM  = 260.0
  ANGLE_PASSIVE_EXIT_FRAMES     = 50      # 0.5 s sustained let-go
  # Phase 6f-3 low-speed intent-disagreement OR-arm. The 6d-1 wheel-angle
  # gate (>= 40°) misses the case where the driver pushes hard while the
  # wheel is still near-straight and op commands the opposite direction.
  # ccnc-drivelog routes 0x3c-0x3f (9899a611, 152 min): 137 sign-disagree
  # clusters over 13,285 frames covering 16-28% of low-speed op-active
  # time, with ~55% of clusters at |wheel|<10°. OR-arm catches them while
  # reusing the existing 5-frame sustain and torque-only exit.
  INTENT_DISAGREE_VEGO_MS    = 30.0 / 3.6   # ≤30 km/h
  # Phase 14-1: 30 -> 260 Nm. At 30 Nm the sign test read the sensor offset,
  # not the driver (a coin flip), and flapped around the low-torque tail.
  # 260 clears the offset so an arm means a REAL opposing push; 0.3 s sustain
  # replaces the shared 5-frame counter for this path.
  INTENT_DISAGREE_TQ_MIN_NM  = 160.0   # Phase 26: driver-domain (was raw 260)
  INTENT_DISAGREE_DELTA_DEG  = 5.0           # |apply_angle_last - wheel|
  INTENT_DISAGREE_SUSTAIN_FRAMES = 30        # 0.3 s
  # Phase 6e-1 transient-blip filter. The Phase 6d entry conjunction
  # is met by sub-50 ms wheel spikes (road bumps, sensor noise) when
  # combined with a driver's reactive grip — once latched, the
  # torque-only exit holds STEER_REQ=0 across the entire reactive
  # window even though no genuine driver-active turn occurred.
  # Require 5 consecutive frames (50 ms) of entry conjunction before
  # latching, mirroring the Phase 5e VM_REJECT_FORCE_PASSIVE_FRAMES
  # 1-counter pattern. Exit and stay-zone behaviour are unchanged.
  ANGLE_PASSIVE_MIN_ENTER_FRAMES = 5

  def __init__(self, CP):
    self.STEER_DELTA_UP = 3
    self.STEER_DELTA_DOWN = 7
    self.STEER_DRIVER_ALLOWANCE = 50
    self.STEER_DRIVER_MULTIPLIER = 2
    self.STEER_DRIVER_FACTOR = 1
    self.STEER_THRESHOLD = 150
    self.STEER_STEP = 1  # 100 Hz

    if CP.flags & HyundaiFlags.CANFD:
      self.STEER_MAX = 270
      self.STEER_DRIVER_ALLOWANCE = 250
      self.STEER_DRIVER_MULTIPLIER = 2
      self.STEER_THRESHOLD = 250
      self.STEER_DELTA_UP = 2
      self.STEER_DELTA_DOWN = 3
      if CP.flags & HyundaiFlags.CCNC:
        self.STEER_STEP = 1  # 100 Hz — matches panda safety frequency
        self.STEER_THRESHOLD = 350  # angle-control: EPS reaction inflates torque

    # To determine the limit for your car, find the maximum value that the stock LKAS will request.
    # If the max stock LKAS request is <384, add your car to this list.
    elif CP.carFingerprint in (CAR.GENESIS_G80, CAR.HYUNDAI_ELANTRA, CAR.HYUNDAI_ELANTRA_GT_I30, CAR.HYUNDAI_IONIQ,
                               CAR.HYUNDAI_IONIQ_EV_LTD, CAR.HYUNDAI_SANTA_FE_PHEV_2022, CAR.HYUNDAI_SONATA_LF, CAR.KIA_FORTE, CAR.KIA_NIRO_PHEV,
                               CAR.KIA_OPTIMA_H, CAR.KIA_OPTIMA_H_G4_FL, CAR.KIA_SORENTO):
      self.STEER_MAX = 255

    # these cars have significantly more torque than most HKG; limit to 70% of max
    elif CP.flags & HyundaiFlags.ALT_LIMITS:
      self.STEER_MAX = 270
      self.STEER_DELTA_UP = 2
      self.STEER_DELTA_DOWN = 3

    elif CP.flags & HyundaiFlags.ALT_LIMITS_2:
      self.STEER_MAX = 170
      self.STEER_DELTA_UP = 2
      self.STEER_DELTA_DOWN = 3

    # Default for most HKG
    else:
      self.STEER_MAX = 384


# Phase 162: every strict hand frame (raw |torque| >= FAST_RETURN_NM) must be a hard frame of the catch-up step,
# and the soft range starts at or below the hard one
assert CarControllerParams.CMD_CATCHUP_HARD_NM < CarControllerParams.FAST_RETURN_NM
assert CarControllerParams.CMD_CATCHUP_SOFT_NM <= CarControllerParams.CMD_CATCHUP_HARD_NM
assert (CarControllerParams.MDPS_ZERO_COMP_HAND_NM <= CarControllerParams.MDPS_ZERO_CUT_HARD_NM
        <= CarControllerParams.CMD_CATCHUP_HARD_NM)   # Phase 213: every strict frame is a hard frame
# Phase 215: the raw-torque leg of the strict frame is never below the let-go level and stays below the EPS flag's release level
assert CarControllerParams.FAST_RETURN_NM <= CarControllerParams.RAW_PRESS_NM < CarControllerParams.FAST_RETURN_TOP_NM
# Phase 183: every strict hand frame is a hard frame of the avoidance add (the add comes off / the force cap applies)
assert CarControllerParams.LANE_AVOID_OFF_WIRE_HARD_NM < CarControllerParams.FAST_RETURN_NM
assert CarControllerParams.LANE_AVOID_OFF_WIRE_LIGHT_NM <= CarControllerParams.LANE_AVOID_OFF_WIRE_SOFT_NM <= CarControllerParams.LANE_AVOID_OFF_WIRE_HARD_NM


class HyundaiSafetyFlags(IntFlag):
  EV_GAS = 1
  HYBRID_GAS = 2
  LONG = 4
  CAMERA_SCC = 8
  CANFD_LKA_STEER_MSG = 16
  CANFD_ALT_BUTTONS = 32
  ALT_LIMITS = 64
  CANFD_LKA_STEER_MSG_ALT = 128
  FCEV_GAS = 256
  ALT_LIMITS_2 = 512
  CANFD_ANGLE_STEERING = 1024
  # i6nv3 port: our CCNC safety param moved off 1024 (collides with upstream
  # CANFD_ANGLE_STEERING). The C header must allocate the same bit.
  CCNC = 2048


# Hyundai/Kia/Genesis SCC (Smart Cruise Control) and steering architecture:
#
# CAN cars:
#   - Default: Radar sends SCC messages on bus 0. For longitudinal control, disable radar
#     (0x7d0) and send our own SCC messages. AEB is lost since radar is disabled.
#   - CAMERA_SCC: Camera sends SCC and AEB/FCA messages (all on bus 2). Block camera SCC
#     and send our own. Stock FCA/AEB messages from camera are forwarded through.
#
# CAN-FD cars:
#   - CANFD_LKA_STEER_MSG (typically HDA2 with ADAS ECU): Camera sends LKA steering
#     message, ADAS DRV ECU forwards it as LFA to MDPS. For longitudinal, disable ADAS
#     ECU (0x730) and send ACC on ECAN. OP also suppresses LFA from ADAS ECU to prevent
#     fighting. Some cars lack the ADAS ECU (long not available).
#   - Non-LKA (HDA1): Camera sends LFA steering directly to MDPS (no ADAS ECU).
#     + CANFD_CAMERA_SCC: Camera also sends SCC (no CANFD_RADAR_SCC flag set).
#       Block camera SCC and send our own.
#     + CANFD_RADAR_SCC: Radar handles SCC instead.
#       Disable radar (0x7d0 on ECAN) for longitudinal.
#   - CANFD_NO_RADAR_DISABLE: Some CAN-FD cars refuse the communication control disable
#     request (0x7F2822 'conditions not correct') — longitudinal not available.

class HyundaiFlags(IntFlag):
  # Dynamic Flags

  # Default assumption: all cars use LFA (ADAS) steering from the camera (HDA1).
  # CANFD_LKA_STEER_MSG/CANFD_LKA_STEER_MSG_ALT cars typically have both LKA (camera) and LFA (ADAS) steering messages,
  # with LKA commands forwarded to the ADAS DRV ECU.
  # Most HDA2 trims are assumed to be equipped with the ADAS DRV ECU, though some variants may not be equipped with one.
  CANFD_LKA_STEER_MSG = 1
  CANFD_ALT_BUTTONS = 2
  CANFD_ALT_GEARS = 2 ** 2
  CANFD_CAMERA_SCC = 2 ** 3

  ALT_LIMITS = 2 ** 4
  CANFD_ENABLE_BLINKERS = 2 ** 5
  CANFD_ALT_GEARS_2 = 2 ** 6
  SEND_LFA = 2 ** 7
  USE_FCA = 2 ** 8
  CANFD_LKA_STEER_MSG_ALT = 2 ** 9

  # these cars use a different gas signal
  HYBRID = 2 ** 10
  EV = 2 ** 11

  # Static flags

  # If 0x500 is present on bus 1 it probably has a Mando radar outputting radar points.
  # If no points are outputted by default it might be possible to turn it on using  selfdrive/debug/hyundai_enable_radar_points.py
  MANDO_RADAR = 2 ** 12
  CANFD = 2 ** 13

  # The radar does SCC on these cars when HDA I, rather than the camera
  CANFD_RADAR_SCC = 2 ** 14
  # The camera does SCC on these cars, rather than the radar
  CAMERA_SCC = 2 ** 15
  CHECKSUM_CRC8 = 2 ** 16
  CHECKSUM_6B = 2 ** 17

  # these cars require a special panda safety mode due to missing counters and checksums in the messages
  LEGACY = 2 ** 18

  # these cars have not been verified to work with longitudinal yet - radar disable, sending correct messages, etc.
  UNSUPPORTED_LONGITUDINAL = 2 ** 19

  # These CAN FD cars do not accept communication control to disable the ADAS ECU,
  # responds with 0x7F2822 - 'conditions not correct'
  CANFD_NO_RADAR_DISABLE = 2 ** 20

  CLUSTER_GEARS = 2 ** 21
  TCU_GEARS = 2 ** 22

  MIN_STEER_32_MPH = 2 ** 23

  HAS_LDA_BUTTON = 2 ** 24

  FCEV = 2 ** 25

  ALT_LIMITS_2 = 2 ** 26

  CCNC = 2 ** 27

  # These cars use different CAN addresses for doors, seatbelts, and blinkers
  CANFD_ALT_DOORS_BLINKERS = 2 ** 28

  # upstream hkg-angle-steering-2025 platforms (Sportage HEV 2026 etc.) —
  # restored on a fresh bit after colliding with our CCNC at 2**27
  CANFD_ANGLE_STEERING = 2 ** 29


@dataclass
class HyundaiCarDocs(CarDocs):
  package: str = "Smart Cruise Control (SCC)"


@dataclass
class HyundaiNonSccCarDocs(CarDocs):
  package: str = "No Smart Cruise Control (Non-SCC)"
  support_type: SupportType = SupportType.COMMUNITY
  support_link: str = "community"


@dataclass
class HyundaiPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "hyundai_can_generated"})

  def init(self):
    if self.flags & HyundaiFlags.MANDO_RADAR:
      self.dbc_dict = {Bus.pt: "hyundai_can_generated", Bus.radar: 'hyundai_kia_mando_front_radar_generated'}

    if self.flags & HyundaiFlags.MIN_STEER_32_MPH:
      self.specs = self.specs.override(minSteerSpeed=32 * CV.MPH_TO_MS)


@dataclass
class HyundaiNonSccPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "hyundai_can_generated"})

  def init(self):
    self.sp_flags |= HyundaiFlagsSP.NON_SCC

    if self.flags & HyundaiFlags.MIN_STEER_32_MPH:
      self.specs = self.specs.override(minSteerSpeed=32 * CV.MPH_TO_MS)


@dataclass
class HyundaiCanFDPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "hyundai_canfd_generated"})

  def init(self):
    self.flags |= HyundaiFlags.CANFD


class CAR(Platforms):
  # Hyundai
  HYUNDAI_AZERA_6TH_GEN = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Azera 2022", "All", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=1600, wheelbase=2.885, steerRatio=14.5),
  )
  HYUNDAI_AZERA_HEV_6TH_GEN = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Azera Hybrid 2019", "All", car_parts=CarParts.common([CarHarness.hyundai_c])),
      HyundaiCarDocs("Hyundai Azera Hybrid 2020", "All", car_parts=CarParts.common([CarHarness.hyundai_k])),
    ],
    CarSpecs(mass=1675, wheelbase=2.885, steerRatio=14.5),
    flags=HyundaiFlags.HYBRID,
  )
  HYUNDAI_AZERA_HEV_7TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai AZERA Hybrid (with HDA II & LFA2) 2025", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_s])),
    ],
    CarSpecs(mass=1720, wheelbase=2.895, steerRatio=13.5),
    flags=HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  HYUNDAI_ELANTRA = HyundaiPlatformConfig(
    [
      # TODO: 2017-18 could be Hyundai G
      HyundaiCarDocs("Hyundai Elantra 2017-18", min_enable_speed=19 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_b])),
      HyundaiCarDocs("Hyundai Elantra 2019", min_enable_speed=19 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_g])),
    ],
    # steerRatio: 14 is Stock | Settled Params Learner values are steerRatio: 15.401566348670535, stiffnessFactor settled on 1.0081302973865127
    CarSpecs(mass=1275, wheelbase=2.7, steerRatio=15.4, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.LEGACY | HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.MIN_STEER_32_MPH,
  )
  HYUNDAI_ELANTRA_GT_I30 = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Elantra GT 2017-20", car_parts=CarParts.common([CarHarness.hyundai_e])),
      HyundaiCarDocs("Hyundai i30 2017-19", car_parts=CarParts.common([CarHarness.hyundai_e])),
    ],
    HYUNDAI_ELANTRA.specs,
    flags=HyundaiFlags.LEGACY | HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.MIN_STEER_32_MPH,
  )
  HYUNDAI_ELANTRA_2021 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Elantra 2021-23", video="https://youtu.be/_EdYQtV52-c", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=2800 * CV.LB_TO_KG, wheelbase=2.72, steerRatio=12.9, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_ELANTRA_HEV_2021 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Elantra Hybrid 2021-23", video="https://youtu.be/_EdYQtV52-c",
                    car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=3017 * CV.LB_TO_KG, wheelbase=2.72, steerRatio=12.9, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.CHECKSUM_CRC8 | HyundaiFlags.HYBRID,
  )
  HYUNDAI_GENESIS = HyundaiPlatformConfig(
    [
      # TODO: check 2015 packages
      HyundaiCarDocs("Hyundai Genesis 2015-16", min_enable_speed=19 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_j])),
      HyundaiCarDocs("Genesis G80 2017", "All", min_enable_speed=19 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_j])),
    ],
    CarSpecs(mass=2060, wheelbase=3.01, steerRatio=16.5, minSteerSpeed=60 * CV.KPH_TO_MS),
    flags=HyundaiFlags.CHECKSUM_6B | HyundaiFlags.LEGACY,
  )
  HYUNDAI_IONIQ = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Hybrid 2017-19", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.HYBRID | HyundaiFlags.MIN_STEER_32_MPH,
  )
  HYUNDAI_IONIQ_HEV_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Hybrid 2020-22", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.HYBRID | HyundaiFlags.LEGACY,
  )
  HYUNDAI_IONIQ_EV_LTD = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Electric 2019", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.EV | HyundaiFlags.LEGACY | HyundaiFlags.MIN_STEER_32_MPH,
  )
  HYUNDAI_IONIQ_EV_2020 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Electric 2020", "All", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.EV,
  )
  HYUNDAI_IONIQ_PHEV_2019 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Plug-in Hybrid 2019", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.HYBRID | HyundaiFlags.MIN_STEER_32_MPH,
  )
  HYUNDAI_IONIQ_PHEV = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq Plug-in Hybrid 2020-22", "All", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=1490, wheelbase=2.7, steerRatio=13.73, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.HYBRID,
  )
  HYUNDAI_KONA = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona 2020", min_enable_speed=6 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_b]))],
    CarSpecs(mass=1275, wheelbase=2.6, steerRatio=13.42, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.ALT_LIMITS,
  )
  HYUNDAI_KONA_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona 2022-23", car_parts=CarParts.common([CarHarness.hyundai_o]))],
    CarSpecs(mass=1491, wheelbase=2.6, steerRatio=13.42, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CAMERA_SCC | HyundaiFlags.ALT_LIMITS_2,
  )
  HYUNDAI_KONA_2ND_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona (without HDA II) 2024-25", car_parts=CarParts.common([CarHarness.hyundai_l]))],
    CarSpecs(mass=1590, wheelbase=2.66, steerRatio=13.6, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_KONA_HEV_2ND_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona Hybrid (without HDA II) 2024", car_parts=CarParts.common([CarHarness.hyundai_l]))],
    CarSpecs(mass=1590, wheelbase=2.66, steerRatio=13.6, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_KONA_EV = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona Electric 2018-21", car_parts=CarParts.common([CarHarness.hyundai_g]))],
    CarSpecs(mass=1685, wheelbase=2.6, steerRatio=13.42, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.EV | HyundaiFlags.ALT_LIMITS,
  )
  HYUNDAI_KONA_EV_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona Electric 2022-23", car_parts=CarParts.common([CarHarness.hyundai_o]))],
    CarSpecs(mass=1743, wheelbase=2.6, steerRatio=13.42, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CAMERA_SCC | HyundaiFlags.EV | HyundaiFlags.ALT_LIMITS,
  )
  HYUNDAI_KONA_EV_2ND_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Kona Electric (with HDA II, Korea only) 2023", video="https://www.youtube.com/watch?v=U2fOCmcQ8hw",
                    car_parts=CarParts.common([CarHarness.hyundai_r])),
      HyundaiCarDocs("Hyundai Kona Electric (without HDA II) 2024", car_parts=CarParts.common([CarHarness.hyundai_a])),
    ],
    CarSpecs(mass=1740, wheelbase=2.66, steerRatio=13.6, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_NO_RADAR_DISABLE | HyundaiFlags.CCNC,
  )
  HYUNDAI_KONA_HEV = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Kona Hybrid 2020", car_parts=CarParts.common([CarHarness.hyundai_i]))],  # TODO: check packages,
    CarSpecs(mass=1425, wheelbase=2.6, steerRatio=13.42, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.HYBRID | HyundaiFlags.ALT_LIMITS,
  )
  HYUNDAI_NEXO_1ST_GEN = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Nexo 2021", "All", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=3990 * CV.LB_TO_KG, wheelbase=2.79, steerRatio=14.19),  # https://www.hyundainews.com/assets/documents/original/42768-2021NEXOProductGuideSpecs.pdf
    flags=HyundaiFlags.FCEV,
  )
  HYUNDAI_SANTA_FE = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Fe 2019-20", "All", video="https://youtu.be/bjDR0YjM__s",
                    car_parts=CarParts.common([CarHarness.hyundai_d]))],
    CarSpecs(mass=3982 * CV.LB_TO_KG, wheelbase=2.766, steerRatio=16.55, tireStiffnessFactor=0.82),
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_SANTA_FE_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Fe 2021-23", "All", video="https://youtu.be/VnHzSTygTS4",
                    car_parts=CarParts.common([CarHarness.hyundai_l]))],
    HYUNDAI_SANTA_FE.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_SANTA_FE_HEV_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Fe Hybrid 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_l]))],
    HYUNDAI_SANTA_FE.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8 | HyundaiFlags.HYBRID,
  )
  HYUNDAI_SANTA_FE_PHEV_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Fe Plug-in Hybrid 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_l]))],
    HYUNDAI_SANTA_FE.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8 | HyundaiFlags.HYBRID,
  )
  HYUNDAI_SONATA = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Sonata 2020-23", "All", video="https://www.youtube.com/watch?v=ix63r9kE3Fw",
                   car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=1513, wheelbase=2.84, steerRatio=13.27 * 1.15, tireStiffnessFactor=0.65),  # 15% higher at the center seems reasonable
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_SONATA_2024 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Sonata (without HDA II) 2024-25", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=1556, wheelbase=2.84, steerRatio=12.81),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_SONATA_LF = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Sonata 2018-19", car_parts=CarParts.common([CarHarness.hyundai_e]))],
    CarSpecs(mass=1536, wheelbase=2.804, steerRatio=13.27 * 1.15),  # 15% higher at the center seems reasonable
    flags=HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.TCU_GEARS,
  )
  HYUNDAI_STARIA_4TH_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Staria 2023", "All", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=2205, wheelbase=3.273, steerRatio=11.94),  # https://www.hyundai.com/content/dam/hyundai/au/en/models/staria-load/premium-pip-update-2023/spec-sheet/STARIA_Load_Spec-Table_March_2023_v3.1.pdf
  )
  HYUNDAI_TUCSON = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Tucson 2021", min_enable_speed=19 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_l])),
      HyundaiCarDocs("Hyundai Tucson Diesel 2019", car_parts=CarParts.common([CarHarness.hyundai_l])),
    ],
    CarSpecs(mass=3520 * CV.LB_TO_KG, wheelbase=2.67, steerRatio=16.1, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.TCU_GEARS,
  )
  HYUNDAI_PALISADE = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Palisade 2020-22", "All", video="https://youtu.be/TAnDqjF4fDY?t=456", car_parts=CarParts.common([CarHarness.hyundai_h])),
      HyundaiCarDocs("Kia Telluride 2020-22", "All", car_parts=CarParts.common([CarHarness.hyundai_h])),
    ],
    CarSpecs(mass=1999, wheelbase=2.9, steerRatio=15.6 * 1.15, tireStiffnessFactor=0.63),
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_VELOSTER = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Veloster 2019-20", min_enable_speed=5. * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_e]))],
    CarSpecs(mass=2917 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75 * 1.15, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.LEGACY | HyundaiFlags.TCU_GEARS,
  )
  HYUNDAI_SONATA_HYBRID = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Sonata Hybrid 2020-23", "All", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    HYUNDAI_SONATA.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8 | HyundaiFlags.HYBRID,
  )
  HYUNDAI_SONATA_HEV_2024 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Sonata Hybrid (without HDA II) 2024-25", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=1616, wheelbase=2.84, steerRatio=13.27),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_IONIQ_5 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Ioniq 5 (Southeast Asia and Europe only) 2022-24", "All", car_parts=CarParts.common([CarHarness.hyundai_q])),
      HyundaiCarDocs("Hyundai Ioniq 5 (without HDA II) 2022-24", "Highway Driving Assist", car_parts=CarParts.common([CarHarness.hyundai_k])),
      HyundaiCarDocs("Hyundai Ioniq 5 (with HDA II) 2022-24", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_q])),
    ],
    CarSpecs(mass=1948, wheelbase=2.97, steerRatio=14.26, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.EV,
  )
  HYUNDAI_IONIQ_5_N = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq 5 N (with HDA II) 2024", car_parts=CarParts.common([CarHarness.hyundai_s]))],
    CarSpecs(mass=2205, wheelbase=3.00, steerRatio=14.26, tireStiffnessFactor=1.3),
    flags=HyundaiFlags.EV | HyundaiFlags.CCNC,
  )
  HYUNDAI_IONIQ_6 = HyundaiCanFDPlatformConfig(
    [
        HyundaiCarDocs("Hyundai Ioniq 6 (without HDA II) 2023-24", "Highway Driving Assist", car_parts=CarParts.common([CarHarness.hyundai_l])),
        HyundaiCarDocs("Hyundai Ioniq 6 (with HDA II) 2023-24", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_p])),
    ],
    HYUNDAI_IONIQ_5.specs,
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_NO_RADAR_DISABLE,
  )
  HYUNDAI_IONIQ_6_N = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Ioniq 6 N (with HDA II) 2026", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_s]))],
    CarSpecs(mass=2175, wheelbase=2.965, steerRatio=14.96, tireStiffnessFactor=1.15),
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_NO_RADAR_DISABLE | HyundaiFlags.CCNC | HyundaiFlags.CANFD_ALT_BUTTONS | HyundaiFlags.CANFD_ALT_DOORS_BLINKERS,
  ) 
  HYUNDAI_TUCSON_4TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Tucson 2022", car_parts=CarParts.common([CarHarness.hyundai_n])),
      HyundaiCarDocs("Hyundai Tucson 2023-24", "All", car_parts=CarParts.common([CarHarness.hyundai_n])),
      HyundaiCarDocs("Hyundai Tucson Hybrid 2022-24", "All", car_parts=CarParts.common([CarHarness.hyundai_n])),
      HyundaiCarDocs("Hyundai Tucson Plug-in Hybrid 2024", "All", car_parts=CarParts.common([CarHarness.hyundai_n])),
    ],
    CarSpecs(mass=1630, wheelbase=2.756, steerRatio=13.7, tireStiffnessFactor=0.385),
  )

  HYUNDAI_TUCSON_2025 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Tucson (without HDA II) 2025-26", car_parts=CarParts.common([CarHarness.hyundai_n]))],
    CarSpecs(mass=1630, wheelbase=2.756, steerRatio=13.7, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_TUCSON_HEV_2025 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Tucson Hybrid (without HDA II) 2025", car_parts=CarParts.common([CarHarness.hyundai_n]))],
    CarSpecs(mass=1630, wheelbase=2.756, steerRatio=13.7, tireStiffnessFactor=0.385),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_SANTA_CRUZ_1ST_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Cruz 2022-24", car_parts=CarParts.common([CarHarness.hyundai_n]))],
    # weight from Limited trim - the only supported trim, steering ratio according to Hyundai News https://www.hyundainews.com/assets/documents/original/48035-2022SantaCruzProductGuideSpecsv2081521.pdf
    CarSpecs(mass=1870, wheelbase=3, steerRatio=14.2),
  )
  HYUNDAI_SANTA_CRUZ_2025 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Hyundai Santa Cruz (without HDA II) 2025", car_parts=CarParts.common([CarHarness.hyundai_n]))],
    CarSpecs(mass=1920, wheelbase=3, steerRatio=14.2),
    flags=HyundaiFlags.CCNC,
  )
  HYUNDAI_CUSTIN_1ST_GEN = HyundaiPlatformConfig(
    [HyundaiCarDocs("Hyundai Custin 2023", "All", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=1690, wheelbase=3.055, steerRatio=17),  # mass: from https://www.hyundai-motor.com.tw/clicktobuy/custin#spec_0, steerRatio: from learner
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )

  # Kia
  KIA_FORTE = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Forte 2019-21", min_enable_speed=6 * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_g])),
      HyundaiCarDocs("Kia Forte 2022-23", car_parts=CarParts.common([CarHarness.hyundai_e])),
    ],
    CarSpecs(mass=2878 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75, tireStiffnessFactor=0.5)
  )
  KIA_K4_2025 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia K4 (without HDA II) 2025", car_parts=CarParts.common([CarHarness.hyundai_a])),
      HyundaiCarDocs("Kia K4 (with HDA II) 2025", car_parts=CarParts.common([CarHarness.hyundai_r])),
    ],
    CarSpecs(mass=2987 * CV.LB_TO_KG, wheelbase=2.72, steerRatio=13.4),
    flags=HyundaiFlags.CCNC,
  )
  KIA_K5_2021 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia K5 2021-24", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=3381 * CV.LB_TO_KG, wheelbase=2.85, steerRatio=13.27, tireStiffnessFactor=0.5),  # 2021 Kia K5 Steering Ratio (all trims)
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  KIA_K5_2025 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Kia K5 (without HDA II) 2025", car_parts=CarParts.common([CarHarness.hyundai_m]))],
    CarSpecs(mass=3230 * CV.LB_TO_KG, wheelbase=2.85, steerRatio=13.27),
    flags=HyundaiFlags.CCNC,
  )
  KIA_K5_HEV_2020 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia K5 Hybrid 2020-22", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    KIA_K5_2021.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.CHECKSUM_CRC8 | HyundaiFlags.HYBRID,
  )
  KIA_K7_2017 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia K7 2017", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=1648, wheelbase=2.86, steerRatio=16.8),
  )
  KIA_K8_HEV_1ST_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Kia K8 Hybrid (with HDA II) 2023", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_q]))],
    # mass: https://carprices.ae/brands/kia/2023/k8/1.6-turbo-hybrid, steerRatio: guesstimate from K5 platform
    CarSpecs(mass=1630, wheelbase=2.895, steerRatio=13.27)
  )
  KIA_NIRO_EV = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Niro EV 2019", "All", video="https://www.youtube.com/watch?v=lT7zcG6ZpGo", car_parts=CarParts.common([CarHarness.hyundai_h])),
      HyundaiCarDocs("Kia Niro EV 2020", "All", video="https://www.youtube.com/watch?v=lT7zcG6ZpGo", car_parts=CarParts.common([CarHarness.hyundai_f])),
      HyundaiCarDocs("Kia Niro EV 2021", "All", video="https://www.youtube.com/watch?v=lT7zcG6ZpGo", car_parts=CarParts.common([CarHarness.hyundai_c])),
      HyundaiCarDocs("Kia Niro EV 2022", "All", video="https://www.youtube.com/watch?v=lT7zcG6ZpGo", car_parts=CarParts.common([CarHarness.hyundai_h])),
    ],
    CarSpecs(mass=3543 * CV.LB_TO_KG, wheelbase=2.7, steerRatio=13.6, tireStiffnessFactor=0.385),  # average of all the cars
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.EV,
  )
  KIA_NIRO_EV_2ND_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Niro EV (without HDA II) 2023-25", "All", car_parts=CarParts.common([CarHarness.hyundai_a])),
      HyundaiCarDocs("Kia Niro EV (with HDA II) 2025", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_r])),
    ],
    KIA_NIRO_EV.specs,
    flags=HyundaiFlags.EV,
  )
  KIA_NIRO_PHEV = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Niro Hybrid 2018", min_enable_speed=10. * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_c])),
      HyundaiCarDocs("Kia Niro Plug-in Hybrid 2018-19", "All", min_enable_speed=10. * CV.MPH_TO_MS, car_parts=CarParts.common([CarHarness.hyundai_c])),
      HyundaiCarDocs("Kia Niro Plug-in Hybrid 2020", car_parts=CarParts.common([CarHarness.hyundai_d])),
    ],
    KIA_NIRO_EV.specs,
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.HYBRID | HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.MIN_STEER_32_MPH,
  )
  KIA_NIRO_PHEV_2022 = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Niro Plug-in Hybrid 2021", car_parts=CarParts.common([CarHarness.hyundai_d])),
      HyundaiCarDocs("Kia Niro Plug-in Hybrid 2022", car_parts=CarParts.common([CarHarness.hyundai_f])),
    ],
    KIA_NIRO_EV.specs,
    flags=HyundaiFlags.HYBRID | HyundaiFlags.MANDO_RADAR,
  )
  KIA_NIRO_HEV_2021 = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Niro Hybrid 2021", car_parts=CarParts.common([CarHarness.hyundai_d])),
      HyundaiCarDocs("Kia Niro Hybrid 2022", car_parts=CarParts.common([CarHarness.hyundai_f])),
    ],
    KIA_NIRO_EV.specs,
    flags=HyundaiFlags.HYBRID,
  )
  KIA_NIRO_HEV_2ND_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Kia Niro Hybrid 2023", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    KIA_NIRO_EV.specs,
  )
  KIA_OPTIMA_G4 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Optima 2017", "Advanced Smart Cruise Control",
                    car_parts=CarParts.common([CarHarness.hyundai_b]))],  # TODO: may support 2016, 2018
    CarSpecs(mass=3558 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.LEGACY | HyundaiFlags.TCU_GEARS | HyundaiFlags.MIN_STEER_32_MPH,
  )
  KIA_OPTIMA_G4_FL = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Optima 2019-20", car_parts=CarParts.common([CarHarness.hyundai_g]))],
    CarSpecs(mass=3558 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.TCU_GEARS,
  )
  # TODO: may support adjacent years. may have a non-zero minimum steering speed
  KIA_OPTIMA_H = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Optima Hybrid 2017", "Advanced Smart Cruise Control", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=3558 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.HYBRID | HyundaiFlags.LEGACY,
  )
  KIA_OPTIMA_H_G4_FL = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Optima Hybrid 2019", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=3558 * CV.LB_TO_KG, wheelbase=2.8, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.HYBRID,
  )
  KIA_SELTOS = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Seltos 2021", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=1337, wheelbase=2.63, steerRatio=14.56),
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  KIA_SPORTAGE_5TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Sportage 2023-24", car_parts=CarParts.common([CarHarness.hyundai_n])),
      HyundaiCarDocs("Kia Sportage Hybrid 2023", car_parts=CarParts.common([CarHarness.hyundai_n])),
    ],
    # weight from SX and above trims, average of FWD and AWD version, steering ratio according to Kia News https://www.kiamedia.com/us/en/models/sportage/2023/specifications
    CarSpecs(mass=1725, wheelbase=2.756, steerRatio=13.6),
  )
  KIA_SPORTAGE_HEV_2026 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Sportage Hybrid 2026", car_parts=CarParts.common([CarHarness.hyundai_n])),
    ],
    CarSpecs(mass=1812, wheelbase=2.756, steerRatio=13.7),
  )
  KIA_SORENTO = HyundaiPlatformConfig(
    [
      HyundaiCarDocs("Kia Sorento 2018", "Advanced Smart Cruise Control & LKAS", video="https://www.youtube.com/watch?v=Fkh3s6WHJz8",
                     car_parts=CarParts.common([CarHarness.hyundai_e])),
      HyundaiCarDocs("Kia Sorento 2019", video="https://www.youtube.com/watch?v=Fkh3s6WHJz8", car_parts=CarParts.common([CarHarness.hyundai_e])),
    ],
    CarSpecs(mass=1985, wheelbase=2.78, steerRatio=14.4 * 1.1),  # 10% higher at the center seems reasonable
    flags=HyundaiFlags.CHECKSUM_6B | HyundaiFlags.UNSUPPORTED_LONGITUDINAL,
  )
  KIA_SORENTO_4TH_GEN = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Kia Sorento 2021-23", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    CarSpecs(mass=3957 * CV.LB_TO_KG, wheelbase=2.81, steerRatio=13.5),  # average of the platforms
    flags=HyundaiFlags.CANFD_RADAR_SCC,
  )
  KIA_SORENTO_2024 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Kia Sorento (without HDA II) 2024-25", car_parts=CarParts.common([CarHarness.hyundai_a]))],
    CarSpecs(mass=3957 * CV.LB_TO_KG, wheelbase=2.81, steerRatio=13.5),
    flags=HyundaiFlags.CCNC,
  )
  KIA_SORENTO_HEV_4TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Sorento Hybrid 2021-23", "All", car_parts=CarParts.common([CarHarness.hyundai_a])),
      HyundaiCarDocs("Kia Sorento Plug-in Hybrid 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_a])),
    ],
    CarSpecs(mass=4395 * CV.LB_TO_KG, wheelbase=2.81, steerRatio=13.5),  # average of the platforms
    flags=HyundaiFlags.CANFD_RADAR_SCC,
  )
  KIA_SORENTO_HEV_4TH_GEN_LFA2 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Sorento Hybrid 2026", "All", car_parts=CarParts.common([CarHarness.hyundai_q])),
    ],
    CarSpecs(mass=1970, wheelbase=2.814, steerRatio=13.27, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  KIA_STINGER = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Stinger 2018-20", video="https://www.youtube.com/watch?v=MJ94qoofYw0",
                    car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=1825, wheelbase=2.78, steerRatio=14.4 * 1.15)  # 15% higher at the center seems reasonable
  )
  KIA_STINGER_2022 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Stinger 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    KIA_STINGER.specs,
  )
  KIA_CEED = HyundaiPlatformConfig(
    [HyundaiCarDocs("Kia Ceed 2019-21", car_parts=CarParts.common([CarHarness.hyundai_e]))],
    CarSpecs(mass=1450, wheelbase=2.65, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.LEGACY,
  )
  KIA_EV6 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia EV6 (Southeast Asia only) 2022-24", "All", car_parts=CarParts.common([CarHarness.hyundai_p])),
      HyundaiCarDocs("Kia EV6 (without HDA II) 2022-24", "Highway Driving Assist", car_parts=CarParts.common([CarHarness.hyundai_l])),
      HyundaiCarDocs("Kia EV6 (with HDA II) 2022-24", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_p]))
    ],
    CarSpecs(mass=2055, wheelbase=2.9, steerRatio=16, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.EV,
  )
  KIA_CARNIVAL_4TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia Carnival 2022-24", car_parts=CarParts.common([CarHarness.hyundai_a])),
      HyundaiCarDocs("Kia Carnival (China only) 2023", car_parts=CarParts.common([CarHarness.hyundai_k]))
    ],
    CarSpecs(mass=2087, wheelbase=3.09, steerRatio=14.23),
    flags=HyundaiFlags.CANFD_RADAR_SCC,
  )

  # Genesis
  GENESIS_GV60_EV_1ST_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Genesis GV60 (Advanced Trim) 2023", "All", car_parts=CarParts.common([CarHarness.hyundai_a])),
      HyundaiCarDocs("Genesis GV60 (Performance Trim) 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_k])),
    ],
    CarSpecs(mass=2205, wheelbase=2.9, steerRatio=17.6),
    flags=HyundaiFlags.EV,
  )
  GENESIS_G70 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Genesis G70 2018", "All", car_parts=CarParts.common([CarHarness.hyundai_f]))],
    CarSpecs(mass=1640, wheelbase=2.84, steerRatio=13.56),
    flags=HyundaiFlags.LEGACY,
  )
  GENESIS_G70_2020 = HyundaiPlatformConfig(
    [
      # TODO: 2021 MY harness is unknown
      HyundaiCarDocs("Genesis G70 2019-21", "All", car_parts=CarParts.common([CarHarness.hyundai_f])),
      # TODO: From 3.3T Sport Advanced 2022 & Prestige 2023 Trim, 2.0T is unknown
      HyundaiCarDocs("Genesis G70 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_l])),
    ],
    GENESIS_G70.specs,
    flags=HyundaiFlags.MANDO_RADAR,
  )
  GENESIS_GV70_1ST_GEN = HyundaiCanFDPlatformConfig(
    [
      # TODO: Hyundai P is likely the correct harness for HDA II for 2.5T (unsupported due to missing ADAS ECU, is that the radar?)
      HyundaiCarDocs("Genesis GV70 (2.5T Trim, without HDA II) 2022-24", "All", car_parts=CarParts.common([CarHarness.hyundai_l])),
      HyundaiCarDocs("Genesis GV70 (3.5T Trim, without HDA II) 2022-23", "All", car_parts=CarParts.common([CarHarness.hyundai_m])),
    ],
    CarSpecs(mass=1950, wheelbase=2.87, steerRatio=14.6),
    flags=HyundaiFlags.CANFD_RADAR_SCC,
  )
  GENESIS_GV70_ELECTRIFIED_1ST_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Genesis GV70 Electrified (Australia Only) 2022", "All", car_parts=CarParts.common([CarHarness.hyundai_q])),
      HyundaiCarDocs("Genesis GV70 Electrified (with HDA II) 2023-24", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_q])),
    ],
    CarSpecs(mass=2260, wheelbase=2.87, steerRatio=17.1),
    flags=HyundaiFlags.EV,
  )
  GENESIS_G80 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Genesis G80 2018-19", "All", car_parts=CarParts.common([CarHarness.hyundai_h]))],
    CarSpecs(mass=2060, wheelbase=3.01, steerRatio=16.5),
    flags=HyundaiFlags.LEGACY,
  )
  GENESIS_G80_2ND_GEN_FL = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Genesis G80 (2.5T Advanced Trim, with HDA II) 2024", "Highway Driving Assist II", car_parts=CarParts.common([CarHarness.hyundai_p]))],
    CarSpecs(mass=2060, wheelbase=3.00, steerRatio=14.0),
  )
  GENESIS_G90 = HyundaiPlatformConfig(
    [HyundaiCarDocs("Genesis G90 2017-20", "All", car_parts=CarParts.common([CarHarness.hyundai_c]))],
    CarSpecs(mass=2200, wheelbase=3.15, steerRatio=12.069),
  )
  GENESIS_GV80 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Genesis GV80 2023", "All", car_parts=CarParts.common([CarHarness.hyundai_m]))],
    CarSpecs(mass=2258, wheelbase=2.95, steerRatio=14.14),
    flags=HyundaiFlags.CANFD_RADAR_SCC,
  )

  # port extensions
  HYUNDAI_BAYON_1ST_GEN_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Hyundai Bayon Non-SCC 2021", car_parts=CarParts.common([CarHarness.hyundai_n]))],
    CarSpecs(mass=1150, wheelbase=2.58, steerRatio=13.27 * 1.15),
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_ELANTRA_2022_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Hyundai Elantra Non-SCC 2022", car_parts=CarParts.common([CarHarness.hyundai_k]))],
    HYUNDAI_ELANTRA_2021.specs,
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  HYUNDAI_KONA_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Hyundai Kona Non-SCC 2019", car_parts=CarParts.common([CarHarness.hyundai_b]))],
    HYUNDAI_KONA.specs,
    flags=HyundaiFlags.ALT_LIMITS,
  )
  HYUNDAI_KONA_EV_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Hyundai Kona Electric Non-SCC 2019", car_parts=CarParts.common([CarHarness.hyundai_g]))],
    HYUNDAI_KONA_EV.specs,
    flags=HyundaiFlags.EV | HyundaiFlags.ALT_LIMITS,
  )
  KIA_CEED_PHEV_2022_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Kia Ceed Plug-in Hybrid Non-SCC 2022", car_parts=CarParts.common([CarHarness.hyundai_i]))],
    CarSpecs(mass=1650, wheelbase=2.65, steerRatio=13.75, tireStiffnessFactor=0.5),
    flags=HyundaiFlags.HYBRID,
  )
  KIA_FORTE_2019_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Kia Forte Non-SCC 2019", car_parts=CarParts.common([CarHarness.hyundai_g]))],
    KIA_FORTE.specs,
    sp_flags=HyundaiFlagsSP.NON_SCC_NO_FCA,
  )
  KIA_FORTE_2021_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Kia Forte Non-SCC 2021", car_parts=CarParts.common([CarHarness.hyundai_g]))],
    KIA_FORTE.specs,
  )
  KIA_SELTOS_2023_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Kia Seltos Non-SCC 2023-24", car_parts=CarParts.common([CarHarness.hyundai_l]))],
    KIA_SELTOS.specs,
    flags=HyundaiFlags.CHECKSUM_CRC8,
  )
  GENESIS_G70_2021_NON_SCC = HyundaiNonSccPlatformConfig(
    [HyundaiNonSccCarDocs("Genesis G70 Non-SCC 2021", car_parts=CarParts.common([CarHarness.hyundai_f]))],
    GENESIS_G70_2020.specs,
    flags=HyundaiFlags.CHECKSUM_CRC8,
    sp_flags=HyundaiFlagsSP.NON_SCC_RADAR_FCA,
  )

  # upstream hkg-angle-steering-2025 platforms (restored after 3-way merge drop)
  GENESIS_GV70_ELECTRIFIED_2ND_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Genesis GV70 Electrified 2026", "All", car_parts=CarParts.common([CarHarness.hyundai_m])),
    ],
    GENESIS_GV70_ELECTRIFIED_1ST_GEN.specs,
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  GENESIS_GV80_2025 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Genesis GV80 (3.5T Prestige Trim, with HDA II & LFA2) 2025", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_q])),
      HyundaiCarDocs("Genesis GV80 Coupe (with HDA II & LFA2) 2025", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_q])),
    ],
    GENESIS_GV80.specs,
    flags=HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  HYUNDAI_IONIQ_5_PE = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Ioniq 5 PE (with HDA II & LFA2) 2025-26", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_q]))
    ],
    HYUNDAI_IONIQ_5.specs,
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  HYUNDAI_IONIQ_9 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Ioniq 9 (with HDA II & LFA2) 2025-26", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_m]))
    ],
    CarSpecs(mass=2700, wheelbase=3.13, steerRatio=16.02),
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  HYUNDAI_SANTA_FE_HEV_5TH_GEN = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Hyundai Santa Fe Hybrid (with HDA II & LFA2) 2024-25", "Highway Driving Assist II & Lane Follow Assist 2",
                     car_parts=CarParts.common([CarHarness.hyundai_p])),
    ],
    CarSpecs(mass=2035, wheelbase=2.81, steerRatio=13.72),
    flags=HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  KIA_EV6_2025 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia EV6 (with HDA I) 2025", "Highway Driving Assist I", car_parts=CarParts.common([CarHarness.hyundai_p]))
    ],
    CarSpecs(mass=2055, wheelbase=2.9, steerRatio=16, tireStiffnessFactor=0.65),
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_ANGLE_STEERING,
  )
  KIA_EV9 = HyundaiCanFDPlatformConfig(
    [
      HyundaiCarDocs("Kia EV9 2025-26", car_parts=CarParts.common([CarHarness.hyundai_r]))
    ],
    CarSpecs(mass=2664, wheelbase=3.1, steerRatio=16),
    flags=HyundaiFlags.EV | HyundaiFlags.CANFD_ANGLE_STEERING,
  )


class Buttons:
  NONE = 0
  RES_ACCEL = 1
  SET_DECEL = 2
  GAP_DIST = 3
  CANCEL = 4  # on newer models, this is a pause/resume button


def get_platform_codes(fw_versions: list[bytes]) -> set[tuple[bytes, bytes | None]]:
  # Returns unique, platform-specific identification codes for a set of versions
  codes = set()  # (code-Optional[part], date)
  for fw in fw_versions:
    code_match = PLATFORM_CODE_FW_PATTERN.search(fw)
    part_match = PART_NUMBER_FW_PATTERN.search(fw)
    date_match = DATE_FW_PATTERN.search(fw)
    if code_match is not None:
      code: bytes = code_match.group()
      part = part_match.group() if part_match else None
      date = date_match.group() if date_match else None
      if part is not None:
        # part number starts with generic ECU part type, add what is specific to platform
        code += b"-" + part[-5:]

      codes.add((code, date))
  return codes


def match_fw_to_car_fuzzy(live_fw_versions, vin, offline_fw_versions) -> set[str]:
  # Non-electric CAN FD platforms often do not have platform code specifiers needed
  # to distinguish between hybrid and ICE. All EVs so far are either exclusively
  # electric or specify electric in the platform code.
  canfd_cars = {c for c in CAR if c.config.flags & HyundaiFlags.CANFD}
  ev_cars = {c for c in CAR if c.config.flags & HyundaiFlags.EV}
  fuzzy_platform_blacklist = {str(c) for c in canfd_cars - ev_cars - CANFD_FUZZY_WHITELIST}
  candidates: set[str] = set()

  for candidate, fws in offline_fw_versions.items():
    # Keep track of ECUs which pass all checks (platform codes, within date range)
    valid_found_ecus = set()
    valid_expected_ecus = {ecu[1:] for ecu in fws if ecu[0] in PLATFORM_CODE_ECUS}
    for ecu, expected_versions in fws.items():
      addr = ecu[1:]
      # Only check ECUs expected to have platform codes
      if ecu[0] not in PLATFORM_CODE_ECUS:
        continue

      # Expected platform codes & dates
      codes = get_platform_codes(expected_versions)
      expected_platform_codes = {code for code, _ in codes}
      expected_dates = {date for _, date in codes if date is not None}

      # Found platform codes & dates
      codes = get_platform_codes(live_fw_versions.get(addr, set()))
      found_platform_codes = {code for code, _ in codes}
      found_dates = {date for _, date in codes if date is not None}

      # Check platform code + part number matches for any found versions
      if not any(found_platform_code in expected_platform_codes for found_platform_code in found_platform_codes):
        break

      if ecu[0] in DATE_FW_ECUS:
        # If ECU can have a FW date, require it to exist
        # (this excludes candidates in the database without dates)
        if not len(expected_dates) or not len(found_dates):
          break

        # Check any date within range in the database, format is %y%m%d
        if not any(min(expected_dates) <= found_date <= max(expected_dates) for found_date in found_dates):
          break

      valid_found_ecus.add(addr)

    # If all live ECUs pass all checks for candidate, add it as a match
    if valid_expected_ecus.issubset(valid_found_ecus):
      candidates.add(candidate)

  return candidates - fuzzy_platform_blacklist


HYUNDAI_VERSION_REQUEST_LONG = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf100)  # Long description

HYUNDAI_VERSION_REQUEST_ALT = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf110)  # Alt long description

HYUNDAI_ECU_MANUFACTURING_DATE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.ECU_MANUFACTURING_DATE)

HYUNDAI_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40])

# Regex patterns for parsing platform code, FW date, and part number from FW versions
PLATFORM_CODE_FW_PATTERN = re.compile(b'((?<=' + HYUNDAI_VERSION_REQUEST_LONG[1:] +
                                      b')[A-Z]{2}[A-Za-z0-9]{0,2})')
DATE_FW_PATTERN = re.compile(b'(?<=[ -])([0-9]{6}$)')
PART_NUMBER_FW_PATTERN = re.compile(b'(?<=[0-9][.,][0-9]{2} )([0-9]{5}[-/]?[A-Z][A-Z0-9]{3}[0-9])')

# We've seen both ICE and hybrid for these platforms, and they have hybrid descriptors (e.g. MQ4 vs MQ4H)
CANFD_FUZZY_WHITELIST = {CAR.KIA_SORENTO_4TH_GEN, CAR.KIA_SORENTO_HEV_4TH_GEN, CAR.KIA_K8_HEV_1ST_GEN,
                         CAR.KIA_SPORTAGE_5TH_GEN,
                         # TODO: the hybrid variant is not out yet
                         CAR.KIA_CARNIVAL_4TH_GEN, CAR.KIA_SORENTO_HEV_4TH_GEN_LFA2}

# List of ECUs expected to have platform codes, camera and radar should exist on all cars
# TODO: use abs, it has the platform code and part number on many platforms
PLATFORM_CODE_ECUS = [Ecu.fwdRadar, Ecu.fwdCamera, Ecu.eps]
# So far we've only seen dates in fwdCamera
# TODO: there are date codes in the ABS firmware versions in hex
DATE_FW_ECUS = [Ecu.fwdCamera]

# Note: an ECU on CAN FD cars may sometimes send 0x30080aaaaaaaaaaa (flow control continue) while we
# are attempting to query ECUs. This currently does not seem to affect fingerprinting from the camera
FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"\xf1\x00[\x00-\xff]{19,56}",
  requests=[
    # TODO: add back whitelists
    # CAN queries (OBD-II port)
    Request(
      [HYUNDAI_VERSION_REQUEST_LONG],
      [HYUNDAI_VERSION_RESPONSE],
    ),

    # CAN & CAN-FD queries (from camera)
    Request(
      [HYUNDAI_VERSION_REQUEST_LONG],
      [HYUNDAI_VERSION_RESPONSE],
      bus=0,
      auxiliary=True,
    ),
    Request(
      [HYUNDAI_VERSION_REQUEST_LONG],
      [HYUNDAI_VERSION_RESPONSE],
      bus=1,
      auxiliary=True,
      obd_multiplexing=False,
    ),

    # CAN & CAN FD query to understand the three digit date code
    # LKA steering cars usually use 6 digit date codes, so skip bus 1
    Request(
      [HYUNDAI_ECU_MANUFACTURING_DATE],
      [HYUNDAI_VERSION_RESPONSE],
      bus=0,
      auxiliary=True,
      logging=True,
    ),

    # CAN-FD alt request logging queries for hvac and parkingAdas
    Request(
      [HYUNDAI_VERSION_REQUEST_ALT],
      [HYUNDAI_VERSION_RESPONSE],
      bus=0,
      auxiliary=True,
      logging=True,
    ),
    Request(
      [HYUNDAI_VERSION_REQUEST_ALT],
      [HYUNDAI_VERSION_RESPONSE],
      bus=1,
      auxiliary=True,
      logging=True,
      obd_multiplexing=False,
    ),
  ],
  # We lose these ECUs without the comma power on these cars.
  # Note that we still attempt to match with them when they are present
  non_essential_ecus={
    Ecu.abs: [CAR.HYUNDAI_PALISADE, CAR.HYUNDAI_SONATA, CAR.HYUNDAI_SANTA_FE_2022, CAR.KIA_K5_2021, CAR.HYUNDAI_ELANTRA_2021,
              CAR.HYUNDAI_SANTA_FE, CAR.HYUNDAI_KONA_EV_2022, CAR.HYUNDAI_KONA_EV, CAR.HYUNDAI_CUSTIN_1ST_GEN, CAR.KIA_SORENTO,
              CAR.KIA_CEED, CAR.KIA_SELTOS],
  },
  extra_ecus=[
    (Ecu.adas, 0x730, None),              # ADAS Driving ECU on platforms with LKA steering
    (Ecu.parkingAdas, 0x7b1, None),       # ADAS Parking ECU (may exist on all platforms)
    (Ecu.hvac, 0x7b3, None),              # HVAC Control Assembly
    (Ecu.cornerRadar, 0x7b7, None),
    (Ecu.combinationMeter, 0x7c6, None),  # CAN FD Instrument cluster
  ],
  # Custom fuzzy fingerprinting function using platform codes, part numbers + FW dates:
  match_fw_to_car_fuzzy=match_fw_to_car_fuzzy,
)

CHECKSUM = {
  "crc8": CAR.with_flags(HyundaiFlags.CHECKSUM_CRC8),
  "6B": CAR.with_flags(HyundaiFlags.CHECKSUM_6B),
}

CAN_GEARS = {
  # which message has the gear. hybrid and EV use ELECT_GEAR
  "use_cluster_gears": CAR.with_flags(HyundaiFlags.CLUSTER_GEARS),
  "use_tcu_gears": CAR.with_flags(HyundaiFlags.TCU_GEARS),
}

CANFD_CAR = CAR.with_flags(HyundaiFlags.CANFD)
CANFD_RADAR_SCC_CAR = CAR.with_flags(HyundaiFlags.CANFD_RADAR_SCC)  # TODO: merge with UNSUPPORTED_LONGITUDINAL_CAR

CANFD_UNSUPPORTED_LONGITUDINAL_CAR = CAR.with_flags(HyundaiFlags.CANFD_NO_RADAR_DISABLE)  # TODO: merge with UNSUPPORTED_LONGITUDINAL_CAR

CAMERA_SCC_CAR = CAR.with_flags(HyundaiFlags.CAMERA_SCC)

HYBRID_CAR = CAR.with_flags(HyundaiFlags.HYBRID)

EV_CAR = CAR.with_flags(HyundaiFlags.EV)

LEGACY_SAFETY_MODE_CAR = CAR.with_flags(HyundaiFlags.LEGACY)

# TODO: another PR with (HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.CAMERA_SCC |
#       HyundaiFlags.CANFD_RADAR_SCC | HyundaiFlags.CANFD_NO_RADAR_DISABLE | )
UNSUPPORTED_LONGITUDINAL_CAR = CAR.with_flags(HyundaiFlags.LEGACY) | CAR.with_flags(HyundaiFlags.UNSUPPORTED_LONGITUDINAL)

# port extensions
NON_SCC_CAR = CAR.with_sp_flags(HyundaiFlagsSP.NON_SCC)

DBC = CAR.create_dbc_map()
