"""One-pass route extractor (09-23; v2 10-02; v6 11-23; v8 11-26; v9 11-28; v23 12-23; v24 12-23; v25 12-23; v26 12-24; v27 12-24; v28 12-24; v29 Phase 222; v30 Phases 263, 321; v31 Phase 328): read a route's rlogs ONCE and save every 100 Hz series the i6nv3 probes
need, so routes can be deleted from the disk-limited container right after extraction and analysed offline.

Saved (carState-rate grid, T relative to the first log message):
  v (km/h), a_ego, ang, rate, pressed, tq_s, tq_eps, lb, rb, gas, brake, bsl, bsr, lat, apply, accel_cmd, wire (LKAS_ALT
  angle), gain (ACI), tx_active (LKAS_ALT LKAS_ANGLE_ACTIVE), k_model, k_ctrl, k_meas, gap (steerCmdGapDeg), lane_min, lcs,
  yaw (deg/s), mdps_active (0xEA LKA_ANGLE_ACTIVE), mdps_fault, mdps_tq (STEERING_OUT_TORQUE), tx_reject (0x110 echoes
  with src >= 192 per frame), sd_active (selfdriveState.active), gps_lat/lon,
  sf_cc (carStateSP.steerFlags, CarController SF_* bits) / sf_ctl (controlsState.steerFlags, STEER_FLAG_* bits) — Phase 46,
  0 on older builds
  events: list of (t, name) for onroadEvents transitions; commit
  v3 (11-21, stock-LFA capture drives): cam_ang / cam_gain / cam_active = the factory camera's OWN LKAS_ALT (bus 2: request
  angle, ACI gain, LKAS_ANGLE_ACTIVE) and cam_b7 / cam_b8 / cam_b13 / cam_b9lo (its other bytes) - in a capture drive this is
  what steers the car; mdps_ang (MDPS STEERING_ANGLE), mdps_col (column torque), cruise (cruiseState.enabled), passive
  (CarParams.passive)
  v4 (11-21): cb_req / cb_gain / cb_lvl2 / cb_aci = ADAS_CMD_35_10ms (0xCB, bus 1) - the angle request, ACI gain and state the
  MDPS actually RECEIVES from the vehicle's ADAS controller (op's LKAS_ALT on the camera bus is only an input to that
  controller); lfa_sym / hda_icon = ADAS_CMD_31_50ms (0x1E0, bus 1) HDA_LFA_SymSta (0 off, 1 standby, 2 active, 3) and HDA_ICON
  - the factory LFA / HDA state; lane_l / lane_r = LEFT / RIGHT_LANE_LINE of the camera's CAM_0x362 (bus 2), lane_tx_l /
  lane_tx_r = the same two fields in the copy op sends to the ADAS controller (-1 when op sends none); tx_b7 = byte 7 of
  the LKAS_ALT op transmits (bit 0 = LFA button bit: op's 'MADS <-> cluster sync pulse'; cam_b7 bit 0 = the camera's)
  v5 (11-22, Phase 72 drives): gw_flags = carStateSP.gatewayFlags (GW_* bits of the car controller: 1 valid, 2 factory LFA
  on, 4 active, 8 relayed, 16 solo profile, 32 button pulse, 64 follow band, 128 hold-off paused; 0 in pre-72 logs),
  lat_paused = carStateSP.lateralControlPaused
  v6 (11-23, Phase 75): mads_state (selfdriveStateSP.mads.state: 0 disabled, 1 paused, 2 enabled, 3 softDisabling,
  4 overriding; -1 = no message) / mads_enabled / mads_active / mads_available; panda_ctrl / panda_lat = pandaStates
  controlsAllowed / controlsAllowedLateral over the pandas in a car safety mode (1 all allow, 0 one does not, -1 unknown);
  buttons = carState.buttonEvents as rows (t, type, pressed), type = car.capnp ButtonEvent.Type (5 cancel, 6 lkas,
  8 mainCruise, 9 setCruise, 10 resumeCruise, ...); gear (carState.gearShifter: 1 park, 2 drive, 3 neutral, 4 reverse);
  lead / lead_d / lead_v = radarState.leadOne present / dRel (m) / vRel (m/s); cruise_avail (cruiseState.available);
  lat_granted (carControlSP.latGranted; True in pre-75 logs), lat_reason (carStateSP.lateralPausedReason, car controller
  PR_*: 1 camera stale, 2 LFA fault, 3 reverse, 4 parking, 5 angle, 6 low-speed grip, 7 scenario, 8 envelope, 9 not
  granted, 10 wheel outrun; 0 = not passive / pre-75); cb_esa / cb_esa_gain = FCA_ESA_ActvSta / FCA_ESA_TqBstGainVal of
  ADAS_CMD_35_10ms (emergency steering assist state and torque boost gain); version = 6 (absent before v6).
  The camera's own LKAS_ALT active / gain / byte 13 are cam_active / cam_gain / cam_b13 (since v3).
  v7 (11-24): fcam_l / fcam_r = the factory camera's own lane-line positions (FR_CMR_03_50ms 0x1B5 Info_LftLnPosVal /
  Info_RtLnPosVal, m from the car; bus 1 preferred) with fcam_ql / fcam_qr (quality 0-7; -1 = no message) - the car's real
  lane position is -(fcam_l + fcam_r) / 2 (+ = right of centre, as E163); lp_sr / lp_ao / lp_aoa = liveParameters steerRatio /
  angleOffsetDeg / angleOffsetAverageDeg; cal_roll / cal_pitch / cal_yaw = liveCalibration rpyCalib (rad).
  v8 (11-26, next-drive check E179 / report 117): blink_state = BLINKERS_ALT (0x400, lowest bus seen) BLINKER_STATE (byte 4
  bits 0-2: 0 off, 1-3 left, 4-6 right; -1 = no message), lamp_l / lamp_r = body controller 0x3E3 byte 11 bit 5 / bit 7
  (the lamps themselves, flashing; -1 = no message); des_turn / des_lc = modelV2.meta.desireState turn (1 + 2) / lane change
  (3 + 4) share, lc_dir = meta.laneChangeDirection (0 none, 1 left, 2 right), frame_drop = modelV2.frameDropPerc,
  model_dt = time since the previous modelV2 (s); can_valid = carState.canValid; free_pct = deviceState.freeSpacePercent
  (-1 = no message), cpu_temp (max core, C), mem_pct; gps_fix = gpsLocationExternal.hasFix, gps_seen =
  carControlSP.gpsFixSeen (both -1 = no message; the schema default of gps_seen is True, so pre-76 logs read 1);
  rx_invalid = any panda safetyRxChecksInvalid (-1 = no message); alerts = rows (t, alertText1, alertText2, status) of
  selfdriveState alert text changes (non-empty), events_sp = (t, name) of onroadEventsSP transitions; invalid = rows
  (service, frames with valid False, first t, last t); build: commit_full / branch / dirty (-1 unknown) / git_diff_len
  (length of the GitDiff param, -1 unknown) / build_desc (UpdaterCurrentDescription) from the FIRST initData, commits = every
  distinct gitCommit over all initData (a route that spans a reboot), lane_turn = "LaneTurnDesire,LaneTurnValue" params;
  segs = segment numbers read by main() (empty from extract()), seg_err = those that raised (truncated).
  sg = input segment number per carState, when run via main(). Does not depend on camera timestamps.
  v9 (11-28, report 119 item 6): yaw was all zeros up to v8 - it was read from livePose, a message this fork's schema does
  not have (locationd publishes liveLocationKalman). yaw (deg/s) = liveLocationKalman.angularVelocityCalibrated z (livePose
  angularVelocityDevice z where a log has that message instead); its sign is that of k_meas (yaw [rad/s] / v = curvature),
  yaw_valid = the measurement's valid flag (-1 = no message); pose_roll / pose_pitch = calibratedOrientationNED roll / pitch
  (rad; body roll + road bank as locationd sees it), lp_roll = liveParameters roll (rad, the road-bank estimate the vehicle
  model uses), lp_stiff = stiffnessFactor. Model lane lines at the car (x = 0), + = right: ll_y_l / ll_y_r (m), ll_std_l /
  ll_std_r (laneLineStds), ll_p_l / ll_p_r (laneLineProbs), re_y_l / re_y_r / re_std_l / re_std_r (road edges);
  model_frame = modelV2.frameId (-1 = no message). Road camera video alignment from (narrow)roadEncodeIdx: vid_seg
  (segmentNum = the fcamera file), vid_idx (segmentId = frame index inside that file), vid_frame (camera frameId, the same
  counter as model_frame), vid_t (shutter time timestampSof on the T axis, s); all -1 before the first message. The frame
  on screen at time t is the row with vid_t nearest to t.
  v10 (11-30, t143): hod = the car's capacitive hands-on detection, HOD_FD_01_100ms (0x208 = 520, 16 bytes, ECAN bus 1,
  200 ms, factory STD DB) HOD_Dir_Status = byte 10 bits 0-2: 0 hands off, 1 touch soft, 2 touch strong, 3 grip soft,
  4 grip strong, 7 invalid; -1 before the first message. (The DBC's 0x2AF HOD message is a wrong address: never on any bus.)
  v12 (12-07, t180): wiper = CCNC_WIPER (0x35C, ECAN) FRONT_WIPER_ON, byte 18 bit 0 (the Phase 37a rain-mode input; -1 = no
  message); the car controller's debounced rain_active / rain_w are not logged - reconstruct them from it.
  v11 (12-05, t174 Phases 130 / 131, log only): os_flag = controlsState.laneOneSide (the factory-camera one-sided mismatch
  flag), os_el / os_er = laneOneSideErrLeftM / RightM (model minus factory line at the car, m; NaN = not comparable);
  mdps_b / mdps_b_n / mdps_b_ok = carStateSP.mdpsZeroOffsetDeg / N / Valid (the MDPS zero offset learned this ignition).
  Older logs read False / 0.
  v13 (12-08, t186 model A/B): the active driving model, from the FIRST initData's params (loggerd logs every param that is
  not DONT_LOG; modelManagerSP itself is not logged, should_log False): model_name = ModelManager_ActiveBundle internalName
  (the models json short_name, e.g. OPM10V3), model_display = its displayName, model_ref = its ref (sunnypilot-models
  commit), model_src = 'param' (a bundle is selected) / 'default' (params logged but no ActiveBundle: the build's built-in
  DEFAULT_MODEL, sunnypilot/models/model_name.py, e.g. CD210 at 06e4bce73, stock runner) / '' (no initData params: unknown),
  model_runner = ModelRunnerTypeCache (0 snpe, 1 tinygrad, 2 stock; -1 unknown; the param is CLEAR_ON_ONROAD_TRANSITION, so
  at initData it can be absent or racy: when absent, the bundle JSON runner is used), model_bundle_runner = the bundle JSON
  runner (-1 none / unknown), model_min_sel = the bundle JSON minimumSelectorVersion (-1 none): helpers._parse_active_bundle
  ignores a bundle whose minimumSelectorVersion != REQUIRED_JSON_VERSION (18 at 06e4bce73) and the device then runs the
  built-in default, so 'param' alone does not prove the bundle ran (model_ab checks it per commit). model_usbgpu = the
  ModelManager_ActiveBundleUSBGPU internalName ('' none); caveat: with a USB GPU present the device runs the USBGPU slot,
  not model_name. models = the model label (model_name, 'default' or '') of every
  initData that has params, in order of first appearance (a route that spans a reboot after a model change).
  Older npz files have none of these fields: read them as unknown ('').
  v14 (12-10, t192 Phase 143 rain latch): wiper_b18 = the whole CCNC_WIPER byte 18 (bit 0 FRONT_WIPER_ON = the front-wiper
  switch in AUTO (report §173 wiper test; Phase 143 had read it as the wiper-OPERATING state - wrong, the wipes are on
  0x3D7); bit 6 WIPER_STALK_PULSE, a ~0.3 s mist / single-wipe flick, read only by the Phase 143 latch (off since Phase
  145, removed in Phase 170); bit 3 an unknown latch held for whole drives on d8-dc / de, not a lever position (v15); bits 0-1 together are
  the lever position, v15 wiper_mode), wiper_cnt = byte 2 (a change counter: +1 only when the payload changes); both -1
  before the first frame. rain_w / rain_act = carStateSP.rainWeight (Phase 142) / rainActive (Phase 143): the car
  controller's rain weight and flag; logs before those phases read 0 / False - reconstruct them from wiper / wiper_b18
  with CarController._update_rain. The 5 Hz frames are sample-and-held on the grid, so a 0.3 s bit-6 pulse is kept.
  v15 (12-16, t203 Phase 147 wiper lever, report §179): wiper_mode = CCNC_WIPER byte 18 bits 0-1, the front-wiper LEVER
  POSITION 0 OFF / 1 AUTO / 2 LOW / 3 HIGH (the Phase 147 rain-mode input; bit 0 alone = the v12 wiper field misses LOW;
  a mist is 0x40 with this field 0; bit 3 is an unknown latch, not part of it); -1 before the first frame. From 0x3D7
  (bus 1, ~10 Hz, 24 bytes): wipe_park = byte 4 bit 2 (1 wiper parked, 0 while the arm moves, ~1.0 s per stroke),
  wipe_auto = byte 5 bit 1 (the AUTO wipe-request pulse), rain_lvl = byte 3 (rain-sensor level: non-zero only in AUTO
  with rain, 0 in dry AUTO and in LOW / HIGH / OFF); all -1 before the first frame, sample-and-held on the grid.
  v16 (12-17, t204 Phase 148, report §180): buttons now also come from the raw CCNC button frames CRUISE_BUTTONS_ALT
  (0x1AA = 426, ECAN, bus 1 preferred): CRUISE_BUTTONS (byte 4 bits 4-6: 1 res/accel -> type 3, 2 set/decel -> 4, 3 gap ->
  11, 4 cancel -> 5), ADAPTIVE_CRUISE_MAIN_BTN (byte 4 bit 2 -> 8 mainCruise), NORMAL_CRUISE_MAIN_BTN (byte 5 bit 1 -> 7
  altButton2), LDA_BTN (byte 4 bit 7 -> 6 lkas), one press / release row per edge (the df-e4 extracts had none: this car's
  carState.buttonEvents stayed empty). With 0x1AA frames in the log, those types come from them and carState supplies
  only the others (blinkers, the camera's LFA button); without them, carState as before. btn_raw = rows (t, src,
  counter, cruise_btn, main_adaptive, main_normal, lda, byte3, byte4, byte5, byte6, byte7) for the first 0x1AA frame and
  every frame in which one of the four button fields changed (bytes 3-6 also carry running values), t route-relative.
  btn_10b = rows (t, byte 10, byte 11, byte 12) of 0x10B (ECAN bus 1, not in the DBC) on every change of byte 10 (byte
  11 reads 0x20): on this car the cruise buttons that act show there - 0x1AA stayed all 0 through both blips (bit 3: the
  main toggle?, an ~80 ms pulse 30-50 ms before SCC_CONTROL.MainMode_ACC fell in e0 20:14:34 / e4 17:56:51 and again
  before it came back; bit 0: set?, before ACC engaged). Which physical buttons these are is unconfirmed, so they stay
  out of buttons (b10b_events / B10B_TYPES are the candidate mapping, not used for buttons). avail_drop =
  rows (t_edge, t_frame, cruise_btn, main_adaptive, main_normal, lda, byte3, byte4, byte5, pressed_1s, t_10b,
  byte10_10b) for every falling edge of cruise_avail: the last 0x1AA frame at or before the edge (t_frame -1 / fields
  -1 without one), whether any 0x1AA button bit was set in the second before, and the last 0x10B byte-10 pulse in the
  second before the edge (up to 20 ms after; -1 / 0 none). The device logs SCC / TCS / 0x1AA at the edge (carstate
  CRUISE_AVAIL_DROP_LOG, logMessage
  'i6n: cruise available fell'). Phase 148 log cleanup: os_flag / os_el / os_er read False / NaN / NaN when the build no
  longer writes them (controlsState.laneOneSide* all at the schema defaults); mdps_b / mdps_b_n / mdps_b_ok hold the
  last written value (the build writes carStateSP.mdpsZeroOffset* only when the offset or its validity changes; a frame
  with all three at the defaults is 'not written').
  v17 (12-17, t216 Phase 155, report §191): mz_fast / mz_comp / mz_nb = carStateSP.mdpsZeroFastDeg / mdpsZeroCompDeg /
  mdpsZeroCompBlocks (the fast per-ignition MDPS zero offset c, the part the wire applies, the learner's confidence
  blocks; written every frame; 0 in older logs); mz_bus / mz_flags = mdpsZeroBusDeg / mdpsZeroFlags (the shift on the
  bus, MZF_* bits: 1 shift active, 2 hand cut; Phase 203: 16 the pull-away cut lowered the message gain; Phase 207: 32 an
  aftermath cap of Phase 121 / 140 / 124 holds the gain down).
  v18 (12-21, Phase 166): cc_fade / cc_corner / cc_corner_add / cc_slip = carControlSP.pressFadeDeg / cornerAhead /
  cornerAheadAddDeg / slipHoldSide - what controlsd hands the car controller besides the command (Phases 106 / 107 /
  151); the value of the last carControlSP at or before each grid time, which is the one the car controller used in
  that frame; 0 before the first message and in logs without the fields. tools/i6nv3_bench/replay_cc.py feeds them
  (ccsp_sidecar.py makes the same four columns for an npz extracted before v18).
  v19 (12-21, Phase 178): exact step values next to the interpolated ones (apply / wire / gain / k_model are interpolated
  at carState times, so a replay fed 'apply' saw the command the car used on only a few % of rows).
    cc_used = carControl.actuators.steeringAngleDeg of the last carControl at or before the row's carState: the command
      the car controller used in that step (card reads carControl before it publishes carState; 0 before the first);
    tx_step_angle / tx_step_gain / tx_step_active = angle (deg), ACI gain and LKAS_ANGLE_ACTIVE of the first LKAS_ALT
      (0x110) in sendcan after the row's carState and before the next one: what that step sent (NaN / NaN / -1 when the
      step sent none);
    sp_guard / hand_flags = carStateSP.steerGuardFlags / handFlags (Phase 145 GF_* / Phase 105 HAND_* bits), sample and
      hold like sf_cc (0 before the first message). card fills carStateSP before it runs the controller and publishes it
      after carState, so row k holds the flags the controller had after the step of row k - 2;
    model_k20 / model_t20 = modelV2.action.desiredCurvature of every model frame and its log time (s, the T axis): the
      20 Hz values themselves, not on the carState grid (first_drive_checks.py p160 inverts the smoothing on them).
  v20 (12-22, Phase 185): the signals of Phases 182 / 183.
    cc_avoid_wh = carControlSP.laneAvoidWithheldDeg (the lane terms the Phase 83 avoidance release withheld from the
      request, wheel deg, sign of steeringAngleDeg: + = left), held like the other cc_* columns: the value the car
      controller used in that frame; 0 before the first message and in logs without the field. replay_cc.py feeds it;
    mz_bus / mz_flags (v17, unchanged columns) mean more since that build: mz_bus = bus angle - wire in total (zero-offset
      shift + catch-up step + avoidance add - pre-turn removal), mz_flags keeps every bit of the UInt8 (sample and hold):
      1 zero-offset shift on the bus, 2 a hand cut that shift or lowered the message gain (now also the gain cut of the
      steps below and its climb back), 4 the pre-turn removal moved the angle (Phase 182), 8 the avoidance add is on the
      bus (Phase 183). As sp_guard, row k holds the controller's state after the step of row k - 2.
  v21 (12-22, Phase 192): held STEERING_ANGLE (the primary MDPS angle).
    mdps_ang_hold = STEERING_ANGLE of the last 0xEA received at or before the row's carState time (deg; NaN before the
      first one), mdps_ang_age = the age of that message at the carState time (ms; -1 before the first one). mdps_ang
      stays as it was: interpolated between the message before and the message AFTER the carState time, so while the
      wheel turns it runs ahead of what the car controller could know at that step (by the wheel's move over the age). An
      older archive has neither column and every reader treats them as optional; replay_cc.py keeps this fallback for v21 archives.
  v22: v_raw = carState.vEgoRaw in m/s (v remains filtered km/h). cb_req_hold = last bus-1 0xCB request (deg).
    mdps_ang2_hold = bus-1 STEERING_ANGLE_2 (deg, NaN before the first sample), mdps_ang2_age in ms (-1 if absent).
    mdps_step_can = largest absolute step between consecutive bus-1 samples received this cycle, including the step
    from the previous cycle's last sample, in 0.1 degree CAN units. Zero if no new pair. See Hyundai CarState.
  v23 (Phase 198): the lane share by part and what reached the bus (log-only fields; 0 in logs without them).
    cc_share_wh / cc_share_in = carControlSP.laneShareWithheldDeg / laneShareInnerDeg: the two parts of cc_avoid_wh after
      their gates (the withheld share of Phases 183 / 186, the inner margin share of Phase 189; wheel deg, + = left);
      cc_share_why = laneShareInnerFlags (controlsd LIS_*: why the inner share is 0 or reduced). Held like cc_avoid_wh.
    sp_share_bus / sp_pto_bus = carStateSP.laneShareBusDeg / preturnOffBusDeg (deg): the lane share and the pre-turn
      removal on the bus on their own (both are in mz_bus); sp_share_flags = laneShareBusFlags (carcontroller LSB_*: why
      the share on the bus is not the one requested). As mz_bus, row k holds the controller's state after the step of
      row k - 2. A log of a build without the fields reads 0 in all six (a reader cannot tell a missing field from a 0;
      a build with them sets a reason bit on nearly every steering frame).
  v24 (Phase 205): log-only telemetry of the gain chain and of the lane (0 in logs without the fields).
    sp_gain_own / sp_gain_shift / sp_gain_last / sp_gain_sent = carStateSP.gainStageOwn / Shift / Last / Sent x 0.004: the
      message gain entering the car controller's post-steps (after the Phase 107 / 120 ratio, the handover and the hold
      freeze), after the zero-offset and catch-up steps, entering the two last steps, and in the message (0 in a passive
      frame). sp_gain_why = gainCauseFlags (carcontroller GC_* / HB_*: which law holds the gain down; freeze on, engage
      taper, its tail, Phase 172 passive; from Phase 204 also bit 15, the count-form freeze's cap lowered the gain sent -
      a new meaning of a spare bit, the same column; Phase 203's pull-away cut, which also lowers the gain sent, has no
      bit in this word: it is mz_flags bit 16 on the same row). As mz_bus, row k holds the controller's state after
      the step of row k - 2.
    cc_lat_cap = bit 13 of carControlSP.laneShareInnerFlags (the lateral-acceleration limit holds the request under the
      demand), cc_lane_open = bits 14-15 (0 none, 1 the lane opens to the left, 2 to the right), cc_pitch_d1s =
      pitchChange1s x 0.05 (deg: the car's pitch now minus 1 s ago). Held like cc_avoid_wh. cc_share_why keeps bits 0-12
      (the reasons of the inner share) only.
  v25 (Phase 206): the plan's curvature around the action time (log-only fields of modelDataV2SP, 20 Hz; 0 in logs
    without them). k_plan_b / k_plan / k_plan_a = planCurvatureBefore / planCurvature / planCurvatureAfter x 1e-5 (1/m,
      the sign of k_model): the formula of the model's action on the plan at the action time less 0.1 s, at it and 0.1 s
      after it; plan_t_ms = planActionTimeMs (the action time on the plan's clock, which starts at the camera frame; 0 =
      no plan on that frame, or a log without the fields). Each row holds the last message at or before it, not
      interpolated; plan_age_ms = how long before the row that message was logged (-1 before the first), and
      frame_age_ms = the age of the camera frame when its modelV2 was logged (logMonoTime - timestampEof; -1 without a
      message): the road time a row's k_plan is for = T - (plan_age_ms + frame_age_ms - plan_t_ms) / 1000.
  v26 (Phase 210): cc_share_weak = carControlSP.laneShareWeakDeg: cc_share_in times the fraction of its lane-line weight
    that the lower schedule gives on that frame (wheel deg, + = left; log only; a part of cc_share_in). Held like cc_avoid_wh; 0 in logs without the field.
  v27 (Phase 212): the place memory's shadow (log-only fields of carControlSP; 0 in logs without them).
    pm_id = placeId (the serial number of the place with an intervention ahead; an opaque counter, not a position; 0 =
      none), pm_flags = placeFlags (bit 0 the memory would act, 1 by its interventions, 2 by short margins, 3 / 4 a
      left / right bend, 5 the position is from a fix, 6 it is the distance since the fix was lost, 7 an intervention
      was written to the table on this frame, 8 the table is not persisted on the device - a failed read or write of
      its param; the log carries it as bit 7 of placeConfidence), pm_passes = placePasses, pm_iv_l / pm_iv_r = the two 4-bit counts of
      placeInterventions (the hand went to the left / right), pm_bias = placeBias x 0.02 (m, + = to the left),
      pm_conf = placeConfidence without its bit 7 (0-100). Held like cc_avoid_wh. tools/i6nv3_bench/place_memory_replay.py runs the same
      memory over archives.
  v28 (Phase 214): the hand confidence's shadow (log-only fields of carStateSP; 0 in logs without them and with the
    switch HAND_CONF_LOG off).
    sp_hand_conf = handConfidence / 255 (0-1: a hand confidence with memory, raised only by torque on strict frames),
      sp_hand_shadow = handShadowGain x 0.004 (min(sp_gain_sent, 1 - confidence): the gain one authority law driven by
      the confidence would send; never above sp_gain_sent), sp_hand_ema = handTorqueEma x 4 (|3-frame low-pass of the
      raw torque|, Nm, 1020 = that or more), sp_hand_hold = handHoldGain x 0.004 (the second shadow, a light
      hand keeps the recent level: sp_gain_sent on a strict frame, at least sp_gain_sent in the 100 frames after one, then back to it). As sp_gain_sent, row k holds the
      controller's state after the step of row k - 2, so the four are compared with sp_gain_sent / sp_gain_own on the
      same row. The table: first_drive_checks.py p214.
  v30 (Phase 263): cc_hand_gap = carControlSP.handGapCdeg (0.01 deg; the gap the hand-lane gap of Phase 115 allows between the
    wheel and the bus; 0 = none, and logs without the field). While it is > 0, mz_bus lacks the shift of Phase 263's step (wire - mz_bus is not the chain's angle there). Held like the other cc_* columns; replay_cc.py feeds it.
    (Phase 321; the archive's version field reads 30 from here on, the archives with cc_hand_gap alone still say 29) What the
    factory camera and the model say about the road beside the own lane. All are the last message at or before the row,
    not interpolated (as model_frame); NaN before the first one and in logs without them.
    0x1B5, next to fcam_l / fcam_r / fcam_ql / fcam_qr, per side l / r: fcam_hd_* = heading (rad), fcam_k_* = curvature
      (1/m), fcam_dk_* = curvature rate (1/m2, clips at +-1.31e-4), all + = right, the sign of k_model;
      fcam_dpt_* = lane departure state (0-3; 1 = that line within about 1 m; -1 = no message). Valid at quality 2 / 3 only; the position clips at +-2.0248 m.
    modelV2, m, + = right, at 0 / 12 / 18.75 m ahead (points 0 / 8 / 10 of the model's grid; suffix 0, 12, 18): ol_y_l* /
      ol_y_r* = the outer lane lines (laneLines[0] / [3]) with ol_p_l / ol_p_r (their probability), re_y_l12 / 18 and
      re_y_r12 / 18 = the road edges (0 m: re_y_l / re_y_r; std: re_std_l / re_std_r), ll_y_l12 / 18 and ll_y_r12 / 18 =
      the own lines (0 m: ll_y_l / ll_y_r). A road edge is no proof of a curb.
  v31 (Phase 328): front_obj = the factory unit's list of vehicles ahead and beside (bus 2, 0x235-0x248, 20 slots, about 32
    cycles a second), one row per occupied slot and cycle, frames with a wrong checksum left out. Columns (FRONT_OBJ_COLS): t
    (s, as T), cycle counter, slot, status (0x23 tracked; 0x2D / 0x28 the vehicle followed), age (cycles, up to 255), id,
    motion, type (1 truck or bus, 2 car, 3 motorcycle, 4 bicycle, 5 pedestrian), distance ahead of the front bumper (m; 0 =
    alongside), lateral position centre to centre (m, + = LEFT, in the car's frame, not corrected for the bend), relative
    speed, lateral speed, ground speed (m/s), width, length (m). Decoded from recordings, not from a data sheet: the lateral
    scale is uncertain by about 4 % and the lateral speed scale is not certain. No row = no vehicle listed or no such message.
  Fields a log does not have keep their defaults. extract(msgs) / parse_* are importable (phase_tests/test_phase75_extract.py).
Usage: PYTHONPATH=... python tools/i6nv3_bench/route_extract.py <route> <out.npz> [log dir]
"""
import binascii
import glob
import json
import os
import sys
import warnings

import numpy as np

from openpilot.tools.lib.logreader import LogReader

VERSION = 31
ROAD_PTS = (0, 8, 10)   # v30: points of the model's distance grid (192 m x (i / 32)^2) at 0 / 12 / 18.75 m
# Same previous-step timebase as sp_gain_sent. Mask all measurements with sp_final_valid.
FINAL_FIELDS = ("finalBusValid", "finalBusActive", "finalBusAngleDeg", "finalBusGain", "laneAvoidFirstAppliedDeg",
                "laneShareNetDeg", "pressFloorActive", "pressFloorTarget", "pressFloorGain")
LOG_DIR = "/home/user/drivelog/drivelog"
NO_CAR_SAFETY = ("silent", "noOutput")   # pandas in these modes say nothing about the car (as the MADS mismatch check)


MIN_FREE_MB = 100   # refuse to write an npz with less free space than this (a route npz is 30-65 MB, compressed in memory first)


def _s14(raw):
  raw &= 0x3FFF
  return raw - 0x4000 if raw & 0x2000 else raw


# v31: name: (start bit, length, scale, offset), little-endian
FRONT_OBJ = {"counter": (16, 8, 1, 0), "slot": None, "status": (24, 8, 1, 0), "age": (32, 8, 1, 0), "id": (40, 8, 1, 0),
             "motion": (48, 4, 1, 0), "type": (52, 4, 1, 0), "dist": (64, 14, 0.05, 0.0), "lat": (78, 12, 0.05, -102.4),
             "v_rel": (91, 12, 0.05, -100.0), "v_lat": (104, 10, 0.05, -25.0), "v_abs": (125, 12, 0.05, -100.0),
             "width": (161, 6, 0.05, 0.0), "length": (168, 8, 0.05, 0.0)}
FRONT_OBJ_COLS = ("t", *FRONT_OBJ)


def parse_front_obj(addr, dd):
  """v31: one slot (0x235-0x248, bus 2) as a row without the time; None for an empty slot or a wrong checksum."""
  if len(dd) != 32 or dd[3] == 0:
    return None
  if (binascii.crc_hqx(dd[2:] + bytes((addr & 0xFF, addr >> 8)), 0) ^ 0x9F5B) != dd[0] | (dd[1] << 8):
    return None
  w = int.from_bytes(dd, "little")
  return tuple(addr - 0x235 if f is None else ((w >> f[0]) & ((1 << f[1]) - 1)) * f[2] + f[3] for f in FRONT_OBJ.values())


def parse_mdps(dd):
  """MDPS (0xEA): LKA_ANGLE_ACTIVE, LKA_ANGLE_FAULT, STEERING_OUT_TORQUE, STEERING_ANGLE (deg), STEERING_COL_TORQUE."""
  a16 = dd[12] | (dd[13] << 8)
  return (dd[18] & 0x3, (dd[18] >> 5) & 1, ((dd[8] | (dd[9] << 8)) & 0xFFF) * 0.1 - 204.8,
          (a16 - 0x10000 if a16 & 0x8000 else a16) * 0.1, ((dd[10] | (dd[11] << 8)) & 0x1FFF) - 4095)


def _sbits(d, start, size):
  v = (int.from_bytes(d, "little") >> start) & ((1 << size) - 1)
  return v - (1 << size) if v & (1 << (size - 1)) else v


def parse_buttons_alt(dd):
  """v16: CRUISE_BUTTONS_ALT (0x1AA): CRUISE_BUTTONS (bits 36-38), ADAPTIVE_CRUISE_MAIN_BTN (34), NORMAL_CRUISE_MAIN_BTN
  (41), LDA_BTN (39)."""
  return (dd[4] >> 4) & 7, (dd[4] >> 2) & 1, (dd[5] >> 1) & 1, (dd[4] >> 7) & 1


# v16: CRUISE_BUTTONS value -> car.capnp ButtonEvent.Type (3 accelCruise, 4 decelCruise, 11 gapAdjustCruise, 5 cancel)
BTN_CRUISE_TYPE = {1: 3, 2: 4, 3: 11, 4: 5}
BTN_RAW_TYPES = (3, 4, 5, 6, 7, 8, 11)   # the types the 0x1AA frames supply (6: LDA_BTN)


def raw_button_events(rows):
  """v16: btn_raw rows -> (t, type, pressed) events, one per edge of each button."""
  ev, prev = [], (0, 0, 0, 0)
  for r in rows:
    t, cb, ma, mn, lda = r[0], int(r[3]), int(r[4]), int(r[5]), int(r[6])
    if cb != prev[0]:
      if prev[0] in BTN_CRUISE_TYPE:
        ev.append((t, BTN_CRUISE_TYPE[prev[0]], False))
      if cb in BTN_CRUISE_TYPE:
        ev.append((t, BTN_CRUISE_TYPE[cb], True))
    for v, pv, typ in ((ma, prev[1], 8), (mn, prev[2], 7), (lda, prev[3], 6)):
      if v != pv:
        ev.append((t, typ, bool(v)))
    prev = (cb, ma, mn, lda)
  return ev


# v16: 0x10B (ECAN bus 1, not in the DBC) byte 10 bits -> ButtonEvent.Type. e0 12-14 20:14:34 and e4 12-16 17:56:51 (the
# cruise-main blips): a ~80 ms pulse of bit 3 came 30-50 ms before SCC_CONTROL.MainMode_ACC went 0 and again before it
# came back (with ACC on), bit 0 30-180 ms before ACC engaged; 0x1AA stayed all 0. Candidate mapping (UNCONFIRMED until
# the owner presses each button on a drive, so not written to buttons): bit 3 -> 8 (mainCruise: the button that toggled
# the factory SCC main), bit 0 -> 9 (setCruise). For analyses that want it explicitly: b10b_events(btn_10b rows).
B10B_TYPES = {3: 8, 0: 9}


def b10b_events(rows):
  """v16: 0x10B byte 10 rows (t, byte10, byte11, byte12) -> (t, type, pressed) per edge of bits 3 and 0."""
  ev, prev = [], 0
  for r in rows:
    t, b = r[0], int(r[1])
    for bit, typ in B10B_TYPES.items():
      if (b ^ prev) >> bit & 1:
        ev.append((t, typ, bool(b >> bit & 1)))
    prev = b
  return ev


def parse_fcam(dd):
  """FR_CMR_03_50ms (0x1B5): left / right lane-line position (m), left / right quality."""
  return _sbits(dd, 29, 14) * 0.0039625, _sbits(dd, 101, 14) * 0.0039625, dd[3] & 7, dd[12] & 7


def parse_fcam_shape(dd):
  """v30: FR_CMR_03_50ms (0x1B5): left / right heading (rad), curvature (1/m), curvature rate (1/m2), departure state."""
  return (_sbits(dd, 43, 10) * 0.000976563, _sbits(dd, 115, 10) * 0.000976563, _sbits(dd, 64, 16) * 1e-6, _sbits(dd, 128, 16) * 1e-6,
          _sbits(dd, 80, 16) * 4e-9, _sbits(dd, 144, 16) * 4e-9, (dd[3] >> 3) & 3, (dd[12] >> 3) & 3)


def road_points(line):
  """v30: y of a modelV2 lane line / road edge at 0 / 12 / 18.75 m; NaN when it lacks the full grid."""
  y = line.y
  return tuple(y[i] for i in ROAD_PTS) if len(y) == 33 else (float("nan"),) * len(ROAD_PTS)


def parse_cb(dd):
  """ADAS_CMD_35_10ms (0xCB): ADAS_StrAnglReqVal (deg), ACI gain, ADAS_ActvACILvl2Sta, ADAS_ActvACISta,
  FCA_ESA_ActvSta, FCA_ESA_TqBstGainVal (v6)."""
  return _s14(dd[4] | (dd[5] << 8)) * 0.1, dd[6] * 0.004, dd[3] >> 4, dd[3] & 0xF, dd[7] & 0x3, dd[8] * 0.004


def parse_lkas_alt(dd):
  """LKAS_ALT (0x110): angle (deg), ACI gain, LKAS_ANGLE_ACTIVE, byte 7, byte 8, byte 13 (0 if short), byte 9 low nibble."""
  return (_s14((dd[10] >> 2) | (dd[11] << 6)) * 0.1, dd[12] * 0.004, (dd[9] >> 4) & 0x3, dd[7], dd[8],
          dd[13] if len(dd) > 13 else 0, dd[9] & 0xF)


def panda_allowed(panda_states):
  """(controlsAllowed, controlsAllowedLateral) over the pandas in a car safety mode: 1 all, 0 not all, -1 no such panda."""
  car = [ps for ps in panda_states if str(ps.safetyModel) not in NO_CAR_SAFETY]
  if not car:
    return -1, -1
  return int(all(ps.controlsAllowed for ps in car)), int(all(getattr(ps, "controlsAllowedLateral", True) for ps in car))


MODEL_KEYS = ("model_name", "model_display", "model_ref", "model_src", "model_runner", "model_usbgpu", "model_min_sel",
              "model_bundle_runner")
RUNNERS = {"snpe": 0, "tinygrad": 1, "stock": 2}


def _bundle_json(raw):
  try:
    o = json.loads(raw.decode(errors="replace"))
    return o if isinstance(o, dict) else {}
  except Exception:  # noqa: BLE001 - a malformed or non-dict param is unknown
    return {}


def _bundle_field(raw, key):
  return str(_bundle_json(raw).get(key) or "")


def _int_or(x, default=-1, names=None):
  """int of a JSON value (int, numeric string, or an enum name in names); default if absent / unparsable."""
  if x is None or x == "":
    return default
  if names and isinstance(x, str) and x.strip().lower() in names:
    return names[x.strip().lower()]
  try:
    return int(x)
  except (TypeError, ValueError):
    return default


def parse_model_params(P):
  """v13: model identity from an initData params dict {key: bytes} (see the docstring). Empty dict -> unknown."""
  out = dict(model_name="", model_display="", model_ref="", model_src="", model_runner=-1, model_usbgpu="", model_min_sel=-1,
             model_bundle_runner=-1)
  if not P:
    return out
  try:
    out["model_runner"] = int(P.get("ModelRunnerTypeCache", b"").decode().strip() or -1)
  except ValueError:
    pass
  ab = P.get("ModelManager_ActiveBundle", b"")
  bj = _bundle_json(ab) if ab else {}
  name = str(bj.get("internalName") or "")
  if name:
    out.update(model_name=name, model_display=str(bj.get("displayName") or ""), model_ref=str(bj.get("ref") or ""),
               model_src="param", model_min_sel=_int_or(bj.get("minimumSelectorVersion")),
               model_bundle_runner=_int_or(bj.get("runner"), names=RUNNERS))
    if out["model_runner"] < 0:     # ModelRunnerTypeCache is cleared on the onroad transition: take the bundle's own runner
      out["model_runner"] = out["model_bundle_runner"]
  elif not ab or ab.strip() in (b"", b"null", b"{}"):
    out["model_src"] = "default"
  usb = P.get("ModelManager_ActiveBundleUSBGPU", b"")
  out["model_usbgpu"] = _bundle_field(usb, "internalName") if usb else ""
  return out


def model_label(m):
  """The A/B grouping label of a parse_model_params() result: the bundle short name, 'default' (built-in) or ''."""
  return m["model_name"] or ("default" if m["model_src"] == "default" else "")


def ccsp_fields(x):
  """v18: carControlSP (pressFadeDeg, cornerAhead, cornerAheadAddDeg, slipHoldSide; v20: laneAvoidWithheldDeg); a field
  the schema lacks reads 0."""
  return (float(getattr(x, "pressFadeDeg", 0.0)), float(getattr(x, "cornerAhead", 0.0)),
          float(getattr(x, "cornerAheadAddDeg", 0.0)), int(getattr(x, "slipHoldSide", 0)),
          float(getattr(x, "laneAvoidWithheldDeg", 0.0)))


def share_fields(x):
  """v23: carControlSP (laneShareWithheldDeg, laneShareInnerDeg, laneShareInnerFlags); a field the schema or the log
  lacks reads 0."""
  return (float(getattr(x, "laneShareWithheldDeg", 0.0)), float(getattr(x, "laneShareInnerDeg", 0.0)),
          int(getattr(x, "laneShareInnerFlags", 0)) & 0x1FFF)   # (v24: bits 13-15 are log_fields')


def weak_field(x):
  """v26: carControlSP.laneShareWeakDeg; a field the schema or the log lacks reads 0."""
  return float(getattr(x, "laneShareWeakDeg", 0.0))


def place_fields(x):
  """v27: carControlSP (placeId, placeFlags with bit 7 of placeConfidence as its bit 8, placePasses, the two counts of
  placeInterventions, placeBias in m, placeConfidence without its bit 7); a field the schema or the log lacks reads 0."""
  iv = int(getattr(x, "placeInterventions", 0))
  conf = int(getattr(x, "placeConfidence", 0))
  return (int(getattr(x, "placeId", 0)), int(getattr(x, "placeFlags", 0)) | (conf >> 7) << 8, int(getattr(x, "placePasses", 0)), iv >> 4,
          iv & 15, 0.02 * int(getattr(x, "placeBias", 0)), conf & 0x7F)


def log_fields(x):
  """v24: carControlSP (bit 13 of laneShareInnerFlags, its bits 14-15 as 0 / 1 left / 2 right, pitchChange1s in deg); a
  field the schema or the log lacks reads 0."""
  f = int(getattr(x, "laneShareInnerFlags", 0))
  return (f >> 13) & 1, (f >> 14) & 3, 0.05 * int(getattr(x, "pitchChange1s", 0))


def plan_fields(x):
  """v25: modelDataV2SP (planCurvatureBefore / planCurvature / planCurvatureAfter in 1/m, planActionTimeMs); a field the
  schema or the log lacks reads 0."""
  return (*(1e-5 * int(getattr(x, k, 0)) for k in ("planCurvatureBefore", "planCurvature", "planCurvatureAfter")),
          int(getattr(x, "planActionTimeMs", 0)))


def hand_fields(x):
  """v28: carStateSP (handConfidence as 0-1, handShadowGain and handHoldGain as gains, handTorqueEma in Nm); a field the
  schema or the log lacks reads 0."""
  return (int(getattr(x, "handConfidence", 0)) / 255.0, 0.004 * int(getattr(x, "handShadowGain", 0)),
          4.0 * int(getattr(x, "handTorqueEma", 0)), 0.004 * int(getattr(x, "handHoldGain", 0)))


def gain_fields(x):
  """v24: carStateSP (gainStageOwn / Shift / Last / Sent as gains, gainCauseFlags); a field the schema or the log lacks
  reads 0."""
  return (*(0.004 * int(getattr(x, k, 0)) for k in ("gainStageOwn", "gainStageShift", "gainStageLast", "gainStageSent")),
          int(getattr(x, "gainCauseFlags", 0)))


class Extractor:
  """feed() every log message in order, then result() -> dict of arrays (None without carState)."""

  def __init__(self):
    (self.cs, self.cc, self.wr, self.ct, self.md, self.lp, self.gp, self.mp, self.rj, self.sd, self.sp, self.cam, self.cbm,
     self.e0m, self.lnc, self.lnt) = ([] for _ in range(16))
    self.mads, self.pnd, self.btn, self.ld, self.ccsp = [], [], [], [], []   # v6
    self.mdsp = []   # v25
    self.fcam, self.lpar, self.cal = [], [], []   # v7
    self.mdps2 = []
    self.fcam_bus1 = False
    # v8
    self.blk, self.lamp, self.mdl, self.dev, self.fix, self.rx, self.alerts, self.events_sp = ([] for _ in range(8))
    self.blk_bus = None; self.prev_alert = None; self.prev_ev_sp = set(); self.last_model = None
    self.invalid = {}; self.commits = []; self.build = dict(commit_full="", branch="", dirty=-1, git_diff_len=-1, build_desc="", lane_turn="")
    self.segs, self.seg_err = [], []
    self.pose, self.lln, self.enc = [], [], []   # v9
    self.fshape, self.road = [], []   # v30
    self.fobj = []   # v31
    self.hod = []   # v10
    self.wiper = []   # v12
    self.wip3d7 = []  # v15
    self.btn_raw = []; self.btn_last = None; self.btn_bus1 = False   # v16
    self.b10b = []; self.b10b_last = None   # v16: 0x10B byte 10 (the cruise buttons that act on this car)
    self.mz_last = (0.0, 0, False)   # v16: the last written mdpsZeroOffset*
    self.model = parse_model_params({}); self.models = []   # v13
    self.passive = False
    self.events = []; self.prev_ev = set()
    self.t0 = None; self.commit = ""

  def _btn_frame(self, t, src, dd):
    """v16: one CRUISE_BUTTONS_ALT frame -> btn_raw when a button field changed (the first frame too). Bytes 3-6 carry
    running values (byte 4 bits 0-1 count 0-3 every frame, byte 6 creeps up; e0 12-14), so only the decoded buttons
    decide; the row keeps the raw bytes 3-7."""
    b = parse_buttons_alt(dd)
    if self.btn_last is not None and b == self.btn_last:
      return
    self.btn_last = b
    self.btn_raw.append((t - self.t0, src, dd[2], *b, *[dd[i] if len(dd) > i else -1 for i in range(3, 8)]))

  def _mz(self, x):
    """v16: carStateSP.mdpsZeroOffset* - all three at the defaults = not written this frame (Phase 148 writes them only
    on a change): the last written value."""
    v = (getattr(x, "mdpsZeroOffsetDeg", 0.0), getattr(x, "mdpsZeroOffsetN", 0), getattr(x, "mdpsZeroOffsetValid", False))
    if v != (0.0, 0, False):
      self.mz_last = v
    return self.mz_last

  def feed(self, m):
    w = m.which(); t = m.logMonoTime * 1e-9
    if self.t0 is None:
      self.t0 = t
    if not getattr(m, "valid", True):
      c = self.invalid.setdefault(w, [0, t - self.t0, t - self.t0]); c[0] += 1; c[2] = t - self.t0
    if w == "carState":
      s = m.carState
      self.cs.append((t, s.vEgo * 3.6, s.aEgo, s.steeringAngleDeg, s.steeringRateDeg, s.steeringPressed, s.steeringTorque,
                      s.steeringTorqueEps, s.leftBlinker, s.rightBlinker, s.gasPressed, s.brakePressed, s.leftBlindspot,
                      s.rightBlindspot, s.cruiseState.enabled, s.cruiseState.available, int(s.gearShifter.raw),
                      getattr(s, "canValid", True), s.vEgoRaw))
      for b in s.buttonEvents:
        self.btn.append((t - self.t0, int(b.type.raw), bool(b.pressed)))
    elif w == "carControl":
      c = m.carControl
      self.cc.append((t, c.latActive, c.actuators.steeringAngleDeg, c.actuators.accel))
    elif w == "controlsState":
      x = m.controlsState
      _os = (getattr(x, "laneOneSide", False), getattr(x, "laneOneSideErrLeftM", 0.0), getattr(x, "laneOneSideErrRightM", 0.0))
      if not _os[0] and _os[1] == 0.0 and _os[2] == 0.0:
        _os = (False, float("nan"), float("nan"))   # v16: not written (Phase 148 log cleanup / older logs)
      self.ct.append((t, x.desiredCurvature, x.curvature, getattr(x, "steerCmdGapDeg", 0.0), getattr(x, "steerFlags", 0),
                      *_os))   # v11
    elif w == "carStateSP":
      self.sp.append((t, getattr(m.carStateSP, "steerFlags", 0), getattr(m.carStateSP, "gatewayFlags", 0),
                      getattr(m.carStateSP, "lateralControlPaused", False), getattr(m.carStateSP, "lateralPausedReason", 0),
                      *self._mz(m.carStateSP),   # v11; v16: the last written value
                      getattr(m.carStateSP, "rainWeight", 0.0), getattr(m.carStateSP, "rainActive", False),   # v14
                      getattr(m.carStateSP, "mdpsZeroFastDeg", 0.0), getattr(m.carStateSP, "mdpsZeroCompDeg", 0.0),
                      getattr(m.carStateSP, "mdpsZeroCompBlocks", 0),
                      getattr(m.carStateSP, "mdpsZeroBusDeg", 0.0), getattr(m.carStateSP, "mdpsZeroFlags", 0),   # v17
                      getattr(m.carStateSP, "steerGuardFlags", 0), getattr(m.carStateSP, "handFlags", 0),   # v19
                      getattr(m.carStateSP, "laneShareBusDeg", 0.0), getattr(m.carStateSP, "preturnOffBusDeg", 0.0),
                      getattr(m.carStateSP, "laneShareBusFlags", 0),   # v23
                      *gain_fields(m.carStateSP), *hand_fields(m.carStateSP),
                      *(getattr(m.carStateSP, k, 0) for k in FINAL_FIELDS)))   # v29
    elif w == "carControlSP":
      self.ccsp.append((t, getattr(m.carControlSP, "latGranted", True), getattr(m.carControlSP, "gpsFixSeen", -1),
                        *ccsp_fields(m.carControlSP), *share_fields(m.carControlSP),   # v18, v20, v23
                        *log_fields(m.carControlSP), weak_field(m.carControlSP), *place_fields(m.carControlSP),
                        getattr(m.carControlSP, "laneAvoidFirstPct", 0),   # v29
                        getattr(m.carControlSP, "handGapCdeg", 0)))   # v30
    elif w == "modelDataV2SP":   # v25
      self.mdsp.append((t, *plan_fields(m.modelDataV2SP), t))
    elif w == "selfdriveStateSP":
      x = m.selfdriveStateSP.mads
      self.mads.append((t, int(x.state.raw), x.enabled, x.active, x.available))
    elif w == "pandaStates":
      self.pnd.append((t, *panda_allowed(m.pandaStates)))
      self.rx.append((t, any(getattr(ps, "safetyRxChecksInvalid", False) for ps in m.pandaStates)))
    elif w == "radarState":
      x = m.radarState.leadOne
      self.ld.append((t, x.present, x.dRel, x.vRel))
    elif w == "modelV2":
      d = m.modelV2
      lm = min(d.laneLineProbs[1], d.laneLineProbs[2]) if len(d.laneLineProbs) >= 4 else 1.0
      self.md.append((t, d.action.desiredCurvature, lm, int(d.meta.laneChangeState.raw),
                      (m.logMonoTime - int(getattr(d, "timestampEof", 0))) * 1e-6))   # v25: the frame's age, ms
      ds = list(d.meta.desireState)
      self.mdl.append((t, ds[1] + ds[2] if len(ds) > 4 else 0.0, ds[3] + ds[4] if len(ds) > 4 else 0.0,
                       int(d.meta.laneChangeDirection.raw), d.frameDropPerc, t - self.last_model if self.last_model else 0.0))
      self.last_model = t
      ll = d.laneLines; re = d.roadEdges; sd_ = list(getattr(d, "laneLineStds", [])); pb = list(d.laneLineProbs); rs = list(getattr(d, "roadEdgeStds", []))
      if len(ll) >= 4 and len(ll[1].y) and len(ll[2].y):
        ok_re = len(re) >= 2 and len(re[0].y) and len(re[1].y)
        self.lln.append((t, ll[1].y[0], ll[2].y[0], *(sd_[1:3] if len(sd_) >= 4 else (0.0, 0.0)), *(pb[1:3] if len(pb) >= 4 else (0.0, 0.0)),
                         re[0].y[0] if ok_re else 0.0, re[1].y[0] if ok_re else 0.0, *(rs[:2] if len(rs) >= 2 else (0.0, 0.0)),
                         int(d.frameId)))
        if len(ll[0].y) == 33:   # v30
          edges = (*road_points(re[0]), *road_points(re[1])) if ok_re else (float("nan"),) * 6
          self.road.append((t, *road_points(ll[0]), *road_points(ll[3]), *(pb[0:4:3] if len(pb) >= 4 else (float("nan"),) * 2),
                            *road_points(ll[1])[1:], *road_points(ll[2])[1:], *edges[1:3], *edges[4:]))
    elif w == "liveLocationKalman":   # this fork's locationd message (yaw was read from livePose only up to v8: all zeros)
      k = m.liveLocationKalman; av = list(k.angularVelocityCalibrated.value); orn = list(k.calibratedOrientationNED.value)
      if len(av) >= 3:
        self.lp.append((t, float(np.degrees(av[2])), bool(k.angularVelocityCalibrated.valid)))
      if len(orn) >= 3:
        self.pose.append((t, orn[0], orn[1]))
    elif w == "livePose":             # schemas that have it instead
      x = m.livePose
      self.lp.append((t, float(np.degrees(x.angularVelocityDevice.z)), bool(getattr(x.angularVelocityDevice, "valid", True))))
    elif w in ("roadEncodeIdx", "narrowRoadEncodeIdx"):
      x = getattr(m, w)
      self.enc.append((t, int(x.segmentNum), int(x.segmentId), int(x.frameId), x.timestampSof * 1e-9 - self.t0))
    elif w == "selfdriveState":
      self.sd.append((t, m.selfdriveState.active))
      a = (m.selfdriveState.alertText1, m.selfdriveState.alertText2, str(m.selfdriveState.alertStatus))
      if a != self.prev_alert:
        if a[0] or a[1]:
          self.alerts.append((t - self.t0, *a))
        self.prev_alert = a
    elif w == "onroadEventsSP":
      cur = {str(e.name) for e in m.onroadEventsSP.events}
      for nm in cur - self.prev_ev_sp:
        self.events_sp.append((t - self.t0, nm))
      self.prev_ev_sp = cur
    elif w == "deviceState":
      x = m.deviceState
      self.dev.append((t, x.freeSpacePercent, max(list(x.cpuTempC) + [0.0]), x.memoryUsagePercent))
    elif w == "onroadEvents":
      cur = {str(e.name) for e in m.onroadEvents}
      for nm in cur - self.prev_ev:
        self.events.append((t - self.t0, nm))
      self.prev_ev = cur
    elif w in ("gpsLocationExternal", "gpsLocation"):
      g = getattr(m, w)
      if g.latitude != 0.0:
        self.gp.append((t, g.latitude, g.longitude))
      if w == "gpsLocationExternal":
        self.fix.append((t, bool(getattr(g, "hasFix", False))))
    elif w == "initData":
      x = m.initData
      if x.gitCommit not in self.commits:
        self.commits.append(x.gitCommit)
      try:   # v13: model identity of every initData (the first one is the route's)
        P0 = {e.key: bytes(e.value) for e in x.params.entries}
      except Exception:  # noqa: BLE001 - params are optional
        P0 = {}
      if P0:
        mi = parse_model_params(P0)
        if not self.models:
          self.model = mi
        if model_label(mi) not in self.models:
          self.models.append(model_label(mi))
      if not self.commit:
        self.commit = x.gitCommit[:9]
        b = self.build; b["commit_full"] = x.gitCommit; b["branch"] = x.gitBranch; b["dirty"] = int(bool(x.dirty))
        try:
          P = {e.key: bytes(e.value) for e in x.params.entries}
          b["git_diff_len"] = len(P["GitDiff"]) if "GitDiff" in P else -1
          b["build_desc"] = P.get("UpdaterCurrentDescription", b"").decode(errors="replace")
          b["lane_turn"] = ",".join(P.get(k, b"").decode(errors="replace") for k in ("LaneTurnDesire", "LaneTurnValue"))
        except Exception:  # noqa: BLE001 - params are optional
          pass
    elif w in ("liveParameters", "vehicleParameters"):       # the schema's name differs by version
      lp = getattr(m, w)
      self.lpar.append((t, lp.steerRatio, lp.angleOffsetDeg, lp.angleOffsetAverageDeg, getattr(lp, "roll", 0.0),
                        getattr(lp, "stiffnessFactor", 0.0)))
    elif w in ("liveCalibration", "extrinsicsCalibration"):
      r = list(getattr(m, w).rpyCalib)
      if len(r) == 3:
        self.cal.append((t, *r))
    elif w == "carParams":
      self.passive = bool(m.carParams.passive)
    elif w == "can":
      nrej = 0
      for c in m.can:
        if c.address == 234 and c.src < 128 and len(c.dat) >= 24:
          self.mp.append((t, *parse_mdps(bytes(c.dat))))
          if c.src == 1:
            self.mdps2.append((t, int.from_bytes(c.dat[16:18], "little", signed=True)))
        elif c.address == 272 and c.src >= 192:
          nrej += 1
        elif c.address == 203 and c.src == 1 and len(c.dat) >= 9:
          self.cbm.append((t, *parse_cb(bytes(c.dat))))
        elif c.address == 480 and c.src == 1 and len(c.dat) >= 8:
          bits = int.from_bytes(bytes(c.dat)[:8], "little")
          self.e0m.append((t, (bits >> 47) & 3, (bits >> 31) & 1))
        elif c.address == 272 and c.src == 2 and len(c.dat) >= 14:
          self.cam.append((t, *parse_lkas_alt(bytes(c.dat))))
        elif c.address == 437 and c.src in (0, 1, 2) and len(c.dat) >= 20:
          if c.src == 1 or not self.fcam_bus1:
            self.fcam_bus1 = self.fcam_bus1 or c.src == 1
            self.fcam.append((t, *parse_fcam(bytes(c.dat))))
            self.fshape.append((t, *parse_fcam_shape(bytes(c.dat))))
        elif 0x235 <= c.address <= 0x248 and c.src == 2:   # v31
          row = parse_front_obj(c.address, bytes(c.dat))
          if row is not None:
            self.fobj.append((t - self.t0, *row))
        elif c.address == 866 and c.src == 2 and len(c.dat) >= 8:
          self.lnc.append((t, c.dat[7] & 3, (c.dat[7] >> 4) & 3))
        elif c.address == 0x400 and c.src in (0, 1) and len(c.dat) >= 5:
          if self.blk_bus is None or c.src < self.blk_bus:
            self.blk_bus = c.src
          if c.src == self.blk_bus:
            self.blk.append((t, c.dat[4] & 7))
        elif c.address == 0x3E3 and c.src < 128 and len(c.dat) >= 12:
          self.lamp.append((t, (c.dat[11] >> 5) & 1, (c.dat[11] >> 7) & 1))
        elif c.address == 0x208 and c.src == 1 and len(c.dat) >= 11:
          self.hod.append((t, c.dat[10] & 7))
        elif c.address == 0x35C and c.src == 1 and len(c.dat) >= 19:   # v12 CCNC_WIPER
          self.wiper.append((t, c.dat[18] & 1, c.dat[18], c.dat[2], c.dat[18] & 3))   # v14: + byte 18, byte 2; v15: + lever
        elif c.address == 0x3D7 and c.src == 1 and len(c.dat) >= 6:   # v15 wiper activity / rain sensor
          self.wip3d7.append((t, (c.dat[4] >> 2) & 1, (c.dat[5] >> 1) & 1, c.dat[3]))
        elif c.address == 0x10B and c.src == 1 and len(c.dat) >= 12:   # v16 (undocumented, byte 10 = button pulses)
          if c.dat[10] != self.b10b_last:
            self.b10b_last = c.dat[10]
            self.b10b.append((t - self.t0, c.dat[10], c.dat[11], c.dat[12] if len(c.dat) > 12 else -1))
        elif c.address == 0x1AA and c.src in (0, 1) and len(c.dat) >= 8:   # v16 CRUISE_BUTTONS_ALT
          if c.src == 1 or not self.btn_bus1:
            self.btn_bus1 = self.btn_bus1 or c.src == 1
            self._btn_frame(t, c.src, bytes(c.dat))
      if nrej:
        self.rj.append((t, nrej))
    elif w == "sendcan":
      for c in m.sendcan:
        if c.address == 272 and len(c.dat) >= 13:
          self.wr.append((t, *parse_lkas_alt(bytes(c.dat))[:4]))
        elif c.address == 866 and len(c.dat) >= 8:
          self.lnt.append((t, c.dat[7] & 3, (c.dat[7] >> 4) & 3))

  def _buttons(self):
    """v16: carState.buttonEvents, with the 0x1AA types taken from the raw frames when the log has them. The 0x10B
    pulses are not buttons here (the physical button is unconfirmed): they stay in btn_10b / avail_drop."""
    if not self.btn_raw:
      return np.array(self.btn, float).reshape(-1, 3)
    ev = [b for b in self.btn if int(b[1]) not in BTN_RAW_TYPES] + raw_button_events(self.btn_raw)
    ev.sort(key=lambda b: b[0])
    return np.array(ev, float).reshape(-1, 3)

  def _avail_drop(self, t, avail):
    """v16: one row per cruise_avail falling edge with the last 0x1AA frame at or before it."""
    rows = []
    br = np.array(self.btn_raw, float).reshape(-1, 12)
    for k in np.flatnonzero(avail[:-1] & ~avail[1:]) + 1:
      te = float(t[k])
      j = int(np.searchsorted(br[:, 0], te, side="right")) - 1 if len(br) else -1
      if j >= 0:
        win = br[(br[:, 0] > te - 1.0) & (br[:, 0] <= te)]
        pr = float(bool(len(win) and (win[:, 3:7] != 0).any()) or bool((br[j, 3:7] != 0).any()))
        row = [te, br[j, 0], *br[j, 3:7], *br[j, 7:10], pr]
      else:
        row = [te, -1.0, -1, -1, -1, -1, -1, -1, -1, 0.0]
      # the last 0x10B byte-10 pulse (non-zero) in the second before the edge: its time and value (-1 / 0: none)
      pul = [r for r in self.b10b if te - 1.0 < r[0] <= te + 0.02 and int(r[1]) != 0]
      row += [pul[-1][0], pul[-1][1]] if pul else [-1.0, 0.0]
      rows.append(tuple(row))
    return np.array(rows, float).reshape(-1, 12)

  def _tx_step(self, T):
    """v19: angle, gain, active of the first sendcan LKAS_ALT after each carState time and before the next (NaN, NaN, -1
    for a step that sent none)."""
    out = np.full((len(T), 3), np.nan)
    out[:, 2] = -1.0
    if self.wr:
      W = np.array(self.wr, float)
      j = np.searchsorted(W[:, 0], T, side="right")
      jc = np.clip(j, 0, len(W) - 1)
      nxt = np.r_[T[1:], np.inf]
      ok = (j < len(W)) & (W[jc, 0] < nxt)
      out[ok] = W[jc[ok], 1:4]
    return out

  def _mdps_hold(self, T):
    """v21: (STEERING_ANGLE of the last 0xEA at or before each carState time, its age in ms); (NaN, -1) before the
    first message. What the car controller could know at that step, where mdps_ang interpolates toward the next message."""
    out = np.full((len(T), 2), np.nan)
    out[:, 1] = -1.0
    if self.mp:
      M = np.array(self.mp, float)
      i = np.searchsorted(M[:, 0], T, side="right") - 1
      ok = i >= 0
      out[ok, 0] = M[i[ok], 4]
      out[ok, 1] = (T[ok] - M[i[ok], 0]) * 1e3
    return out

  def _mdps2_samples(self, T):
    """Mirror Hyundai CarState's sample peak. A sample at T[i] belongs to row i, even in a multi-sample CAN batch."""
    angle, age = np.full(len(T), np.nan), np.full(len(T), -1.0)
    step = np.zeros(len(T), dtype=np.int32)
    if self.mdps2:
      ts, raw = np.asarray(self.mdps2, dtype=float).T
      last = np.searchsorted(ts, T, side="right") - 1
      ok = last >= 0
      angle[ok] = raw[last[ok]] * 0.1
      age[ok] = (T[ok] - ts[last[ok]]) * 1e3
      row = np.searchsorted(T, ts[1:], side="left")
      valid = row < len(T)
      np.maximum.at(step, row[valid], np.abs(np.diff(raw.astype(np.int32)))[valid])
    return angle, age, step

  def result(self):
    CS = np.array(self.cs, float)
    if not len(CS):
      return None
    T = CS[:, 0]; t0 = self.t0

    def res(a, col, default=0.0, kind="interp"):
      A = np.array(a, float)
      if not len(A):
        return np.full(len(T), default)
      if kind in ("hold", "since"):
        i = np.searchsorted(A[:, 0], T, side="right") - 1
        y = A[np.clip(i, 0, len(A) - 1), col]
        return np.where(i < 0, default, y) if kind == "since" else y   # since: the default until the first sample
      return np.interp(T, A[:, 0], A[:, col])
    rej = np.zeros(len(T))
    if self.rj:
      RJ = np.array(self.rj, float); idx = np.clip(np.searchsorted(T, RJ[:, 0]), 0, len(T) - 1); np.add.at(rej, idx, RJ[:, 1])
    cc, wr, ct, md, lp, gp, mp, sd, sp = self.cc, self.wr, self.ct, self.md, self.lp, self.gp, self.mp, self.sd, self.sp
    cam, cbm, e0m, lnc, lnt = self.cam, self.cbm, self.e0m, self.lnc, self.lnt

    def held(a, col, default=np.nan):   # v30
      return res(a, col, default, kind="since").astype(np.float32)
    txs = self._tx_step(T)
    mh = self._mdps_hold(T)
    angle2, age2, step = self._mdps2_samples(T)
    return dict(
      T=T - t0, v=CS[:, 1], a_ego=CS[:, 2], ang=CS[:, 3], rate=CS[:, 4], pressed=CS[:, 5] > 0.5,
      tq_s=CS[:, 6], tq_eps=CS[:, 7], lb=CS[:, 8] > 0.5, rb=CS[:, 9] > 0.5, gas=CS[:, 10] > 0.5,
      brake=CS[:, 11] > 0.5, bsl=CS[:, 12] > 0.5, bsr=CS[:, 13] > 0.5,
      lat=res(cc, 1, kind="hold") > 0.5, apply=res(cc, 2), accel_cmd=res(cc, 3),
      wire=res(wr, 1), gain=res(wr, 2), tx_active=res(wr, 3, kind="hold"),
      k_ctrl=res(ct, 1), k_meas=res(ct, 2), gap=res(ct, 3), k_model=res(md, 1),
      lane_min=res(md, 2, 1.0), lcs=res(md, 3, kind="hold"), yaw=res(lp, 1),
      mdps_active=res(mp, 1, kind="hold"), mdps_fault=res(mp, 2, kind="hold"), mdps_tq=res(mp, 3),
      tx_reject=rej, sd_active=res(sd, 1, kind="hold") > 0.5,
      gps_lat=res(gp, 1), gps_lon=res(gp, 2), commit=np.array(self.commit),
      sf_cc=res(sp, 1, kind="hold").astype(np.int64), sf_ctl=res(ct, 4, kind="hold").astype(np.int64),
      gw_flags=res(sp, 2, kind="hold").astype(np.int64), lat_paused=res(sp, 3, kind="hold") > 0.5,
      cam_ang=res(cam, 1), cam_gain=res(cam, 2, kind="hold"), cam_active=res(cam, 3, kind="hold"),
      cam_b7=res(cam, 4, kind="hold"), cam_b8=res(cam, 5, kind="hold"), cam_b13=res(cam, 6, kind="hold"),
      cam_b9lo=res(cam, 7, kind="hold"), mdps_ang=res(mp, 4), mdps_col=res(mp, 5),
      cb_req=res(cbm, 1), cb_gain=res(cbm, 2), cb_lvl2=res(cbm, 3, kind="hold"), cb_aci=res(cbm, 4, kind="hold"),
      lfa_sym=res(e0m, 1, -1.0, kind="hold"), hda_icon=res(e0m, 2, -1.0, kind="hold"),
      lane_l=res(lnc, 1, -1.0, kind="hold"), lane_r=res(lnc, 2, -1.0, kind="hold"),
      lane_tx_l=res(lnt, 1, -1.0, kind="hold"), lane_tx_r=res(lnt, 2, -1.0, kind="hold"),
      tx_b7=res(wr, 4, kind="hold"),
      cruise=CS[:, 14] > 0.5, passive=np.array(self.passive),
      events=np.array(self.events, dtype=object),
      # v6
      version=np.array(VERSION), cruise_avail=CS[:, 15] > 0.5, gear=CS[:, 16].astype(np.int64),
      mads_state=res(self.mads, 1, -1.0, kind="since").astype(np.int64), mads_enabled=res(self.mads, 2, kind="since") > 0.5,
      mads_active=res(self.mads, 3, kind="since") > 0.5, mads_available=res(self.mads, 4, kind="since") > 0.5,
      panda_ctrl=res(self.pnd, 1, -1.0, kind="since").astype(np.int64),
      panda_lat=res(self.pnd, 2, -1.0, kind="since").astype(np.int64),
      buttons=self._buttons(),
      lead=res(self.ld, 1, kind="since") > 0.5, lead_d=res(self.ld, 2, kind="since"), lead_v=res(self.ld, 3, kind="since"),
      lat_granted=res(self.ccsp, 1, 1.0, kind="since") > 0.5, lat_reason=res(sp, 4, kind="since").astype(np.int64),
      cb_esa=res(cbm, 5, kind="since").astype(np.int64), cb_esa_gain=res(cbm, 6, kind="since"),
      # v7
      fcam_l=res(self.fcam, 1, kind="since"), fcam_r=res(self.fcam, 2, kind="since"),
      fcam_ql=res(self.fcam, 3, -1.0, kind="since").astype(np.int64), fcam_qr=res(self.fcam, 4, -1.0, kind="since").astype(np.int64),
      lp_sr=res(self.lpar, 1, kind="since"), lp_ao=res(self.lpar, 2, kind="since"), lp_aoa=res(self.lpar, 3, kind="since"),
      cal_roll=res(self.cal, 1, kind="since"), cal_pitch=res(self.cal, 2, kind="since"), cal_yaw=res(self.cal, 3, kind="since"),
      # v8
      blink_state=res(self.blk, 1, -1.0, kind="since").astype(np.int64),
      lamp_l=res(self.lamp, 1, -1.0, kind="since").astype(np.int64), lamp_r=res(self.lamp, 2, -1.0, kind="since").astype(np.int64),
      des_turn=res(self.mdl, 1, kind="since"), des_lc=res(self.mdl, 2, kind="since"),
      lc_dir=res(self.mdl, 3, kind="since").astype(np.int64), frame_drop=res(self.mdl, 4, kind="since"),
      model_dt=res(self.mdl, 5, kind="since"), can_valid=CS[:, 17] > 0.5,
      free_pct=res(self.dev, 1, -1.0, kind="since"), cpu_temp=res(self.dev, 2, kind="since"), mem_pct=res(self.dev, 3, kind="since"),
      gps_fix=res(self.fix, 1, -1.0, kind="since").astype(np.int64),
      gps_seen=res(self.ccsp, 2, -1.0, kind="since").astype(np.int64),
      rx_invalid=res(self.rx, 1, -1.0, kind="since").astype(np.int64),
      alerts=np.array(self.alerts, dtype=object).reshape(-1, 4), events_sp=np.array(self.events_sp, dtype=object).reshape(-1, 2),
      invalid=np.array([(k, *c) for k, c in sorted(self.invalid.items())], dtype=object).reshape(-1, 4),
      commits=np.array(self.commits, dtype=str), segs=np.array(self.segs, np.int64), seg_err=np.array(self.seg_err, np.int64),
      # v9
      yaw_valid=res(lp, 2, -1.0, kind="since").astype(np.int64),
      pose_roll=res(self.pose, 1, kind="since"), pose_pitch=res(self.pose, 2, kind="since"),
      lp_roll=res(self.lpar, 4, kind="since"), lp_stiff=res(self.lpar, 5, kind="since"),
      ll_y_l=res(self.lln, 1), ll_y_r=res(self.lln, 2), ll_std_l=res(self.lln, 3), ll_std_r=res(self.lln, 4),
      ll_p_l=res(self.lln, 5), ll_p_r=res(self.lln, 6), re_y_l=res(self.lln, 7), re_y_r=res(self.lln, 8),
      re_std_l=res(self.lln, 9), re_std_r=res(self.lln, 10), model_frame=res(self.lln, 11, -1.0, kind="since").astype(np.int64),
      vid_seg=res(self.enc, 1, -1.0, kind="since").astype(np.int64), vid_idx=res(self.enc, 2, -1.0, kind="since").astype(np.int64),
      vid_frame=res(self.enc, 3, -1.0, kind="since").astype(np.int64), vid_t=res(self.enc, 4, -1.0, kind="since"),
      # v10
      hod=res(self.hod, 1, -1.0, kind="since").astype(np.int64),
      wiper=res(self.wiper, 1, -1.0, kind="since").astype(np.int64),
      # v14
      wiper_b18=res(self.wiper, 2, -1.0, kind="since").astype(np.int64),
      wiper_cnt=res(self.wiper, 3, -1.0, kind="since").astype(np.int64),
      # v15
      wiper_mode=res(self.wiper, 4, -1.0, kind="since").astype(np.int64),
      wipe_park=res(self.wip3d7, 1, -1.0, kind="since").astype(np.int64),
      wipe_auto=res(self.wip3d7, 2, -1.0, kind="since").astype(np.int64),
      rain_lvl=res(self.wip3d7, 3, -1.0, kind="since").astype(np.int64),
      rain_w=res(sp, 8, kind="since"), rain_act=res(sp, 9, kind="since") > 0.5,
      # v16
      btn_raw=np.array(self.btn_raw, float).reshape(-1, 12), btn_10b=np.array(self.b10b, float).reshape(-1, 4),
      avail_drop=self._avail_drop(CS[:, 0] - t0, CS[:, 15] > 0.5),
      # v11
      os_flag=res(ct, 5, kind="hold") > 0.5, os_el=res(ct, 6, kind="hold"), os_er=res(ct, 7, kind="hold"),
      mdps_b=res(sp, 5, kind="hold"), mdps_b_n=res(sp, 6, kind="hold").astype(np.int64), mdps_b_ok=res(sp, 7, kind="hold") > 0.5,
      # v17
      mz_fast=res(sp, 10, kind="since"), mz_comp=res(sp, 11, kind="since"), mz_nb=res(sp, 12, kind="since").astype(np.int64),
      mz_bus=res(sp, 13, kind="since"), mz_flags=res(sp, 14, kind="since").astype(np.int64),
      # v18
      cc_fade=res(self.ccsp, 3, kind="since"), cc_corner=res(self.ccsp, 4, kind="since"),
      cc_corner_add=res(self.ccsp, 5, kind="since"), cc_slip=res(self.ccsp, 6, kind="since").astype(np.int64),
      # v20
      cc_avoid_wh=res(self.ccsp, 7, kind="since"),
      # v23
      cc_share_wh=res(self.ccsp, 8, kind="since"), cc_share_in=res(self.ccsp, 9, kind="since"),
      cc_share_why=res(self.ccsp, 10, kind="since").astype(np.int64),
      sp_share_bus=res(sp, 17, kind="since"), sp_pto_bus=res(sp, 18, kind="since"),
      sp_share_flags=res(sp, 19, kind="since").astype(np.int64),
      # v24
      sp_gain_own=res(sp, 20, kind="since"), sp_gain_shift=res(sp, 21, kind="since"), sp_gain_last=res(sp, 22, kind="since"),
      sp_gain_sent=res(sp, 23, kind="since"), sp_gain_why=res(sp, 24, kind="since").astype(np.int64),
      cc_lat_cap=res(self.ccsp, 11, kind="since") > 0.5, cc_lane_open=res(self.ccsp, 12, kind="since").astype(np.int64),
      cc_pitch_d1s=res(self.ccsp, 13, kind="since"),
      cc_share_weak=res(self.ccsp, 14, kind="since"),   # v26
      # v28
      sp_hand_conf=res(sp, 25, kind="since"), sp_hand_shadow=res(sp, 26, kind="since"), sp_hand_ema=res(sp, 27, kind="since"),
      sp_hand_hold=res(sp, 28, kind="since"),
      sp_final_valid=res(sp, 29, kind="since") > 0.5, sp_final_active=res(sp, 30, kind="since") > 0.5,
      sp_final_deg=res(sp, 31, kind="since"), sp_final_gain=res(sp, 32, kind="since"),
      sp_af_deg=res(sp, 33, kind="since"), sp_share_net_deg=res(sp, 34, kind="since"),
      sp_pf_active=res(sp, 35, kind="since") > 0.5, sp_pf_target=res(sp, 36, kind="since"),
      sp_pf_gain=res(sp, 37, kind="since"), cc_af_pct=res(self.ccsp, 22, kind="since"), cc_hand_gap=res(self.ccsp, 23, kind="since"),
      front_obj=np.array(self.fobj, np.float32).reshape(-1, len(FRONT_OBJ_COLS)),   # v31
      # v30 (Phase 321)
      **{k: held(self.fshape, i) for i, k in enumerate(("fcam_hd_l", "fcam_hd_r", "fcam_k_l", "fcam_k_r", "fcam_dk_l", "fcam_dk_r"), 1)},
      fcam_dpt_l=held(self.fshape, 7, -1.0).astype(np.int8), fcam_dpt_r=held(self.fshape, 8, -1.0).astype(np.int8),
      **{k: held(self.road, i) for i, k in enumerate((
        "ol_y_l0", "ol_y_l12", "ol_y_l18", "ol_y_r0", "ol_y_r12", "ol_y_r18", "ol_p_l", "ol_p_r", "ll_y_l12", "ll_y_l18",
        "ll_y_r12", "ll_y_r18", "re_y_l12", "re_y_l18", "re_y_r12", "re_y_r18"), 1)},
      # v27
      pm_id=res(self.ccsp, 15, kind="since").astype(np.int64), pm_flags=res(self.ccsp, 16, kind="since").astype(np.int64),
      pm_passes=res(self.ccsp, 17, kind="since").astype(np.int64), pm_iv_l=res(self.ccsp, 18, kind="since").astype(np.int64),
      pm_iv_r=res(self.ccsp, 19, kind="since").astype(np.int64), pm_bias=res(self.ccsp, 20, kind="since"),
      pm_conf=res(self.ccsp, 21, kind="since").astype(np.int64),
      # v25
      k_plan_b=res(self.mdsp, 1, kind="since"), k_plan=res(self.mdsp, 2, kind="since"), k_plan_a=res(self.mdsp, 3, kind="since"),
      plan_t_ms=res(self.mdsp, 4, kind="since").astype(np.int64),
      plan_age_ms=np.where(np.isfinite(res(self.mdsp, 5, np.nan, kind="since")), (T - res(self.mdsp, 5, np.nan, kind="since")) * 1e3, -1.0),
      frame_age_ms=res(md, 4, -1.0, kind="since"),
      # v22
      v_raw=CS[:, 18], mdps_ang2_hold=angle2, mdps_ang2_age=age2, mdps_step_can=step,
      cb_req_hold=res(cbm, 1, np.nan, kind="since"),
      # v21
      mdps_ang_hold=mh[:, 0], mdps_ang_age=mh[:, 1],
      # v19
      sp_guard=res(sp, 15, kind="since").astype(np.int64), hand_flags=res(sp, 16, kind="since").astype(np.int64),
      cc_used=res(cc, 2, kind="since"), tx_step_angle=txs[:, 0], tx_step_gain=txs[:, 1], tx_step_active=txs[:, 2].astype(np.int64),
      model_k20=np.array([r[1] for r in md], float), model_t20=np.array([r[0] - t0 for r in md], float),
      # v13
      models=np.array(self.models, dtype=str), **{k: np.array(x) for k, x in self.model.items()},
      **{k: np.array(x) for k, x in self.build.items()})


def extract(msgs):
  ex = Extractor()
  for m in msgs:
    ex.feed(m)
  return ex.result()


def main(r, out, log_dir=LOG_DIR):
  files = sorted(glob.glob(f"{log_dir}/*_{r}--*--rlog.zst"), key=lambda f: int(f.split("--")[-2]))
  ex = Extractor()
  segment_ends = []
  for f in files:
    ex.segs.append(int(f.split("--")[-2]))
    try:
      with warnings.catch_warnings(record=True) as wn:   # LogReader only warns on a truncated segment
        warnings.simplefilter("always")
        for m in LogReader(f):
          ex.feed(m)
      if any("Corrupted" in str(x.message) for x in wn):
        ex.seg_err.append(ex.segs[-1])
    except Exception as e:  # noqa: BLE001 - a truncated last segment must not lose the route
      ex.seg_err.append(ex.segs[-1])
      print(f"  {f.split('/')[-1]}: {type(e).__name__}: {e}")
    segment_ends.append(len(ex.cs))
  d = ex.result()
  if d is None:
    print(f"== {r}: no carState"); return
  # Keep partial segments and empty files aligned with the same rows that result() saves.
  d["sg"] = np.repeat(d["segs"], np.diff([0, *segment_ends]))
  # write to a temporary file and rename it, so a full disk never leaves a truncated npz under the real name
  # (route cb, 12-07: 25 fields lost when the disk filled during the write); refuse to start below MIN_FREE_MB
  import shutil
  free_mb = shutil.disk_usage(os.path.dirname(os.path.abspath(out)) or ".").free / 2**20
  if free_mb < MIN_FREE_MB:
    raise SystemExit(f"== {r}: only {free_mb:.0f} MB free (< {MIN_FREE_MB}), not writing {out}")
  tmp = out + ".tmp.npz"
  try:
    np.savez_compressed(tmp, **d)
    os.replace(tmp, out)
  except BaseException:
    if os.path.exists(tmp):
      os.remove(tmp)
    raise
  print(f"== {r}: {len(d['T']) / 6000:.1f} min, commit {ex.commit} ({ex.build['branch']}, dirty {ex.build['dirty']}), "
        f"model {model_label(ex.model) or '?'}, segments {len(ex.segs)} (truncated {ex.seg_err}), lat active {np.mean(d['lat']) * 100:.0f}%, events {len(d['events'])}")


if __name__ == "__main__":
  main(*sys.argv[1:4])
