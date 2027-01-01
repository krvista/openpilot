using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  dec @0 :DynamicExperimentalControl;
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;

  struct DynamicExperimentalControl {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitched @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    # i6n Phase 75
    cruiseMainRequired @25;   # LFA button pressed with SCC main off: lateral cannot be granted
    lateralPaused @26;        # the steering request is passive with lateral on (prompt)
    factoryLfaActive @27;     # the factory LFA is steering instead of openpilot
    lfaHoldOffPaused @28;     # the factory LFA is no longer being switched off (hold-off paused)
    lateralPausedStatus @29;  # i6n Phase 102: persistent status line while the request stays passive
    escModeOff @30;           # i6n Phase 117 (removed in Phase 137, 12-08): no longer raised; ordinal kept
    modelOutputInvalid @31;   # i6n Phase 140 (audit ctl-3): the model action stayed non-finite (fault, MADS soft disable)
    heavyRainNotice @32;      # i6n Phase 151: wiper lever LOW / HIGH with MADS active - informational status line only
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  # Phase 37b-2: model laneChangeState == laneChangeStarting (op is actively
  # crossing); lets the car controller tell op's own lane change from a queued one
  lateralLaneChangeActive @5 :Bool;
  # Phase 45: min(inner-left, inner-right) model lane-line probability. Lets the car controller release the
  # parking-mode latch once the car is plainly on a marked road. 0.0 when absent (old logs) = never releases.
  laneLineProbMin @6 :Float32;
  # i6n Phase 72: True = the pre-72 behaviour (factory LFA switched on with MADS, Phase 6-69 stack); False (default) =
  # openpilot steers alone. Phase 89: that behaviour was removed - never written (always False), kept for old logs.
  stockLfaWithOp @7 :Bool;
  # i6n Phase 75: the panda currently allows lateral control (controlsd, from pandaStates). While False with latActive
  # the car controller sends passive frames and keeps its request on the wheel. Default true: a message without the
  # field (old logs, replay) behaves as before.
  latGranted @8 :Bool = true;
  # i6n Phase 76: GPS has had a fix since openpilot started (controlsd, latched). False = not yet: with low speed that is
  # a parking-mode signature (underground car park / cold start). Default true: old logs carry no such signature.
  gpsFixSeen @9 :Bool = true;
  # i6n Phase 107c: a corner is coming and op is pre-turning into it, hands off (controlsd, 0..1, held ~1 s). The car
  # controller raises the hands-off ACI gain toward its own error-boost ceiling with it. 0.0 = none (old logs, replay).
  cornerAhead @10 :Float32;
  # i6n Phase 107: the anticipation add (pre-turn / pre-unwind) in the request, wheel degrees (steeringAngleDeg sign).
  # The car controller runs its gain path on the request without it, so no gain comes from the add. 0.0 = none.
  cornerAheadAddDeg @11 :Float32;
  # i6n Phase 106: degrees the car controller may move its WIRE off the request toward the wheel while the driver presses
  # (the request without the Phase 106 fade minus the request with it; controlsd). actuators.steeringAngleDeg stays the
  # request without the fade, so every gain path of the car controller reads it as before. 0 (default) = no fade.
  pressFadeDeg @12 :Float32;
  # i6n Phase 151: the slip / understeer guard's held side (controlsd selfdrive/controls/lib/rain_guard.py; yaw-rate vs
  # wheel-angle curvature), steeringAngleDeg sign: +1 / -1, 0 = none (default: old logs, replay). The car controller
  # acts on it only in rain mode: the wire does not move further out on that side (values.py RAIN_SLIP_HOLD).
  slipHoldSide @13 :Int8;
  # i6n Phase 183 / 186 / 189: the lane share for the hands-off bus angle, wheel degrees (steeringAngleDeg sign), the sum
  # of two parts (controlsd): what the Phase 83 avoidance release withholds from the request (the lane terms with the
  # release weight at 1 minus the lane terms sent), only in a curve and toward its outside (Phase 186); and the inner
  # margin share (Phase 189: less turning into a curve whose planned line comes too close to the inner lane line). Neither
  # is in the request. The car controller adds it to the bus angle only on frames without a hand (values.py
  # LANE_AVOID_RELEASE_OFF_WIRE, LANE_AVOID_OFF_WIRE_*); what is on the bus: carStateSP.mdpsZeroBusDeg, mdpsZeroFlags bit 3.
  # 0.0 = none (default: old logs, replay).
  laneAvoidWithheldDeg @14 :Float32;
  # i6n Phase 198 (log only: nothing reads them): the two parts of laneAvoidWithheldDeg after their gates, wheel degrees
  # (the withheld share of Phases 183 / 186, the inner margin share of Phase 189), and why the inner share is 0 or reduced
  # this frame (controlsd LIS_*: bit 0 unusable (blinker / lane change / press / dropout / unreadable / non-finite model
  # action), 1 not in a curve, 2 speed, 3 lane-line probability, 4 blind spot on the outer side (or the published part
  # within the hold and rise after one on its side), 5 lane width, 6 the plan leaves the lane, 7 the car stands outside
  # of the lane centre, 8 limited by the request, 9 the planned margin is not short, 10 Phase 186's weight below 1,
  # 11 at its lateral-acceleration cap, 12 wanted but still inside its backlash: nothing published yet). Each part is
  # limited to +-5 deg on its own, as the sum is: where that limit acts the parts need not add up to
  # laneAvoidWithheldDeg. What the car controller has on the bus of them: carStateSP.laneShareBusDeg. 0 = none
  # (default: old logs).
  laneShareWithheldDeg @15 :Float32;
  laneShareInnerDeg @16 :Float32;
  laneShareInnerFlags @17 :UInt16;
  # i6n Phase 205 (log only: nothing reads them). laneShareInnerFlags bits 13-15 are not reasons of the inner share
  # (controlsd LLF_*): bit 13 lateral is on and the lateral-acceleration limit holds the request under the demand this
  # frame; bit 14 / 15 the lane opens to the left / right (the lane width at the car is more than 0.4 m above the
  # narrowest of the last second, that side's line moved out more, the other line read probability 0.8 or more where
  # the opening began; 0.5 m in logs of builds before Phase 209).
  # pitchChange1s: the car's pitch (carControl.orientationNED[1]) now minus 1 s ago, in 0.05 deg (+-127 = 6.35 deg or
  # more; 0 until a second of samples is there, and in old logs). The same value can be computed offline from the pose
  # in the log. Cost on the wire: one 8-byte word per message at 100 Hz (0.8 kB/s raw), about 0.03 kB/s compressed
  # (measured on one drive's values with this struct alone in a zstd level 10 stream).
  pitchChange1s @18 :Int8;
  # i6n Phase 210 (log only: nothing reads it): how much of laneShareInnerDeg comes from the lower lane-line schedule,
  # wheel degrees (controlsd LANE_WEAK_SHARE): the published inner margin share times (weight on LANE_WEAK_PROB - weight
  # on LANE_CENTER_PROB) / weight on LANE_WEAK_PROB of that control frame. The share follows its target through a 0.2-0.3
  # s low-pass, so right after the weights change this is the current fraction of a share that still carries the earlier
  # weight. A part of laneShareInnerDeg, not a third part of the sum. Limited to +-5 deg. 0 = none (default: old logs).
  # It lies in the word pitchChange1s opened: no byte more per message.
  laneShareWeakDeg @19 :Float32;
  # i6n Phase 212 (log only: nothing reads them): the place memory's shadow (selfdrive/controls/lib/place_memory.py). The
  # car keeps a table of the places it drove through hands-free (cells of 30 m by 8 directions of travel) and of the
  # driver interventions that began there. While a place with an intervention is 2.5 s ahead (and until the car has
  # passed it): placeId = that place's serial number in the table (an opaque counter, 1-65535; never a position),
  # placePasses = torque-free passes there so far (255 = that or more), placeInterventions = the interventions there so
  # far as two 4-bit counts (bits 4-7 the hand went to the left, bits 0-3 to the right; 15 = that or more),
  # placeBias = the learned lateral move in 0.02 m (the median of how far the driver moved the car in the 1.5 s after
  # the press, of the hand direction that leads; + = to the left, the sign of steeringAngleDeg), placeConfidence =
  # 0-100 from the counts (n / (n + 2) times the share of the leading hand direction) in bits 0-6; bit 7 of
  # placeConfidence = the table is not persisted (its param could not be read or written, e.g. a params library built
  # before the key existed): set on every frame from the first failure on, with or without a place ahead.
  # placeFlags: bit 0 the memory would act here under its rule (3 passes or more, 2 interventions or more in one hand
  # direction, two thirds of all there, on half of the passes or more), bit 1 by the interventions, bit 2 by short
  # margins (not used as shipped), bit 3 / 4 the place is a left / right bend, bit 5 the position is from a GPS fix,
  # bit 6 it is the distance driven since the fix was lost (a tunnel; at most 120 s), bit 7 an intervention was written
  # to the table on this frame. Bits 5-7 are set with or without a place ahead; everything else is 0 without one.
  # All 0 = no memory (default: old logs, PLACE_MEMORY_LOG off). The table itself (which holds cell indices, i.e.
  # positions) stays on the device in the PlaceMemoryTable param and is in no message.
  # Cost on the wire: one data word. placeId and placeFlags lie in the word pitchChange1s opened (bytes 34-35 and 33);
  # laneShareWeakDeg has the rest of that word, so the other four open a sixth data word (bytes 40-43): every
  # CarControlSP message is 8 bytes longer than before these fields (96 -> 104 with empty leads), set or not.
  placeId @20 :UInt16;
  placeFlags @21 :UInt8;
  placePasses @22 :UInt8;
  placeInterventions @23 :UInt8;
  placeBias @24 :Int8;
  placeConfidence @25 :UInt8;
  # i6n Phase 221: the model's avoidance goes first: how much of the lane share (laneAvoidWithheldDeg, which stays in full)
  # the car controller takes off the bus angle again, in % (controlsd LANE_AVOID_FIRST: 100 x (1 - w), w -> 0 while the
  # plan moves to the inside of a curve by more than the curve explains). The car controller's last step does it, only on
  # frames without a hand (_avoid_first_off_wire). 0 = nothing (default: old logs, replay). It lies in the word
  # placePasses opened: no byte more per message.
  laneAvoidFirstPct @26 :UInt8;
  # i6n Phase 263: the hand-lane gap of Phase 115 itself: how far the bus angle may stand from the wheel, in 0.01 deg
  # (controlsd HAND_LANE_GAP_SEND), beside pressFadeDeg, which stays the part of the request beyond it. The car
  # controller's last step (_hand_lane_gap_wire) keeps the angle it really sends at that gap. Not written while a Phase
  # 106 press fade is in pressFadeDeg. 0 = none (default: old logs, replay): pressFadeDeg as before. It lies in the word
  # placePasses opened: no byte more per message.
  handGapCdeg @27 :UInt16;
  # i6n Phase 332 (log only): the shift of the lane-centre place beside a vehicle being passed (cm, + = right; not written when 0)
  sideShiftCm @28 :Int8;

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  # i6n Phase 27: True while the carcontroller intentionally holds lateral
  # passive (parking mode / low-speed passthrough / angle-passive) with
  # latActive still set — mirrored from the CarController by card.py so the
  # UI can show the paused presentation instead of "engaged".
  lateralControlPaused @1 :Bool;
  # i6n Phase 46: which CarController steering latches / yield paths acted on the
  # previous control step (bits: opendbc hyundai carcontroller.py SF_*), mirrored by card.py.
  steerFlags @2 :UInt32;
  # i6n Phase 72: what the vehicle's ADAS controller does with our steering request on the previous control step
  # (bits: opendbc hyundai carcontroller.py GW_* - valid, factory LFA on / active, relayed, solo profile, button pulse,
  # follow band binding, hold-off paused), mirrored by card.py.
  gatewayFlags @3 :UInt8;
  # i6n Phase 75: why the steering request is passive although lateral is on, on the previous control step
  # (opendbc hyundai carcontroller.py PR_*; 0 = it is not passive), mirrored by card.py.
  lateralPausedReason @4 :UInt8;
  # i6n Phase 105: a hand on the wheel as the car controller saw it on the previous control step (bits: opendbc
  # hyundai carcontroller.py HF_* - any hand, press, capacitive HOD, torque), mirrored by card.py. Read by controlsd only
  # to hold its learning states; HOD never gates or scales steering.
  handFlags @5 :UInt8;
  # i6n Phase 117: the drive-mode controller's ESC mode (ICSC_02.DMIC_EscModSta: 2 normal, 5 in N2; -1 unknown), mirrored
  # by card.py from CarState.esc_mode. Log only since Phase 137 (12-08): nothing reads it; the factory SCC cancels the cruise when it leaves normal.
  escModeSta @6 :Int8;
  # i6n Phase 128: the driver pushes toward the one blinker on (+1 left, -1 right, 0 none), computed by card.py at 100 Hz
  # (selfdrive/controls/lib/desire_helper.py SoftLaneChangePush: column torque >= LC_DESIRE_SOFT_NM toward that side for
  # LC_DESIRE_SOFT_FRAMES, no opposite torque in the last 0.5 s). Read by the desire helper only, to start the model lane
  # change from preLaneChange; it never gates or scales steering.
  laneChangeSoftPush @7 :Int8;
  # i6n Phase 130: the factory camera's own inner lane lines (FR_CMR_03_50ms 0x1B5, ECAN; opendbc hyundai CarState.fcam_lines),
  # mirrored by card.py: position at the car (m, + = right) and quality (0-7; -1 = unknown: not parsed / not received /
  # stale). Input only; controlsd derives its log-only one-sided mismatch flag from them (controlsState.laneOneSide*).
  fcamLaneLeftM @8 :Float32;
  fcamLaneRightM @9 :Float32;
  fcamLaneQualLeft @10 :Int8;
  fcamLaneQualRight @11 :Int8;
  # i6n Phase 131: the MDPS zero offset b = median(MDPS STEERING_ANGLE_2 - steeringAngleDeg + twist x torque) on
  # near-straight, still, hands-off frames of this ignition (deg), its sample count and whether it has enough samples
  # (opendbc hyundai values.py MDPS_ZERO_*), mirrored by card.py. Log only: nothing reads it, the sent angle is unchanged.
  mdpsZeroOffsetDeg @12 :Float32;
  mdpsZeroOffsetN @13 :UInt32;
  mdpsZeroOffsetValid @14 :Bool;
  # i6n Phase 142 (ui-6): the car controller's rain-mode weight rain_w (0 dry .. 1 full rain; wiper-driven, Phase 37a /
  # 133), mirrored by card.py. Display only: the mici onroad UI draws a droplet next to the steering icon while it is > 0.
  rainWeight @15 :Float32;
  # i6n Phase 143: the car controller's rain-mode flag rain_active (Phase 37a debounce; the Phase 143 rain latch is off since
  # Phase 145: the bit is the wiper switch AUTO position), mirrored by
  # card.py. Display only: the mici droplet is drawn at full opacity while it is set (an old log reads False: no droplet).
  rainActive @16 :Bool;
  # i6n Phase 145: the car controller's Phase 145 guard on the previous control step (bits: opendbc hyundai carcontroller.py
  # GF_* - a clone bound the wire / gain, pre-138 clone running, dry clone running, a clone run failed and was dropped),
  # mirrored by card.py. Telemetry only: nothing reads it.
  steerGuardFlags @17 :UInt8;
  # i6n Phase 151: the front-wiper lever position (CCNC_WIPER byte 18 bits 0-1: 0 OFF, 1 AUTO, 2 LOW, 3 HIGH), mirrored by
  # card.py; -1 = not known (message stale / missing). Read by selfdrived for the heavy-rain notice (display only).
  # (steerGuardFlags since Phase 151: bit 5 rain wire slew bound, bit 6 slip hold bound, bit 7 Phase 133 rain gain bound)
  wiperMode @18 :Int8 = -1;
  # i6n Phase 155 (report §191): the fast per-ignition MDPS zero offset (opendbc hyundai mdps_zero.py MdpsZeroFast) and what
  # the wire applies of it, mirrored by card.py every frame (logged; controlsd no longer reads them since Phase 170).
  # mdpsZeroFastDeg: the learner's target c
  # (deg, + = left; 0 until confident; computed even when the wire compensation is off). mdpsZeroCompDeg: the part the
  # wire applies (= mdpsZeroFastDeg with values.py MDPS_ZERO_COMP on, else 0). (controlsd's lane-centre b feed-forward,
  # switched off and removed in Phase 170, used their difference.) mdpsZeroCompBlocks: the learner's confidence
  # (1-s blocks with enough samples).
  mdpsZeroFastDeg @19 :Float32;
  mdpsZeroCompDeg @20 :Float32;
  mdpsZeroCompBlocks @21 :UInt16;
  # i6n Phase 155 review r1: the shift actually on the bus last step (deg; carcontroller mzc_bus_c / 10: 0 while ramping
  # in from 0, under a hand, or with the compensation off). (controlsd's widened integral range, switched off and removed in
  # Phase 170, followed this, not the target.)
  # Phase 162: bus angle - wire in total, i.e. plus the trend catch-up step (cc_q / 10: -0.1 / 0 / +0.1).
  # Phase 182 / 183: plus the corner pre-turn add taken off the bus angle (pto_c / 10) and the avoidance add (la_q / 10).
  # Phase 263: NOT in it is the shift of the hand-lane-gap step (carcontroller hlg_c, up to about 20 deg while
  # carControlSP.handGapCdeg is > 0). That shift gives back a part of pressFadeDeg, which was never in this field either,
  # and lagd takes the request plus this field as the angle sent. The angle really sent: finalBusAngleDeg.
  mdpsZeroBusDeg @22 :Float32;
  # i6n Phase 155 review r2: the wire shift's telemetry (moved out of steerGuardFlags, whose bits 5-7 Phase 151 uses;
  # carcontroller MZF_*: bit 0 the bus carries a shift this frame, bit 1 a hand cut the shift / lowered the message gain),
  # mirrored by card.py. Telemetry only: nothing reads it. Phase 182: bit 2 the corner pre-turn add is off the bus angle
  # this frame (the last step moved the bus angle). Phase 183: bit 3 the avoidance release's withheld share is on it.
  # Phase 203: bit 4 the pull-away cut lowered the message gain this frame (values.py PULL_AWAY_CUT; to 0 or its climb back).
  mdpsZeroFlags @23 :UInt8;
  # i6n Phase 198 (log only: nothing reads them), mirrored by card.py: two of the steps in mdpsZeroBusDeg on their own
  # (deg): the lane share on the bus last step (carcontroller la_q / 10; requested: carControlSP.laneAvoidWithheldDeg and
  # its parts) and the corner pre-turn add taken off the bus angle (pto_c / 10). laneShareBusFlags: why the lane share on
  # the bus is not the one requested (carcontroller LSB_*: bit 0 a held hand, 1 a hard hand frame, 2 gated (blinker /
  # lane-change hold / rain / LFA band / rejected echo), 3 limited against the wheel, 4 limited by the panda window,
  # 5 its weight below 1 (fading out, the quiet time after a hand, fading in), 6 held back by the step limit / play /
  # slow fall). 0 = none (default: old logs).
  laneShareBusDeg @24 :Float32;
  preturnOffBusDeg @25 :Float32;
  laneShareBusFlags @26 :UInt8;
  # i6n Phase 205 (log only: nothing reads them), mirrored by card.py from the previous control step: the message gain at
  # four places of the car controller's chain, each as gain / 0.004 (0-250) - gainStageOwn entering the post-steps (the
  # controller's own, after the Phase 107 / 120 force ratio and its climb, the handover and the hold freeze),
  # gainStageShift after the zero-offset and catch-up steps, gainStageLast entering the two last steps (the lane share,
  # the pre-turn removal), gainStageSent in the message (0 in a passive frame). gainCauseFlags: which law holds the gain
  # down and the hand-back states the other flag words lack (carcontroller GC_* / HB_*: bit 0 the last step cut it with
  # the angle across a wheel sensor's value, 1 on a sensor's own count, 2 by the force ratio, 3 the lane share's cut,
  # 4 the Phase 107 / 120 ratio, 5 the zero-offset step, 6 the catch-up step, 7 fast-return aftermath, 8 the Phase 184
  # lift raised it, 9 the last step holds it down (cut or climb back), 10 the hold-climb freeze is on, 11 engage taper,
  # 12 its tail, 13 a Phase 172 passive frame, 14 the Phase 176 lift raised it, 15 the count-form freeze's cap lowered it
  # (Phase 204: the last min on the message gain, after the two last steps, so gainStageSent is that cap and stands
  # below gainStageLast; logs of builds before it never set the bit)). 0 = none (default: old logs).
  # Phase 203: the pull-away cut lowers the message gain between the two last steps and that cap, and this word has no
  # free bit: a gainStageSent below gainStageLast with none of bits 9, 13, 15 is that cut's, marked by mdpsZeroFlags bit 4
  # on the same frame (where the cut and the cap both lower the gain, bit 4 there and bit 15 here are both set).
  # Cost on the wire: one 8-byte word per message at 100 Hz (0.8 kB/s raw), about 0.05 kB/s compressed (same measurement).
  gainStageOwn @27 :UInt8;
  gainStageShift @28 :UInt8;
  gainStageLast @29 :UInt8;
  gainStageSent @30 :UInt8;
  gainCauseFlags @31 :UInt16;
  # i6n Phase 214 (log only: nothing reads them; values.py HAND_CONF_LOG), mirrored by card.py from the previous control
  # step. handConfidence: a hand confidence with memory x 255 - it rises at once with torque evidence on a strict frame
  # (EPS press flag, driver_pressed, raw |torque| >= 120 Nm; band 120-220 Nm on the 3-frame low-pass of the raw torque),
  # falls by 0.01 a frame after a long hand and by 0.12 after a short pulse or once the low-pass has been below 40 Nm for
  # 12 frames. handShadowGain: min(gainStageSent, 1 - confidence) / 0.004 (0-250), the gain one authority law driven by
  # the confidence would send - never above gainStageSent and equal to it with no strict frame in the last 100 frames
  # (a light resting hand is not lowered). handTorqueEma: |the low-pass| / 4 Nm (255 = 1020 Nm or more).
  # handHoldGain / 0.004: the second shadow, "hold more under a light hand" - gainStageSent on a strict frame; within
  # 100 frames of one max(gainStageSent, min(level x (1 - confidence), its last value + 0.04)), level = the largest gain
  # sent in the last 2.5-3 s; then back to gainStageSent by 0.04 a frame (0 on a frame that does not send). Never below
  # gainStageSent.
  # 0 in all four = switched off, and old logs. Cost on the wire: none in size - the four bytes lie in spare bytes of
  # the struct's nine data words (the message stays 88 bytes); what a compressed log pays for four changing bytes.
  handConfidence @32 :UInt8;
  handShadowGain @33 :UInt8;
  handTorqueEma @34 :UInt8;
  handHoldGain @35 :UInt8;

  # Phase 222: previous sendcan LKAS_ALT request, not an EPS acknowledgement. Old/missing = !finalBusValid.
  finalBusValid @36 :Bool;
  finalBusActive @37 :Bool;
  finalBusAngleDeg @38 :Float32;
  finalBusGain @39 :Float32;
  laneAvoidFirstAppliedDeg @40 :Float32;  # signed af_c / 10
  laneShareNetDeg @41 :Float32;           # la_q + af_c, not the sum of all steering corrections
  pressFloorActive @42 :Bool;             # pf_on, primary floor branch
  pressFloorTarget @43 :Float32;          # pf_hold, including assisted return
  pressFloorGain @44 :Float32;            # achieved at floor step, before Phase 221
  # Phase 227. Counter zero is valid. Only interpret the new fields with finalBusCounterValid.
  finalBusCounterValid @45 :Bool;
  finalBusCounter @46 :UInt8;
  pressFloorCapped @47 :Bool;
  pressFloorDeltaDeciDeg @48 :Int16;  # pf_last_c - pf_base_c before Phase 221
  # i6n Phase 332: the vehicle in the next lane on each side that is being passed or is about to be (the factory unit's
  # object list; selfdrive/controls/lib/side_room.py summary()): distance ahead of the front bumper (cm, 0 = beside), its
  # near side from the car's centre line (cm), and the flags VEH_LEFT .. LIST_OK of that file. Read by controlsd SIDE_ROOM.
  sideVehFlags @49 :UInt8;
  sideVehLeftCm @50 :UInt16;
  sideVehLeftEdgeCm @51 :UInt16;
  sideVehRightCm @52 :UInt16;
  sideVehRightEdgeCm @53 :UInt16;
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  # i6n Phase 206 (log only: nothing reads them). The plan's curvature by the formula the action comes from (drive_helpers
  # get_curvature_from_plan_win, on the plan, speed and press flag the action of this frame was made with): at the
  # action time t_a (planCurvature), 0.1 s before it (planCurvatureBefore) and 0.1 s after it (planCurvatureAfter), in
  # 1e-5 1/m, the sign of action.desiredCurvature, +-32767 = 0.33 1/m or more. planActionTimeMs = t_a in ms on the
  # plan's clock, which starts at the camera frame (the lateral delay the model is told + its lead + 75). 0 in all four
  # = no plan on this frame, and old logs. Cost on the wire: one 8-byte word per message at 20 Hz (0.16 kB/s raw).
  planCurvatureBefore @3 :Int16;
  planCurvature @4 :Int16;
  planCurvatureAfter @5 :Int16;
  planActionTimeMs @6 :UInt16;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
