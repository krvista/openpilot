from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.front_objects import FrontObjects
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.mdps_zero import MdpsZeroFast, MdpsZeroOffset
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.hyundai.escc import EsccCarStateBase
from opendbc.sunnypilot.car.hyundai.mads import MadsCarState
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


def blinkers_alt_state(state) -> tuple[bool, bool]:
  """BLINKERS_ALT (0x400) BLINKER_STATE -> (left, right): 1-3 left, 4-6 right, 7 (never seen; both old lamp bits) both."""
  v = int(state)
  return (1 <= v <= 3 or v == 7), (4 <= v <= 7)


class CarState(CarStateBase, EsccCarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    EsccCarStateBase.__init__(self)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self._mdps2_last_sample = None   # Phase 38-3: last MDPS.STEERING_ANGLE_2 CAN sample of the previous frame
    self.mdps_angle_2_step_can = 0   # Phase 38-3: largest sample-to-sample step this frame, CAN units (0.1 deg)
    self.aci_fault_cnt = 0           # Phase 109: consecutive frames with MDPS_ADAS_AciFltSig_Lv2 != 0 while moving
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0
    # OEM LFA button from the camera-sent LKAS_ALT message. On the HDA2-ALT +
    # CCNC angle-control platform (Ioniq 6 N 2026), the stock LFA wheel button
    # press does NOT toggle CRUISE_BUTTONS_ALT.LDA_BTN — that bit never goes
    # high across an entire route. The press surfaces only as a ~20 ms ACK
    # pulse on LKAS_ALT.LFA_BUTTON published by the camera on the CAM bus.
    # Captured here so a rising edge can be folded into ButtonType.lkas in
    # `update_canfd` for MADS toggle parity with stock LFA UX.
    self.lfa_button_oem = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}
    self.msg_161, self.msg_162, self.msg_1b5 = {}, {}, {}
    self.fault_lfa = 0
    self.fault_das = 0
    self.ccnc_162_stale = False   # Phase 140 (audit can-5): CCNC_0x162 never received / older than CCNC_162_STALE_NS (log only)
    # Phase 72 (report §96): the vehicle's ADAS controller, read from the ECAN. lfa_state = LFAHDA_CLUSTER.LFA_ICON
    # (0 off, 1 on / standby, 2 active, 3 releasing; -1 = not received lately), gw_req_* = ADAS_CMD_35_10ms, the angle
    # request / state the MDPS actually receives (gw_req_valid False = not received lately).
    self.lfa_state = -1
    self.hda_icon = 0
    # Phase 99: capacitive hands-on state (HOD_Dir_Status 0-7), -1 = unknown (switch off / never / stale). Input only.
    self.hod_state = -1
    # Phase 117: drive-mode ESC state (ICSC_02.DMIC_EscModSta; 2 = normal, 5 = N2), -1 = unknown. Input only.
    self.esc_mode = -1
    # Phase 148: cruiseState.available falling-edge log (values.py CRUISE_AVAIL_DROP_LOG); log only
    self.cruise_avail_prev = None
    self.cruise_avail_off_frames = 0
    self.cruise_avail_log_age = 10**6
    self.cruise_avail_log_skipped = 0
    self.cruise_avail_drop_logged = False   # the last falling edge was logged (its 'back' line is due)
    # Phase 130: factory-camera lane lines (left y, right y, left quality, right quality); qualities -1 = unknown. Input only.
    self.fcam_lines = (0.0, 0.0, -1, -1)
    # Phase 131: MDPS zero offset b against the steering-angle sensor, learned this ignition (log only)
    self.mdps_zero_est = MdpsZeroOffset()
    self.mdps_zero = (0.0, 0, False)
    self.mdps_zero_fast_est = MdpsZeroFast()   # Phase 155: per ignition, never carried over
    self.mdps_zero_fast = (0.0, 0.0, 0)        # (target c deg, estimate deg, confidence blocks)
    self.gw_req_valid = False
    self.gw_req_angle = 0.0
    self.gw_req_lvl2 = 0
    self.gw_req_gain = 0.0

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if (not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC) and not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.enableBsm:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = self.get_main_cruise(ret)

    CarStateExt.update(self, ret, ret_sp, can_parsers, speed_conv)

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret, ret_sp

  def update_canfd(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    self.front_objects = can_parsers.get(Bus.adas)   # Phase 332 (read by card.py)
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    if self.CP.flags & HyundaiFlags.CANFD_ALT_DOORS_BLINKERS:
      ret.doorOpen = any([cp.vl["DOORS_ALT"]["DRIVER_DOOR"], cp.vl["DOORS_ALT"]["PASSENGER_DOOR"],
                          cp.vl["DOORS_ALT"]["DRIVER_REAR_DOOR"], cp.vl["DOORS_ALT"]["PASSENGER_REAR_DOOR"]])
      ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS_ALT"]["DRIVER_SEATBELT"] == 0
    else:
      ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # parse_wheel_speeds only assigns vEgoRaw; per-wheel fl/fr/rl/rr fields
    # on carState.wheelSpeeds are intentionally left at 0 (no Hyundai code
    # path reads them; only the body car platform populates per-wheel speeds).
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["STEERING_COL_TORQUE"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["STEERING_OUT_TORQUE"]
    # R4 (2026-06-10 review): hysteresis on the pressed threshold for CCNC
    # angle-control. The column-torque signal includes EPS reaction torque and
    # rides near the (already-raised, 350) threshold under light grip: 0x44/0x48
    # measured 38-56 steeringPressed flips/min op-active (steerOverride 670-730
    # events / 30 min). Enter at STEER_THRESHOLD, exit at 80% of it. Control is
    # unaffected (override blend is torque-proportional, not pressed-gated);
    # this cleans the event stream and MADS yield chatter.
    steer_threshold = self.params.STEER_THRESHOLD
    if (self.CP.flags & HyundaiFlags.CCNC) and (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT) \
       and self.steering_pressed_cnt > 5:
      steer_threshold *= 0.8
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > steer_threshold, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["LKA_FAULT"] != 0
    # Phase 109: MDPS angle-interface fault (upstream carstate.py:261), debounced and only while moving
    if (self.CP.flags & HyundaiFlags.CCNC) and (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT) and \
       CarControllerParams.ACI_FAULT_READ:
      aci_fault = cp.vl["MDPS"]["MDPS_ADAS_AciFltSig_Lv2"] != 0 and not ret.standstill and \
                  ret.vEgoRaw >= CarControllerParams.ACI_FAULT_MIN_MS
      self.aci_fault_cnt = self.aci_fault_cnt + 1 if aci_fault else 0
      if self.aci_fault_cnt >= CarControllerParams.ACI_FAULT_FRAMES:
        ret.steerFaultTemporary = True

    alt = ""
    if self.CP.flags & HyundaiFlags.CCNC:
      alt = "_ALT"
      # Capture CCNC messages for later re-publication (non-HDA2 path,
      # `create_ccnc` in carcontroller). On non-HDA2 CCNC cars these three
      # messages are forwarded from the camera bus, so we read them via
      # `cp_cam` (bus 2).
      #
      # NOTE: on the HDA2-ALT + CCNC angle-control platform (Ioniq 6 N
      # 2026 and future CCNC | CANFD_LKA_STEER_MSG_ALT cars), CCNC_0x161,
      # CCNC_0x162, and FR_CMR_03_50ms are natively published by a
      # gateway ECU on bus 1 (ECAN), NOT forwarded from the camera bus.
      # Accessing `cp_cam.vl["CCNC_0x161"]` there auto-registers the
      # message on the cam parser's validation set (VLDict behaviour in
      # opendbc/can/parser.py); because it never arrives on bus 2, the
      # parser's `can_valid` goes False within ~10 s → CarState.canValid
      # False → `canError` event → "Unknown Vehicle Variant" alert +
      # controls disabled (fault cascade observed in route 00000030
      # 2026-04-15: 100 % of 23,511 carState frames had canValid=False).
      #
      # The alert-suppression feature that originally motivated capturing
      # these messages on HDA2-ALT (commit 81c451f) has since been
      # disabled in carcontroller because the native bus-1 publisher
      # cannot be silenced, so any TX from openpilot creates a
      # dual-publisher fault visible as ADAS icon flicker. We therefore
      # simply skip the capture on HDA2-ALT entirely.
      if not self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
        self.msg_161, self.msg_162, self.msg_1b5 = map(copy.copy, (cp_cam.vl["CCNC_0x161"], cp_cam.vl["CCNC_0x162"], cp_cam.vl["FR_CMR_03_50ms"]))
        self.cruise_info = copy.copy((cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp).vl["SCC_CONTROL"])
    if self.CP.flags & HyundaiFlags.CANFD_ALT_DOORS_BLINKERS:
      if CarControllerParams.BLINKERS_ALT_STATE:
        ret.leftBlinker, ret.rightBlinker = blinkers_alt_state(cp.vl["BLINKERS_ALT"]["BLINKER_STATE"])
      else:
        ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS_ALT"]["LEFT_LAMP"],
                                                                          cp.vl["BLINKERS_ALT"]["RIGHT_LAMP"])
    else:
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS"][f"LEFT_LAMP{alt}"],
                                                                        cp.vl["BLINKERS"][f"RIGHT_LAMP{alt}"])
    if self.CP.enableBsm:
      ret.leftBlindspot = cp.vl["BLINDSPOTS_REAR_CORNERS"][f"FL_INDICATOR{alt}"] != 0
      ret.rightBlindspot = cp.vl["BLINDSPOTS_REAR_CORNERS"][f"FR_INDICATOR{alt}"] != 0
      if (self.CP.flags & HyundaiFlags.CCNC) and (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT):
        # Phase 328: the bit read above is the STEADY warning only. When the blinker points at an occupied side the
        # unit raises the warning to its flashing level and that bit reads 0 for as long as the warning stays at that
        # level, although the vehicle is still there (see rear_corner_warning). Only ever adds "occupied": a side that
        # read occupied before still does. Verified on this platform only, so the other CAN FD cars keep the line above.
        bsm = cp.vl["BLINDSPOTS_REAR_CORNERS"]
        ret.leftBlindspot = ret.leftBlindspot or self.rear_corner_warning(bsm, "Lt", "FL")
        ret.rightBlindspot = ret.rightBlindspot or self.rear_corner_warning(bsm, "Rt", "FR")

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    prev_lfa_button_oem = self.lfa_button_oem
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    # For the HDA2-ALT + CCNC angle-control platform (CCNC |
    # CANFD_LKA_STEER_MSG_ALT), capture the camera's native LKAS_ALT so
    # carcontroller can pass its bits through unchanged except for the
    # angle command. This preserves camera-native fields (LKA_AVAILABLE,
    # LFA_BUTTON, LKA_ICON, and the hidden-nibble validation bits at
    # byte 9) that ADAS DRV uses to authenticate the LKAS_ALT message
    # as a legitimate camera command and activate its LFA processing
    # pipeline rather than falling back to LKA.
    if (self.CP.flags & HyundaiFlags.CCNC) and (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT):
      self.lkas_alt_cam_msg = copy.copy(cp_cam.vl["LKAS_ALT"])
      # OEM stock LFA wheel button press surfaces as a one-frame (~20 ms) ACK
      # pulse on the camera-sent LKAS_ALT.LFA_BUTTON bit, not on LDA_BTN.
      # Phase 138 (audit can-1): OR over every frame drained this step (vl_all) so a 2-frame pulse that ends inside
      # one drain still gives a rising edge; vl holds only the last frame
      _lfa = cp_cam.vl_all["LKAS_ALT"]["LFA_BUTTON"]
      self.lfa_button_oem = int(any(_lfa)) if len(_lfa) else int(self.lkas_alt_cam_msg["LFA_BUTTON"])
      # Phase 37a rain input: front-wiper switch position AUTO (ECAN 0x35c byte 18
      # bit 0, see CCNC_WIPER in the DBC; Phase 145 / report §173: the switch
      # position, not the wiping - the wipes are on 0x3D7; Phase 147 / report §179: bits 0-1
      # are the whole lever position, wiper_mode below). Not part of canValid (alive/counter
      # ignored below); staleness is judged against the 100 Hz MDPS timestamp
      # so a silent message reads as "unknown" -> rain mode off.
      # MDPS.STEERING_ANGLE_2 = the sample panda's inactive-angle check uses
      # (hyundai_canfd.h reads 0xEA bytes 16-17). Differs from
      # STEERING_SENSORS.STEERING_ANGLE by up to 4.4 deg at parking lock /
      # fast turns (route 00000002), more than the +/-0.1 deg tolerance, so
      # the passive LKAS_ALT angle must be THIS value. Control keeps using
      # steeringAngleDeg.
      self.mdps_angle_2 = float(cp.vl["MDPS"]["STEERING_ANGLE_2"])
      # Phase 38-3: the wheel's per-SAMPLE step (not per control frame — card's 100 Hz loop and the
      # 100 Hz MDPS drift, and a frame that swallows two samples would double a frame-differenced step)
      _vals = [float(x) for x in cp.vl_all["MDPS"]["STEERING_ANGLE_2"]]
      _seq = ([self._mdps2_last_sample] if self._mdps2_last_sample is not None else []) + _vals
      self.mdps_angle_2_step_can = max((abs(int(round(b * 10.0)) - int(round(a * 10.0))) for a, b in zip(_seq, _seq[1:])), default=0)
      if _vals:
        self._mdps2_last_sample = _vals[-1]
      # Phase 38-2: rejected-echo flag for this frame (see get_can_parsers)
      _rej = can_parsers.get(Bus.loopback)
      self.tx_rejected = bool(_rej is not None and len(_rej.vl_all["LKAS_ALT"]["COUNTER"]) > 0)
      self.wiper_front_on = bool(cp.vl["CCNC_WIPER"]["FRONT_WIPER_ON"])
      # Phase 147 (report §179): byte 18 bits 0-1 = the lever position 0 OFF / 1 AUTO / 2 LOW / 3 HIGH (bit 0 alone misses
      # LOW); MIST (0x40) reads 0 here. Input only, same message and staleness as wiper_front_on.
      self.wiper_mode = int(cp.vl["CCNC_WIPER"]["FRONT_WIPER_MODE"])
      _ts_w = cp.ts_nanos["CCNC_WIPER"]["FRONT_WIPER_ON"]
      _ts_ref = cp.ts_nanos["MDPS"]["STEERING_COL_TORQUE"]
      self.wiper_stale = (_ts_w == 0) or (_ts_ref - _ts_w > CarControllerParams.RAIN_STALE_NS)
      # Phase 72: factory LFA state and the request the MDPS receives (never part of canValid; staleness against the
      # 100 Hz MDPS timestamp as for the wiper, so a silent message reads as "unknown")
      _ts_l = cp.ts_nanos["LFAHDA_CLUSTER"]["LFA_ICON"]
      if _ts_l == 0 or _ts_ref - _ts_l > CarControllerParams.GW_STALE_NS:
        self.lfa_state, self.hda_icon = -1, 0
      else:
        self.lfa_state = int(cp.vl["LFAHDA_CLUSTER"]["LFA_ICON"])
        self.hda_icon = int(cp.vl["LFAHDA_CLUSTER"]["HDA_ICON"])
      _ts_g = cp.ts_nanos["ADAS_CMD_35_10ms"]["ADAS_StrAnglReqVal"]
      self.gw_req_valid = not (_ts_g == 0 or _ts_ref - _ts_g > CarControllerParams.GW_STALE_NS)
      self.gw_req_angle = float(cp.vl["ADAS_CMD_35_10ms"]["ADAS_StrAnglReqVal"])
      self.gw_req_lvl2 = int(cp.vl["ADAS_CMD_35_10ms"]["ADAS_ActvACILvl2Sta"])
      self.gw_req_gain = float(cp.vl["ADAS_CMD_35_10ms"]["ADAS_ACIAnglTqRedcGainVal"])
      self.hod_state = self.read_hod_state(cp, _ts_ref)   # Phase 99 (input only)
      self.esc_mode = self.read_esc_mode(cp, _ts_ref)     # Phase 117 (input only)
      self.fcam_lines = self.read_fcam_lines(cp, _ts_ref)  # Phase 130 (input only)
      self.mdps_zero = self.mdps_zero_est.update(self.mdps_angle_2, ret.steeringAngleDeg, ret.steeringRateDeg,  # Phase 131
                                                 ret.steeringTorque, ret.steeringPressed, self.hod_state, ret.vEgo,
                                                 ret.aEgo)
      self.mdps_zero_fast = self.mdps_zero_fast_est.update(  # Phase 155 (values.py MDPS_ZERO_FAST_*)
        self.mdps_angle_2, ret.steeringAngleDeg, ret.steeringRateDeg, ret.steeringTorque, ret.steeringPressed, self.hod_state,
        ret.vEgo, ret.aEgo, ret.steeringTorqueEps, int(cp.vl["MDPS"]["LKA_ANGLE_ACTIVE"]) == 2, self.CP.steerRatio,
        self.CP.wheelbase)

    MadsCarState.update_mads_canfd(self, ret, can_parsers)

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas}),
                        *create_button_events(self.lfa_button_oem, prev_lfa_button_oem, {1: ButtonType.lkas})]

    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = self.get_main_cruise(ret)

    # Phase 148 (values.py CRUISE_AVAIL_DROP_LOG): after the final value (here SCC_CONTROL.MainMode_ACC, MADS update_mads_canfd)
    if CarControllerParams.CRUISE_AVAIL_DROP_LOG:
      self._cruise_avail_log(cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp, cp,
                             bool(ret.cruiseState.available))

    if (self.CP.flags & HyundaiFlags.CCNC) and (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT):
      ccnc_162 = cp.vl["CCNC_0x162"]
      self.fault_lfa = int(ccnc_162["FAULT_LFA"])
      self.fault_das = int(ccnc_162["FAULT_DAS"])
      # Phase 140 (audit can-5, option a): unlike the other inputs, 0x162 (20 Hz, normal max gap 63 ms) had no staleness
      # check, so a silent message freezes FAULT_LFA at its last value. Flag it as LFAHDA_CLUSTER is flagged (never
      # received, or older than CCNC_162_STALE_NS against the 100 Hz MDPS timestamp) and log once per episode. LOG
      # ONLY: fault_lfa and every control path are unchanged. Kill: CCNC_162_STALE_LOG = False.
      if CarControllerParams.CCNC_162_STALE_LOG:
        _ts_162 = cp.ts_nanos["CCNC_0x162"]["FAULT_LFA"]
        _ts_ref162 = cp.ts_nanos["MDPS"]["STEERING_COL_TORQUE"]
        stale = _ts_ref162 != 0 and (_ts_162 == 0 or _ts_ref162 - _ts_162 > CarControllerParams.CCNC_162_STALE_NS)
        if stale != self.ccnc_162_stale:
          if stale:
            carlog.warning(f"i6n: CCNC_0x162 stale (last {(_ts_ref162 - _ts_162) / 1e9 if _ts_162 else -1:.2f} s ago), "
                           f"FAULT_LFA held at {self.fault_lfa}")
          else:
            carlog.warning("i6n: CCNC_0x162 received again")
        self.ccnc_162_stale = stale

    CarStateExt.update_canfd_ext(self, ret, ret_sp, can_parsers, speed_factor)

    ret.blockPcmEnable = not self.recent_button_interaction()

    return ret, ret_sp

  def _cruise_avail_log(self, cp_scc, cp, avail: bool) -> None:
    """Phase 148 (values.py CRUISE_AVAIL_DROP_LOG): one carlog line on a falling edge of cruiseState.available (on this
    car SCC_CONTROL.MainMode_ACC, set by the MADS update) with the SCC_CONTROL / TCS values and the raw
    CRUISE_BUTTONS_ALT frames of this update, and one when it comes back - only after a falling edge that was logged.
    Falling edges within CRUISE_AVAIL_DROP_LOG_GAP_FRAMES of the last logged one are only counted (nothing formatted).
    Log only."""
    P = CarControllerParams
    self.cruise_avail_log_age = min(self.cruise_avail_log_age + 1, 10**6)
    prev, self.cruise_avail_prev = self.cruise_avail_prev, avail
    off_frames = self.cruise_avail_off_frames
    self.cruise_avail_off_frames = 0 if avail else min(off_frames + 1, 10**6)   # frames off, this one included
    if prev is None or avail == prev:
      return
    if not avail:
      if self.cruise_avail_log_age < P.CRUISE_AVAIL_DROP_LOG_GAP_FRAMES:
        self.cruise_avail_log_skipped += 1
        self.cruise_avail_drop_logged = False
        return
      self.cruise_avail_log_age = 0
      self.cruise_avail_drop_logged = True
    elif not self.cruise_avail_drop_logged:
      return   # the matching falling edge was not logged: no 'back' line either
    else:
      self.cruise_avail_drop_logged = False
    name = self.cruise_btns_msg_canfd
    try:
      tcs = cp.vl["TCS"]
      tcs_s = f"ACCEnable={int(tcs['ACCEnable'])} ACC_REQ={int(tcs.get('ACC_REQ', -1))} DriverBraking={int(tcs.get('DriverBraking', -1))}"
      scc = cp_scc.vl.get("SCC_CONTROL", {}) if hasattr(cp_scc.vl, "get") else cp_scc.vl["SCC_CONTROL"]
      tcs_s = (f"SCC MainMode_ACC={int(scc.get('MainMode_ACC', -1))} ACCMode={int(scc.get('ACCMode', -1))} " +
               f"VSetDis={scc.get('VSetDis', -1)}; TCS {tcs_s}")
      va = cp.vl_all.get(name, {}) if hasattr(cp.vl_all, "get") else cp.vl_all[name]
      sigs = [k for k in ("COUNTER", "CRUISE_BUTTONS", "ADAPTIVE_CRUISE_MAIN_BTN", "NORMAL_CRUISE_MAIN_BTN", "LDA_BTN") if k in va]
      frames = [",".join(f"{k}={int(va[k][i])}" for k in sigs) for i in range(min((len(va[k]) for k in sigs), default=0))]
      last = cp.vl.get(name, {}) if hasattr(cp.vl, "get") else cp.vl[name]
      last_s = ",".join(f"{k}={int(last[k])}" for k in sigs if k in last)
    except Exception as e:   # never let a log line break carstate
      tcs_s, frames, last_s = f"unreadable ({e})", [], ""
    if not avail:
      carlog.warning(f"i6n: cruise available fell: {tcs_s}; {name} frames this update [{'; '.join(frames)}] last {last_s}; " +
                     f"main {list(self.main_buttons)} cruise {list(self.cruise_buttons)} (skipped {self.cruise_avail_log_skipped})")
      self.cruise_avail_log_skipped = 0
    else:
      carlog.warning(f"i6n: cruise available back after {off_frames} frames: {tcs_s}; {name} frames [{'; '.join(frames)}]")

  @staticmethod
  def read_hod_state(cp, ts_ref: int) -> int:
    """Phase 99: HOD_FD_01_200ms.HOD_Dir_Status (0 hands off .. 4 grip strong, 7 invalid), -1 when the switch is off, the
    message is not parsed / never received, or older than HOD_STALE_NS against ts_ref (the 100 Hz MDPS timestamp)."""
    if not CarControllerParams.HOD_PARSE or 0x208 not in cp.message_states:
      return -1
    ts = cp.ts_nanos["HOD_FD_01_200ms"]["HOD_Dir_Status"]
    if ts == 0 or ts_ref - ts > CarControllerParams.HOD_STALE_NS:
      return -1
    return int(cp.vl["HOD_FD_01_200ms"]["HOD_Dir_Status"])

  @staticmethod
  def read_esc_mode(cp, ts_ref: int) -> int:
    """Phase 117: ICSC_02.DMIC_EscModSta (2 normal, 5 in N2), -1 when the switch is off, the message is not parsed /
    never received, or older than ESC_MODE_STALE_NS against ts_ref (the 100 Hz MDPS timestamp)."""
    if not CarControllerParams.ESC_MODE_PARSE or 0x205 not in cp.message_states:
      return -1
    ts = cp.ts_nanos["ICSC_02"]["DMIC_EscModSta"]
    if ts == 0 or ts_ref - ts > CarControllerParams.ESC_MODE_STALE_NS:
      return -1
    return int(cp.vl["ICSC_02"]["DMIC_EscModSta"])

  @staticmethod
  def read_fcam_lines(cp, ts_ref: int) -> tuple[float, float, int, int]:
    """Phase 130: FR_CMR_03_50ms (0x1B5, ECAN) left / right lane-line position (m, + = right) and quality (0-7); the
    qualities are -1 (unknown) when the switch is off, the message is not parsed / never received, or older than
    FCAM_LINES_STALE_NS against ts_ref (the 100 Hz MDPS timestamp)."""
    if not CarControllerParams.FCAM_LINES_PARSE or 0x1B5 not in cp.message_states:
      return 0.0, 0.0, -1, -1
    ts = cp.ts_nanos["FR_CMR_03_50ms"]["Info_LftLnPosVal"]
    if ts == 0 or ts_ref - ts > CarControllerParams.FCAM_LINES_STALE_NS:
      return 0.0, 0.0, -1, -1
    m = cp.vl["FR_CMR_03_50ms"]
    return (float(m["Info_LftLnPosVal"]), float(m["Info_RtLnPosVal"]), int(m["Info_LftLnQualSta"]),
            int(m["Info_RtLnQualSta"]))

  @staticmethod
  def rear_corner_warning(msg, side: str, corner: str) -> bool:
    """Phase 328: True while the rear corner unit warns of a vehicle on one side (side "Lt" / "Rt", corner "FL" /
    "FR"), at the steady level (1) or at the flashing level (2, blinker toward that side). The message carries the
    warning three times: the unit's own state (BCW_xxIndSta), the two-bit field whose low bit is xx_INDICATOR_ALT, and
    the mirror lamp (OSMrrLamp_xxIndSta). At the flashing level each of them drops out on its own for up to 0.6 s
    (the lamp fields follow the flashing, the unit state pauses) while the others stay on, so any one of them counts.
    The mirror lamp counts at the flashing level only: its steady level is also lit by other functions at standstill
    with no vehicle reported."""
    return bool(msg[f"BCW_{side}IndSta"] != 0 or msg[f"{corner}_INDICATOR_ALT_STATE"] != 0
                or (int(msg[f"OSMrrLamp_{side}IndSta"]) & 0x3) == 2)

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]

    # CCNC cars (Ioniq 5 N, Ioniq 6 N, etc.): ACCELERATOR and MANUAL_SPEED_LIMIT_ASSIST
    # use +2 counter increment instead of +1, causing counter validation failure.
    # Register them here so we can disable counter checking before CarState accesses them.
    if CP.flags & HyundaiFlags.CCNC:
      msgs += [("ACCELERATOR", 50), ("MANUAL_SPEED_LIMIT_ASSIST", 5)]
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
        msgs += [("CCNC_0x162", 20), ("CCNC_WIPER", 5)]
        msgs += [("LFAHDA_CLUSTER", 20), ("ADAS_CMD_35_10ms", 100)]   # Phase 72 (alive / counter ignored below)
        if CarControllerParams.HOD_PARSE:
          msgs += [("HOD_FD_01_200ms", 5)]   # Phase 99 (alive / counter ignored below, checksum checked)
        if CarControllerParams.ESC_MODE_PARSE:
          msgs += [("ICSC_02", 10)]          # Phase 117 (alive / counter ignored below, no CAN-FD checksum)
        if CarControllerParams.FCAM_LINES_PARSE:
          msgs += [("FR_CMR_03_50ms", 20)]   # Phase 130 (ECAN native on HDA2-ALT; alive / counter ignored below)

    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
    }
    if CP.flags & HyundaiFlags.CCNC and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
      # Phase 38-2: our own LKAS_ALT echoes that the panda REJECTED come back on
      # src = ECAN-bus + CAN_REJECTED_BUS_OFFSET (192). Seeing one means the
      # panda reset its desired_angle_last to the measured angle; the car
      # controller mirrors that reset exactly instead of guessing (watchdog).
      # Never part of canValid (alive/counter ignored).
      # src = the bus we TX LKAS_ALT on (ACAN) + CAN_REJECTED_BUS_OFFSET; rlog evidence: 0x110 echoes at src 128 (accepted) / 192 (rejected)
      rej = CANParser(DBC[CP.carFingerprint][Bus.pt], [("LKAS_ALT", 0)], CanBus(CP).ACAN + 192)
      if 0x110 in rej.message_states:
        rej.message_states[0x110].ignore_counter = True
        rej.message_states[0x110].ignore_alive = True
        rej.message_states[0x110].ignore_checksum = True
      parsers[Bus.loopback] = rej
      if CarControllerParams.FRONT_OBJ_PARSE:
        parsers[Bus.adas] = FrontObjects(DBC[CP.carFingerprint][Bus.pt], CanBus(CP).CAM)   # Phase 332 (never part of canValid)

    if CP.flags & HyundaiFlags.CCNC:
      skip_addrs = [0x35, 0x2E0]  # ACCELERATOR, MANUAL_SPEED_LIMIT_ASSIST
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
        skip_addrs.append(0x162)  # CCNC_0x162
        skip_addrs.append(0x35c)  # CCNC_WIPER (Phase 37a; never gates canValid)
        skip_addrs += [0x1E0, 0xCB]  # LFAHDA_CLUSTER, ADAS_CMD_35_10ms (Phase 72; never gate canValid)
        skip_addrs.append(0x208)  # HOD_FD_01_200ms (Phase 99; counter steps by 2; never gates canValid)
        skip_addrs.append(0x205)  # ICSC_02 (Phase 117; never gates canValid)
        skip_addrs.append(0x1B5)  # FR_CMR_03_50ms (Phase 130; never gates canValid)
      for addr in skip_addrs:
        if addr in parsers[Bus.pt].message_states:
          parsers[Bus.pt].message_states[addr].ignore_counter = True
          # Phase 138 (audit can-2): ACCELERATOR (0x35) only steps its counter by 2; keep its alive check (as upstream
          # and the panda's 50 Hz rx check) so a lost gas / gear message is a CAN error, not frozen values. 0x2E0
          # (5 Hz, feeds only cruiseState.nonAdaptive, not panda-checked) stays ignored: a quiet non-essential
          # signal must not disengage (its boot / N-mode cadence is unverified)
          parsers[Bus.pt].message_states[addr].ignore_alive = addr != 0x35

    return parsers

  def get_can_parsers(self, CP, CP_SP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
