"""i6n (Ioniq 6 N CCNC) angle-steering safety tests — i6nv3 bench stage 0.

Runs the upstream LKAS_ALT angle-steering suite under the REAL i6n safety
param (CCNC forces angle steering — no CANFD_ANGLE_STEERING bit), and adds
the model-id path falsification the port review asked for. Phase 62: model 11
carries the Ioniq 6 N's own CarSpecs (it carried the Sportage baseline before). Proving that a DIFFERENT model id
(KIA_EV9, distinct physics) changes the enforced limits under the very same
CCNC config demonstrates the selector is live; proving id 11 enforces the
Ioniq 6 N's own envelope (wider than the baseline) pins the intended entry.
"""

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.structs import CarParams
from opendbc.sunnypilot.car.hyundai.values import (ANGLE_STEERING_MODEL_BY_CAR, HyundaiAngleSteeringModel,
                                                    encode_angle_model_id)
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd import TestHyundaiCanfdLKASteeringAltAngle, ANGLE_SAFETY_BASELINE_MODEL, round_angle

I6N_CAR = "HYUNDAI_IONIQ_6_N"
# What interface.py produces for the Ioniq 6 N after fingerprinting:
# EV gas, LKA-msg steering + ALT (0x110 on cam bus), ALT buttons, CCNC.
I6N_SAFETY_PARAM = (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG |
                    HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT | HyundaiSafetyFlags.CANFD_ALT_BUTTONS |
                    HyundaiSafetyFlags.CCNC)


class TestI6nCcncAngleSteering(TestHyundaiCanfdLKASteeringAltAngle):
  """Upstream LKAS_ALT angle suite + i6n additions, under the i6n CCNC param."""

  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")  # EV_GAS
  ANGLE_TEST_CAR = I6N_CAR                         # Phase 62: model 11 = the car's own CarSpecs

  def setUp(self):
    self.packer = CANPackerSafety("hyundai_canfd_generated")
    self.safety = libsafety_py.libsafety
    # model id is resolved INSIDE set_safety_hooks (init), so the SP param must
    # be in place before the hooks are set — same ordering pandad guarantees
    self.safety.set_current_safety_param_sp(encode_angle_model_id(ANGLE_STEERING_MODEL_BY_CAR[I6N_CAR]))
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, int(I6N_SAFETY_PARAM))
    self.safety.init_tests()

  # Phase 146: what the car controller sends - the LKAS_ALT torque fields idle (TORQUE_REQUEST 0 Nm = raw 1024, STEER_REQ 0);
  # the upstream suite packs them as raw 0 (-1024 Nm), which the CCNC check now rejects
  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True, gain: float = 0.0,
                     torque_request: float = 0.0, steer_req: int = 0):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    values = {"ADAS_StrAnglReqVal": angle, "LKAS_ANGLE_ACTIVE": 2 if enabled else 1,
              "ADAS_ACIAnglTqRedcGainVal": gain, "TORQUE_REQUEST": torque_request, "STEER_REQ": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  # ALT_BUTTONS platform: the panda samples CRUISE_BUTTONS_ALT (0x1aa), not 0x1cf
  def _button_msg(self, buttons, main_button=0, bus=1):
    values = {"CRUISE_BUTTONS": buttons, "ADAPTIVE_CRUISE_MAIN_BTN": main_button}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _lkas_button_msg(self, enabled):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, {"LDA_BTN": enabled})

  def test_button_sends(self):
    # Phase 138 (audit safety-3): 0x1CF CRUISE_BUTTONS on bus 1 is whitelisted (inherited LKA_ALT config) but our
    # CarController never sends it on the CCNC platform (factory SCC owns cancel/resume; F3). Pack the real 0x1CF
    # so the panda's actual decisions are pinned; CRUISE_BUTTONS_ALT (0x1aa) is not on the TX list at all.
    from opendbc.car.hyundai.values import Buttons

    def msg(b):
      return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.BUTTONS_TX_BUS, {"CRUISE_BUTTONS": b})

    self.safety.set_controls_allowed(0)
    self.safety.set_cruise_engaged_prev(False)
    for btn in (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL):
      self.assertFalse(self._tx(msg(btn)))
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(msg(Buttons.RES_ACCEL)))
    self.assertTrue(self._tx(msg(Buttons.SET_DECEL)))
    self.assertFalse(self._tx(msg(Buttons.CANCEL)))
    self.safety.set_cruise_engaged_prev(True)
    self.assertTrue(self._tx(msg(Buttons.CANCEL)))
    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for btn in (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL):
        self.assertFalse(self._tx(self._button_msg(btn, bus=self.BUTTONS_TX_BUS)))

  # --- i6n additions ---

  def test_i6n_param_has_no_upstream_angle_bit(self):
    # the whole point of this file: angle enforcement must come from CCNC alone
    assert not (I6N_SAFETY_PARAM & HyundaiSafetyFlags.CANFD_ANGLE_STEERING)
    assert I6N_SAFETY_PARAM & HyundaiSafetyFlags.CCNC == 2048

  def test_i6n_model_id_resolves_to_11(self):
    self.assertEqual(ANGLE_STEERING_MODEL_BY_CAR[I6N_CAR], HyundaiAngleSteeringModel.HYUNDAI_IONIQ_6_N)
    self.assertEqual(self.safety.get_hyundai_angle_model_id(), 11)

  def test_ccnc_forces_angle_enforcement(self):
    # an over-limit angle step must be BLOCKED even though CANFD_ANGLE_STEERING is unset
    speed = 20.0
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(speed + 1)
    self._tx(self._angle_cmd_msg(0, True))
    vm = self.get_vm(ANGLE_SAFETY_BASELINE_MODEL)
    max_delta = get_max_angle_delta_vm(speed, vm, self.get_baseline_limits())
    self.assertTrue(self._tx(self._angle_cmd_msg(round_angle(max_delta), True)))
    self._tx(self._angle_cmd_msg(0, True))
    self.assertFalse(self._tx(self._angle_cmd_msg(round_angle(max_delta * 3.0), True)))

  def _delta_allowed(self, speed, delta):
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(speed + 1)
    self._tx(self._angle_cmd_msg(0, True))
    return self._tx(self._angle_cmd_msg(delta, True))

  def test_model_11_enforces_i6n_envelope(self):
    # Phase 62: id 11 carries the Ioniq 6 N's own CarSpecs — the accepted jerk envelope must equal
    # get_max_angle_delta_vm(i6n VM), and anything clearly above it is still blocked
    vm = self.get_vm(I6N_CAR)
    lim = self.get_baseline_limits()
    for speed in (5.0, 12.0, 20.0, 30.0):
      d = round_angle(get_max_angle_delta_vm(speed, vm, lim))
      self.assertTrue(self._delta_allowed(speed, d), f"i6n delta {d} rejected at {speed}")
      self.assertFalse(self._delta_allowed(speed, round_angle(d * 1.15, 6)), f"over-i6n accepted at {speed}")

  def test_model_11_is_no_longer_the_baseline(self):
    # a step between the baseline (Sportage) and the i6n envelope must now pass — proves the table entry changed
    vm_i6n, vm_base = self.get_vm(I6N_CAR), self.get_vm(ANGLE_SAFETY_BASELINE_MODEL)
    lim = self.get_baseline_limits()
    for speed in (12.0, 20.0, 30.0):
      d_i6n = get_max_angle_delta_vm(speed, vm_i6n, lim)
      d_base = get_max_angle_delta_vm(speed, vm_base, lim)
      self.assertGreater(d_i6n, d_base * 1.08, f"i6n envelope not wider than baseline at {speed}")
      self.assertTrue(self._delta_allowed(speed, round_angle((d_i6n + d_base) / 2.0)), f"baseline still enforced at {speed}")

  def test_python_safety_vm_mirrors_panda_entry(self):
    # the carcontroller's secondary safety VM for this car must be the car's own model (same numbers as the C table)
    from opendbc.car.hyundai.carcontroller import get_baseline_safety_cp
    from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
    cp = get_baseline_safety_cp(I6N_CAR)
    self.assertAlmostEqual(cp.steerRatio, 14.96, places=4)
    self.assertAlmostEqual(cp.wheelbase, 2.965, places=4)
    self.assertAlmostEqual(calc_slip_factor(VehicleModel(cp)), -0.0004919077400089671, places=12)

  def test_model_selection_is_live_under_ccnc(self):
    # FALSIFICATION: same CCNC param, different model id -> different envelope.
    # KIA_EV9 (wb 3.1 / sr 16 / mass 2664) has distinct physics from baseline
    # (wb 2.756 / sr 13.7). If the encode->decode->table path were dead, the
    # panda would enforce baseline here and this test would fail.
    ev9 = "KIA_EV9"
    self.safety.set_current_safety_param_sp(encode_angle_model_id(ANGLE_STEERING_MODEL_BY_CAR[ev9]))
    self._reset_safety_hooks()
    self.assertEqual(self.safety.get_hyundai_angle_model_id(), ANGLE_STEERING_MODEL_BY_CAR[ev9])
    vm_ev9, vm_base = self.get_vm(ev9), self.get_vm(ANGLE_SAFETY_BASELINE_MODEL)
    lim = self.get_baseline_limits()
    checked = 0
    for speed in (8.0, 12.0, 20.0, 30.0):
      d_ev9 = get_max_angle_delta_vm(speed, vm_ev9, lim)
      d_base = get_max_angle_delta_vm(speed, vm_base, lim)
      if abs(d_ev9 - d_base) / max(d_base, 1e-9) < 0.03:
        continue  # envelopes too close to discriminate at this speed
      checked += 1
      d_ev9_r = round_angle(d_ev9)
      self.assertTrue(self._delta_allowed(speed, d_ev9_r), f"EV9 delta {d_ev9_r} rejected at {speed}")
      if d_ev9 > d_base:
        # a delta only legal under EV9 physics must pass -> baseline would have blocked it
        probe = round_angle((d_ev9 + d_base) / 2.0)
        self.assertTrue(self._delta_allowed(speed, probe), f"selector dead: baseline envelope enforced at {speed}")
      else:
        probe = round_angle((d_ev9 + d_base) / 2.0, 6)
        self.assertFalse(self._delta_allowed(speed, probe), f"selector dead: baseline envelope enforced at {speed}")
    self.assertGreater(checked, 0, "no speed discriminated EV9 from baseline — test is vacuous")

  # --- Phase 146: the LKAS_ALT torque fields stay idle on the CCNC angle platform ---

  def _angle_frame_ok(self, enabled, **kw):
    self.safety.set_controls_allowed(enabled)
    self._reset_angle_measurement(0)
    self._set_prev_desired_angle(0)
    return self._tx(self._angle_cmd_msg(0, enabled, gain=0.5 if enabled else 0.0, **kw))

  def test_p146_idle_torque_fields_pass(self):
    for enabled in (True, False):
      self.assertTrue(self._angle_frame_ok(enabled), enabled)

  def test_p146_torque_request_rejected(self):
    for enabled in (True, False):
      for tq in (1, -1, 100, -100, 1023, -1024):
        self.assertFalse(self._angle_frame_ok(enabled, torque_request=tq), (enabled, tq))

  def test_p146_steer_req_rejected(self):
    for enabled in (True, False):
      self.assertFalse(self._angle_frame_ok(enabled, steer_req=1), enabled)
      self.assertFalse(self._angle_frame_ok(enabled, torque_request=50, steer_req=1), enabled)

  def test_p146_raw_zero_is_a_torque_request(self):
    # raw 0 is -1024 Nm: an upstream-suite frame with the fields left unset is rejected under CCNC
    self.safety.set_controls_allowed(True)
    self._reset_angle_measurement(0)
    self._set_prev_desired_angle(0)
    values = {"ADAS_StrAnglReqVal": 0, "LKAS_ANGLE_ACTIVE": 2, "ADAS_ACIAnglTqRedcGainVal": 0.5}
    self.assertFalse(self._tx(self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)))

  def test_p146_car_controller_frames_pass(self):
    # both car-controller paths (camera-based and the boot fallback) hard-code the idle torque fields
    import inspect
    from opendbc.car.hyundai import hyundaicanfd
    body = inspect.getsource(hyundaicanfd.create_steering_messages)
    ccnc = body[body.index("if ccnc_lka_alt:"):body.index("return [packer.make_can_msg(\"LKAS_ALT\"")]
    assert ccnc.count('"TORQUE_REQUEST":            0,') == 1 and ccnc.count('"TORQUE_REQUEST": 0,') == 1
    assert ccnc.count('"STEER_REQ":                 0,') == 1 and ccnc.count('"STEER_REQ": 0,') == 1
