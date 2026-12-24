"""Phase 165: CarController.update() (what card.py calls) against the direct create_canfd_msgs path every other phase
test and bench replay drives. update() holds apply_steer_req = CC.latActive, apply_torque = 0, the mixin calls, the
reported actuators (steeringAngleDeg = tx_angle_last) and the frame counter; no other test executes those lines.

The two controllers are compared with each other on the same build, so the test pins update()'s own statements and
not the steering rules (no stored digest).

Also: the one helper of the Phase 121 / 140 / 124 aftermath gain caps, and which hand predicate of the tick each of its
six sites takes (the Phase 121 / 124 / 140 tests do not tell a falling hand from a strict hand inside those windows).

Also: the send governor (the only unguarded BASELINE_VM use) runs only on the CCNC angle platform, so update() no longer
raises on the other CAN-FD Hyundai / Kia / Genesis platforms."""
import ast
import math
import types

import numpy as np
import pytest

from opendbc.car import structs, Bus
import opendbc.car.hyundai.carcontroller as ccmod
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController

from phase_tests.harness import make_cp, CAM_MSG_TEMPLATE, PRESS_THRESHOLD_NM, PRESS_DEBOUNCE_FRAMES

N = 900
LEAD_FROM, LEAD_M = 300, 40.0
OUTPUTS = ('tx_angle_last', 'apply_angle_last', 'aci_gain_last', 'steer_debug_flags', 'guard_flags', 'hand_flags',
           'gw_flags', 'lat_passive_reason', 'lat_passive_indicated', 'frame', 'last_button_frame')


def _controller():
  return ccmod.CarController({Bus.pt: 'hyundai_canfd_generated'}, make_cp(), structs.CarParamsSP())


def _inputs(i):
  """lateral off, on with hands off, a resting hand, a press (350 Nm / 5 frames), a MADS pause, on again"""
  t = i * 0.01
  tq = 30.0 * math.sin(3.0 * t)
  if 400 <= i < 500:
    tq = 200.0
  elif 500 <= i < 560:
    tq = 520.0
  return {'v': 22.0, 'tq': tq, 'cmd': 4.0 * math.sin(0.6 * t), 'lat': (100 <= i < 600) or i >= 650, 'mads': i >= 50,
          'lead': LEAD_M if i >= LEAD_FROM else None}


class _Stream:
  """One car's inputs per frame: CarState stub (as tools/i6nv3_bench/probes/qa/e184_solo_identity.Car.step builds it),
  CarControl reader and CarControlSP."""

  def __init__(self):
    self.press = 0
    self.wheel = 0.0

  def frame(self, i, tx_prev):
    x = _inputs(i)
    self.wheel += (0.95 * tx_prev - self.wheel) * 0.01 / 0.18
    out = structs.CarState()
    out.vEgoRaw = out.vEgo = x['v']
    out.steeringTorque = x['tq']
    out.steeringAngleDeg = self.wheel
    out.gearShifter = 'drive'
    out.cruiseState.available = True
    self.press = self.press + 1 if abs(x['tq']) > PRESS_THRESHOLD_NM else 0
    out.steeringPressed = self.press >= PRESS_DEBOUNCE_FRAMES
    cam = dict(CAM_MSG_TEMPLATE)
    cam["COUNTER"] = i % 256

    def cs():
      return types.SimpleNamespace(out=out, lkas_alt_cam_msg=dict(cam), fault_lfa=0, msg_161=None, lfa_block_msg=None,
                                   is_metric=True, main_cruise_enabled=True, wiper_front_on=False, wiper_stale=False,
                                   mdps_angle_2=float(self.wheel), tx_rejected=False, mdps_angle_2_step_can=0,
                                   lfa_state=0, gw_req_valid=True, gw_req_angle=float(tx_prev), gw_req_lvl2=2)

    CC = structs.CarControl()
    CC.latActive = x['lat']
    CC.enabled = x['lat']
    CC.actuators.steeringAngleDeg = x['cmd']

    def sp():
      s = structs.CarControlSP()
      s.mads.available = True
      s.mads.enabled = x['mads']
      if x['lead'] is not None:
        s.leadOne.status = True
        s.leadOne.dRel = x['lead']
      return s

    return x, cs, CC.as_reader(), sp


def _by_addr(msgs):
  return sorted((int(m[0]), int(m[2]), bytes(m[1])) for m in msgs)


def _run():
  a, b = _controller(), _controller()
  st = _Stream()
  rows = []
  lead_run = 0
  for i in range(N):
    x, cs, CC, sp = st.frame(i, float(a.tx_angle_last))
    sp_a = sp()
    act, sends_a = a.update(CC, sp_a, cs(), int(i * 1e7))
    # the direct path of harness.Sim.step / e184 Car.step: the mixins' outputs written by hand
    b._cc_sp = sp()
    lead_run = lead_run + 1 if x['lead'] is not None else 0
    b.lead_visible = lead_run >= LeadDataCarController.LEAD_HYSTERESIS_FRAMES
    b.lead_distance = float(x['lead']) if x['lead'] is not None else 0.0
    sends_b = b.create_canfd_msgs(bool(CC.latActive), 0, 0.0, 0.0, False, CC.hudControl, cs(), CC)
    b.frame += 1
    mix = {'sp_is_ours': a._cc_sp is sp_a, 'mads': tuple(a.mads), 'lead_visible': a.lead_visible, 'lead_distance': a.lead_distance}
    rows.append((x, mix, act, sends_a, sends_b, {k: getattr(a, k) for k in OUTPUTS}, {k: getattr(b, k) for k in OUTPUTS}))
  return a, b, rows


def test_update_sends_what_the_direct_path_sends():
  a, b, rows = _run()
  wire_active = 0
  for i, (_x, _mix, _act, sends_a, sends_b, oa, ob) in enumerate(rows):
    assert _by_addr(sends_a) == _by_addr(sends_b), i
    assert sum(1 for m in sends_a if int(m[0]) == 0x110) == 1, i
    assert oa == ob, (i, oa, ob)
    wire_active += bool(oa['steer_debug_flags'] & ccmod.SF_WIRE_ACTIVE)
  assert wire_active > 300                      # the scenario steers (not two passive controllers agreeing)
  assert a.frame == b.frame == N


def test_update_reports_the_sent_angle():
  _a, _b, rows = _run()
  moved = 0
  for i, (_x, _mix, act, _sa, _sb, oa, _ob) in enumerate(rows):
    assert float(act.steeringAngleDeg) == float(np.float32(oa['tx_angle_last'])), i
    assert float(act.torque) == 0.0 and int(act.torqueOutputCan) == 0, i
    moved += abs(oa['tx_angle_last']) > 0.5
  assert moved > 100


def test_update_mixins_write_what_the_harness_writes():
  a, b, rows = _run()
  h = LeadDataCarController.LEAD_HYSTERESIS_FRAMES
  for i, (x, mix, *_rest) in enumerate(rows):
    assert mix['sp_is_ours'], i
    # MADS mixin: (enable_mads, lat_active, disengaging, paused)
    assert mix['mads'][0] is True and mix['mads'][1] == x['lat'] and mix['mads'][3] == (x['mads'] and not x['lat']), i
    # lead mixin: the distance at once, the flag after its hysteresis (the harness writes both at once)
    assert mix['lead_distance'] == (x['lead'] if x['lead'] is not None else 0.0), i
    assert mix['lead_visible'] == (i >= LEAD_FROM + h - 1), i
  assert a.lead_visible == b.lead_visible and a.lead_distance == b.lead_distance
  assert a.last_button_frame == 0                # the cruise-button mixin is not run on this platform


# ---- the send governor only on the CCNC angle platform (BASELINE_VM exists only there)
def _apply_lat_active(platform, frames=10):
  from opendbc.car import DT_CTRL
  from opendbc.car.car_helpers import interfaces
  CI = interfaces[platform]
  fp = {i: {} for i in range(7)}
  CP = CI.get_params(platform, fp, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CI.get_params_sp(CP, platform, fp, [], alpha_long=False, is_release_sp=False, docs=False)
  ci = CI(CP, CP_SP)
  CC = structs.CarControl()
  CC.enabled = CC.latActive = CC.longActive = True
  CC = CC.as_reader()
  sends = 0
  for i in range(frames):
    ci.update([])
    _act, msgs = ci.apply(CC, structs.CarControlSP(), int(i * DT_CTRL * 1e9))
    sends += len(msgs)
  return ci, sends


@pytest.mark.parametrize("platform", ["HYUNDAI_IONIQ_5", "KIA_EV6", "GENESIS_GV70_1ST_GEN", "HYUNDAI_IONIQ_6",
                                      "KIA_SPORTAGE_HEV_2026", "KIA_SORENTO_HEV_4TH_GEN_LFA2", "HYUNDAI_AZERA_HEV_7TH_GEN"])
def test_other_canfd_platforms_run_lateral_active(platform):
  """Before Phase 165 the first lateral-active frame of any CAN-FD Hyundai without the CCNC angle flags raised
  AttributeError (BASELINE_VM) in the send governor."""
  ci, sends = _apply_lat_active(platform)
  assert not ccmod.is_ccnc_angle_platform(ci.CP.flags)
  assert not hasattr(ci.CC, 'BASELINE_VM')       # still created only where the panda has the angle limits
  assert sends > 0 and ci.CC.frame == 10


def test_governor_gate_is_true_on_this_car():
  c = _controller()
  assert ccmod.is_ccnc_angle_platform(c.CP.flags) and hasattr(c, 'BASELINE_VM')


# ---- the aftermath gain caps (Phase 121 / 140 / 124): one helper, the strict hand of the tick at all three call sites
def test_after_cap_step_rule():
  f = ccmod._after_cap_step
  up = ccmod.CarControllerParams.ACIGAIN_RATE_UP_CAP_V[0]
  assert f(None, 0.3, True, True) == (None, 0.3)       # no gain on the message this frame: nothing moves
  assert f(0.8, None, False, True) == (0.8, None)      # window closed, no cap pending: untouched, hand or not
  assert f(0.8, None, True, False) == (0.8, None)      # window open, no strict hand: no cap starts
  assert f(0.8, None, True, True) == (0.0, 0.0)        # a strict hand in the window: gain 0
  assert f(0.8, 0.5, True, True) == (0.0, 0.0)
  g, c = f(0.8, 0.0, True, False)                      # the hand is gone: up at the 37a rise cap, on the 0.004 grid
  assert c == pytest.approx(math.floor(up / 0.004 + 1e-6) * 0.004) and g == c and 0.0 < c < 0.8
  g, c = f(0.8, 0.0, False, True)                      # window closed: a hand no longer zeroes, the cap keeps climbing
  assert g == c and c > 0.0
  assert f(0.2, 0.5, False, False) == (0.2, None)      # gain at or below the cap outside the window: the cap is dropped
  g, c = f(0.2, 0.5, True, False)                      # inside the window it stays armed
  assert g == 0.2 and c is not None
  c, n = 0.0, 0
  while c is not None and n < 2000:                    # the climb ends: never above 1, dropped once the gain is under it
    g, c = f(1.0, c, False, False)
    n += 1
    assert g <= 1.0
  assert c is None and g == 1.0 and n < 2000


def test_hand_predicate_of_the_tick_at_its_six_sites():
  with open(ccmod.__file__) as fh:
    tree = ast.parse(fh.read())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'create_canfd_msgs')
  assigns = sorted((n for n in ast.walk(fn) if isinstance(n, ast.Assign)), key=lambda n: n.lineno)
  defs = {n.targets[0].id: ast.unparse(n.value) for n in assigns
          if isinstance(n.targets[0], ast.Name) and n.targets[0].id in ('_hand_any', '_hand_strict', '_vmr_open', '_vmr_hand',
                                                                        '_rpf_hand')}
  nm = '_tqa >= CarControllerParams.FAST_RETURN_NM'
  assert defs['_hand_any'] == f'fr_grip or {nm}'
  # (Phase 215: the raw-torque leg of the strict hand reads its own level, values.py RAW_PRESS_NM; kill 120.0 = FAST_RETURN_NM)
  assert defs['_hand_strict'] == 'fr_grip or (_tqa >= CarControllerParams.RAW_PRESS_NM and (not self.fr_falling))'   # a falling hand is not a strict hand
  assert defs['_vmr_open'] == 'bool(self.vmr_after_armed or self.vmr_head_stuck or self.vmr_after_left > 0)'
  sites = [n for n in assigns if isinstance(n.value, ast.Call) and getattr(n.value.func, 'id', None) == '_after_cap_step']
  got = []
  for n in sites:
    gain, cap = (ast.unparse(x) for x in n.targets[0].elts)
    a = [ast.unparse(x) for x in n.value.args]
    assert gain == a[0] == 'gain_tx' and a[1] == cap        # each window's own cap goes in and comes back
    assert a[3] == '_hand_strict'
    got.append((cap, a[2]))
  assert got == [('self.ap_after_cap', 'bool(self.ap_after_armed or self.ap_after_left > 0)'),
                 ('self.vmr_after_cap', '_vmr_open'),
                 ('self.lsg_after_cap', 'bool(self.lsg_after_armed or self.lsg_after_left > 0)')]
  # the other three places that read the tick's hand: the VM-reject window restart (strict), the pre-138 clone guard and
  # the rain wire filter (any hand, falling or not)
  assert defs['_vmr_hand'] == '_hand_strict'
  assert defs['_rpf_hand'] == 'bool(_hand_any or 1 <= _hod_in <= 4 or driver_tq >= _gs_dry)'
  guard = [n for n in ast.walk(fn) if isinstance(n, ast.Call) and getattr(n.func, 'attr', None) == '_p145_guard']
  assert len(guard) == 1 and ast.unparse(guard[0].args[2]) == '_hand_any'


def test_phase111_block_calls_ey_step_on_its_own_state_and_table():
  """The cruise-on early yield (Phase 111) runs the shared machine on ey_cap / ey_hold / ey_quiet / ey_post with the
  EARLY_YIELD_NM start (the MADS-only and N2 copies have their own state and start tables)."""
  with open(ccmod.__file__) as fh:
    tree = ast.parse(fh.read())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_gain_caps')
  st = '(self.ey_cap, self.ey_hold, self.ey_quiet, self.ey_post)'
  calls = [n for n in ast.walk(fn) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == st
           and isinstance(n.value, ast.Call)]
  assert len(calls) == 1 and ast.unparse(calls[0].value.func) == 'self._ey_step'
  assert [ast.unparse(a) for a in calls[0].value.args] == [st, 'a', 'press', 'gate', 'P.EARLY_YIELD_NM']
  # and the machine itself: below the start the cap stays 1, above it the cap comes down at the fall rate
  P = ccmod.CarControllerParams
  me = types.SimpleNamespace(fr_falling=False)
  lo, hi = 0.5 * (P.EARLY_YIELD_NM[0] + P.EARLY_YIELD_MADS_NM[0]), P.EARLY_YIELD_NM[1]
  assert P.EARLY_YIELD_NM[0] < lo < P.EARLY_YIELD_MADS_NM[0]
  cap = ccmod.CarController._ey_step(me, (1.0, 0, 0, False), P.EARLY_YIELD_NM[0] - 1.0, False, True, P.EARLY_YIELD_NM)[0]
  assert cap == 1.0
  cap = ccmod.CarController._ey_step(me, (1.0, 0, 0, False), hi, False, True, P.EARLY_YIELD_NM)[0]
  assert cap == pytest.approx(1.0 - P.EARLY_YIELD_RATE_DN)
  cap = ccmod.CarController._ey_step(me, (1.0, 0, 0, False), hi, False, False, P.EARLY_YIELD_NM)[0]
  assert cap == 1.0                                    # out of the gate: no target
