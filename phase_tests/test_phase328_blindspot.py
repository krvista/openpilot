"""Phase 328: the blind-spot flags of carState on the HDA2-ALT CCNC car.
BLINDSPOTS_REAR_CORNERS (0x1BA) carries the warning of each side three times: the unit's own state (BCW_LtIndSta /
BCW_RtIndSta), the two-bit field whose low bit is FL_INDICATOR_ALT / FR_INDICATOR_ALT, and the mirror lamp
(OSMrrLamp_LtIndSta / OSMrrLamp_RtIndSta). 1 = steady warning, 2 = flashing warning (the blinker points at the occupied
side). CarState used to read the low bit only, which is 0 at level 2: with the blinker toward an occupied side the flag
read "free" and the lane-change block, the blinker concession and the withholding toward that side were lifted.
Now the side is occupied while any of the three reports a warning (the mirror lamp at the flashing level only: its
steady level is also lit at standstill with no vehicle reported). Other CAN FD cars keep the single field."""
import itertools
import types

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import DBC, HyundaiFlags
from phase_tests.harness import make_cp
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)

MSG = "BLINDSPOTS_REAR_CORNERS"
SIDES = (("Lt", "FL"), ("Rt", "FR"))

# (unit state, mirror lamp, two-bit field) per frame at 20 Hz, as the car sends them around a blinker toward an
# occupied side: steady warning, then the flashing level with the pauses of each field, then steady again
RECORDED = ([(1, 1, 1)] * 20 + [(2, 2, 2)] * 4 + [(0, 2, 2)] * 2 + [(0, 2, 0)] * 4 + [(0, 2, 2)] * 6 + [(2, 2, 0)] * 4 +
            [(2, 2, 2)] * 6 + [(2, 0, 2)] * 4 + [(2, 2, 0)] * 4 + [(2, 2, 2)] * 6 + [(1, 2, 0)] * 3 + [(1, 2, 2)] * 2 +
            [(1, 0, 2)] * 4 + [(1, 1, 0)] * 4 + [(1, 1, 1)] * 30 + [(0, 0, 0)] * 10)
# the same event where the unit state falls to 0 for good while the lamps finish their flashing
RECORDED_TAIL = [(1, 1, 1)] * 10 + [(2, 2, 2)] + [(0, 2, 2)] * 5 + [(0, 2, 0)] * 4 + [(0, 2, 2)] * 6 + [(0, 0, 0)] * 10
# every combination seen on the road (46 min of raw frames), with the reading wanted
SEEN = {(0, 0, 0): False, (0, 1, 0): False, (1, 1, 1): True, (1, 0, 0): True, (1, 1, 0): True, (2, 2, 2): True,
        (2, 0, 0): True, (2, 2, 0): True, (2, 0, 2): True, (0, 2, 2): True, (0, 2, 0): True, (0, 0, 2): True,
        (1, 2, 2): True, (1, 2, 0): True, (1, 0, 2): True}


def fields(left=(0, 0, 0), right=(0, 0, 0)):
  v = {}
  for (side, corner), (unit, lamp, two) in zip(SIDES, (left, right), strict=True):
    v[f"BCW_{side}IndSta"] = unit
    v[f"OSMrrLamp_{side}IndSta"] = lamp
    v[f"{corner}_INDICATOR_ALT_STATE"] = two
  return v


class Rig:
  def __init__(self, flags_off=0, bsm=True):
    CP = make_cp()
    CP.flags &= ~flags_off
    CP.enableBsm = bsm
    self.cs = CarState(CP, structs.CarParamsSP())
    self.ps = self.cs.get_can_parsers(CP, structs.CarParamsSP())
    self.pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
    self.bus = self.ps[Bus.pt].bus
    self.t = 0
    for _ in range(3):                                           # the parser takes a message from its second frame on
      self.step({})

  def step(self, values):
    self.t += 50_000_000
    msgs = [self.pk.make_can_msg("MDPS", self.bus, {"STEERING_COL_TORQUE": 0}),
            self.pk.make_can_msg("WHEEL_SPEEDS", self.bus, {f"WHL_Spd{w}Val": 50 for w in ("FL", "FR", "RL", "RR")}),
            self.pk.make_can_msg(MSG, self.bus, values)]
    for p in self.ps.values():
      p.update([(self.t, msgs)])
    ret, _ = self.cs.update(self.ps)
    return bool(ret.leftBlindspot), bool(ret.rightBlindspot)


def test_dbc_layout():
  from opendbc import get_generated_dbcs
  dbc = get_generated_dbcs()["hyundai_canfd_generated"]
  assert "BO_ 442 BLINDSPOTS_REAR_CORNERS: 24" in dbc
  for line in ("BCW_LtIndSta : 31|2@0+", "BCW_RtIndSta : 32|2@1+", "OSMrrLamp_LtIndSta : 128|2@1+", "OSMrrLamp_RtIndSta : 130|6@1+",
               "FL_INDICATOR_ALT : 138|1@0+", "FR_INDICATOR_ALT : 141|1@0+", "FL_INDICATOR_ALT_STATE : 138|2@1+",
               "FR_INDICATOR_ALT_STATE : 141|2@1+"):
    assert f" SG_ {line} (1,0)" in dbc, line


def test_bytes_on_the_wire():
  """Each field sits where the car puts it: unit state byte 3 bits 6-7 (left) / byte 4 bits 0-1 (right), mirror lamp
  byte 16 bits 0-1 / 2-3, two-bit field byte 17 bits 2-3 / 5-6 (its low bit is the bit that was read before)."""
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  for unit, lamp, two in itertools.product(range(3), repeat=3):
    d = pk.make_can_msg(MSG, 1, fields(left=(unit, lamp, two)))[1]
    assert (d[3] >> 6, d[4] & 3, d[16] & 3, (d[16] >> 2) & 3, (d[17] >> 2) & 3, (d[17] >> 5) & 3) == (unit, 0, lamp, 0, two, 0)
    d = pk.make_can_msg(MSG, 1, fields(right=(unit, lamp, two)))[1]
    assert (d[3] >> 6, d[4] & 3, d[16] & 3, (d[16] >> 2) & 3, (d[17] >> 2) & 3, (d[17] >> 5) & 3) == (0, unit, 0, lamp, 0, two)
  d = pk.make_can_msg(MSG, 1, {"FL_INDICATOR_ALT": 1, "FR_INDICATOR_ALT": 1})[1]
  assert d[17] == 0b100100


@pytest.mark.parametrize("state, occupied", sorted(SEEN.items()))
def test_every_state_seen_on_the_road(state, occupied):
  r = Rig()
  assert r.step(fields(left=state)) == (occupied, False)
  assert r.step(fields(right=state)) == (False, occupied)
  assert r.step(fields(left=state, right=state)) == (occupied, occupied)
  assert r.step(fields()) == (False, False)                    # no memory in the parser: free on the next frame


def test_all_combinations_never_free_what_read_occupied_before():
  r = Rig()
  for unit, lamp, two in itertools.product(range(4), repeat=3):
    want = unit != 0 or two != 0 or lamp == 2
    assert r.step(fields(left=(unit, lamp, two))) == (want, False), (unit, lamp, two)
    assert r.step(fields(right=(unit, lamp, two))) == (False, want), (unit, lamp, two)
    if two & 1:                                                # the bit read before
      assert want


def test_mirror_lamp_upper_bits_are_ignored():
  """OSMrrLamp_RtIndSta is defined six bits wide; only its two low bits are the lamp of the right side."""
  r = Rig()
  for upper in (4, 8, 16, 32, 60):
    assert r.step({"OSMrrLamp_RtIndSta": upper}) == (False, False)
    assert r.step({"OSMrrLamp_RtIndSta": upper | 2}) == (False, True)
    assert r.step({"OSMrrLamp_RtIndSta": upper | 1}) == (False, False)


@pytest.mark.parametrize("side", (0, 1))
@pytest.mark.parametrize("frames", (RECORDED, RECORDED_TAIL))
def test_recorded_blinker_toward_an_occupied_side(side, frames):
  r = Rig()
  new, old = [], []
  for f in frames:
    out = r.step(fields(left=f) if side == 0 else fields(right=f))
    assert not out[1 - side]
    new.append(out[side]); old.append(bool(f[2] & 1))
  raw = [f != (0, 0, 0) for f in frames]
  assert new == raw                                            # occupied from the first to the last frame of the warning
  assert all(n or not o for n, o in zip(new, old, strict=True))
  gap = sum(1 for n, o in zip(new, old, strict=True) if n and not o)
  assert gap >= 16                                             # the single bit read "free" for 0.8 s or more of it


def test_other_can_fd_cars_keep_the_single_field():
  # CCNC without the alternative steering message: the bit only
  r = Rig(flags_off=HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value)
  assert r.step(fields(left=(2, 2, 2), right=(1, 0, 0))) == (False, False)
  assert r.step(fields(left=(1, 1, 1), right=(1, 1, 3))) == (True, True)
  # not CCNC: FL_INDICATOR / FR_INDICATOR only
  r = Rig(flags_off=HyundaiFlags.CCNC.value)
  assert r.step(fields(left=(2, 2, 2), right=(1, 1, 1))) == (False, False)
  assert r.step({"FL_INDICATOR": 1}) == (True, False)
  assert r.step({"FR_INDICATOR": 1}) == (False, True)


def test_without_the_unit_nothing_is_read():
  r = Rig(bsm=False)
  assert r.step(fields(left=(2, 2, 2), right=(1, 1, 1))) == (False, False)


def test_no_new_message_in_the_parsers():
  """The extra fields come from the message that was read already: nothing new can make canValid false."""
  with_unit, without = Rig(), Rig(bsm=False)
  for r in (with_unit, without):
    r.step(fields(left=(2, 2, 2), right=(2, 2, 2)))
  for bus in with_unit.ps:
    extra = set(with_unit.ps[bus].message_states) - set(without.ps[bus].message_states)
    assert extra == ({0x1BA} if bus == Bus.pt else set())


def test_lane_change_waits_while_the_warning_flashes():
  """The lane-change logic with the flags as parsed: a push toward the blinker side does not start a change while the
  side is occupied, flashing level included, and starts it once the side is free."""
  FakeParams().put("LaneTurnValue", "20"); FakeParams().put("AutoLaneChangeTimer", 0)
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib import desire_helper as dh
  LCS = log.LaneChangeState

  def run(read_bit_only):
    r, DH, states = Rig(), dh.DesireHelper(), []
    for k, f in enumerate([(0, 0, 0)] * 2 + RECORDED):
      left = r.step(fields(left=f))[0]
      if read_bit_only:
        left = bool(f[2] & 1)
      blinker = 22 <= k < 22 + 60                                 # on with the first flashing frame
      c = types.SimpleNamespace(vEgo=25.0, leftBlinker=blinker, rightBlinker=False, leftBlindspot=left, rightBlindspot=False,
                                steeringPressed=blinker, steeringTorque=300.0 if blinker else 0.0, brakePressed=False)
      DH.update(c, True, 1.0)
      states.append((DH.lane_change_state, f != (0, 0, 0)))
    return states

  fixed = run(False)
  assert LCS.preLaneChange in [s for s, _ in fixed]
  assert not any(s == LCS.laneChangeStarting and occ for s, occ in fixed)
  before = run(True)
  assert any(s == LCS.laneChangeStarting and occ for s, occ in before)   # what the bit alone allowed
