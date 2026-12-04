"""Phase 117 (route c7, 12-05 00:16:00 / 00:16:49): entering N2 moves the drive mode's ESC setting off normal
(ICSC_02 0x205 DMIC_EscModSta 2 -> 5) and the factory SCC cancels the cruise in the same 10 ms while its main stays on,
so MADS kept steering. CarState.esc_mode reads it (input only, never gates canValid), card.py mirrors it into
carStateSP.escModeSta and MADS raises escModeOff while it is known and not 2: lateral off (USER_DISABLE) and kept off
(NO_ENTRY); the silent retries are dropped. N1 (ESC 2) and an unknown state change nothing.
Kill: ESC_MODE_PARSE = False (values.py), ESC_MODE_MADS_OFF = False (mads.py)."""
import types

import pytest

from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import CarControllerParams as P
from openpilot.cereal import custom
import openpilot.sunnypilot.mads.mads as mm
from phase_tests.harness import make_cp
from phase_tests.test_phase75b import mk_mads, mk_cs, frame, ps

EventNameSP = custom.OnroadEventSP.EventName
# real ICSC_02 frames, route c7 seg 8 (bus 1, 24 bytes): normal, N1, N2
NORMAL = "5f67f30222022262522200002200220852000000404c4000"
N1 = "ee33860022022266552200002200220855000000404c4000"
N2 = "b879cf0022022566562200002600220856000000404c4000"


def parsers(parse=True):
  from opendbc.car.hyundai.carstate import CarState
  old = P.ESC_MODE_PARSE
  try:
    P.ESC_MODE_PARSE = parse
    CP = make_cp(); CP_SP = structs.CarParamsSP()
    return CarState(CP, CP_SP).get_can_parsers(CP, CP_SP)
  finally:
    P.ESC_MODE_PARSE = old


def test_shipped_values():
  assert P.ESC_MODE_PARSE is True and P.ESC_MODE_STALE_NS == int(1.0e9)
  assert mm.ESC_MODE_MADS_OFF is True and mm.ESC_MODE_NORMAL == 2


def test_dbc_message():
  from opendbc import get_generated_dbcs
  dbc = get_generated_dbcs()["hyundai_canfd_generated"]
  assert "BO_ 517 ICSC_02: 24" in dbc and "DMIC_EscModSta : 48|4@1+" in dbc and "DMIC_DrvModSta : 24|4@1+" in dbc


def test_real_frames_decode_and_stale():
  from opendbc.car.hyundai.carstate import CarState
  cp = parsers()[Bus.pt]
  st = cp.message_states[0x205]
  assert st.ignore_alive and st.ignore_counter
  assert CarState.read_esc_mode(cp, 10**9) == -1                       # never received
  t = 1_000_000_000
  for h, drv, esc in ((NORMAL, 2, 2), (N1, 0, 2), (N2, 0, 5), (NORMAL, 2, 2)):
    t += 100_000_000
    cp.update([(t, [(0x205, bytes.fromhex(h), cp.bus)])])
    assert cp.vl["ICSC_02"]["DMIC_DrvModSta"] == drv
    assert CarState.read_esc_mode(cp, t + 10_000_000) == esc
  assert CarState.read_esc_mode(cp, t + P.ESC_MODE_STALE_NS) == 2
  assert CarState.read_esc_mode(cp, t + P.ESC_MODE_STALE_NS + 1) == -1  # stale -> unknown


def test_parse_kill_switch():
  from opendbc.car.hyundai.carstate import CarState
  cp = parsers(parse=False)[Bus.pt]
  assert 0x205 not in cp.message_states
  assert CarState.read_esc_mode(cp, 10**9) == -1


def test_never_gates_can_valid():
  cp = parsers()[Bus.pt]
  assert cp.message_states[0x205].ignore_alive   # a silent ICSC_02 never makes canValid False


class SM(dict):
  def __init__(self, esc, alive=True):
    super().__init__({'pandaStates': [ps(True)], 'carStateSP': types.SimpleNamespace(escModeSta=esc)})
    self.alive = {'carStateSP': alive}; self.seen = {'carStateSP': alive}


def run(seq, mads=None, sd=None):
  """seq: list of (esc, CS kwargs). Returns per-frame (mads.enabled, alert text or None)."""
  if mads is None:
    mads, sd = mk_mads()
  out = []
  for esc, kw in seq:
    sd.sm = SM(esc)
    a = frame(mads, sd, mk_cs(**kw))
    out.append((mads.enabled, None if a is None or not (a.alert_text_1 or a.alert_text_2) else (a.alert_text_1, a.alert_text_2)))
  return out, mads, sd


def test_n2_turns_mads_off_with_a_chime_and_n1_does_not():
  seq = [(2, {})] * 30 + [(2, {'cruise': True})] * 10    # normal, cruising (boot engage alert has ended)
  seq += [(2, {'cruise': True})] * 3                      # N1: ESC stays 2
  seq += [(5, {'cruise': False})] + [(5, {})] * 20         # N2: SCC cancels
  out, mads, sd = run(seq)
  assert all(e for e, _ in out[:43])                     # on through normal and N1
  assert not out[43][0]                                  # off on the first N2 frame
  assert out[43][1] == ("Steering Off", "Drive Mode ESC Setting")
  assert not any(e for e, _ in out[43:])


def test_blocked_while_in_n2_and_lfa_button_shows_why():
  seq = [(2, {})] * 3 + [(5, {})] * 400 + [(5, {'lkas': True})] + [(5, {})] * 10
  out, mads, sd = run(seq)
  assert not any(e for e, _ in out[3:])
  assert out[-11][1] is not None and out[-11][1][1] == "Drive Mode ESC Setting"   # no-entry text on the button press


def test_no_silent_retry_flapping_in_n2():
  # boot with the car already in N2: never enables; the only text is the reason (once, from the main-on edge), the
  # silent retries never flap the state or re-raise it
  out, mads, sd = run([(5, {})] * 400)
  assert not any(e for e, _ in out)
  assert {a for _, a in out if a is not None} <= {("openpilot Unavailable", "Drive Mode ESC Setting")}
  assert out[-1][1] is None


def test_back_to_normal_then_cruise_or_button_brings_it_back():
  seq = [(2, {})] * 3 + [(5, {})] * 5 + [(2, {})] * 5     # N2 then normal: stays off by itself
  out, mads, sd = run(seq)
  assert not out[-1][0]
  out, mads, sd = run([(2, {'cruise': True})] * 3, mads, sd)   # cruise engagement (Phase 75m) re-enables
  assert out[-1][0]


def test_unknown_state_and_kill_switch_change_nothing(monkeypatch):
  out, _, _ = run([(2, {})] * 3 + [(-1, {})] * 10)
  assert all(e for e, _ in out)
  monkeypatch.setattr(mm, "ESC_MODE_MADS_OFF", False)
  out, _, _ = run([(2, {})] * 3 + [(5, {})] * 10)
  assert all(e for e, _ in out)


def test_stale_car_state_sp_never_acts():
  mads, sd = mk_mads()
  frame(mads, sd, mk_cs())
  assert mads.enabled
  for _ in range(10):
    sd.sm = SM(5, alive=False)
    frame(mads, sd, mk_cs())
  assert mads.enabled


def test_plain_dict_sm_is_safe():
  mads, sd = mk_mads()            # the 75b harness sm is a plain dict (no alive / seen)
  frame(mads, sd, mk_cs())
  assert mads.enabled and not mads.esc_mode_off()
