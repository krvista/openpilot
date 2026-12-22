"""Phase 117 (route c7, 12-05 00:16:00 / 00:16:49): entering N2 moves the drive mode's ESC setting off normal
(ICSC_02 0x205 DMIC_EscModSta 2 -> 5) and the factory SCC cancels the cruise in the same 10 ms while its main stays on,
so MADS kept steering. CarState.esc_mode reads it (input only, never gates canValid), card.py mirrors it into
carStateSP.escModeSta. Phase 137 (12-08, owner request) removed the MADS reaction: entering N2 no longer turns MADS off or
blocks it (the factory SCC still cancels the cruise itself); the ESC mode is parsed and logged only.
Kill: ESC_MODE_PARSE = False (values.py)."""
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
  assert not hasattr(mm, "ESC_MODE_MADS_OFF") and not hasattr(mm.ModularAssistiveDrivingSystem, "esc_mode_off")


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


def test_phase137_n2_keeps_mads_on_without_alert():
  seq = [(2, {})] * 30 + [(2, {'cruise': True})] * 10    # normal, cruising (boot engage alert has ended)
  seq += [(2, {'cruise': True})] * 3                      # N1: ESC stays 2
  seq += [(5, {'cruise': False})] + [(5, {})] * 20         # N2: the factory SCC cancels the cruise
  out, mads, sd = run(seq)
  assert all(e for e, _ in out)                          # MADS stays on through N1 and N2
  assert not any(a is not None and "Drive Mode ESC Setting" in a for _, a in out)


def test_phase137_boot_in_n2_and_lfa_button_enable():
  out, mads, sd = run([(5, {})] * 5)
  assert all(e for e, _ in out)                          # boot / main-on engagement works in N2
  out, mads, sd = run([(5, {})] * 3 + [(5, {'lkas': True})] + [(5, {})] * 5, mads, sd)
  assert not any(a is not None and "Drive Mode ESC Setting" in a for _, a in out)


def test_unknown_and_stale_esc_change_nothing():
  out, _, _ = run([(2, {})] * 3 + [(-1, {})] * 10)
  assert all(e for e, _ in out)
  mads, sd = mk_mads()
  frame(mads, sd, mk_cs())
  for _ in range(10):
    sd.sm = SM(5, alive=False)
    frame(mads, sd, mk_cs())
  assert mads.enabled
