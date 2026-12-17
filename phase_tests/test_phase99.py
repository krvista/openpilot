"""Phase 99 (t143): the car's capacitive hands-on detection is READ as an input. HOD_FD_01_200ms (0x208, ECAN bus 1, 16 bytes,
200 ms; factory STD DB name HOD_FD_01_100ms at 0x208) HOD_Dir_Status (byte 10 bits 0-2) -> CarState.hod_state (-1 unknown).
Nothing transmits, fakes or answers it; it never gates canValid; the controller does not consume it (yet).
Kill: HOD_PARSE = False (no parser entry, hod_state always -1)."""
import pathlib

import pytest

from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import CarControllerParams as P
from phase_tests.harness import make_cp

# real frames, route bb seg 5 (HOD_Dir_Status 0 / 1 / 3 / 4); hkg CAN-FD CRC valid
FRAMES = {0: "dec64500000000000000000101020100", 1: "e9cfa5000000000000000101040c0100",
          3: "32fccb00000000000000030131120100", 4: "e327f100000000000000040134250100"}
HERE = pathlib.Path(__file__).resolve().parent.parent / "opendbc_repo/opendbc/car/hyundai"


def parsers(parse=True):
  from opendbc.car.hyundai.carstate import CarState
  old = P.HOD_PARSE
  try:
    P.HOD_PARSE = parse
    CP = make_cp(); CP_SP = structs.CarParamsSP()
    return CarState(CP, CP_SP).get_can_parsers(CP, CP_SP)
  finally:
    P.HOD_PARSE = old


def test_shipped_values():
  assert P.HOD_PARSE is True and P.HOD_STALE_NS == int(1.5e9)


def test_dbc_message():
  from opendbc import get_generated_dbcs
  dbc = get_generated_dbcs()["hyundai_canfd_generated"]
  assert "BO_ 520 HOD_FD_01_200ms: 16" in dbc and "HOD_Dir_Status : 80|3@1+" in dbc and "HOD_Option : 88|2@1+" in dbc


def test_real_frames_decode_and_state():
  from opendbc.car.hyundai.carstate import CarState
  cp = parsers()[Bus.pt]
  st = cp.message_states[0x208]
  assert st.ignore_alive and st.ignore_counter and not st.ignore_checksum
  assert CarState.read_hod_state(cp, 10**9) == -1                     # never received
  t = 1_000_000_000
  for k, h in FRAMES.items():
    t += 200_000_000
    cp.update([(t, [(0x208, bytes.fromhex(h), cp.bus)])])
    assert cp.vl["HOD_FD_01_200ms"]["HOD_Option"] == 1
    assert CarState.read_hod_state(cp, t + 10_000_000) == k
  assert CarState.read_hod_state(cp, t + P.HOD_STALE_NS) == 4          # at the timeout still valid
  assert CarState.read_hod_state(cp, t + P.HOD_STALE_NS + 1) == -1     # stale -> unknown


def test_bad_checksum_is_not_taken():
  from opendbc.car.hyundai.carstate import CarState
  cp = parsers()[Bus.pt]
  cp.update([(1_000_000_000, [(0x208, bytes.fromhex(FRAMES[0]), cp.bus)])])
  bad = bytearray(bytes.fromhex(FRAMES[4])); bad[0] ^= 0xFF
  cp.update([(1_200_000_000, [(0x208, bytes(bad), cp.bus)])])
  assert CarState.read_hod_state(cp, 1_210_000_000) == 0


@pytest.mark.parametrize("parse", [False])
def test_kill_switch(parse):
  from opendbc.car.hyundai.carstate import CarState
  on, off = parsers(True)[Bus.pt], parsers(parse)[Bus.pt]
  assert 0x208 not in off.message_states
  assert set(on.message_states) - set(off.message_states) == {0x208}
  for a in off.message_states:                                       # every other message is registered identically
    x, y = on.message_states[a], off.message_states[a]
    assert (x.ignore_alive, x.ignore_counter, x.ignore_checksum) == (y.ignore_alive, y.ignore_counter, y.ignore_checksum)
  off.update([(1_000_000_000, [(0x208, bytes.fromhex(FRAMES[3]), off.bus)])])
  assert CarState.read_hod_state(off, 1_010_000_000) == -1


def test_input_only():
  """no TX of 0x208 / HOD anywhere and the controller does not read hod_state (no authority path changes)."""
  for f in ("carcontroller.py", "hyundaicanfd.py"):
    src = (HERE / f).read_text()
    assert "HOD_FD" not in src and "0x208" not in src
    # Phase 148 (owner: HOD an auxiliary input only): the one read stretches the hold-freeze onset (a cap that only
    # lowers the gain; HOD never starts or ends it)
    assert src.count("hod_state") == (1 if f == "carcontroller.py" else 0)
    if f == "carcontroller.py":
      # Phase 151 (later): read once (_hod_in) for the freeze onset and, in rain, the slew's hand test (slower only)
      assert "_hod_in = int(getattr(CS, 'hod_state', -1))" in src
      assert "_hod_in)" in src.split("gain_tx = self._hold_climb_freeze(")[1].split("\n\n")[0]
