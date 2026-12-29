"""Phase 328: route_extract.py v31 - front_obj, the factory unit's list of vehicles ahead and beside (bus 2, 0x235-0x248).
The frames below are as recorded on bus 2."""
import numpy as np
import pytest

from phase_tests.test_phase321_extract import ev, rx

EMPTY = (0x238, "f06d8600000000000080f30300e80308f4f13f3a011894310000000000000000")
FOLLOWED = (0x235, "ea6bc72dff30128bbec3fab13df501c03801209c62ffc91f0000000000000000")
TRUCK_LEFT = (0x237, "d651c723ff2d128b7d00104a3cf7f12f3351219d5cba58240000000000000000")
BESIDE_RIGHT = (0x236, "8aff682309ea21810080f0513ff4414019f13f9d46566b0e0000000000000000")
VALUES = (
  (FOLLOWED, dict(slot=0, status=0x2D, age=255, id=48, type=1, dist=47.9, lat=-1.05, v_rel=-1.3, v_abs=25.1, width=2.45, length=12.75)),
  (TRUCK_LEFT, dict(slot=2, status=0x23, id=45, motion=2, type=1, dist=6.25, lat=3.2, v_rel=-3.55, v_lat=0.15, v_abs=22.85, width=2.3,
                    length=9.3)),
  (BESIDE_RIGHT, dict(slot=1, status=0x23, age=9, id=234, type=2, dist=0.0, lat=-3.1, v_rel=1.3, v_abs=12.5, width=1.75, length=4.3)),
)


def raw(frame):
  return frame[0], bytes.fromhex(frame[1])


def run(frames):
  """frames: (time, bus, address, data)"""
  msgs = []
  for i in range(40):
    e, s = ev(10.0 + i * 0.01, "carState")
    s.vEgo = 20.0
    msgs.append(e)
  for t, bus, addr, dat in frames:
    e, c = ev(10.0 + t, "can", 1)
    c[0].address, c[0].dat, c[0].src = addr, dat, bus
    msgs.append(e)
  return rx.extract(sorted(msgs, key=lambda m: m.logMonoTime))


@pytest.mark.parametrize("frame, want", VALUES)
def test_values(frame, want):
  row = dict(zip(rx.FRONT_OBJ, rx.parse_front_obj(*raw(frame)), strict=True))
  for k, v in want.items():
    assert row[k] == pytest.approx(v, abs=1e-6), k


def test_empty_short_and_damaged_frames_are_left_out():
  assert rx.parse_front_obj(*raw(EMPTY)) is None
  addr, dat = raw(TRUCK_LEFT)
  assert rx.parse_front_obj(addr, dat[:16]) is None
  assert rx.parse_front_obj(addr + 1, dat) is None                 # the address is part of the checksum
  for byte in range(32):
    bad = bytearray(dat)
    bad[byte] ^= 0x10
    assert rx.parse_front_obj(addr, bytes(bad)) is None


def test_rows_in_the_archive():
  d = run([(0.10, 2, *raw(FOLLOWED)), (0.10, 2, *raw(EMPTY)), (0.13, 2, *raw(TRUCK_LEFT)), (0.13, 1, *raw(BESIDE_RIGHT)),
           (0.16, 2, *raw(BESIDE_RIGHT))])
  o = d["front_obj"]
  assert o.shape == (3, len(rx.FRONT_OBJ_COLS)) and o.dtype == np.float32      # the frame on bus 1 is another message
  col = rx.FRONT_OBJ_COLS.index
  assert o[:, col("t")] == pytest.approx([0.10, 0.13, 0.16], abs=1e-4)
  assert o[:, col("slot")].tolist() == [0, 2, 1]
  assert o[:, col("lat")] == pytest.approx([-1.05, 3.2, -3.1], abs=1e-5)
  assert int(d["version"]) == rx.VERSION and "v31 " in rx.__doc__.splitlines()[0]


def test_a_log_without_the_list():
  assert run([])["front_obj"].shape == (0, len(rx.FRONT_OBJ_COLS))
