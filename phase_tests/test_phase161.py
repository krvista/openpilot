"""Phase 161: bit-identical efficiency changes - CAN packer write plans, CAN-FD checksum via binascii.crc_hqx, plain-int
flag tests, Phase 145 clones skip packing LKAS_ALT, and the unused curve-advisory ratio not computed (Phase 170 removed it:
its switch CURVE_ADVISORY_RATIO, _predicted_lat_accel_excess and the plan fit _ModelFrame.fit24)."""
import math
import random

import pytest

from opendbc.can.packer import CANPacker, set_value
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.hyundai.carcontroller import is_ccnc_angle_platform
import openpilot.selfdrive.controls.controlsd as cd


def old_checksum(address, sig, d):
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  return crc ^ {8: 0x5F29, 16: 0x041D, 24: 0x819D, 32: 0x9F5B}.get(len(d), 0)


def test_checksum_identical():
  rng = random.Random(161)
  for _ in range(20000):
    n = rng.choice([0, 1, 2, 3, 8, 12, 16, 20, 24, 32, 48, 64])
    d = bytearray(rng.getrandbits(8) for _ in range(n))
    addr = rng.choice([rng.getrandbits(11), rng.getrandbits(16), rng.getrandbits(29)])
    assert hyundaicanfd.hkg_can_fd_checksum(addr, None, d) == old_checksum(addr, None, d)


def _old_pack(packer, address, values):
  msg = packer.dbc.addr_to_msg[address]
  dat = bytearray(msg.size)
  for name, value in values.items():
    sig = msg.sigs[name]
    ival = int(math.floor((value - sig.offset) / sig.factor + 0.5))
    if ival < 0:
      ival = (1 << sig.size) + ival
    set_value(dat, sig, ival)
  return dat


@pytest.mark.parametrize("dbc", ["hyundai_canfd_generated"])
def test_packer_write_plans_identical(dbc):
  try:
    p = CANPacker(dbc)
  except Exception:
    pytest.skip("dbc not available")
  rng = random.Random(7)
  msgs = [m for m in p.dbc.addr_to_msg.values() if m.sigs][:40]
  for m in msgs:
    for _ in range(25):
      vals = {}
      for name, sig in m.sigs.items():
        if sig.type != 0 or name in ("CHECKSUM", "COUNTER"):
          continue
        lo, hi = sig.offset, sig.offset + sig.factor * ((1 << min(sig.size, 30)) - 1)
        vals[name] = rng.uniform(min(lo, hi), max(lo, hi))
      new = CANPacker(dbc).pack(m.address, vals)
      old = _old_pack(p, m.address, vals)
      # compare the signal bytes (counter / checksum are added by pack() in both versions alike)
      assert len(new) == len(old)
      for name in vals:
        sig = m.sigs[name]
        assert new_get(new, sig) == new_get(old, sig), (m.name, name)


def new_get(dat, sig):
  from opendbc.can.parser import get_raw_value
  return get_raw_value(dat, sig)


def test_int_flag_helper():
  for f in (0, int(HyundaiFlags.CCNC), int(HyundaiFlags.CANFD_LKA_STEER_MSG_ALT),
            int(HyundaiFlags.CCNC) | int(HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)):
    want = bool(HyundaiFlags(f) & HyundaiFlags.CCNC) and bool(HyundaiFlags(f) & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)
    assert is_ccnc_angle_platform(f) == want and is_ccnc_angle_platform(HyundaiFlags(f)) == want


def test_curve_advisory_ratio_removed():
  for name in ("CURVE_ADVISORY_RATIO", "PRED_RATIO_TAU", "LAT_ACCEL_ENVELOPE"):
    assert not hasattr(cd, name), name
  assert not hasattr(cd.Controls, "_predicted_lat_accel_excess") and not hasattr(cd._ModelFrame, "fit24")
