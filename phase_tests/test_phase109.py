"""Phase 109 (t160): hygiene bundle from upstream.
  (1) MDPS angle-interface fault: MDPS_ADAS_AciFltSig_Lv2 != 0 -> steerFaultTemporary (upstream opendbc carstate.py:261),
      only while moving and after ACI_FAULT_FRAMES consecutive frames (values.py ACI_FAULT_*; kill ACI_FAULT_READ).
  (2) panda register map out-of-bounds write fix (panda 7b80be39): REGISTER_MAP_SIZE 0x400, hash masked with SIZE - 1.
  (3) safety: MADS state updated once per RX frame (opendbc 3b4d6af8); a (re)engage request resets the MADS heartbeat
      mismatch count (878f2a6f / 66b40028). The i6n heartbeat re-request is unchanged.
  (4) selfdrived excessive-actuation false-positive fix (openpilot 9ada6b94a): the steering angle must agree with the yaw
      rate, paramsd must be valid, 1 s engage buffer for the longitudinal check (helpers.py; kill EXCESSIVE_ACT_AGREE)."""
import os
import re
import shutil
import subprocess
import tempfile
import types

import pytest

from phase_tests.harness import make_cp
from opendbc.can import CANPacker
from opendbc.car import structs, Bus
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
import openpilot.selfdrive.selfdrived.helpers as hp

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KPH = 1 / 3.6


# ------------------------------------------------------------------ (1) MDPS angle-interface fault
def cs_run(frames, monkeypatch=None, **over):
  """frames: list of (Lv2 value, wheel speed km/h, LKA_FAULT). Returns steerFaultTemporary per frame (real parser / DBC)."""
  CP = make_cp(); cs = CarState(CP, structs.CarParamsSP()); ps = cs.get_can_parsers(CP, structs.CarParamsSP())
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt]); bus = ps[Bus.pt].bus
  out = []
  for i, (lv2, kph, lka) in enumerate(frames):
    m1 = pk.make_can_msg("MDPS", bus, {"MDPS_ADAS_AciFltSig_Lv2": lv2, "LKA_FAULT": lka, "COUNTER": i % 256})
    m2 = pk.make_can_msg("WHEEL_SPEEDS", bus, {f"WHL_Spd{w}Val": kph for w in ("FL", "FR", "RL", "RR")})
    for p in ps.values():
      p.update([((i + 1) * 10_000_000, [m1, m2])])
    ret, _ = cs.update(ps)
    out.append(bool(ret.steerFaultTemporary))
  return out


def test_aci_fault_reads_after_the_debounce_while_moving():
  f = cs_run([(0, 50, 0)] * 3 + [(2, 50, 0)] * 8 + [(0, 50, 0)] * 2)
  assert f[:3 + P.ACI_FAULT_FRAMES - 1] == [False] * (3 + P.ACI_FAULT_FRAMES - 1)
  assert all(f[3 + P.ACI_FAULT_FRAMES - 1:11])
  assert f[11:] == [False, False]                    # clears on the first clean frame


@pytest.mark.parametrize("lv2", [1, 2, 4, 7])
def test_aci_fault_every_nonzero_value(lv2):
  assert cs_run([(lv2, 40, 0)] * 10)[-1]


def test_aci_fault_never_at_standstill_boot_or_parking():
  assert not any(cs_run([(7, 0, 0)] * 50))           # standstill (boot, parking, stop)
  assert not any(cs_run([(7, 2, 0)] * 50))           # creeping below ACI_FAULT_MIN_MS
  # a fault that started at standstill only counts from the frame the car moves
  f = cs_run([(7, 0, 0)] * 20 + [(7, 30, 0)] * 10)
  assert not any(f[:20 + P.ACI_FAULT_FRAMES - 1]) and f[-1]


def test_aci_fault_short_blips_are_ignored():
  frames = ([(2, 60, 0)] * (P.ACI_FAULT_FRAMES - 1) + [(0, 60, 0)]) * 10
  assert not any(cs_run(frames))


def test_aci_fault_kill_switch(monkeypatch):
  monkeypatch.setattr(P, "ACI_FAULT_READ", False)
  assert not any(cs_run([(7, 60, 0)] * 30))
  assert cs_run([(0, 60, 1)] * 2)[-1]                # the LKA_FAULT read is untouched


def test_lka_fault_still_immediate():
  assert cs_run([(0, 0, 1)] * 2)[-1]               # (the parser shows a message from its second update)


# ------------------------------------------------------------------ (2) panda register map
def test_register_map_bounds():
  drv = open(os.path.join(ROOT, "panda/board/drivers/drivers.h")).read()
  reg = open(os.path.join(ROOT, "panda/board/drivers/registers.h")).read()
  assert re.search(r"#define REGISTER_MAP_SIZE 0x400U", drv)
  assert "& (REGISTER_MAP_SIZE - 1U));" in reg
  assert "static reg register_map[REGISTER_MAP_SIZE];" in reg


def test_register_map_hash_stays_in_bounds_host_build():
  cc = shutil.which("cc")
  if cc is None:
    pytest.skip("no C compiler")
  reg = open(os.path.join(ROOT, "panda/board/drivers/registers.h")).read()
  reg = reg.replace('#include "board/drivers/drivers.h"', "").replace("(uint32_t) addr", "(uint32_t)(uintptr_t) addr")
  reg = reg.replace("(uint32_t) register_map", "(uint32_t)(uintptr_t) register_map")
  drv = open(os.path.join(ROOT, "panda/board/drivers/drivers.h")).read()
  defs = "\n".join(l for l in drv.splitlines() if re.match(r"#define (REGISTER_MAP_SIZE|HASHING_PRIME)", l))
  src = ("#include <stdint.h>\n#include <stdbool.h>\n#include <stdio.h>\n#define ENTER_CRITICAL()\n#define EXIT_CRITICAL()\n"
         "#define FAULT_REGISTER_DIVERGENT 1\nstatic int faults = 0; static void fault_occurred(int f) { (void)f; faults++; }\n"
         + defs + "\n" + reg + "\nint main(void) { static uint32_t regs[1 << 16]; unsigned mx = 0; init_registers();\n"
         "  for (uint32_t i = 0; i < (1u << 16); i++) register_set(&regs[i], i, 0xFFFFFFFFu);\n"
         "  for (uint64_t a = 0; a < (1ull << 32); a += 4093) { unsigned h = hash_addr((uint32_t)a); if (h > mx) mx = h; }\n"
         "  check_registers(); printf(\"%u %u %d\\n\", (unsigned)REGISTER_MAP_SIZE, mx, faults); return 0; }\n")
  tmp = tempfile.mkdtemp()
  try:
    c, exe = os.path.join(tmp, "r.c"), os.path.join(tmp, "r")
    open(c, "w").write(src)
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    try:
      subprocess.check_call([cc, *flags, c, "-o", exe], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError:
      flags = []
      subprocess.check_call([cc, c, "-o", exe])
    size, mx, faults = map(int, subprocess.check_output([exe]).split())
    assert mx < size and size == 0x400 and faults == 0
  finally:
    shutil.rmtree(tmp, ignore_errors=True)


# ------------------------------------------------------------------ (3) safety: MADS once per RX, mismatch reset
def test_mads_state_update_moved_to_rx_hook():
  s = open(os.path.join(ROOT, "opendbc_repo/opendbc/safety/safety.h")).read()
  rx = s[s.index("bool safety_rx_hook("):s.index("static bool tx_msg_safety_check(")]
  ecu = s[s.index("static void stock_ecu_check(bool stock_ecu_detected) {"):s.index("static void relay_malfunction_reset(void) {")]
  assert rx.count("mads_state_update(") == 1 and "mads_state_update(" not in ecu
  assert rx.index("generic_rx_checks();") < rx.index("mads_state_update(") < rx.index("stock_ecu_check(")


@pytest.fixture(scope="module")
def panda():
  cc_bin = shutil.which("cc")
  if cc_bin is None:
    pytest.skip("no C compiler")
  from opendbc.safety.tests.libsafety import libsafety_py
  from opendbc.safety.tests.common import CANPackerSafety
  from opendbc.safety import ALTERNATIVE_EXPERIENCE
  from opendbc.car.hyundai.values import HyundaiSafetyFlags
  from opendbc.sunnypilot.car.hyundai.values import ANGLE_STEERING_MODEL_BY_CAR, encode_angle_model_id
  root = os.path.join(ROOT, "opendbc_repo")
  tmp = tempfile.mkdtemp()
  try:
    obj, lib = os.path.join(tmp, "safety.os"), os.path.join(tmp, "libsafety.so")
    try:
      subprocess.check_call([cc_bin, "-fPIC", "-nostdlib", "-fno-builtin", "-std=gnu11", "-Wno-pointer-to-int-cast", "-O0", "-I", root,
                             "-c", os.path.join(root, "opendbc/safety/tests/libsafety/safety.c"), "-o", obj],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      subprocess.check_call([cc_bin, "-shared", obj, "-o", lib], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, OSError):
      pytest.skip("the safety library does not build here")
    libsafety_py.load(lib)
    S = libsafety_py.libsafety
    packer = CANPackerSafety("hyundai_canfd_generated")
    param = (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT |
             HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.CCNC)

    def init():
      S.set_current_safety_param_sp(encode_angle_model_id(ANGLE_STEERING_MODEL_BY_CAR["HYUNDAI_IONIQ_6_N"]))
      S.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, int(param))
      S.init_tests()
      S.set_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
      S.mads_apply_alternative_experience(ALTERNATIVE_EXPERIENCE.ENABLE_MADS)

    def rx_speed(kph=0.0):
      S.safety_rx_hook(packer.make_can_msg_safety("WHEEL_SPEEDS", 1, {f"WHL_Spd{p}Val": kph for p in ("FL", "FR", "RL", "RR")}))

    yield types.SimpleNamespace(S=S, init=init, rx_speed=rx_speed)
  finally:
    shutil.rmtree(tmp, ignore_errors=True)


def test_i6n_engage_request_resets_the_mads_heartbeat_count(panda):
  S = panda.S; panda.init()
  S.set_controls_allowed(False); panda.rx_speed()
  S.set_controls_allowed_lateral(True); S.set_heartbeat_engaged_mads(False)
  for _ in range(2):
    S.mads_heartbeat_engaged_check()
  S.set_controls_allowed(True); panda.rx_speed()              # op engage edge -> a (re)engage request
  for _ in range(2):
    S.mads_heartbeat_engaged_check()
  assert S.get_controls_allowed_lateral()                     # count restarted at the request
  S.mads_heartbeat_engaged_check()
  assert not S.get_controls_allowed_lateral()                 # 3 mismatches without a request still revoke


def test_i6n_heartbeat_re_request_still_works(panda):
  S = panda.S; panda.init()
  S.set_controls_allowed_lateral(True); S.set_heartbeat_engaged_mads(False)
  for _ in range(3):
    S.mads_heartbeat_engaged_check()
  assert not S.get_controls_allowed_lateral()
  S.set_heartbeat_engaged_mads(True); S.mads_heartbeat_engaged_check()
  assert S.get_controls_requested_lateral()
  panda.rx_speed()                                            # one RX frame consumes the request
  assert S.get_controls_allowed_lateral()


# ------------------------------------------------------------------ (4) excessive actuation
class _Pose:
  def __init__(self, yaw, ax=0.0):
    self.angular_velocity = types.SimpleNamespace(yaw=yaw)
    self.acceleration = types.SimpleNamespace(x=ax)


def _sm(curv, valid=True, lat=True, long=False, roll=0.0):
  return {'carControl': types.SimpleNamespace(latActive=lat, longActive=long),
          'vehicleParameters': types.SimpleNamespace(roll=roll, valid=valid),
          'controlsState': types.SimpleNamespace(curvature=curv)}


def _cs(v, a=0.0, pressed=False):
  return types.SimpleNamespace(vEgo=v, aEgo=a, steeringPressed=pressed)


def ea_run(n, v, yaw, curv, valid=True, ax=0.0, long=False):
  ch = hp.ExcessiveActuationCheck(); out = None
  for _ in range(n):
    r = ch.update(_sm(curv, valid=valid, long=long), _cs(v, a=ax), _Pose(yaw, ax))
    out = r if r is not None else out
  return out


def test_lateral_flag_needs_the_steering_to_agree():
  v = 20.0; yaw = 0.4                                         # v * yaw = 8 m/s^2 > 2 * ISO (6)
  assert ea_run(200, v, yaw, curv=yaw / v) == hp.ExcessiveActuationType.LATERAL      # steering agrees
  assert ea_run(200, v, yaw, curv=0.0) is None                # straight wheel, yaw from a loose mount
  assert ea_run(200, v, yaw, curv=-yaw / v) is None           # opposite sign
  assert ea_run(200, v, yaw, curv=yaw / v, valid=False) is None   # paramsd not valid


def test_long_flag_needs_one_second_engaged():
  assert ea_run(hp.MIN_ENGAGE_BUFFER, 10.0, 0.0, 0.0, ax=-8.0, long=True) is None
  assert ea_run(hp.MIN_ENGAGE_BUFFER + hp.MIN_EXCESSIVE_ACTUATION_COUNT + 5, 10.0, 0.0, 0.0, ax=-8.0, long=True) == \
    hp.ExcessiveActuationType.LONGITUDINAL


def test_excessive_actuation_kill_switch(monkeypatch):
  monkeypatch.setattr(hp, "EXCESSIVE_ACT_AGREE", False)
  assert ea_run(200, 20.0, 0.4, curv=0.0) == hp.ExcessiveActuationType.LATERAL       # the old behaviour
  assert ea_run(hp.MIN_EXCESSIVE_ACTUATION_COUNT + 2, 10.0, 0.0, 0.0, ax=-8.0, long=True) == \
    hp.ExcessiveActuationType.LONGITUDINAL
