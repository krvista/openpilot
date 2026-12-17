"""Phase 131 (report §152, t173 lens chain): the MDPS zero offset b = median(STEERING_ANGLE_2 - steeringAngleDeg + 0.004 x
steeringTorque) on near-straight, still, hands-off frames of one ignition is learned in CarState and logged in carStateSP
(mdpsZeroOffsetDeg / N / Valid). LOG ONLY: nothing reads it, the sent angle and every CarState field are unchanged.
Kill: MDPS_ZERO_LEARN = False (values.py)."""
import os
import re

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.mdps_zero import MdpsZeroOffset
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
from phase_tests.harness import make_cp

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
C8_ROUTE_B = 0.218   # route c8 (12-05), the estimator over the whole drive: 35467 samples
C8_SAMPLES = [  # (STEERING_ANGLE_2, steeringAngleDeg, steeringTorque), 300 qualifying frames spread over route c8
  (-0.7, -0.7, 0), (4.0, 3.6, -4), (0.0, -0.1, 14), (0.3, 0.1, 5), (0.6, 0.2, -1), (0.1, -0.1, 11), (0.2, 0.0, 7), (-0.1, -0.3, 17),
  (0.0, -0.4, -32), (3.2, 3.2, 7), (3.0, 2.9, -12), (-4.7, -4.9, -4), (-4.3, -4.3, 25), (0.2, 0.1, -12), (0.4, 0.2, 8), (0.1, 0.0, -7),
  (-1.2, -1.3, 6), (0.0, -0.1, 18), (-0.8, -0.8, 20), (-1.8, -1.7, 36), (-2.0, -2.1, 2), (-2.1, -2.1, 37), (-1.8, -2.0, 11), (-2.1, -2.2, 3),
  (-1.9, -2.1, -1), (-1.8, -1.9, 16), (-2.4, -2.5, 2), (-1.8, -2.1, -3), (-1.6, -1.8, -6), (-2.1, -2.1, 23), (-1.7, -2.0, -12), (-2.0, -2.1, 10),
  (-1.7, -2.0, 6), (-2.0, -2.1, -5), (-1.1, -1.3, -13), (-1.3, -1.4, 0), (-2.2, -2.3, 11), (-1.9, -2.1, 18), (-1.5, -1.8, -16), (-1.3, -1.5, 5),
  (1.1, 0.7, -13), (3.2, 2.7, -8), (3.5, 2.8, -8), (0.5, 0.5, 10), (0.3, 0.2, 4), (0.2, 0.2, 22), (0.4, 0.2, 4), (0.3, 0.2, -10),
  (0.4, 0.2, 17), (0.2, 0.2, 17), (0.5, 0.2, 5), (0.3, 0.2, 6), (0.3, 0.2, 9), (0.2, 0.2, 17), (0.1, 0.1, 13), (-0.8, -1.1, -12),
  (-0.8, -1.0, -1), (-1.5, -1.5, -6), (-1.3, -1.4, -4), (-1.1, -1.3, -8), (-1.1, -1.3, -8), (-1.2, -1.3, 3), (-1.1, -1.3, -5), (-1.1, -1.3, -3),
  (-1.1, -1.3, -3), (-1.1, -1.3, 9), (-1.3, -1.4, 9), (-1.3, -1.4, 8), (-1.0, -1.2, 23), (-1.1, -1.3, 28), (0.6, 0.2, -27), (1.1, 1.0, 9),
  (1.3, 1.2, 5), (1.4, 1.2, -9), (1.3, 1.2, -4), (1.3, 1.2, 3), (1.1, 0.9, -17), (1.0, 0.9, 30), (-0.3, -0.4, 12), (-1.5, -1.5, 36),
  (-1.6, -1.8, -8), (-1.1, -1.2, 30), (-1.3, -1.4, 5), (-0.9, -1.2, -9), (-0.9, -1.2, 12), (-1.0, -1.3, 14), (-0.9, -1.2, 0), (-1.0, -1.3, 1),
  (-0.8, -1.1, -2), (-0.7, -1.0, 10), (-1.2, -1.3, 16), (-0.6, -0.9, -9), (-0.6, -0.9, 0), (-0.7, -1.0, -3), (-0.3, -0.7, -23), (0.0, -0.4, -8),
  (0.0, -0.4, -10), (0.7, 0.2, -7), (0.0, -0.1, 21), (0.0, -0.1, -5), (0.2, 0.0, -20), (0.2, 0.0, -3), (0.4, 0.2, 0), (0.0, -0.1, 15),
  (0.0, -0.2, 5), (0.5, 0.3, 14), (0.8, 0.6, 26), (0.5, 0.5, 3), (0.3, 0.2, 10), (0.2, 0.1, 6), (0.4, 0.2, -4), (0.5, 0.2, -9),
  (0.1, 0.0, 14), (0.0, -0.1, 9), (0.1, -0.1, 4), (0.5, 0.1, -3), (0.6, 0.3, -9), (0.7, 0.7, 2), (0.1, 0.0, 0), (0.3, 0.0, 0),
  (0.2, -0.1, 10), (0.3, 0.0, -5), (0.1, -0.1, 1), (-1.3, -1.4, 17), (-1.0, -1.3, -10), (-0.1, -0.3, 7), (-1.5, -1.8, 1), (-2.0, -2.1, 19),
  (-3.0, -3.1, -6), (-2.8, -2.8, 7), (-2.7, -2.8, 8), (0.6, 0.1, 2), (0.6, 0.2, -11), (0.5, 0.1, -7), (0.6, 0.2, -6), (0.2, 0.1, 1),
  (0.3, 0.0, 4), (0.0, -0.1, -4), (0.4, 0.1, 4), (0.8, 0.4, -10), (0.7, 0.4, 12), (0.3, 0.1, 12), (0.1, 0.0, 16), (-0.3, -0.4, 14),
  (0.0, -0.1, -4), (0.2, 0.0, 7), (0.2, 0.0, 12), (0.7, 0.2, -19), (0.4, 0.1, 9), (0.2, 0.0, 3), (0.0, -0.1, 7), (0.0, -0.1, 2),
  (-0.1, -0.3, 3), (0.2, 0.0, 4), (0.3, 0.0, 19), (0.7, 0.2, -3), (0.1, 0.0, 1), (0.0, -0.1, 2), (0.0, -0.2, 7), (0.1, -0.1, -9),
  (0.0, -0.2, -11), (0.5, 0.0, -11), (0.3, 0.0, -4), (0.4, 0.0, -7), (0.3, 0.0, 25), (0.2, 0.0, 5), (0.2, 0.0, 3), (0.1, -0.1, 1),
  (-1.9, -2.0, -2), (-1.4, -1.6, 33), (0.2, 0.0, 9), (0.6, 0.2, 6), (0.5, 0.2, 21), (0.0, -0.1, -2), (0.1, -0.2, 1), (0.1, -0.1, -2),
  (0.0, -0.1, -8), (0.0, -0.1, -3), (0.2, 0.0, 25), (0.3, 0.0, 0), (0.1, -0.1, -12), (0.4, 0.0, -2), (0.0, -0.2, 19), (0.1, 0.0, 13),
  (0.4, 0.1, 4), (0.3, 0.2, 12), (0.5, 0.1, -2), (0.0, -0.2, 0), (0.0, -0.2, 32), (0.1, -0.1, 4), (0.2, -0.1, 8), (-2.0, -2.3, 4),
  (-2.4, -2.5, 9), (-1.8, -2.1, -1), (0.0, -0.3, 0), (0.8, 0.3, -4), (0.2, 0.0, 3), (0.0, -0.3, 1), (0.2, -0.1, 4), (0.6, 0.3, 4),
  (0.7, 0.3, -5), (0.6, 0.3, -5), (0.4, 0.1, 1), (0.4, 0.1, -4), (0.5, 0.1, -7), (0.3, 0.1, 15), (0.9, 0.4, -23), (0.7, 0.2, -1),
  (0.0, -0.1, 7), (0.0, -0.2, 11), (0.3, 0.0, -4), (0.0, -0.2, 14), (0.3, 0.0, -4), (0.0, -0.1, 6), (0.1, -0.1, -8), (0.2, 0.1, 8),
  (0.0, -0.1, 16), (0.0, -0.2, -13), (0.4, 0.1, 1), (0.0, -0.1, -6), (0.1, 0.0, 4), (0.0, -0.3, 17), (-0.2, -0.5, 5), (0.5, 0.1, -12),
  (0.8, 0.3, -10), (0.6, 0.2, 1), (-0.7, -0.7, 9), (-0.4, -0.7, -9), (-0.3, -0.6, -6), (-0.1, -0.5, -9), (0.5, 0.2, -10), (0.7, 0.3, -11),
  (0.6, 0.2, -2), (0.5, 0.2, -3), (0.3, 0.2, 7), (0.3, 0.1, 7), (0.0, -0.1, -2), (0.0, -0.1, 18), (-1.9, -2.2, -4), (-2.8, -2.8, 24),
  (-2.4, -2.6, 13), (-2.0, -2.2, 9), (0.1, -0.1, 9), (0.2, 0.0, -27), (-2.2, -2.4, 6), (0.1, -0.1, 18), (-0.1, -0.4, -3), (0.9, 0.4, -10),
  (-3.4, -3.4, 8), (-2.8, -3.1, 4), (-3.0, -3.4, -8), (-0.5, -0.8, -6), (-0.4, -0.7, -8), (-0.2, -0.3, 4), (-0.2, -0.3, -2), (-0.6, -0.7, -2),
  (-0.6, -0.8, -16), (-0.5, -0.8, -8), (-0.2, -0.5, -3), (-0.9, -1.0, -6), (-0.4, -0.7, -18), (-0.4, -0.6, 4), (-0.8, -0.8, 7), (0.0, -0.4, -23),
  (-0.4, -0.4, 11), (-0.4, -0.5, -3), (-0.8, -0.8, 9), (0.0, -0.5, -8), (-0.9, -0.7, 29), (-0.3, -0.6, -16), (-0.3, -0.6, -3), (-0.3, -0.6, -18),
  (-0.2, -0.5, -13), (-0.7, -0.7, -3), (-0.2, -0.3, 2), (-0.8, -0.8, 6), (-0.4, -0.6, -2), (-0.3, -0.6, -16), (-0.3, -0.6, -5), (-0.7, -0.8, -6),
  (-1.0, -0.9, 21), (-0.6, -0.8, -8), (-0.4, -0.7, -18), (-0.6, -0.7, 1), (-0.4, -0.7, -8), (-0.4, -0.7, -3), (-0.4, -0.6, -5), (-1.1, -1.5, -26),
  (0.0, -0.3, 5), (-1.7, -2.3, -8), (0.5, 0.0, -5), (-2.8, -3.5, -15), (-1.3, -1.6, 13), (0.0, -0.1, 1), (0.0, -0.2, 14), (0.1, 0.0, -8),
  (0.9, 1.1, 23), (3.6, 3.5, -3), (0.1, 0.1, 17), (0.1, -0.1, -30),
]


def feed(est, samples, reps=1, **over):
  kw = dict(rate=0.0, pressed=False, hod=0, v_ego=20.0, a_ego=0.0); kw.update(over)
  out = None
  for _ in range(reps):
    for md, ang, tq in samples:
      out = est.update(md, ang, kw['rate'], tq, kw['pressed'], kw['hod'], kw['v_ego'], kw['a_ego'])
  return out


def quiet(est, n=P.MDPS_ZERO_QUIET_FRAMES):
  feed(est, [(0.0, 0.0, 0.0)] * n, v_ego=0.0)   # hands off for the quiet time (not learned: standing)


def test_shipped_values():
  assert P.MDPS_ZERO_LEARN is True and P.MDPS_ZERO_TWIST_DEG_PER_NM == 0.004
  assert (P.MDPS_ZERO_MIN_MS, P.MDPS_ZERO_MAX_ANGLE_DEG, P.MDPS_ZERO_MAX_RATE_DPS, P.MDPS_ZERO_MAX_TQ) == (10.0 / 3.6, 15.0, 2.0, 40.0)
  assert (P.MDPS_ZERO_QUIET_FRAMES, P.MDPS_ZERO_MAX_ACCEL, P.MDPS_ZERO_RANGE_DEG, P.MDPS_ZERO_BIN_DEG) == (100, 2.5, 3.0, 0.1)
  assert (P.MDPS_ZERO_UPDATE_FRAMES, P.MDPS_ZERO_MIN_N) == (100, 3000)


def test_real_c8_frames_learn_the_route_offset():
  est = MdpsZeroOffset(); quiet(est)
  b, n, ok = feed(est, C8_SAMPLES)
  assert n == len(C8_SAMPLES) and not ok                                  # 300 samples: not yet valid
  b, n, ok = feed(est, C8_SAMPLES, reps=10)
  assert n == 11 * len(C8_SAMPLES) and ok
  assert b == pytest.approx(C8_ROUTE_B, abs=0.02)                         # the whole drive's value (12-05 c8)
  assert b == pytest.approx(est.median(), abs=0.005)                     # recomputed every 100 samples


def test_grouped_median_resolves_below_the_step():
  est = MdpsZeroOffset(); quiet(est)
  b, _, _ = feed(est, [(-0.4, 0.0, 0.0)] * 601 + [(-0.3, 0.0, 0.0)] * 400)   # 1001 samples: recomputed on the last
  assert b == pytest.approx(-0.45 + 500.5 / 601 * 0.1, abs=1e-9)         # -0.367, not the -0.4 step
  est = MdpsZeroOffset(); quiet(est)
  b, _, _ = feed(est, [(10.2, 10.0, 0.0)] * 501 + [(10.3, 10.0, 0.0)] * 500)   # near-straight curve
  assert b == pytest.approx(0.15 + 500.5 / 501 * 0.1, abs=1e-9)


def test_twist_term():
  est = MdpsZeroOffset(); quiet(est)
  b, _, _ = feed(est, [(0.1, 0.0, 25.0)] * 200)
  assert b == pytest.approx(0.1 + 0.004 * 25.0, abs=0.05 + 1e-9)


@pytest.mark.parametrize("over", [dict(v_ego=2.0), dict(rate=4.0), dict(a_ego=3.0), dict(a_ego=float('nan'))])
def test_gate_rejects(over):
  est = MdpsZeroOffset(); quiet(est)
  assert feed(est, [(0.3, 0.0, 0.0)] * 200, **over) == (0.0, 0, False)


def test_gate_rejects_angle_and_range():
  est = MdpsZeroOffset(); quiet(est)
  assert feed(est, [(20.3, 20.0, 0.0)] * 200) == (0.0, 0, False)          # |angle| > 15 deg
  assert feed(est, [(4.0, 0.0, 0.0)] * 200) == (0.0, 0, False)            # |sample| > 3 deg: not this offset


@pytest.mark.parametrize("held", [dict(pressed=True), dict(hod=1), dict(hod=4)])
def test_hands_reset_the_quiet_time(held):
  est = MdpsZeroOffset(); quiet(est)
  feed(est, [(0.3, 0.0, 0.0)] * 5, **held)
  assert est.n == 0
  feed(est, [(0.3, 0.0, 0.0)] * (P.MDPS_ZERO_QUIET_FRAMES - 1))
  assert est.n == 0                                                       # still within the quiet time
  feed(est, [(0.3, 0.0, 0.0)])
  assert est.n == 1
  est2 = MdpsZeroOffset(); quiet(est2)
  feed(est2, [(0.3, 0.0, 41.0)])                                          # a hand under the press threshold
  feed(est2, [(0.3, 0.0, 0.0)] * (P.MDPS_ZERO_QUIET_FRAMES - 1))
  assert est2.n == 0
  assert feed(MdpsZeroOffset(), [(0.3, 0.0, 0.0)] * 50, hod=-1)[1] == 0   # HOD unknown counts as off, quiet still needed


def test_kill_switch(monkeypatch):
  monkeypatch.setattr(P, "MDPS_ZERO_LEARN", False)
  est = MdpsZeroOffset(); quiet(est)
  assert feed(est, C8_SAMPLES, reps=11) == (0.0, 0, False) and est.n == 0


# ------------------------------------------------------------------ CarState end to end (real parser / DBC)
def cs_drive(n, md_off, learn=True):
  from opendbc.car.hyundai.carstate import CarState
  old = P.MDPS_ZERO_LEARN
  P.MDPS_ZERO_LEARN = learn
  try:
    CP = make_cp(); cs = CarState(CP, structs.CarParamsSP()); ps = cs.get_can_parsers(CP, structs.CarParamsSP())
    pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt]); bus = ps[Bus.pt].bus
    rets = []
    for i in range(n):
      ang = 1.2 if (i // 7) % 2 else 1.1
      msgs = [pk.make_can_msg("MDPS", bus, {"STEERING_ANGLE_2": ang + md_off, "STEERING_ANGLE": ang + md_off,
                                            "STEERING_COL_TORQUE": 3.0, "COUNTER": i % 256}),
              pk.make_can_msg("STEERING_SENSORS", bus, {"STEERING_ANGLE": ang, "STEERING_RATE": 0, "COUNTER": i % 256}),
              pk.make_can_msg("WHEEL_SPEEDS", bus, {f"WHL_Spd{w}Val": 60.0 for w in ("FL", "FR", "RL", "RR")})]
      for p in ps.values():
        p.update([((i + 1) * 10_000_000, msgs)])
      ret, _ = cs.update(ps)
      rets.append((ret.steeringAngleDeg, ret.steeringTorque, ret.steeringPressed, ret.vEgo))
    return cs, rets
  finally:
    P.MDPS_ZERO_LEARN = old


def test_carstate_learns_and_changes_nothing_else():
  cs, rets = cs_drive(3300, -0.3)
  b, n, ok = cs.mdps_zero
  assert ok and n >= P.MDPS_ZERO_MIN_N
  assert b == pytest.approx(-0.3 + 0.004 * 3.0, abs=0.03)
  cs_off, rets_off = cs_drive(3300, -0.3, learn=False)
  assert cs_off.mdps_zero == (0.0, 0, False)
  assert rets == rets_off                                                 # CarState itself is untouched


def test_log_only_nothing_reads_it():
  import opendbc.car.hyundai.carcontroller as ccm
  import openpilot.selfdrive.controls.controlsd as cd
  for mod in (ccm, cd):
    src = open(mod.__file__).read()
    # Phase 155: the wire compensation reads the FAST learner (CS.mdps_zero_fast, carStateSP.mdpsZero{Fast,Comp}Deg);
    # the Phase 131 value itself (CS.mdps_zero, carStateSP.mdpsZeroOffset*) is still read by nothing
    assert not re.search(r"mdps_zero\b", src) and "mdpsZeroOffset" not in src
  card = open(os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")).read()
  assert "CS_SP.mdpsZeroOffsetDeg" in card and "getattr(self.CI.CS, 'mdps_zero'" in card


def test_schema_fields():
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  m.mdpsZeroOffsetDeg, m.mdpsZeroOffsetN, m.mdpsZeroOffsetValid = -0.37, 4218, True
  assert m.mdpsZeroOffsetN == 4218 and m.mdpsZeroOffsetValid and m.mdpsZeroOffsetDeg == pytest.approx(-0.37)
