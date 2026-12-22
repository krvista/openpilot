"""Phase 98 (report §135.8), on at 2 frames: the Phase 97 press descent also runs while the RAW column torque has been >= ACIGAIN_PRESS_RAW_NM (350, the EPS flag
level) for ACIGAIN_PRESS_RAW_FRAMES frames, i.e. before the 5-frame EPS debounce. steeringPressed is not touched.
It only lowers the gain; target, thresholds, the transmitted angle and the active bit do not change."""
import numpy as np

from phase_tests.harness import Sim
from opendbc.car.hyundai.values import CarControllerParams as P

SW = ("ACIGAIN_PRESS_RAW_FRAMES", "ACIGAIN_PRESS_RAW_NM")


def run(cfg, seq, v_kph=50.0, settle=300):
  """seq = [(raw_tq, eps_flag, wheel, cmd, wheel_rate), ...]. Returns (tx gain, rows[active, tx angle, aci_gain_ref])."""
  old = {k: getattr(P, k) for k in SW}
  try:
    for k, val in cfg.items():
      setattr(P, k, val)
    sim = Sim(); v = v_kph / 3.6
    for _ in range(settle):
      sim.step(v=v, tq=0.0, wheel=0.0, cmd=0.0)
    g, rows = [], []
    for tq, flag, wheel, cmd, rate in seq:
      sim.step(v=v, tq=tq, wheel=wheel, cmd=cmd, pressed=flag, wheel_rate=rate)
      g.append(sim.tx_gain() if sim.effective_lat_active() else 0.0)
      m = sim.lkas_alt()
      rows.append((int(m["LKAS_ANGLE_ACTIVE"]), float(m["ADAS_StrAnglReqVal"]), sim.cc.aci_gain_ref))
    return np.array(g), np.array(rows)
  finally:
    for k, val in old.items():
      setattr(P, k, val)


OFF = {"ACIGAIN_PRESS_RAW_FRAMES": 0}
A2 = {"ACIGAIN_PRESS_RAW_FRAMES": 2}


def rand_seq(n, seed):
  rng = np.random.default_rng(seed)
  flag = (np.arange(n) % 250) < rng.integers(5, 60, n)
  ramp = (np.arange(n) % 250) >= 244                                 # raw torque rises 6 frames before each flag
  tq = np.where(flag | ramp, rng.uniform(360, 700, n), rng.uniform(-340, 340, n)) * rng.choice([-1, 1], n)
  rate = rng.choice([-20, -8, 0, 8, 20], n).astype(float)
  wheel = np.cumsum(rate) / 100.0
  return [(float(t), bool(f), float(w), float(c), float(r)) for t, f, w, c, r in
          zip(tq, flag, wheel, 4.0 * np.sin(np.arange(n) / 60.0), rate, strict=True)]


def test_shipped_value():
  assert P.ACIGAIN_PRESS_RAW_FRAMES == 2


def test_off_equals_unreachable_thresholds():
  seq = rand_seq(1500, 1)
  for v in (25.0, 50.0, 100.0):
    g0, r0 = run(OFF, seq, v)
    g1, r1 = run({"ACIGAIN_PRESS_RAW_FRAMES": 2, "ACIGAIN_PRESS_RAW_NM": 1e9}, seq, v)
    assert np.array_equal(g0, g1) and np.array_equal(r0, r1)


def test_starts_before_the_flag():
  # raw torque 420 for 5 frames before the debounced flag, then the flag
  seq = [(420.0, i >= 5, 0.1 * i, 0.0, 10.0) for i in range(60)]
  for v in (30.0, 60.0, 100.0):
    g_on, _ = run(A2, seq, v); g_off, _ = run(OFF, seq, v)
    assert g_on[5] < g_off[5] - 0.2, (v, g_on[5], g_off[5])
    assert np.all(g_on <= g_off + 1e-9)


def test_single_frame_spike_is_ignored():
  seq = [(400.0 if i % 40 == 0 else 50.0, False, 0.0, 0.0, 0.0) for i in range(400)]
  for v in (30.0, 80.0):
    assert np.array_equal(run(A2, seq, v)[0], run(OFF, seq, v)[0])


def test_never_more_authority_same_angle_same_reference():
  seq = rand_seq(3000, 3)
  for v in (25.0, 50.0, 100.0):
    g_on, r_on = run(A2, seq, v); g_off, r_off = run(OFF, seq, v)
    assert np.all(g_on <= g_off + 1e-9), v
    assert np.any(g_on < g_off - 0.05), v
    assert np.array_equal(r_on[:, :2], r_off[:, :2]), v
    assert np.array_equal(r_on[:, 2], r_off[:, 2]), v              # the Phase 85 evidence (aci_gain_ref) is left alone


def test_road_impact_keeps_the_phase85_decision():
  for v in (30.0, 50.0, 65.0):
    for delay in (2, 20, 80):
      w, seq = 0.0, []
      for i in range(4 + delay + 150):
        if 4 + delay <= i < 4 + delay + 4:
          w += 2.5
        seq.append((380.0 if i < 4 else (40.0 if i % 2 else -40.0), False, w, 0.0, 0.0))
      g_on, r_on = run(A2, seq, v); g_off, r_off = run(OFF, seq, v)
      assert np.array_equal(r_on[:, :2], r_off[:, :2]), (v, delay)
      assert np.all(g_on <= g_off + 1e-9)
