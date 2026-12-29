"""Phase 176 (report §208): the Phase 43b accel yield keeps authority in a hands-off curve (values.py ACCEL_YIELD_CURVE_*).

f0 T 463.3: hard throttle in a hands-off left curve, the 43b yield took the gain from 1.00 to 0.48, the car ran about
25 cm wide and the driver grabbed into the corner. Now, while the yield is on (gas, >= 20 km/h, aEgo > 1.5 m/s^2) in op's
curve (|k_req| >= 1e-3 1/m and v^2 |k_req| >= 0.3 m/s^2 at >= 40 km/h, held 0.5 s), with no blinker / lane change for
1 s and no hand for 0.5 s (hand: a strict frame - EPS flag, driver_pressed, raw >= 120 Nm not falling - or raw >= 60 Nm
for 5 frames in a row), the message carries the gain of the gain path without the 43b scale (its own four scalars).
Every state of the controller stays the build's; a hand frame sends the build's message exactly. Kill:
ACCEL_YIELD_CURVE_KEEP = False = d2e16f2463 bit for bit (KILL_DIGEST below was made by running _trace() on d2e16f2463)."""
import contextlib
import hashlib
import math

import numpy as np
import pytest

from phase_tests.harness import Sim
from opendbc.car.hyundai import carcontroller as ccmod
from opendbc.car.hyundai.values import CarControllerParams as P

KPH = 1 / 3.6
# sha256 of _trace() on d2e16f2463 (the road build, which has no ACCEL_YIELD_CURVE_KEEP)
KILL_DIGEST = "c7527a56cdf3892158c99aa180a40498897fccb1bbba11ec64b208a86b22652a"


@contextlib.contextmanager
def cfg(**kw):
  keep = {k: getattr(P, k, None) for k in kw}
  for k, v in kw.items():
    setattr(P, k, v)
  try:
    yield
  finally:
    for k, v in keep.items():
      setattr(P, k, v)


def curve_cmd(k, cp):
  """the command angle (deg, left +) of op's curvature k (1/m, left +), as the car controller reads it back"""
  return math.degrees(math.atan(k * cp.wheelbase)) * cp.steerRatio


def scenario(n=900, k=-2.2e-3, v0=50.0, a=3.0, gas_at=300, blinker=False, cc_lc=False, tq=None, err=2.0, seed=0):
  """per-frame inputs of an f0-like run: 3 s at v0 in op's curve hands-off, then hard throttle (aEgo a) from gas_at.
  The wheel lags the command by err deg (as in the curve on f0); tq: raw column torque per frame (default: hands-off
  noise up to 20 Nm)."""
  r = np.random.RandomState(seed)
  out = []
  v = v0
  for i in range(n):
    gas = i >= gas_at
    acc = a if gas else 0.0
    v = v + acc * 3.6 * 0.01
    t = float(tq[i]) if tq is not None else float(r.uniform(-20.0, 20.0))
    out.append({"v": v, "k": k, "gas": gas, "a": acc, "tq": t, "blinker": blinker, "cc_lc": cc_lc, "err": err})
  return out


def run(sc, on=True):
  """per frame (active, bus angle, message gain, strict, wheel, SF_ACCEL_YIELD, lifted, rain mode); a frame of sc may
  also carry lat (op lateral, default on), wiper and cc_bl (CarControl left blinker), default off"""
  rows = []
  with cfg(ACCEL_YIELD_CURVE_KEEP=on):
    s = Sim()
    press = 0
    for x in sc:
      cmd = curve_cmd(x["k"], s.cc.CP)
      wheel = cmd - math.copysign(x["err"], cmd)
      press = press + 1 if abs(x["tq"]) > 350.0 else 0
      s.step(v=x["v"] * KPH, tq=x["tq"], wheel=wheel, cmd=cmd, a_ego=x["a"], gas=x["gas"], blinker=x["blinker"],
             cc_lc_active=x["cc_lc"], lat_active=x.get("lat", True), cruise_enabled=True, lane_prob_min=1.0,
             wiper=x.get("wiper", False), cc_blinker_left=x.get("cc_bl", False))
      m = s.lkas_alt()
      cc = s.cc
      strict = press >= 5 or cc.driver_pressed or (abs(x["tq"]) >= 120.0 and not cc.fr_falling)
      rows.append((int(m["LKAS_ANGLE_ACTIVE"]), float(m["ADAS_StrAnglReqVal"]), float(m["ADAS_ACIAnglTqRedcGainVal"]),
                   bool(strict), wheel, bool(cc.steer_debug_flags & ccmod.SF_ACCEL_YIELD), bool(getattr(cc, "ay_lifted", False)),
                   bool(cc.rain_active)))
  return rows


def gains(rows):
  return np.array([r[2] if r[0] == 2 else 0.0 for r in rows])


def _trace():
  h = hashlib.sha256()
  for sc in (scenario(), scenario(blinker=True), scenario(k=0.0), scenario(n=600, v0=22.0, a=1.6, k=-8e-3),
             scenario(tq=_hand_tq(900, 520, 300.0)), scenario(tq=_hand_tq(900, 520, 90.0), seed=1),
             scenario(k=2.5e-3, a=4.0, seed=2)):
    for r in run(sc, on=False):
      h.update(b"%d,%.4f,%.4f;" % r[:3])
  return h.hexdigest()


def _hand_tq(n, start, level, length=60):
  """hands-off noise, and a hand of `level` Nm (sign into the left curve: +) from `start` for `length` frames"""
  r = np.random.RandomState(7)
  t = r.uniform(-20.0, 20.0, n)
  t[start:start + length] = level + r.uniform(-5.0, 5.0, min(length, n - start))
  return t


# ====================================================================== constants / kill switch
def test_constants():
  assert P.ACCEL_YIELD_CURVE_KEEP is True
  assert (P.ACCEL_YIELD_CURVE_K, P.ACCEL_YIELD_CURVE_ALAT, P.ACCEL_YIELD_CURVE_MIN_KPH) == (1.0e-3, 0.3, 40.0)
  assert (P.ACCEL_YIELD_CURVE_HOLD_FRAMES, P.ACCEL_YIELD_CURVE_BLINKER_FRAMES) == (50, 100)
  assert (P.ACCEL_YIELD_CURVE_NM, P.ACCEL_YIELD_CURVE_HAND_FRAMES, P.ACCEL_YIELD_CURVE_QUIET_FRAMES) == (60.0, 5, 50)
  # the 43b yield itself and the press thresholds are unchanged (350 Nm x 5 frames EPS flag, 280 Nm release, 120 strict)
  assert (P.ACCEL_YIELD_MIN_KPH, P.ACCEL_YIELD_A_V, P.ACCEL_YIELD_SCALE_V) == (20.0, [1.5, 3.0], [1.0, 0.5])
  assert P.ACIGAIN_PRESS_RAW_NM == 350.0 and P.FAST_RETURN_TOP_NM == 280.0 and P.FAST_RETURN_NM == 120.0


@pytest.mark.usefixtures("before_phase325")   # (Phase 325, later: digests of an earlier build over drives with let-gos)
@pytest.mark.usefixtures("before_phase319")   # (Phase 319, later: digests of an earlier build over drives with sudden grabs)
def test_kill_switch_is_the_road_build_bit_for_bit():
  # Phases 162 and 172 ship in the same build and are pinned by their own tests: held off here
  with cfg(ACCEL_YIELD_CURVE_KEEP=False, CMD_CATCHUP=False, TX_ENVELOPE_PASSIVE=False):
    assert _trace() == KILL_DIGEST


def test_shipped_differs_from_the_kill():
  a, b = run(scenario(), on=False), run(scenario(), on=True)
  assert gains(a).tolist() != gains(b).tolist()


# ====================================================================== the f0-like case
def test_hands_off_curve_keeps_authority():
  """hard throttle in a hands-off left curve: the kill yields toward 0.5, the shipped message keeps the gain"""
  a, b = run(scenario(), on=False), run(scenario(), on=True)
  ga, gb = gains(a), gains(b)
  assert (ga[:300] == gb[:300]).all()                 # before the throttle: identical
  w = slice(500, 900)                                 # 2-6 s after the throttle
  assert ga[w].max() <= 0.62 and gb[w].min() >= 0.9   # kill near the 0.5 ceiling scale; shipped full authority
  assert any(r[6] for r in b) and not any(r[6] for r in a)
  # telemetry: SF_ACCEL_YIELD clear on a lifted frame, set on the kill's
  assert all(not r[5] for r in b[500:900] if r[6]) and all(r[5] for r in a[500:900])
  # the bus angle is the build's on every frame (the lift is on the gain only)
  assert [r[1] for r in a] == [r[1] for r in b]


def test_right_curve_too():
  a, b = run(scenario(k=2.5e-3, a=4.0, seed=2), on=False), run(scenario(k=2.5e-3, a=4.0, seed=2), on=True)
  assert gains(b)[500:900].min() >= gains(a)[500:900].max() + 0.3


# ====================================================================== where it must not act
@pytest.mark.parametrize("kw", [{"blinker": True}, {"cc_lc": True}, {"k": 0.0}, {"k": -0.6e-3},
                                {"n": 600, "v0": 22.0, "a": 1.6, "k": -8e-3}], ids=["blinker", "lane_change", "straight", "near_straight",
                                                                    "below_40kph"])
def test_identical_to_the_kill(kw):
  """blinker / op lane change, a straight, |k| below 1e-3, below 40 km/h (a junction-turn exit): the build's message"""
  sc = scenario(**kw)
  a, b = run(sc, on=False), run(sc, on=True)
  assert [r[:3] for r in a] == [r[:3] for r in b]


def test_op_blinker_on_carcontrol():
  """op's own blinker (CarControl, a lane change desire) counts as a blinker: the build's message"""
  sc = scenario()
  for x in sc:
    x["cc_bl"] = True
  a, b = run(sc, on=False), run(sc, on=True)
  assert gains(a)[600:900].max() <= 0.62
  assert [r[:3] for r in a] == [r[:3] for r in b]


def test_low_lateral_accel_is_not_kept():
  """|k_req| >= 1e-3 at >= 40 km/h but v^2 |k_req| below 0.3 m/s^2 all the way (a wide bend, 41 -> 57 km/h): the
  build's message"""
  sc = scenario(n=450, v0=41.0, k=-1.05e-3)
  assert (sc[-1]["v"] * KPH) ** 2 * 1.05e-3 < 0.3
  a, b = run(sc, on=False), run(sc, on=True)
  assert gains(a)[449] <= 0.62
  assert [r[:3] for r in a] == [r[:3] for r in b]


def test_curve_hold_bridges_a_short_gap():
  """op's request eases below 1e-3 for 0.3 s inside the curve: the keep is held 0.5 s, so the lift does not dip"""
  sc = scenario()
  for i in range(600, 630):
    sc[i]["k"] = -0.5e-3
  a, b = run(sc, on=False), run(sc, on=True)
  assert gains(a)[600:700].max() <= 0.62 and gains(b)[600:700].min() >= 0.95


def test_lateral_off_restarts_from_the_build():
  """op lateral drops for 0.6 s in the middle of a lift: the passive frames and the first active frame after them are
  the build's message (the kept path starts again from the build's state - no step up to the old kept gain), then the
  lift comes back at the gain path's own rise"""
  sc = scenario()
  for i in range(600, 660):
    sc[i]["lat"] = False
  a, b = run(sc, on=False), run(sc, on=True)
  ga, gb = gains(a), gains(b)
  assert gb[599] >= 0.9 and ga[599] <= 0.62
  assert (ga[600:661] == gb[600:661]).all() and ga[660] < 0.5
  assert np.diff(gb[660:900]).max() <= 0.04 + 1e-9 and gb[800:900].min() >= 0.9


def test_no_lift_in_rain():
  """rain mode (wiper on) is one of the chain's states the lift does not override: lifted before it, the build's
  message on every rain-mode frame"""
  sc = scenario(n=1300)
  for x in sc:
    x["wiper"] = True
  a, b = run(sc, on=False), run(sc, on=True)
  rain = [i for i, r in enumerate(b) if r[7]]
  assert len(rain) >= 300 and any(r[6] for r in b[:rain[0]])
  assert all(a[i][:3] == b[i][:3] for i in rain)


def test_blinker_off_needs_one_second():
  """the blinker went off 0.5 s after the throttle: no lift until 1 s after the last blinker frame (349 + 100)"""
  sc = scenario()
  for i in range(350):
    sc[i]["blinker"] = True
  a, b = run(sc, on=False), run(sc, on=True)
  ga, gb = gains(a), gains(b)
  assert (ga[:449] == gb[:449]).all() and gb[449] > ga[449]
  assert gb[600:900].min() >= 0.9 and ga[600:900].max() <= 0.62


# ====================================================================== hands
def test_strict_frame_sends_the_build_message():
  """a 300 Nm hand (strict, rising / steady) arrives while the lift is on: on every strict frame the message gain and
  gain x |bus - wheel| (SAS frame) are the kill's exactly; the lift stops and needs 0.5 s quiet to come back"""
  sc = scenario(tq=_hand_tq(900, 520, 300.0))
  a, b = run(sc, on=False), run(sc, on=True)
  ga, gb = gains(a), gains(b)
  assert gb[505:519].min() >= 0.9 and ga[505:519].max() <= 0.62      # lifted just before the hand
  st = [i for i, r in enumerate(b) if r[3]]
  assert len(st) >= 50
  for i in st:
    assert gb[i] <= ga[i] + 1e-9
    assert gb[i] * abs(b[i][1] - b[i][4]) <= ga[i] * abs(a[i][1] - a[i][4]) + 1e-9
  # the hand's last frame is 579: no lift until 0.5 s after it (579 + 50), then back up
  assert (ga[520:629] == gb[520:629]).all() and gb[629] > ga[629] and gb[700:900].min() >= 0.9


def test_light_hand_keeps_the_yield():
  """a 90 Nm hand (below the strict level): the first 4 frames keep the lift (a spike), from the 5th the build's message"""
  sc = scenario(tq=_hand_tq(900, 520, 90.0), seed=1)
  a, b = run(sc, on=False), run(sc, on=True)
  ga, gb = gains(a), gains(b)
  assert gb[519] >= 0.9 and ga[519] <= 0.62
  assert (ga[524:629] == gb[524:629]).all() and gb[629] > ga[629]


def test_short_spike_keeps_the_lift():
  """a 90 Nm road spike of 3 frames in the curve is not a hand: the lift stays"""
  sc = scenario(tq=_hand_tq(900, 600, 90.0, length=3))
  a, b = run(sc, on=False), run(sc, on=True)
  assert gains(b)[600:700].min() >= 0.9 and gains(a)[600:700].max() <= 0.62


def test_gain_way_back_is_smooth():
  """the curve ends while the throttle stays: the message comes back down to the build's at the gain path's own
  descent (no step down of more than 0.01 per frame on hands-off frames)"""
  sc = scenario(n=1300)
  for i in range(800, 1300):
    sc[i]["k"] = 0.0
  a, b = run(sc, on=False), run(sc, on=True)
  gb = gains(b)
  assert gb[790] >= 0.9
  assert np.diff(gb[790:1300]).min() >= -0.01
  assert abs(gb[1299] - gains(a)[1299]) < 1e-9


def test_kept_path_is_the_gain_path_without_the_scale():
  """the kept path is the build's gain path (Phase 97 reference, 107c shadow) with ceiling_scale 1.0: with the 43b
  scale at 1.0 (no yield anywhere) it equals the build's gain on every frame of the f0-like run"""
  sc = scenario()
  with cfg(ACCEL_YIELD_SCALE_V=[1.0, 1.0]):
    a = run(sc, on=False)
  b = run(sc, on=True)
  ga, gb = gains(a), gains(b)
  assert np.abs(ga[500:900] - gb[500:900]).max() <= 1e-9


def test_no_lift_over_a_change_of_the_chain(monkeypatch):
  """a step of the message chain lowers the gain on a keep frame (here a stand-in for a cap the lift does not list):
  the message is that lowered gain, not the kept path's"""
  orig = ccmod.CarController._rain_climb_limit

  def capped(self, gain_tx, wire_active):
    g = orig(self, gain_tx, wire_active)
    return None if g is None else min(g, 0.4)
  monkeypatch.setattr(ccmod.CarController, "_rain_climb_limit", capped)
  sc = scenario()
  a, b = run(sc, on=False), run(sc, on=True)
  assert gains(b)[300:900].max() <= 0.4 + 1e-9
  assert [r[:3] for r in a] == [r[:3] for r in b]


def _press_step_run(on, press_at=400, plen=40, step_at=700, step=1.0, n=1000):
  """hands-off curve at 55 km/h under hard throttle (aEgo 2.2 from frame 300); an EPS-flag press at press_at arms the
  Phase 104 release, and a request step at step_at starts its lead - a blocker of the lift - for a few frames"""
  r = np.random.RandomState(3)
  cmd = np.full(n, 6.0)
  cmd[step_at:] += step
  wheel = np.empty(n)
  wheel[0] = cmd[0]
  for k in range(1, n):
    wheel[k] = wheel[k - 1] + 0.08 * (cmd[k - 1] - wheel[k - 1])
  rows = []
  with cfg(ACCEL_YIELD_CURVE_KEEP=on):
    s = Sim()
    v = 55.0
    for k in range(n):
      gas = k >= 300
      v += (2.2 * 3.6 * 0.01) if gas else 0.0
      s.step(v=v * KPH, tq=float(r.uniform(-15.0, 15.0)), wheel=float(wheel[k]), cmd=float(cmd[k]), a_ego=2.2 if gas else 0.0,
             gas=gas, pressed=press_at <= k < press_at + plen, lat_active=True, cruise_enabled=True, lane_prob_min=1.0)
      m = s.lkas_alt()
      rows.append((int(m["LKAS_ANGLE_ACTIVE"]), float(m["ADAS_ACIAnglTqRedcGainVal"]), bool(getattr(s.cc, "ay_lifted", False))))
  return rows


@pytest.mark.parametrize("step", [1.0, -1.0])
def test_lift_never_steps_the_gain_up_faster_than_the_build(step):
  # when a blocker of the lift clears (here the Phase 104 lead after an armed press), the message climbs back from the
  # build's gain at the gain path's rise cap; it never jumps to the kept path's gain in one frame
  on, off = _press_step_run(True, step=step), _press_step_run(False, step=step)
  assert any(r[2] for r in on[700:760])                       # the lift is back after the blocker
  rise = P.ACIGAIN_RATE_UP_CAP_V[0] + 0.004 + 1e-9
  for k in range(1, len(on)):
    if on[k][0] == 2 and on[k - 1][0] == 2:
      up_on, up_off = on[k][1] - on[k - 1][1], off[k][1] - off[k - 1][1]
      assert up_on <= max(rise, up_off), (k, on[k - 1][1], on[k][1])
