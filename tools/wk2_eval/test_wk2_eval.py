import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate
import extract


def make_log(tmp_path, pressed_torque=0.):
  """10 s at 20 m/s in a right-hand curve of 1 m/s^2, car 0.4 m right of the lane centre (inside)."""
  n = 1000
  c = dict.fromkeys(extract.CTRL, 0.) | {"v": 20., "lat": 1., "mcurv": 1. / 400, "dcurv": 1. / 400, "l1": -2., "l2": 1.2}
  ctrl = np.tile([c[k] for k in extract.CTRL], (n, 1))
  if pressed_torque:
    ctrl[400:450, extract.CTRL.index("pressed")] = 1.
    ctrl[400:450, extract.CTRL.index("storque")] = pressed_torque
  lane = np.tile([1. if k in ("lat", "pr1", "pr2") else 0. for k in extract.LANE], (200, 1))
  path = str(tmp_path / "b4_000.npz")
  extract.save(path, "b4", 0, "x", np.arange(n) * .01, ctrl, np.arange(200) * .05, lane)
  return evaluate.Log(path), n


def result(n, moved=0., torque=0., shift=0.):
  return {"shift": np.full((200, 2), shift), "moved": np.full(n, moved), "torque": np.full(n, torque)}


def test_position(tmp_path):
  log, n = make_log(tmp_path)
  driven = result(n)
  assert log.score(driven, driven)["inside"] == log.curve.sum() == n
  assert log.score(result(n, moved=.2), driven)["inside"] == 0  # 0.2 m left: 0.2 m inside is left
  assert log.score(result(n, moved=.7), driven)["outside"] == n
  # a learned shift already in the log is part of the model frame, not of the car's position
  shifted = result(n, shift=.2)
  assert log.score(shifted, shifted)["inside"] == 0


def test_press_direction(tmp_path):
  log, n = make_log(tmp_path, pressed_torque=-150.)  # driver right, into the curve
  driven = result(n)
  s = log.score(result(n, torque=100.), driven)      # openpilot left
  assert (s["in_n"], s["out_n"]) == (1, 0)
  assert np.isclose(s["in_opp"], 50.) and np.isclose(s["in_ret"], 300.)
  assert log.score(result(n, torque=-100.), driven)["in_opp"] == 0
  log, _ = make_log(tmp_path, pressed_torque=150.)
  assert log.presses[0][3] == "out"


def sums(inside, straight=100., torque=10.):
  s = {"curve_n": 1000., "straight_n": 1000., "inside": inside, "outside": 10., "straight": straight}
  for k in ("in", "out", "st"):
    s |= {k + "_n": 1., k + "_opp": torque, k + "_ret": torque}
  return [s]


def test_verdict():
  base = {"b4": sums(100.), "b5": sums(100.)}
  assert evaluate.judge(base, base)[0] == "NO CHANGE"
  assert evaluate.judge(base, {"b4": sums(80.), "b5": sums(80.)})[0] == "PASS"
  assert evaluate.judge(base, {"b4": sums(98.), "b5": sums(98.)})[0] == "NO CHANGE"          # below the limits
  assert evaluate.judge(base, {"b4": sums(80., torque=12.), "b5": sums(80.)})[0] == "FAIL"   # one gain does not buy a loss


def test_gain_on_few_routes_is_not_a_pass():
  base = {r: sums(100.) for r in ("b4", "b5", "b6")}
  assert evaluate.judge(base, base | {"b4": sums(20.)})[0] == "NO CHANGE"


def test_later_routes_are_held_back():
  assert not {"ba", "be", "bf"} & set(evaluate.SELECTION)


def test_range_of_the_change():
  base = {r: sums(100.) for r in ("b4", "b5", "b6", "b7", "b8", "b9")}
  same = evaluate.spread(base, {r: sums(80.) for r in base})["inside"]
  assert np.allclose(same, -20.)
  mixed = evaluate.spread(base, {r: sums(60. if i % 2 else 120.) for i, r in enumerate(base)})["inside"]
  assert mixed[0] < -20. and mixed[1] > 0.
  assert evaluate.spread({"b4": sums(100.)}, {"b4": sums(80.)})["inside"] is None  # one drive has no spread
  # the range informs, the verdict keeps its rules
  assert evaluate.judge(base, {r: sums(60. if i % 2 else 120.) for i, r in enumerate(base)})[0] == "PASS"
