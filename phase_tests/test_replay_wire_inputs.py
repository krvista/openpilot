"""Replay inputs from the carState and bus-1 MDPS samples actually available at each control step."""
import numpy as np
import pytest

from phase_tests.test_phase75_extract import T0, can_frames, ev, frame, rx
from phase_tests.test_phase178 import _load

rc = _load("replay_cc_wire_inputs", "replay_cc.py")


def _extract():
  msgs = []

  def mdps(ms, *angles, bus=1):
    e, cn = ev(T0 + ms * 0.001, "can", len(angles))
    can_frames(cn, [frame("MDPS", bus, {"STEERING_ANGLE": 45.0, "STEERING_ANGLE_2": a}) for a in angles])
    msgs.append(e)

  def state(ms, raw=12.5):
    e, cs = ev(T0 + ms * 0.001, "carState")
    cs.vEgo, cs.vEgoRaw = 13.0, raw
    msgs.append(e)

  state(0)
  mdps(7, -1.0)                     # first sample has no predecessor
  state(10)
  mdps(12, -0.2)
  mdps(19, 77.0, bus=0)             # only bus 1 supplies STEERING_ANGLE_2
  mdps(20, -1.0)                    # exactly on the boundary, net displacement zero
  state(20, raw=0.0)
  mdps(21, 99.0, bus=2)
  state(30)                         # no bus-1 sample, step zero
  mdps(39, -0.8, -0.5, -0.1)        # three samples in the same packet, net 9 but max step 4
  state(40)
  mdps(47, 0.5)                     # 6 steps across zero
  state(50)
  mdps(51, 30.0)                    # after the last state, must not contaminate it
  return rx.extract(msgs)


def _route(tmp_path, data):
  path = tmp_path / "inputs.npz"
  np.savez(path, **data)
  return rc.Route(path, cmd="used")


def test_raw_speed_is_mps_and_does_not_replace_filtered_speed(tmp_path):
  d = _extract()
  assert np.allclose(d["v"], 13.0 * 3.6)
  assert np.array_equal(d["v_raw"], [12.5, 12.5, 0.0, 12.5, 12.5, 12.5])
  R = _route(tmp_path, d)
  for i in range(R.n):
    kw, _, _ = R.inputs(i, {})
    assert kw["v"] == pytest.approx(13.0)
    assert kw["v_raw"] == d["v_raw"][i]


def test_peak_mdps_step_between_consecutive_can_samples(tmp_path):
  d = _extract()
  assert np.isnan(d["mdps_ang2_hold"][0])
  assert np.allclose(d["mdps_ang2_hold"][1:], [-1.0, -1.0, -1.0, -0.1, 0.5])
  assert np.issubdtype(d["mdps_step_can"].dtype, np.integer)
  assert np.array_equal(d["mdps_step_can"], [0, 0, 8, 0, 4, 6])
  R = _route(tmp_path, d)
  for i, angle in enumerate([None, -1.0, -1.0, -1.0, -0.1, 0.5]):
    kw, _, _ = R.inputs(i, {})
    assert kw["mdps_step_can"] == d["mdps_step_can"][i]
    if angle is None:
      assert kw["mdps_angle_2"] is None
    else:
      assert kw["mdps_angle_2"] == pytest.approx(angle)


def test_no_bus_1_sample_preserves_the_held_angle_fallback(tmp_path):
  e, cn = ev(T0, "can", 1)
  can_frames(cn, [frame("MDPS", 0, {"STEERING_ANGLE": 2.0, "STEERING_ANGLE_2": 99.0})])
  s, cs = ev(T0 + 0.003, "carState")
  cs.vEgo = 18.0
  d = rx.extract([e, s])
  assert np.isnan(d["mdps_ang2_hold"][0])
  assert d["mdps_step_can"][0] == 0
  kw, _, _ = _route(tmp_path, d).inputs(0, {})
  assert kw["mdps_angle_2"] == pytest.approx(2.0)


def test_pre_v22_archive_keeps_the_original_car_step_defaults(tmp_path):
  d = _extract()
  old = {k: v for k, v in d.items() if k in (
    "T", "v", "ang", "a_ego", "tq_s", "lat", "pressed", "lb", "rb", "bsl", "bsr", "rate", "gas", "lane_min", "cc_used",
    "mdps_ang", "mdps_ang_hold",
  )}
  old["version"] = np.array(21)
  kw, _, _ = _route(tmp_path, old).inputs(1, {})
  assert kw.get("v_raw") is None and kw.get("mdps_step_can") is None
  assert kw["v"] == pytest.approx(13.0)
  assert kw["mdps_angle_2"] == pytest.approx(old["mdps_ang_hold"][1])


def test_explicit_interp_does_not_mix_in_sample_steps(tmp_path):
  d = _extract()
  path = tmp_path / "f.npz"
  np.savez(path, **d)
  kw, _, _ = rc.Route(path, cmd="used", mdps="interp").inputs(4, {})
  assert kw["mdps_angle_2"] == pytest.approx(d["mdps_ang"][4])
  assert "mdps_step_can" not in kw
  assert kw["v_raw"] == pytest.approx(12.5)


def test_held_gateway_and_recorded_offset(tmp_path):
  d = _extract()
  d["cb_req"][:] = 12.3
  d["cb_req_hold"][:] = 4.5
  d["mz_fast"][:] = -0.2
  d["mz_nb"][:] = 5
  r = _route(tmp_path, d)
  assert r.inputs(4, {})[0]["gw_req_angle"] == pytest.approx(4.5)
  assert rc.mdps_zero_source(r, "logged")[4] == pytest.approx((-0.2, -0.2, 5))
  r.series.remove("mz_nb")
  with pytest.raises(SystemExit, match="mz_nb"):
    rc.mdps_zero_source(r, "logged")


def test_joint_replay_metric_counts_missing_active_steps(tmp_path):
  import json
  from phase_tests.test_phase185 import _drive
  d = _drive(60, wh=0.0)
  d.update(tx_step_active=np.full(60, 2), tx_step_angle=np.zeros(60), tx_step_gain=np.zeros(60))
  d["lat"][:] = False
  path = tmp_path / "inactive.npz"
  np.savez(path, **d)
  stats = json.loads(str(rc.run(path, ("head",))["summ"]))
  assert stats["logged_active"] == 60
  assert stats["cfg"]["head"]["active_exact_n"] == 0
  assert stats["cfg"]["head"]["active_exact_pct"] == 0.0
