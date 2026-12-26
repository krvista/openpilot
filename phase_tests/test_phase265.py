"""Phase 265: three savings in the control step that leave every output and state as it was."""
import inspect
import types

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as ccmod
from phase_tests.test_control_compute import cd, mk_model


@pytest.mark.parametrize("dist", [0.0, 5.0, 23.7, 40.0])
def test_preview_is_the_same_result_and_read_once(monkeypatch, dist):
  want = cd._ModelFrame(mk_model(), 1).lane_preview(dist)
  frame = cd._ModelFrame(mk_model(), 1)
  assert frame.lane_preview(dist) == want
  calls = []
  interp = np.interp
  monkeypatch.setattr(np, "interp", lambda *a: calls.append(a[0]) or interp(*a))
  assert frame.lane_preview(dist) == want and not calls
  assert frame.lane_preview(dist + 1.0) != want and calls          # another distance is calculated
  assert cd._ModelFrame(mk_model(), 2)._preview == {}              # another model frame starts empty


def test_preview_keeps_no_unreadable_result():
  frame = cd._ModelFrame(mk_model(), 1)
  assert frame.lane_preview(1e3) is None and frame.lane_preview(float("nan")) is None
  assert frame._preview == {}


def test_relay_check_equals_the_per_entry_form():
  rng = np.random.default_rng(265)
  seen = set()
  for _ in range(4000):
    h = [round(float(x), 1) for x in rng.uniform(-3, 3, 12)]
    cc = types.SimpleNamespace(gw_tx_hist=h[:4], wire_tx_hist=h[4:8], rpf_tx_hist=h[8:], p145_kind=None, af_c=int(rng.integers(-9, 10)),
                               mzc_bus_c=int(rng.integers(-5, 6)), cc_q=int(rng.integers(-5, 6)), la_q=0, pto_c=int(rng.integers(-5, 6)))
    cs = types.SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=round(float(rng.uniform(-6, 6)), 1))
    req = cs.gw_req_angle
    if cc.mzc_bus_c or cc.cc_q or cc.la_q or cc.pto_c:
      req -= (cc.mzc_bus_c + cc.cc_q + cc.la_q + cc.pto_c) / 10.0
    hist = h if ccmod.CarControllerParams.RAIN_POSTFILTER else h[:8]
    want = min(abs(req - cc.af_c / 10.0 - a) for a in hist) <= ccmod.CarControllerParams.GW_RELAY_TOL_DEG
    assert ccmod.CarController._gw_relayed(cc, cs) is want
    seen.add(want)
  assert seen == {True, False}


def test_gain_reuse_asks_for_every_input_that_differs_between_the_two_calls():
  src = inspect.getsource(ccmod.CarController.create_canfd_msgs)
  i = src.index("prev_sh_ref = self.ant_sh_ref")
  part = src[i:src.index("if self.ant_firm <= 0.0 and effective_aci_gain > sh", i)]
  assert part.index("prev_sh_ref") < part.index("self.ant_sh_ref = compute_torque_reduction_gain(")
  assert "if press_fast and self.ant_sh_last == prev_sh_ref and rate_dn_floor == rate_dn_floor_pre:" in part
  a, b = (part.split("compute_torque_reduction_gain(")[n].split("**kw0")[0].split() for n in (1, 2))
  diff = {(x, y) for x, y in zip(a, b, strict=True) if x != y}
  assert diff == {("self.ant_sh_ref,", "self.ant_sh_last,"), ("rate_dn_floor=rate_dn_floor_pre,", "rate_dn_floor=rate_dn_floor,")}
