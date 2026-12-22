"""Phase 160: kill switch for the OPM10V3 lateral timing of 4c3eccf430 (50 ms curvature smoothing + 25 ms plan lead).
OPM10V3_LAT_TIMING = False restores the bundle override (lat .0) exactly; other bundles and external PKLs never use it."""
import os

import numpy as np
import pytest
from unittest.mock import patch

from openpilot.cereal import log
from openpilot.sunnypilot.modeld_v2 import modeld
from openpilot.sunnypilot.modeld_v2.tests.test_lateral_timing import make_state

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))


def plan():
  st = make_state()
  p = np.zeros((1, 33, 15), dtype=np.float32)
  p[0, :, 3] = 10.0
  p[0, :, 11] = np.asarray(st.constants.T_IDXS) * 0.1
  p[0, :, 14] = 0.1
  return p


def curvatures(on):
  with patch.object(modeld, "OPM10V3_LAT_TIMING", on):
    st = make_state()
  prev = log.ModelDataV2.Action(desiredCurvature=-0.002)
  out = []
  for _ in range(4):
    prev = st.get_action_from_model({"plan": plan()}, prev, 0.400, 0.875, 10.0)
    out.append(prev.desiredCurvature)
  return st, out


def test_shipped_on():
  assert modeld.OPM10V3_LAT_TIMING is True
  st, _ = curvatures(True)
  assert (st.LAT_SMOOTH_SECONDS, st.LAT_LEAD_SECONDS) == (0.050, 0.025)


def test_kill_restores_the_bundle_override():
  st, c = curvatures(False)
  assert st.LAT_SMOOTH_SECONDS == st.LAT_LEAD_SECONDS == 0.0
  assert st.LONG_SMOOTH_SECONDS == 0.3
  assert all(x == pytest.approx(0.010, abs=1e-7) for x in c)    # no smoothing: the plan curvature at once
  _, on = curvatures(True)
  assert on[0] != pytest.approx(0.010, abs=1e-5)                 # on: the 50 ms filter acts


@pytest.mark.parametrize("on", [True, False])
def test_other_bundles_never_use_it(on):
  with patch.object(modeld, "OPM10V3_LAT_TIMING", on):
    st = make_state(lat=".1", internalName="RDFM")
  assert (st.LAT_SMOOTH_SECONDS, st.LAT_LEAD_SECONDS) == (0.1, 0.1)


def test_docs():
  c = open(os.path.join(ROOT, "CHANGELOG.md"), encoding="utf-8").read()
  assert "Phase 160" in c and "OPM10V3_LAT_TIMING" in c
  r = open(os.path.join(ROOT, "tools/i6nv3_bench/STEERING_RULES.md"), encoding="utf-8").read()
  assert "OPM10V3_LAT_TIMING" in r
