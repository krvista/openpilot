import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.file_chunker import get_manifest_path
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2 import modeld
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants


def make_state(lat=".0", pkl="", **changes):
  fields = dict(internalName="OPM10V3", ref="7d4c295c27bc3f72727c49ec73b98e45745b588d", runner="tinygrad",
                generation=12, is20hz=True, overrides=[{"key": "lat", "value": lat}, {"key": "long", "value": ".3"}])
  bundle = custom.ModelManagerSP.ModelBundle(**{**fields, **changes})
  with patch.dict(os.environ, COMBINED_MODEL_PKL=pkl), patch.object(modeld, "get_active_bundle", return_value=bundle), \
       patch.object(modeld, "_find_driving_pkl", return_value="unused"), patch.object(modeld.ModelState, "_init_combined"):
    state = modeld.ModelState(1344, 760)
  state.constants = SplitModelConstants()
  return state


class TestLateralTiming(OpenpilotTestCase):
  def test_only_opm10v3_changes(self):
    state = make_state()
    assert (state.LAT_SMOOTH_SECONDS, state.LAT_LEAD_SECONDS) == (0.050, 0.025)
    assert state.LONG_SMOOTH_SECONDS == 0.3

    for changes in (dict(internalName="RDFM"), dict(ref=""), dict(ref="a" * 40), dict(runner="stock"),
                    dict(generation=11), dict(is20hz=False)):
      with self.subTest(**changes):
        other = make_state(lat=".1", **changes)
        assert (other.LAT_SMOOTH_SECONDS, other.LAT_LEAD_SECONDS) == (0.1, 0.1)
        assert other.LONG_SMOOTH_SECONDS == 0.3

  def test_external_pkl_never_inherits_opm_tuning(self):
    with TemporaryDirectory() as tmp:
      pkl = os.path.join(tmp, "external.pkl")
      for path in (pkl, get_manifest_path(pkl)):
        Path(path).touch()
        state = make_state(pkl=pkl)
        assert state.LAT_SMOOTH_SECONDS == state.LAT_LEAD_SECONDS == 0.0
        Path(path).unlink()

  def test_curvature_step_and_low_speed_hold(self):
    state = make_state()
    plan = np.zeros((1, 33, 15), dtype=np.float32)
    plan[0, :, 3] = 10.0
    plan[0, :, 11] = np.asarray(state.constants.T_IDXS) * 0.1
    plan[0, :, 14] = 0.1
    previous = log.ModelDataV2.Action(desiredCurvature=-0.002)
    for frame in (1, 2):
      previous = state.get_action_from_model({"plan": plan}, previous, 0.400, 0.875, 10.0)
      self.assertAlmostEqual(previous.desiredCurvature, 0.010 - 0.012 * math.exp(-frame), places=7)
    held = state.get_action_from_model({"plan": plan}, previous, 0.400, 0.875, 0.3)
    assert held.desiredCurvature == previous.desiredCurvature
