"""Phase 164: modeld drops every off-policy plan key, not 'plan' alone.

With an on-policy plan in the bundle the off-policy plan is discarded. Only 'plan' was popped; 'plan_stds' (the stds of
modelV2.position and temporalPose) stayed in the off-policy output and was overwritten by the on-policy one only because
the on-policy head is merged second - an order fixed in compile_modeld._load_policy_runners, not in modeld. A bundle
listing the heads the other way round published the off-policy stds next to the on-policy plan.

The tests run the real ModelState.run merge on a stand-in (no camera, no JIT: the runners return the raw vectors) with
the output slices of the shipped OPM10V3 bundle, in both orders.
"""
import os

import numpy as np
import pytest

from openpilot.sunnypilot.modeld_v2 import modeld
from openpilot.sunnypilot.modeld_v2.constants import Plan
from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_xyzt
from openpilot.sunnypilot.modeld_v2.parse_model_outputs_split import Parser
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants as C
from openpilot.cereal import log

# output_slices of the three OPM10V3 heads (bundle ref 7d4c295c; from the ONNX metadata)
VISION = {'meta': slice(0, 55), 'desire_pred': slice(55, 87), 'pose': slice(87, 99), 'wide_from_device_euler': slice(99, 105),
          'road_transform': slice(105, 117), 'hidden_state': slice(117, 629), 'pad': slice(-3, None)}
OFF = {'plan': slice(0, 990), 'lane_lines': slice(990, 1518), 'lane_lines_prob': slice(1518, 1526), 'road_edges': slice(1526, 1790),
       'lead': slice(1790, 1934), 'lead_prob': slice(1934, 1937), 'pad': slice(-3, None)}
ON = {'plan': slice(0, 990), 'desire_state': slice(990, 998), 'pad': slice(-2, None)}
SLICES = {'off_policy': OFF, 'on_policy': ON}
SIZE = {'vision': 632, 'off_policy': 1940, 'on_policy': 1000}
PLAN_KEYS = ('plan', 'plan_stds', 'plan_weights', 'plan_hypotheses', 'plan_stds_hypotheses')   # as dropped in modeld.py


class _Raw:
  def __init__(self, a):
    self.a = a

  def numpy(self):
    return self.a


def raw(seed=0):
  rnd = np.random.default_rng(seed)
  return {k: rnd.normal(0.0, 1.0, n).astype(np.float32) for k, n in SIZE.items()}


def merge(order, vec, slices=SLICES):
  """ModelState.run on the raw vectors `vec`, the policy heads listed in `order`."""
  st = modeld.ModelState.__new__(modeld.ModelState)
  st.frame_buf_params, st._blob_cache, st.full_frames = {}, {}, {'road': None, 'wide': None}
  st._road_key, st._wide_key, st._desire_key = 'road', 'wide', 'desire'
  st.numpy_inputs = {'desire': np.zeros(8, np.float32), 'tfm': np.zeros((3, 3), np.float32), 'big_tfm': np.zeros((3, 3), np.float32)}
  st.prev_desire = np.zeros(8, np.float32)
  st.input_queues = dict.fromkeys(modeld.WARP_INPUTS)
  st.is_legacy_model, st.usbgpu, st.generation = False, False, 12
  st.warp = lambda **kw: None
  st.run_policy = lambda **kw: [_Raw(vec['vision'].copy())] + [_Raw(vec[k].copy()) for k in order]
  st._combined_model_type = 'multi_policy'
  st.vision_output_slices = VISION
  st._policy_keys = list(order)
  st._policy_slices_list = [slices[k] for k in order]
  st._has_on_policy = any('on' in k.lower() for k in order)
  st.parser = Parser()
  eye = np.eye(3, dtype=np.float32)
  return st.run({}, {'road': eye, 'wide': eye}, {'desire': np.zeros(8, np.float32)}, prepare_only=False)


def head(vec, name, slices=SLICES):
  """One head parsed alone (the parser works in place on a fresh dict)."""
  return Parser().parse_policy_outputs({k: vec[name][np.newaxis, v].copy() for k, v in slices[name].items()})


def y_std(outputs):
  """modelV2.position.yStd as fill_model_msg writes it (the value controlsd reads for its confidence term)."""
  m = log.ModelDataV2.new_message()
  fill_xyzt(m.position, C.T_IDXS, *outputs['plan'][0, :, Plan.POSITION].T, *outputs['plan_stds'][0, :, Plan.POSITION].T)
  return np.asarray(m.position.yStd, np.float32).tobytes()


SHIPPED, OTHER = ('off_policy', 'on_policy'), ('on_policy', 'off_policy')
ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_both_merge_orders_publish_the_on_policy_plan_and_stds(seed):
  vec = raw(seed)
  on, off = head(vec, 'on_policy'), head(vec, 'off_policy')
  assert not np.array_equal(on['plan_stds'], off['plan_stds'])          # the heads differ, so the test can tell
  a, b = merge(SHIPPED, vec), merge(OTHER, vec)
  for out in (a, b):
    assert out['plan'].tobytes() == on['plan'].tobytes()
    assert out['plan_stds'].tobytes() == on['plan_stds'].tobytes()
    assert y_std(out) == y_std(on) != y_std(off)
  # the same dict either way ('pad' is each head's unparsed padding: the last one merged stays, nothing reads it)
  assert set(a) == set(b)
  assert all(a[k].tobytes() == b[k].tobytes() for k in a if k != 'pad')
  # everything else of the off-policy head is still there
  for k in ('lane_lines', 'lane_lines_stds', 'lane_lines_prob', 'road_edges', 'lead', 'lead_prob'):
    assert a[k].tobytes() == off[k].tobytes()
  assert a['desire_state'].tobytes() == on['desire_state'].tobytes()


def test_plan_keys_of_the_parser_are_the_dropped_ones():
  vec = raw(3)
  # OPM10V3: a single-hypothesis plan (990 = 2 x 33 x 15) -> exactly 'plan' and 'plan_stds'
  parsed = Parser().parse_policy_outputs({'plan': vec['off_policy'][np.newaxis, OFF['plan']].copy()})
  assert set(parsed) == {'plan', 'plan_stds'}
  # a multi-hypothesis plan head: the hypotheses and weights as well - all five are dropped
  n = C.PLAN_MHP_N * (2 * C.IDX_N * C.PLAN_WIDTH + C.PLAN_MHP_SELECTION)
  mhp = Parser().parse_policy_outputs({'plan': np.random.default_rng(4).normal(0.0, 1.0, (1, n)).astype(np.float32)})
  assert set(mhp) == set(PLAN_KEYS)
  src = open(modeld.__file__, encoding="utf-8").read()
  assert "for k in ('plan', 'plan_stds', 'plan_weights', 'plan_hypotheses', 'plan_stds_hypotheses'):" in src


def test_multi_hypothesis_off_policy_leaves_no_plan_key_behind():
  n = C.PLAN_MHP_N * (2 * C.IDX_N * C.PLAN_WIDTH + C.PLAN_MHP_SELECTION)
  slices = {'off_policy': {'plan': slice(0, n), 'lane_lines': slice(n, n + 528)}, 'on_policy': ON}
  rnd = np.random.default_rng(5)
  vec = {'vision': raw(5)['vision'], 'off_policy': rnd.normal(0.0, 1.0, n + 528).astype(np.float32), 'on_policy': raw(5)['on_policy']}
  on = head(vec, 'on_policy')
  for order in (SHIPPED, OTHER):
    out = merge(order, vec, slices)
    assert sorted(k for k in out if k.startswith('plan')) == ['plan', 'plan_stds']
    assert out['plan'].tobytes() == on['plan'].tobytes() and out['plan_stds'].tobytes() == on['plan_stds'].tobytes()


def test_off_policy_plan_is_kept_without_an_on_policy_plan():
  # the drop needs an on-policy head WITH a plan: otherwise the off-policy plan and its stds are the plan (as before)
  vec = raw(6)
  off = head(vec, 'off_policy')
  out = merge(('off_policy',), vec)
  assert out['plan'].tobytes() == off['plan'].tobytes() and out['plan_stds'].tobytes() == off['plan_stds'].tobytes()
  no_plan = {'off_policy': OFF, 'on_policy': {'desire_state': slice(990, 998)}}
  out = merge(SHIPPED, vec, no_plan)
  assert out['plan'].tobytes() == off['plan'].tobytes() and out['plan_stds'].tobytes() == off['plan_stds'].tobytes()


def test_docs():
  c = open(os.path.join(ROOT, "CHANGELOG.md"), encoding="utf-8").read()
  assert "Phase 164" in c and "plan_stds" in c
