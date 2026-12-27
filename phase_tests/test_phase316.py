"""Separate known curb, verified absence and unknown evidence on each physical side."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from tools.i6nv3_bench import phase318_edges as edges
from tools.i6nv3_bench.phase316_clearance import Boundary, check_road, check_side, paired_extents
from tools.i6nv3_bench.phase317_sides import CLEAR, CURB, roads, score


def trace(offset, psi=0., k=0.):
  e = np.asarray(offset, dtype=float)
  return {'e': e, 'psi': np.broadcast_to(psi, e.shape), 'k_road': np.broadcast_to(k, e.shape), 't': np.arange(len(e))*.01}


@pytest.mark.parametrize('side', [-1, 1])
def test_inward_recovery_allowed_only_with_evidence(side):
  base = trace([0., 0.])
  trial = trace([.02*side, .03*side])
  ext = paired_extents(base, trial, 1., 3., 2., .10)
  assert check_road(ext, CLEAR, CLEAR)
  assert not check_road(ext, CLEAR, Boundary(1.7))
  assert not check_road(ext, Boundary(1.7), CLEAR)
  assert bool(check_road(ext, CLEAR, CURB)) == (side == -1)
  assert bool(check_road(ext, CURB, CLEAR)) == (side == 1)
  assert not check_road(ext, CURB, CURB)


def test_curb_side_is_fixed_across_reversal_and_loss_is_paired():
  road = [.004, 0., -.004]
  base = trace([.20, .04, .01], k=road)
  trial = trace([.18, .03, .05], k=road)
  ext = paired_extents(base, trial, 1., 3., 3., .1)
  r = check_side(CURB, *ext[1])
  assert r['trial_mm'] > r['base_mm']
  assert r['loss_mm'] == pytest.approx(40.)
  assert not r['geometry_ok'] and not check_road(ext, CURB, CLEAR)
  assert check_road(ext, CLEAR, CLEAR)


@pytest.mark.parametrize('angle,side,reach', [(.05, 1, 3.), (-.05, 1, 2.), (.05, -1, 2.), (-.05, -1, 3.)])
def test_front_and_rear_heading(angle, side, reach):
  base, trial = trace([0., 0.]), trace([0., 0.], angle)
  a, b = paired_extents(base, trial, 1., 3., 2., 0.)[side]
  assert b[0] == pytest.approx(np.cos(angle) + reach*abs(np.sin(angle)))
  assert not check_side(Boundary(1.09, 'clear'), a, b)['geometry_ok']


def test_contact_is_a_hold_for_both_reference_and_trial():
  a, b = np.array([1., 1.]), np.array([1., 1.4])
  for boundary in (Boundary(1.4, 'clear'), Boundary(1.5, 'curb', 1.4), Boundary(1.4, 'curb', 1.6)):
    assert not check_side(boundary, a, b)['geometry_ok']
    assert not check_side(boundary, b, a)['geometry_ok']
    assert not check_side(boundary, b, b)['geometry_ok']
    assert check_side(boundary, a, a)['geometry_ok']
  assert check_side(Boundary(1.401, 'clear'), a, b)['geometry_ok']


def test_both_paint_edges_and_uncertainty():
  a, b = trace([0., 0.]), trace([-.4, 0.])
  narrow = Boundary(1.45, 'clear')
  assert check_road(paired_extents(a, b, 1., 3., 3., 0.), narrow, CLEAR)
  assert not check_road(paired_extents(a, b, 1., 3., 3., .05), narrow, CLEAR)
  assert not check_road(paired_extents(a, b, 1., 3., 3., .04), Boundary(1.43, 'clear'), CLEAR)
  x = trace([0., 0.], k=.004)
  assert paired_extents(x, x, 1., 3., 3., 0.)[1][0][0] > 1.02


@pytest.mark.parametrize('args', [(0.,), (np.nan,), (1., 'guess'), (1., 'clear', 1.4), (1., 'curb'), (1., 'curb', np.inf)])
def test_missing_or_conflicting_geometry(args):
  with pytest.raises(ValueError):
    Boundary(*args)


@pytest.mark.parametrize('field,value', [('psi', np.nan), ('e', np.inf), ('k_road', .01), ('t', .015)])
def test_unpaired_or_invalid_data(field, value):
  a = trace([0., 0.])
  with pytest.raises(ValueError):
    paired_extents(a, {**a, field: np.array([0., value])}, 1., 3., 3., .1)


def test_bus_comparison_includes_runout():
  case, lag = next(roads())
  a = trace(np.zeros(1200))
  b = trace(np.zeros(1200))
  b['e'][-1] = -.01
  bus = np.zeros((1200, 8))
  sent = bus.copy()
  sent[-2, 5] = .1
  ref = a, bus, 0
  row = score(case, lag, 'cue', ref, (b, sent, 1))
  assert row['clear_ok'] and row['right_curb_ok'] and not row['left_curb_ok']
  assert row['left_loss_mm'] == pytest.approx(10.)
  assert row['base_rms'] == row['trial_rms'] == 0.
  with pytest.raises(ValueError, match='unexplained'):
    score(case, lag, 'cue', ref, (b, bus, 1))
  sent[-1, 7] = 1.
  with pytest.raises(ValueError, match='activation'):
    score(case, lag, 'cue', ref, (b, sent, 1))
  with pytest.raises(ValueError, match='incomplete'):
    score(case, lag, 'cue', (trace(np.zeros(1199)), bus, 0), ref)


def test_no_curb_label_from_predicted_edges(monkeypatch, tmp_path):
  def line(y):
    return NS(x=[0.], y=[y])

  good = NS(roadEdges=[line(-4.), line(4.)], laneLines=[line(x) for x in (-5., -1.8, 1.8, 5.)],
            laneLineProbs=[0., 1., 1., 0.], roadEdgeStds=[.01, .01])
  missing = NS(**{**vars(good), 'roadEdges': []})
  a, b = tmp_path/'pair.npz', tmp_path/'pair.zst'
  monkeypatch.setattr(edges, 'samples', lambda _: (np.array([0., .05]), [good, missing]))
  np.savez(a, model_t20=[0., .05])
  r = edges.audit(a, b)
  assert r['models'] == 2 and r['geometry_at_x0'] == r['both_probs_ge_090'] == 1
  assert r['curb_evidence'] == 'unknown'
  np.savez(a, model_t20=[0., .06])
  with pytest.raises(ValueError, match='timestamps'):
    edges.audit(a, b)
