"""Regression tests for offline timing and step measurements."""
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest


@pytest.fixture()
def events(monkeypatch):
  monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools" / "i6nv3_bench"))
  import steering_events
  return steering_events


def msg(ns, kind, payload, valid=True):
  return NS(which=lambda: kind, logMonoTime=ns, valid=valid, **{kind: payload})


def tx(angle, gain=225):
  raw = bytearray(32)
  raw[10:12] = ((angle & 0x3FFF) << 2).to_bytes(2, "little")
  raw[12] = gain
  return NS(address=0x110, dat=bytes(raw), src=0)


def test_tx_is_discrete_and_causal(events):
  log = [msg(30, "sendcan", [tx(4)]), msg(10, "sendcan", [tx(1), tx(-2, 187)]),
         msg(20, "sendcan", [tx(0)], False)]
  data = events.extract_events(log)
  rows, age = events.sample_at(data["tx"], [9, 10, 15, 16, 20, 30], max_age_ns=5)
  np.testing.assert_array_equal(age, [-1, 0, 5, 6, 0, 0])
  np.testing.assert_array_equal(rows["valid"], [False, True, True, False, False, True])
  np.testing.assert_allclose(data["tx"]["angle"], [.1, -.2, 0, .4])
  np.testing.assert_allclose(rows["angle"][1:3], [-.2, -.2])
  np.testing.assert_allclose(rows["gain"][1:3], [.748, .748])
  no_future = events.extract_events(log[1:])
  past, _ = events.sample_at(no_future["tx"], [9, 10, 15, 16, 20], max_age_ns=5)
  np.testing.assert_array_equal(past, rows[:-1])


def test_empty_and_expiry(events):
  data = events.extract_events([])
  for records in data.values():
    rows, age = events.sample_at(records, [1, 2], max_age_ns=1)
    assert not rows["valid"].any()
    assert np.all(age == -1)
    with pytest.raises(ValueError):
      events.sample_at(records, [1], max_age_ns=-1)


def test_missing_model_lane_does_not_reuse_previous_frame(events):
  m = NS(frameId=41, action=NS(desiredCurvature=.001), laneLines=[NS(y=[v]) for v in (-4, -2, 2, 4)])
  n = NS(frameId=42, action=NS(desiredCurvature=.002), laneLines=[])
  data = events.extract_events([msg(10, "modelV2", m), msg(60, "modelV2", n),
                                msg(65, "controlsState", NS(lateralPlanMonoTime=10))])
  rows, _ = events.sample_at(data["model"], [10, 59, 60], max_age_ns=50)
  np.testing.assert_array_equal(rows["frame"], [41, 41, 42])
  np.testing.assert_allclose(rows["curvature"], [.001, .001, .002])
  np.testing.assert_allclose(rows["lane_l"], [-2, -2, np.nan])
  assert data["control"]["model_ns"][0] == 10


def test_bus_and_second_angle(events):
  raw = bytearray(24)
  raw[16:18] = (-13).to_bytes(2, "little", signed=True)
  bus = [NS(address=0xEA, src=i, dat=bytes(raw)) for i in (0, 1, 129)]
  e = events.extract_events([msg(7, "can", bus)])
  np.testing.assert_allclose(e["mdps"]["angle2"], [-1.3])
