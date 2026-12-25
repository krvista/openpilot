"""Recorded-model experiments and actual message diagnostics, Phases 224–227."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.car.steering_log import publish_steering, lkas_payload
from tools.i6nv3_bench.packet_audit import audit
from tools.i6nv3_bench.toll_replay import Recovery, geometry
from phase_tests.test_phase222 import controller
from phase_tests.test_phase223 import cd


def test_recovery_counts_models_not_controls():
  r = Recovery()
  good = [True, False, True, False, True, True, True, False, True]
  for k, (ok, expected) in enumerate(zip(good, [False]*4 + [True, True, False, False, False], strict=True)):
    for _ in range(5):
      assert r.update(k, ok) == expected


@pytest.mark.parametrize('width,off,valid,conflict', [
  (3.6, 0.6, True, False), (4.1, 0.1, True, False), (4.1, -0.6, True, True),
  (3.0, 0.7, True, True), (5., 0.8, False, True)])
def test_asymmetric_transition(width, off, valid, conflict):
  mf = NS(lane_min_p=.9, lane_preview=lambda d: (0., 0., off, 3.6, width), width_consistent=lambda d: True)
  assert geometry(cd, mf, 20.) == (valid, conflict)


def pair(t, counter):
  data = bytearray(32)
  data[2], data[9], data[12] = counter, 32, 8
  tx = log.Event.new_message(logMonoTime=t)
  frame = tx.init('sendcan', 1)[0]
  frame.address, frame.src, frame.dat = 272, 0, bytes(data)
  event = log.Event.new_message(logMonoTime=t + 9000000)
  sp = event.init('carStateSP')
  cc = controller()
  cc.pf_last_c, cc.pf_base_c, cc.pf_cap = -12, 10, 0.
  publish_steering(sp, cc, data)
  assert sp.pressFloorDeltaDeciDeg == -22 and sp.pressFloorCapped
  return tx, event


def test_reorder_wrap_missing_and_mismatch():
  a, b = pair(1, 255)
  c, d = pair(10000001, 0)
  result = audit([b, a, d, c])
  assert result['verified_counter'] == result['primary'] == result['capped'] == result['floor_angle_changed'] == 2
  assert audit([a, c, d])['unpaired_packets'] == 2
  assert audit([a, d])['counter_mismatch'] == 1
  b.carStateSP.finalBusGain = .9
  assert audit([a, b])['payload_mismatch'] == 1
  b.carStateSP.finalBusValid = False
  assert audit([a, b])['no_diagnostics'] == 1
  assert audit([a, b], bus=1)['unpaired_packets'] == 0


def test_packer_counter_and_state_roundtrip():
  from tools.i6nv3_bench import replay_cc
  car = replay_cc.load_e184().Car()
  records = []
  for i in range(550):
    hand = 200 <= i < 300
    car.step(v=15., wheel=1., cmd=3., tq=420. if hand else 0., pressed=hand, mdps_angle_2=1.,
             cruise_enabled=True, lat_active=i < 500, lane_prob_min=1.)
    data = lkas_payload(car.cc, car.msgs)
    tx = log.Event.new_message(logMonoTime=i * 10000000)
    f = tx.init('sendcan', 1)[0]
    f.address, f.src, f.dat = 272, 0, bytes(data)
    state = log.Event.new_message(logMonoTime=tx.logMonoTime + 9000000)
    publish_steering(state.init('carStateSP'), car.cc, data)
    records.extend((tx, state))
  counts = audit(log.Event.read_multiple_bytes(b''.join(e.to_bytes() for e in records)))
  assert counts['verified_counter'] == 550 and counts['primary'] > 0


@pytest.mark.parametrize('sign', [-1, 1])
def test_corner_offsets_and_exclusions(sign):
  import numpy as np
  from tools.i6nv3_bench.corner_response import events
  t = np.arange(401) * .01
  def angle(lag):
    return sign * np.clip(10. * (t - 1.5 - lag), 0., 10.)
  d = dict(T=t, cc_used=angle(0.), tx_step_angle=angle(.03), ang=angle(.25),
           tx_step_active=np.full(len(t), 2), tx_step_gain=np.ones(len(t)), v=np.full(len(t), 60.))
  for k in ('lb', 'rb', 'pressed', 'lcs', 'tq_s', 'lat'):
    d[k] = np.full(len(t), k == 'lat')
  result, = events(d)
  assert result['request_to_bus_ms'] == 30. and result['bus_to_wheel_ms'] == 220.
  d['pressed'][200] = True
  assert not list(events(d))
  d['pressed'][200] = False
  d['tx_step_active'][192] = -1
  assert not list(events(d))


def test_brief_crossing_is_not_entry():
  import numpy as np
  from tools.i6nv3_bench.corner_response import crossing
  t = np.arange(100) / 100.
  signal = np.zeros_like(t)
  signal[20:28] = 6.
  assert crossing(t, signal, 5.) is None
  signal[50:] = 6.
  assert crossing(t, signal, 5.) == pytest.approx(.49 + .01 * 5/6)


def test_release_configuration():
  assert cd.LANE_CHECK_INTERIOR
  assert not cd.CURVE_ONSET_INTERP  # §248 paired hand-frame regressions
