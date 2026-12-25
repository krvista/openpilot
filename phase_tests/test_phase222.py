from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import custom
from openpilot.selfdrive.car.steering_log import lkas_payload, publish_steering
from tools.i6nv3_bench import route_extract as rx


def controller():
  return NS(BASELINE_VM=object(), CAN=NS(ACAN=1), la_q=20, af_c=-15, pf_on=True, pf_hold=0.104, pf_gain=0.032)


@pytest.mark.parametrize('angle', [-8192, -123, 0, 567, 8191])
@pytest.mark.parametrize('active', [True, False])
def test_packet(angle, active):
  data = bytearray(32)
  data[9] = 0x2f if active else 0x1f
  data[10:12] = ((angle << 2) | 3).to_bytes(2, "little", signed=True)
  data[12] = 5 if active else 0
  cc = controller()
  msg = custom.CarStateSP.new_message()
  sends = [(272, bytes(32), 0), (272, data, 1)]
  before = bytes(data)
  publish_steering(msg, cc, lkas_payload(cc, sends))
  assert bytes(data) == before and msg.finalBusValid and msg.finalBusActive == active
  assert (msg.finalBusAngleDeg, msg.finalBusGain) == pytest.approx(rx.parse_lkas_alt(data)[:2])
  assert msg.pressFloorActive == active
  assert (msg.laneAvoidFirstAppliedDeg, msg.laneShareNetDeg, msg.pressFloorTarget, msg.pressFloorGain) == pytest.approx(
    (-1.5, 0.5, 0.104, 0.032) if active else (0, 0, 0, 0))


def test_no_packet_or_other_platform():
  cc = controller()
  assert lkas_payload(cc, [(272, b'', 1), (272, bytes(32), 2), (273, bytes(32), 1)]) is None
  assert lkas_payload(NS(), [(272, bytes(32), 1)]) is None
  msg = custom.CarStateSP.new_message()
  publish_steering(msg, cc, None)
  assert not msg.finalBusValid


def test_archive_timing_and_missing_packet():
  from phase_tests.test_phase205 import T0, ev
  events = []
  for i in range(4):
    t = T0 + 0.01 * i
    e, cs = ev(t, 'carState')
    cs.vEgo = 20.
    events.append(e)
    e, sp = ev(t + 0.0005, 'carStateSP')
    if i == 1:
      cc = controller()
      cc.pf_on = False
      publish_steering(sp, cc, bytes(9) + bytes([32, 40, 0, 8]) + bytes(19))
    events.append(e)
  d = rx.extract(events)
  assert d['sp_final_valid'].tolist() == [False, False, True, False]
  assert d['sp_final_deg'][2] == 1.0 and d['sp_share_net_deg'][2] == 0.5
  assert not d['sp_pf_active'][2] and d['sp_pf_target'][2] == pytest.approx(0.104)
  assert d['sp_pf_gain'][2] == pytest.approx(0.032)


def test_real_ioniq6_packer_and_press_release():
  from tools.i6nv3_bench import replay_cc as replay
  car = replay.load_e184().Car()
  on = floor = passive = 0
  for i in range(500):
    car.step(v=15., wheel=1., cmd=3., tq=420. if 200 <= i < 300 else 0., pressed=200 <= i < 300,
             mdps_angle_2=1., cruise_enabled=True, lat_active=i < 475, lane_prob_min=1.)
    msg = custom.CarStateSP.new_message()
    publish_steering(msg, car.cc, lkas_payload(car.cc, car.msgs))
    assert msg.finalBusValid
    active, angle, gain = replay.lkas_alt(car.msgs)
    assert msg.finalBusActive == active
    assert (msg.finalBusAngleDeg, msg.finalBusGain) == pytest.approx((angle, gain))
    on += active
    passive += not active
    floor += msg.pressFloorActive
  assert on and passive and floor
