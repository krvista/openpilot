import numpy as np
from cereal import car, log

from openpilot.selfdrive.controls.tests.test_curve_centering import make_model
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import (ADAPT_MAX, AdaptiveOffset, CameraOffsetHelper,
                                                                  read_adaptive_shift, write_adaptive_shift)


def cs(v=22., **kw):
  return car.CarState.new_message(vEgo=v, **kw)


class Loop:
  """modeld + car: the model holds its own line `bias` m right of centre in the frame it sees (shifted by the applied
  offset); the car follows the plan with a 1.5 s lag; CameraOffsetHelper smooths at liveCalibration's 4 Hz."""
  def __init__(self, bias, camera_offset=0.07, ao=None):
    self.ao = ao or AdaptiveOffset()
    self.h = CameraOffsetHelper()
    self.h.camera_offset = self.h.actual_camera_offset = self.h.actual_base_offset = camera_offset
    self.bias, self.c = bias, camera_offset
    self.y = bias - camera_offset  # road frame, + = right of the lane centre

  def run(self, n, lat_accel=0., c=None, lat_active=True, lane_change=log.LaneChangeState.off, prob=0.9, width=3.2):
    c = c or cs()
    for i in range(n):
      if i % 5 == 0:
        target = float(np.clip(self.h.camera_offset + self.h.adaptive_offset, -0.35, 0.35))
        self.h.actual_camera_offset = 0.9 * self.h.actual_camera_offset + 0.1 * target
        self.h.actual_base_offset = 0.9 * self.h.actual_base_offset + 0.1 * self.h.camera_offset
      shift = self.h.actual_camera_offset
      self.y += (self.bias - shift - self.y) * 0.05 / 1.5
      md = make_model(22., lat_accel, self.y + shift, width=width, prob=prob, lane_change=lane_change)
      self.h.adaptive_offset = self.ao.update(md, c, lat_active, self.h.applied_adaptive())
    return self.h.adaptive_offset

  @property
  def road_error(self):  # from the line CameraOffset asks for
    return self.y + self.c


class TestAdaptiveOffset:
  def test_centred_learns_nothing(self):
    lp = Loop(0.05)
    assert lp.run(1200) == 0.

  def test_car_right_ends_on_the_camera_offset_line(self):
    # the model frame keeps showing the model's own bias, the road-frame error closes (no deadband left over)
    lp = Loop(0.20)
    lp.run(600)  # 30 s
    assert abs(lp.road_error) < 0.04
    assert 0.15 < lp.ao.offset < 0.22

  def test_no_overshoot(self):
    lp = Loop(0.14)
    worst = 0.
    for _ in range(60):
      lp.run(20)
      worst = min(worst, lp.road_error)
    assert worst > -0.02

  def test_car_left_shifts_right_and_is_capped(self):
    lp = Loop(-0.6)
    assert -ADAPT_MAX - 1e-6 <= lp.run(1200) < -ADAPT_MAX + 0.01

  def test_needs_persistence(self):
    lp = Loop(0.25)
    assert abs(lp.run(20)) < 0.01  # 1 s is not enough

  def test_held_through_gates_and_faded_in_curves(self):
    lp = Loop(0.20)
    lp.run(600)
    learned = lp.ao.offset
    for kw, lat_accel in (({'leftBlinker': True}, 0.), ({'steeringPressed': True}, 0.), ({'v': 8.}, 0.), ({}, 1.0)):
      lp.run(300, lat_accel=lat_accel, c=cs(**kw))
      assert abs(lp.ao.offset - learned) < 0.02, kw
    assert lp.run(1, lat_accel=1.0) == 0.  # applied shift fully faded in a 1 m/s^2 curve
    assert abs(lp.run(1, lat_accel=0.) - learned) < 0.02  # back without relearning

  def test_dropped_after_lane_change_or_lateral_off(self):
    for kw in ({'lane_change': log.LaneChangeState.laneChangeStarting}, {'lat_active': False}):
      lp = Loop(0.20)
      lp.run(600)
      assert lp.ao.offset > 0.12
      lp.run(300, **kw)  # 15 s
      assert abs(lp.ao.offset) < 0.01, kw

  def test_never_toward_a_car_alongside(self):
    assert Loop(0.25).run(600, c=cs(leftBlindspot=True)) == 0.
    lp = Loop(0.25)
    lp.run(600)
    assert lp.ao.offset > 0.15
    lp.run(100, c=cs(leftBlindspot=True))  # 5 s
    assert lp.ao.offset < 0.01
    assert Loop(0.25).run(600, c=cs(rightBlindspot=True)) > 0.1

  def test_lane_reassociation_starts_over(self):
    ao = AdaptiveOffset()
    for _ in range(600):
      ao.update(make_model(22., 0.0, -0.3), cs(), True, 0.)
    ao.update(make_model(22., 0.0, 1.4), cs(), True, 0.)  # raw offset jumps 1.7 m
    assert abs(ao.bias) < 0.15 and not ao.learning

  def test_bad_lanes(self):
    assert Loop(0.25).run(600, prob=0.3) == 0.
    ao = AdaptiveOffset()
    assert ao.update(log.ModelDataV2.new_message(), cs(), True, 0.) == 0.

  def test_disabled(self):
    assert Loop(0.25, ao=AdaptiveOffset(enabled=False)).run(600) == 0.

  def test_helper_splits_the_applied_shift(self):
    h = CameraOffsetHelper()
    h.camera_offset, h.adaptive_offset = 0.30, 0.20
    for _ in range(100):
      target = float(np.clip(h.camera_offset + h.adaptive_offset, -0.35, 0.35))
      h.actual_camera_offset = 0.9 * h.actual_camera_offset + 0.1 * target
      h.actual_base_offset = 0.9 * h.actual_base_offset + 0.1 * h.camera_offset
    assert abs(h.applied_adaptive() - 0.05) < 1e-3  # clipped at 0.35 total: only 0.05 of the 0.20 is in the image

  def test_shared_shift(self, tmp_path):
    path = str(tmp_path / "shift")
    assert read_adaptive_shift(path) == 0.
    write_adaptive_shift(-0.123, path)
    assert abs(read_adaptive_shift(path) + 0.123) < 1e-4
    write_adaptive_shift(3.0, path)
    assert read_adaptive_shift(path) == 0.  # out of range


def test_no_unlearning_after_curves():
  lp = Loop(0.25)
  lp.run(800)
  learned = lp.ao.offset
  for _ in range(3):
    lp.run(400, lat_accel=0.8)  # 20 s curve: the shift fades out, the car goes back to the model's line
    lp.run(400)
    assert lp.ao.offset > learned - 0.01
  assert abs(lp.road_error) < 0.05


def test_stays_within_the_total_clip():
  lp = Loop(0.30, camera_offset=0.25)
  lp.ao.camera_offset = 0.25
  lp.run(1200)
  assert lp.ao.offset <= 0.10 + 1e-6  # 0.35 total: no wind-up past what reaches the image


def test_learns_in_narrow_lanes():
  # 2.5-2.7 m lanes are learned like wider ones (the model's bias is there as well); narrower ones only hold
  lp = Loop(0.20)
  lp.run(600, width=2.55)
  assert abs(lp.road_error) < 0.04
  held = lp.ao.offset
  lp.run(300, width=2.4)
  assert abs(lp.ao.offset - held) < 0.02


def test_cap_fits_the_total_clip_with_seven_cm_base():
  lp = Loop(0.60)
  lp.ao.camera_offset = 0.07
  assert abs(lp.run(1500) - ADAPT_MAX) < 0.01
  assert ADAPT_MAX + 0.07 <= 0.35 + 1e-9


def test_publish_retries_after_a_failed_write(monkeypatch):
  import openpilot.sunnypilot.modeld_v2.camera_offset_helper as H
  ok = [False]
  monkeypatch.setattr(H, "write_adaptive_shift", lambda shift: ok[0])
  ao = AdaptiveOffset()
  ao.publish(0.1)
  assert ao.written is None
  ok[0] = True
  ao.publish(0.1)
  assert ao.written == 0.1


def test_saved_shift_survives_parking_and_relearns(tmp_path):
  path = str(tmp_path / 'offset.json')
  for bias in (0.20, -0.20):
    first = Loop(bias, 0., AdaptiveOffset(state_path=path))
    first.run(900)
    first.ao.memory.writer.shutdown()
    saved = first.ao.offset
    assert abs(bias - saved) < 0.04
    second = Loop(bias, 0., AdaptiveOffset(state_path=path))
    assert second.ao.memory.pending == saved
    assert second.run(600, lat_active=False) == 0.
    assert second.run(100, lat_accel=1.) == 0.
    assert second.run(100, prob=0.3) == 0.
    assert second.run(100, c=cs(steeringPressed=True)) == 0.
    assert second.run(100, c=cs(leftBlindspot=True, rightBlindspot=True)) == 0.
    assert second.run(1) == saved
    assert second.h.applied_adaptive() == 0.  # restore goes through the normal image filter
    second.run(600)
    assert abs(second.road_error) < 0.04
    second.bias = -bias
    second.run(1000)
    assert abs(second.road_error) < 0.04
    second.ao.memory.writer.shutdown()
    assert AdaptiveOffset(state_path=path).memory.pending == second.ao.offset


def test_no_save_before_settling_or_during_gates(tmp_path):
  path = tmp_path / 'offset.json'
  lp = Loop(0., 0., AdaptiveOffset(state_path=str(path)))
  for kw in ({'lat_active': False}, {'lat_accel': 1.}, {'c': cs(rightBlindspot=True)}, {'c': cs(leftBlinker=True)},
             {'lane_change': log.LaneChangeState.laneChangeStarting}, {'prob': 0.2}):
    lp.run(19)
    lp.run(1, **kw)
  assert lp.ao.memory.write is None
  lp.run(20)
  lp.ao.memory.writer.shutdown()
  assert path.exists()
  lp.run(300)  # unchanged settled shift must not schedule more writes
  assert lp.ao.memory.write is None


def test_restore_rejects_bad_state_and_changed_settings(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = tmp_path / 'offset.json'
  for bad in ('broken', 'null', '{}', '{"version":1,"base":0,"shift":NaN}', '{"version":1,"base":0,"shift":0.29}',
              '{"version":2,"base":0,"shift":0.2}'):
    path.write_text(bad)
    assert AdaptiveOffset(state_path=str(path)).memory.pending is None
  assert save_offset(str(path), 0.20, 0.22)
  assert AdaptiveOffset(state_path=str(path), camera_offset=0.20).memory.pending is None
  assert save_offset(str(path), 0., 0.16)
  assert AdaptiveOffset(state_path=str(path), camera_offset=0.01).memory.pending is None
  ao = AdaptiveOffset(state_path=str(path))
  ao.set_base(0.01)
  assert ao.memory.pending is None and ao.offset == 0.


def test_restore_once_only_with_matching_evidence(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.2)
  ao = AdaptiveOffset(state_path=path)
  for _ in range(50):
    assert ao.update(make_model(22., 0., 0.2), cs(), True, valid=False) == 0.
  assert ao.memory.pending == 0.2
  lp = Loop(-0.18, 0., ao)
  assert lp.run(1) == 0.
  assert ao.memory.pending is None
  lp.run(700)
  assert lp.ao.offset < -0.13
  ao.memory.writer.shutdown()


def test_no_prebuilt_default_or_overwrite_of_user_setting():
  from openpilot.selfdrive.controls.lib.curve_centering import read_camera_offset

  class Params:
    value = None

    def get(self, key, return_default=False):
      return 0.07 if self.value is None and return_default else self.value

    def put(self, key, value):
      self.value = value

  params = Params()
  h = CameraOffsetHelper()
  for stored in (None, 0., 0.01, -0.12):
    params.value = stored
    assert read_camera_offset(params) == (stored or 0.)
    h.load_offset(params)
    assert h.camera_offset == (stored or 0.)
    assert params.value == (stored or 0.)


def test_saved_tunnel_shift_rejected_on_centred_road(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.25)
  ao = AdaptiveOffset(state_path=path)
  assert Loop(0.02, 0., ao).run(1) == 0.
  assert ao.memory.pending is None


def test_offset_storage_only_on_wk2_hardware(monkeypatch):
  from openpilot.system import hardware
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import adaptive_state_path, STATE_PATH
  wk2 = 'JEEP_GRAND_CHEROKEE_2019'
  monkeypatch.delenv('REPLAY', raising=False)
  monkeypatch.delenv('SIMULATION', raising=False)
  monkeypatch.setattr(hardware, 'PC', False)
  assert adaptive_state_path(wk2, False) == STATE_PATH
  assert adaptive_state_path(wk2, True) is None
  assert adaptive_state_path('OTHER', False) is None
  monkeypatch.setenv('REPLAY', '1')
  assert adaptive_state_path(wk2, False) is None
