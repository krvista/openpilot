import numpy as np
from cereal import car, log

from openpilot.selfdrive.controls.tests.test_curve_centering import make_model
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import (ADAPT_MAX, EDGE_SHIFT, AdaptiveOffset, CameraOffsetHelper,
                                                                  read_adaptive_shift, read_adaptive_shifts, write_adaptive_shift)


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

  def run(self, n, lat_accel=0., c=None, lat_active=True, lane_change=log.LaneChangeState.off, prob=0.9, width=3.2,
          edges=None, std=0.1):
    c = c or cs()
    for i in range(n):
      if i % 5 == 0:
        target = float(np.clip(self.h.camera_offset + self.h.adaptive_offset, -0.35, 0.35))
        self.h.actual_camera_offset = 0.9 * self.h.actual_camera_offset + 0.1 * target
        self.h.actual_base_offset = 0.9 * self.h.actual_base_offset + 0.1 * self.h.camera_offset
      shift = self.h.actual_camera_offset
      self.y += (self.bias - shift - self.y) * 0.05 / 1.5
      md = make_model(22., lat_accel, self.y + shift, width=width, prob=prob, lane_change=lane_change)
      if edges is not None:  # gaps from the lane lines to the road edges
        e = md.init('roadEdges', 2)
        e[0].y = [y - edges[0] for y in md.laneLines[1].y]
        e[1].y = [y + edges[1] for y in md.laneLines[2].y]
        md.roadEdgeStds = [0.1, std]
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

  def test_past_the_line_is_undone_from_a_smaller_error(self):
    for sign in (1, -1):
      lp = Loop(0.20 * sign, camera_offset=0.)
      lp.run(600)
      held = abs(lp.ao.offset)
      lp.bias = (held - 0.08) * sign  # the scene changes: the held shift now puts the car 8 cm past the line
      lp.run(600)
      assert abs(lp.ao.offset) < held - 0.03
      assert abs(lp.y) < 0.05

  def test_no_learning_against_a_press(self):
    for sign in (1, -1):  # the driver keeps pulling the car to one side, openpilot steering in between
      lp = Loop(-0.25 * sign, camera_offset=0.)
      pressed = cs(steeringPressed=True, steeringTorque=150. * sign)
      for _ in range(10):
        lp.run(20, c=pressed)
        lp.run(80)
      assert lp.ao.offset == 0.
      lp.run(800)  # and learns again once the driver has left the wheel alone
      assert lp.ao.offset * sign < -0.1

  def test_press_does_not_stop_learning_toward_it(self):
    lp = Loop(0.25, camera_offset=0.)
    lp.run(20, c=cs(steeringPressed=True, steeringTorque=150.))
    lp.run(160)
    assert lp.ao.offset > 0.05
    lp = Loop(-0.25, camera_offset=0.)  # a shift to the right, then the bias goes: unlearned in spite of a press right
    lp.run(600)
    held = lp.ao.offset
    lp.bias = 0.
    lp.run(10, c=cs(steeringPressed=True, steeringTorque=-150.))
    lp.run(180)
    assert held < -0.1 and lp.ao.offset > held + 0.05

  def test_press_against_the_shift_lets_go_of_it(self):
    for sign in (1, -1):
      for toward in (True, False):
        lp = Loop(0.25 * sign, camera_offset=0.)
        lp.run(600)
        held = abs(lp.ao.offset)
        lp.run(40, c=cs(steeringPressed=True, steeringTorque=150. * (sign if toward else -sign)))
        assert held > 0.2
        assert abs(lp.ao.offset) > held - 0.01 if toward else abs(lp.ao.offset) < 0.2 * held

  def test_near_right_edge_keeps_a_little_left(self):
    lp = Loop(0., camera_offset=0.)
    lp.run(1200, c=cs(v=16.), edges=(4., 0.5))
    assert abs(lp.y + EDGE_SHIFT) < 0.02
    assert abs(lp.ao.offset) < 0.01  # not learned as an error, neither now ...
    lp.run(600, c=cs(v=16.), edges=(4., 3.))
    assert abs(lp.y) < 0.02 and abs(lp.ao.offset) < 0.01  # ... nor once the edge is far again

  def test_near_right_edge_with_a_learned_bias(self):
    for bias in (0.2, -0.2):
      lp = Loop(bias, camera_offset=0.)
      lp.run(1600, c=cs(v=16.), edges=(4., 0.5))
      assert abs(lp.y + EDGE_SHIFT) < 0.05, bias
    lp = Loop(0.5, camera_offset=0.)  # both together stay within the learned part's limit
    assert lp.run(1600, c=cs(v=16.), edges=(4., 0.5)) <= ADAPT_MAX + 1e-6

  def test_near_right_edge_adds_nothing_to_a_car_already_left(self):
    lp = Loop(-0.09, camera_offset=0.)  # inside the learning deadband
    lp.run(1200, c=cs(v=16.), edges=(4., 0.5))
    assert -EDGE_SHIFT - 0.02 < lp.y < -0.1

  def test_near_right_edge_keeps_the_left_margin(self):
    lp = Loop(0., camera_offset=0.)
    lp.run(1200, c=cs(v=16.), edges=(4., 0.5), width=2.9)  # 0.48 m on each side of the car: room for 0.08 m
    assert -0.09 < lp.y < -0.06
    lp = Loop(0., camera_offset=0.)
    lp.run(600, c=cs(v=16.), edges=(4., 0.5))
    lp.y = -0.30  # blown to 0.33 m from the left line: let go faster than the shift came
    before = lp.ao.edge
    lp.run(10, c=cs(v=16.), edges=(4., 0.5))
    assert lp.ao.edge < 0.65 * before

  def test_near_right_edge_conditions(self):
    near = {'c': cs(v=16.), 'edges': (4., 0.5)}
    for kw in ({'edges': None}, {'edges': (4., 1.5)}, {'edges': (0.6, 0.5)}, {'c': cs(v=22.)}, {'width': 2.7}, {'std': 0.9},
               {'std': float('nan')}, {'c': cs(v=16., leftBlindspot=True)}, {'c': cs(v=16., leftBlinker=True)}, {'prob': 0.4},
               {'lat_accel': 1.}, {'lat_active': False}, {'lane_change': log.LaneChangeState.laneChangeStarting}):
      assert abs(Loop(0., camera_offset=0.).run(600, **{**near, **kw})) < 0.01, kw
    lp = Loop(0., camera_offset=0.)
    lp.run(600, **near)
    lp.run(10, **{**near, 'c': cs(v=16., steeringPressed=True, steeringTorque=-150.)})
    assert lp.run(100, **near) < 0.01  # the driver wants to be further right
    lp = Loop(0., camera_offset=0.)
    lp.run(600, **near)
    before = lp.run(1, **near)
    assert abs(lp.run(60, **{**near, 'c': cs(v=16., steeringPressed=True, steeringTorque=150.)}) - before) < 0.01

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
    write_adaptive_shift(0.2, path, edge=0.08)
    assert read_adaptive_shifts(path) == (0.2, 0.08)
    write_adaptive_shift(0.2, path, edge=0.5)
    assert read_adaptive_shifts(path) == (0.2, 0.)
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
  monkeypatch.setattr(H, "write_adaptive_shift", lambda shift, edge=0.: ok[0])
  ao = AdaptiveOffset()
  ao.publish(0.1)
  assert ao.written is None
  ok[0] = True
  ao.publish(0.1)
  assert ao.written == (0.1, 0.)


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
  for bad in ('broken', 'null', '{}', '{"version":2,"base":0,"shift":NaN}', '{"version":2,"base":0,"shift":0.29}',
              '{"version":1,"base":0,"shift":0.2}'):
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
    assert params.value == stored  # missing is read as zero without racing a sunnylink restore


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


def test_reject_small_opposite_or_unsupported_restore(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  for sign in (-1., 1.):
    for saved, fresh in [(0.075, -0.02), (0.09, 0.), (0.18, 0.09), (0.14, 0.65)]:
      assert save_offset(path, 0., saved * sign)
      lp = Loop(fresh * sign, 0., AdaptiveOffset(state_path=path))
      assert lp.run(1) == 0.
      assert lp.ao.memory.pending is None  # don't retry on each frame


def test_invalid_curvature_does_not_poison_warp_or_learning(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.2)
  ao = AdaptiveOffset(state_path=path)
  md = make_model(22., 0., 0.2)
  md.action.desiredCurvature = float('nan')
  assert ao.update(md, cs(), True) == 0.
  assert ao.memory.pending == 0.2
  good = make_model(22., 0., 0.2)
  assert ao.update(good, cs(), True) == 0.2
  assert np.isfinite(ao.update(good, cs(), True, applied=float('nan')))
  assert np.isfinite(ao.bias) and np.isfinite(ao.seen)
  assert np.isfinite(ao.update(md, cs(), True))
  assert np.isfinite(ao.update(good, cs(), True))


def test_no_restore_or_save_during_column_torque(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.15)
  ao = AdaptiveOffset(state_path=path)
  lp = Loop(0.15, 0., ao)
  assert lp.run(40, c=cs(steeringTorque=-85)) == 0.
  assert lp.run(1, c=cs(steeringTorque=15)) == 0.15
  ao = AdaptiveOffset(state_path=str(tmp_path / 'second.json'))
  Loop(0., 0., ao).run(40, c=cs(steeringTorque=50))
  assert ao.memory.write is None


def test_write_failure_leaves_previous_file_and_no_scratch(tmp_path, monkeypatch):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = tmp_path / 'offset.json'
  assert save_offset(str(path), 0., 0.1)
  original = path.read_bytes()

  def fail(_):
    raise OSError('No space left')

  monkeypatch.setattr('os.fsync', fail)
  assert not save_offset(str(path), 0., 0.2)
  assert path.read_bytes() == original
  assert list(tmp_path.iterdir()) == [path]


def test_malformed_cache_not_used_on_startup(tmp_path):
  path = tmp_path / 'offset.json'
  for bad in ('{"version":true,"base":0,"shift":0.2}', '{"version":2,"base":false,"shift":0.2}', '[' * 2000 + ']' * 2000):
    path.write_text(bad)
    assert AdaptiveOffset(state_path=str(path)).memory.pending is None


def test_single_misleading_frame_does_not_lock_in_previous_shift(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.075)
  ao = AdaptiveOffset(state_path=path)
  lp = Loop(0., 0., ao)
  lp.h.adaptive_offset = ao.update(make_model(22., 0., 0.075), cs(), True)
  assert lp.h.adaptive_offset == 0.075  # first frame, no warm-up
  assert lp.run(20) == 0.
  lp.run(300)
  assert abs(lp.road_error) < 0.005
  ao.memory.writer.shutdown()


def test_refresh_clears_pending_target_before_next_warp(tmp_path, monkeypatch):
  import openpilot.sunnypilot.modeld_v2.camera_offset_helper as h
  ao = AdaptiveOffset(state_path=str(tmp_path / 'offset.json'))
  helper = CameraOffsetHelper()
  helper.adaptive_offset = ao.offset = 0.2
  monkeypatch.setattr(h, 'read_adaptive_enabled', lambda params: True)
  helper.refresh_settings({'CameraOffset': 0.01}, ao)
  assert helper.camera_offset == ao.camera_offset == 0.01
  assert helper.adaptive_offset == ao.offset == 0.
  helper.adaptive_offset = ao.offset = 0.12
  monkeypatch.setattr(h, 'read_adaptive_enabled', lambda params: False)
  helper.refresh_settings({'CameraOffset': 0.01}, ao)
  assert not ao.enabled and helper.adaptive_offset == 0.


def test_restore_waits_for_calibration_and_publishes_only_applied_shift(tmp_path, monkeypatch):
  from types import SimpleNamespace
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset

  class Services(dict):
    def all_alive(self, services):
      return self.fresh or 'liveCalibration' not in services

    def all_valid(self, services):
      return True

  path = str(tmp_path / 'offset.json')
  assert save_offset(path, 0., 0.18)
  ao = AdaptiveOffset(state_path=path)
  published = []
  monkeypatch.setattr(ao, 'publish', published.append)
  helper = CameraOffsetHelper()
  sm = Services(carState=cs(canValid=True), carControl=SimpleNamespace(latActive=True),
                liveCalibration=log.LiveCalibrationData.new_message())
  msg = SimpleNamespace(valid=True, modelV2=make_model(22., 0., 0.18))
  sm.fresh = True
  helper.update_adaptive(ao, msg, sm)
  assert helper.adaptive_offset == 0.
  sm['liveCalibration'].calStatus = log.LiveCalibrationData.Status.calibrated
  sm.fresh = False
  helper.update_adaptive(ao, msg, sm)
  assert helper.adaptive_offset == 0.
  sm.fresh = True
  helper.update_adaptive(ao, msg, sm)
  assert helper.adaptive_offset == 0.18
  assert published == [0., 0., 0.]
  assert len(helper.trace.rows) == 3
  assert dict(zip(helper.trace.columns.split(), helper.trace.rows[-1], strict=True))['restore'] == 'checking'
  msg.modelV2 = make_model(22., 0., -0.5)
  helper.update_adaptive(ao, msg, sm)
  recorded = dict(zip(helper.trace.columns.split(), helper.trace.rows[-1], strict=True))
  assert recorded['reassociated'] and recorded['restore'] == 'interrupted'


def test_writer_failure_can_retry_without_blocking_model(tmp_path, monkeypatch):
  from openpilot.sunnypilot.modeld_v2 import camera_offset_helper as h
  path = str(tmp_path / 'offset.json')
  original = h.save_offset

  def broken_writer(*args):
    raise OSError('disk unavailable')

  monkeypatch.setattr(h, 'save_offset', broken_writer)
  mem = h.OffsetMemory(path, 0.)
  for _ in range(h.SETTLE_FRAMES):
    mem.observe(0.12, True)
  assert isinstance(mem.write.exception(timeout=2), OSError)
  assert mem.saved is None
  monkeypatch.setattr(h, 'save_offset', original)
  for _ in range(h.SETTLE_FRAMES):
    mem.observe(0.12, True)
  mem.writer.shutdown()
  mem.observe(0.12, True)
  assert mem.saved == h.OffsetMemory(path, 0.).pending == 0.12


def test_interrupted_restore_cannot_hold_unconfirmed_shift(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import save_offset
  path = str(tmp_path / 'offset.json')
  for gate in ({'prob': 0.3}, {'c': cs(steeringTorque=41)}, {'c': cs(leftBlindspot=True)}, {'lat_active': False}):
    assert save_offset(path, 0., 0.075)
    lp = Loop(0.075, 0., AdaptiveOffset(state_path=path))
    assert lp.run(1) == 0.075
    assert lp.run(1, **gate) == 0.
    lp.bias = lp.y = 0.
    assert lp.run(40) == 0.
    assert lp.ao.memory.pending is None
    lp.ao.memory.writer.shutdown()


def test_old_write_cannot_mark_new_base_as_saved(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import SETTLE_FRAMES
  path = str(tmp_path / 'offset.json')
  ao = AdaptiveOffset(state_path=path)
  mem = ao.memory
  for _ in range(SETTLE_FRAMES):
    mem.observe(0.12, True)
  ao.set_base(0.01)
  assert mem.write.result(timeout=2)
  mem.observe(0.12, False)
  assert mem.saved is None
  assert AdaptiveOffset(state_path=path, camera_offset=0.01).memory.pending is None
  for _ in range(SETTLE_FRAMES):
    mem.observe(0.12, True)
  mem.writer.shutdown()
  assert AdaptiveOffset(state_path=path, camera_offset=0.01).memory.pending == 0.12


def test_saved_offset_requires_small_absolute_residual_in_same_window(tmp_path):
  from openpilot.sunnypilot.modeld_v2.camera_offset_helper import OffsetMemory, SETTLE_FRAMES
  path = str(tmp_path / 'offset.json')
  mem = OffsetMemory(path, 0.)
  for i in range(2 * SETTLE_FRAMES):
    mem.observe(0.12, True, (-1)**i * 0.09)
  assert mem.write is None
  for residual in [0., float('nan')]:
    mem.observe(0.12, bool(residual), residual)
    assert not mem.errors
    for _ in range(SETTLE_FRAMES - 1):
      mem.observe(0.12, True, 0.05)
    assert mem.write is None
  mem.observe(0.12, True, 0.05)
  mem.writer.shutdown()
  assert mem.write.result()
  restored = OffsetMemory(path, 0.)
  assert restored.restore(0.12) == 0.12
  assert restored.restore_status == 'checking'
  for _ in range(SETTLE_FRAMES):
    assert restored.restore(0.12) is None
  assert restored.restore_status == 'confirmed'
