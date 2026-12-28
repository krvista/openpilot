import numpy as np

from cereal import car, log
from openpilot.selfdrive.controls.lib.curve_centering import CurveCentering, DRIVER_LINE_MAX, MAX_LAT_ACCEL, PARAM, TOGGLE_DIR, read_camera_offset, read_enabled
from openpilot.selfdrive.modeld.constants import ModelConstants


def make_model(v, lat_accel, offset, width=3.2, prob=0.9, lane_change=log.LaneChangeState.off, car_offset=None):
  """Constant-curvature road; the car sits `car_offset` (default `offset`) m right of the lane centre and
  the planned path runs `offset` m right of it."""
  car_offset = offset if car_offset is None else car_offset
  curv = lat_accel / v ** 2
  md = log.ModelDataV2.new_message()
  md.action.desiredCurvature = curv
  md.meta.laneChangeState = lane_change
  x = np.array(ModelConstants.X_IDXS)
  lines = md.init('laneLines', 4)
  for i, y0 in enumerate([-1.5 * width, -width / 2, width / 2, 1.5 * width]):
    lines[i].x = x.tolist()
    lines[i].y = (y0 - car_offset + curv * x ** 2 / 2).tolist()
  md.laneLineProbs = [prob] * 4
  px = v * np.array(ModelConstants.T_IDXS)
  md.position.x = px.tolist()
  md.position.y = (offset - car_offset + curv * px ** 2 / 2).tolist()
  return md


def make_cs(v, left_bsm=False, right_bsm=False, blinker=False):
  return car.CarState.new_message(vEgo=v, leftBlindspot=left_bsm, rightBlindspot=right_bsm, leftBlinker=blinker)


def settle(cc, md, cs, lat_active=True):
  k = 0.
  for i in range(500):
    k = cc.update(lat_active, md, i % 5 == 0, cs)
  return k * cs.vEgo ** 2


class TestCurveCentering:
  def test_straight_untouched(self):
    assert settle(CurveCentering(), make_model(25., 0.1, 0.3), make_cs(25.)) == 0.

  def test_right_curve_inside_pushes_left(self):
    cc = CurveCentering()
    out = settle(cc, make_model(25., 1.2, 0.3), make_cs(25.))
    assert abs(cc.inside - 0.3) < 0.02
    assert -MAX_LAT_ACCEL <= out < -0.2

  def test_left_curve_inside_pushes_right(self):
    assert 0.2 < settle(CurveCentering(), make_model(25., -1.2, -0.3), make_cs(25.)) <= MAX_LAT_ACCEL

  def test_outside_or_centred_untouched(self):
    assert settle(CurveCentering(), make_model(25., 1.2, -0.3), make_cs(25.)) == 0.
    assert settle(CurveCentering(), make_model(25., 1.2, 0.005), make_cs(25.)) == 0.

  def test_bsm_on_inside_aims_outward_of_centre(self):
    md = make_model(25., 1.0, 0.0)
    assert settle(CurveCentering(), md, make_cs(25.)) == 0.
    assert settle(CurveCentering(), md, make_cs(25., right_bsm=True)) < -0.05
    assert settle(CurveCentering(), md, make_cs(25., left_bsm=True)) == 0.
    assert settle(CurveCentering(), md, make_cs(25., left_bsm=True, right_bsm=True)) == 0.

  def test_bsm_on_outside_no_push(self):
    # right curve, car inside, but a car alongside on the outside (left): keep the model's line
    md = make_model(25., 1.2, 0.3)
    assert settle(CurveCentering(), md, make_cs(25.)) < -0.2
    assert settle(CurveCentering(), md, make_cs(25., left_bsm=True)) == 0.
    assert settle(CurveCentering(), md, make_cs(25., left_bsm=True, right_bsm=True)) == 0.

  def test_gates(self):
    for md, cs in [(make_model(25., 1.2, 0.3, prob=0.4), make_cs(25.)),
                   (make_model(25., 1.2, 0.3, width=5.0), make_cs(25.)),
                   (make_model(25., 1.2, 0.3, lane_change=log.LaneChangeState.laneChangeStarting), make_cs(25.)),
                   (make_model(25., 1.2, 0.3), make_cs(25., blinker=True)),
                   (make_model(10., 1.2, 0.3), make_cs(10.))]:
      assert settle(CurveCentering(), md, cs) == 0.
    assert settle(CurveCentering(), make_model(25., 1.2, 0.3), make_cs(25.), lat_active=False) == 0.
    assert settle(CurveCentering(enabled=False), make_model(25., 1.2, 0.3), make_cs(25.)) == 0.

  def test_bounded_by_model_lat_accel(self):
    # far inside on a gentle curve: limited to half of the model's own 0.5 m/s^2
    out = settle(CurveCentering(), make_model(25., 0.5, 1.0), make_cs(25.))
    assert -0.25 - 1e-3 < out < -0.24

  def test_smooth(self):
    cc = CurveCentering()
    md, cs = make_model(25., 1.2, 0.5), make_cs(25.)
    prev = 0.
    for i in range(300):
      out = cc.update(True, md, i % 5 == 0, cs) * 25. ** 2
      assert abs(out - prev) < 0.01  # per 10 ms
      prev = out

  def test_malformed_model_returns_zero(self):
    md = make_model(25., 1.2, 0.3)
    md.position.x = []
    assert settle(CurveCentering(), md, make_cs(25.)) == 0.

  def test_toggle_read_without_params_key(self, tmp_path):
    class PrebuiltParams:  # prebuilt params library: the key is unknown, only the path lookup works
      def get_param_path(self, key=""):
        return str(tmp_path / key)
      def get_bool(self, key, block=False):
        raise Exception(f"UnknownKeyName {key}")
    p = PrebuiltParams()
    assert read_enabled(p)
    (tmp_path / PARAM).write_text("0")
    assert not read_enabled(p)
    (tmp_path / PARAM).write_text("1")
    assert read_enabled(p)

  def test_toggle_survives_params_clear(self, tmp_path):
    # Params.clearAll deletes unknown keys from the params directory: the switch also lives next to it
    d = tmp_path / "params" / "d"
    d.mkdir(parents=True)
    class P:
      def get_param_path(self, key=""):
        return str(d / key)
    assert read_enabled(P())
    (tmp_path / "params" / TOGGLE_DIR).mkdir()
    (tmp_path / "params" / TOGGLE_DIR / PARAM).write_text("0")
    assert not read_enabled(P())
    (d / PARAM).write_text("1")  # the persistent switch wins over a stale params-directory file
    assert not read_enabled(P())

  def test_inside_allowance_does_not_follow_camera_offset(self):
    # CameraOffset moves the straight-road line only: the same plan in the model frame gets the same correction.
    # 0.05 m inside is past the 0.01 m allowance with or without the shift (it used to be left alone at 0.00).
    for lat_accel, offset in ((1.2, 0.05), (-1.2, -0.05), (1.2, 0.15), (-1.0, -0.3)):
      ref = settle(CurveCentering(), make_model(25., lat_accel, offset), make_cs(25.))
      assert ref * lat_accel < 0.
      for co in (0.07, 0.12, -0.05):
        assert settle(CurveCentering(camera_offset=co), make_model(25., lat_accel, offset), make_cs(25.)) == ref, (lat_accel, co)
      cc = CurveCentering()
      cc.set_camera_offset(0.07)
      assert settle(cc, make_model(25., lat_accel, offset), make_cs(25.)) == ref
    # never pushes past the centre
    assert settle(CurveCentering(camera_offset=0.07), make_model(25., 1.2, -0.01), make_cs(25.)) == 0.
    assert settle(CurveCentering(camera_offset=0.12), make_model(25., 1.2, 0.01), make_cs(25.)) == 0.

  def test_camera_offset_keeps_bsm_margin_in_road_frame(self):
    # left curve, car alongside on the inside (left): aim 0.10 m right of the road centre = 0.17 m right of the
    # shifted one, so the push is stronger than without the shift
    md = make_model(25., -1.0, -0.02)  # small enough that neither result reaches MAX_LAT_ACCEL
    out0 = settle(CurveCentering(), md, make_cs(25., left_bsm=True))
    assert settle(CurveCentering(camera_offset=0.07), md, make_cs(25., left_bsm=True)) > out0 > 0.
    # right curve, car alongside on the right: aim 0.10 m left of the road centre = 0.03 m left of the shifted one
    assert settle(CurveCentering(camera_offset=0.07), make_model(25., 1.0, -0.05), make_cs(25., right_bsm=True)) == 0.
    assert settle(CurveCentering(camera_offset=0.07), make_model(25., 1.0, 0.0), make_cs(25., right_bsm=True)) < 0.

  def test_read_camera_offset(self):
    class P:
      def __init__(self, v):
        self.v = v
      def get(self, key, block=False, return_default=False):
        if isinstance(self.v, Exception):
          raise self.v
        return self.v
    assert read_camera_offset(P(0.07)) == 0.07
    assert read_camera_offset(P(b"0.04")) == 0.04
    assert read_camera_offset(P(Exception("UnknownKeyName"))) == 0.0
    # out of range (older sunnypilot stored whole centimetres) or not a number: none, as modeld does
    for bad in (4.0, -35.0, float('nan'), float('inf')):
      assert read_camera_offset(P(bad)) == 0.0
    assert read_camera_offset(P(-0.35)) == -0.35

  def test_curve_entry_plan_inside_car_centred(self):
    # turn-in: the plan is already inside but the car is still centred -> leave the turn-in alone
    assert settle(CurveCentering(), make_model(25., 1.2, 0.3, car_offset=0.0), make_cs(25.)) == 0.
    # once the car is inside as well, correct by the smaller of the two
    cc = CurveCentering()
    assert settle(cc, make_model(25., 1.2, 0.3, car_offset=0.2), make_cs(25.)) < 0.
    assert abs(cc.inside - 0.2) < 0.02

  def _run(self, cc, md, cs, n, op_torque=0.3):  # op_torque + = left: against a driver steering right
    k = 0.
    for i in range(n):
      k = cc.update(True, md, i % 5 == 0, cs, op_torque)
    return k * cs.vEgo ** 2

  def test_yields_to_driver_steering_inward(self):
    # right-hand curve, car inside: the correction pushes left (-); the driver steers right (- torque) against it
    cc, md = CurveCentering(), make_model(25., 1.2, 0.1)
    full = self._run(cc, md, make_cs(25.), 500)
    assert full < -0.15
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    assert abs(self._run(cc, md, press, 150)) < 0.1 * abs(full)
    # released 0.1 m inside: that is the driver's line for the rest of the curve, no push back out of it
    assert abs(self._run(cc, md, make_cs(25.), 300)) < 0.01
    # the plan going deeper than the driver's line is still corrected, by the excess only
    deeper = self._run(cc, make_model(25., 1.2, 0.16), make_cs(25.), 500)
    assert full < deeper < -0.1
    # the curve ends (straight for CURVE_END_S): the next curve starts from the normal allowance
    self._run(cc, make_model(25., 0.1, 0.0), make_cs(25.), 60)
    assert abs(self._run(cc, md, make_cs(25.), 500) - full) < 0.01

  def test_driver_line_needs_the_curve_to_end(self):
    cc, md = CurveCentering(), make_model(25., 1.2, 0.1)
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    self._run(cc, md, press, 100)
    # a short straight-ish dip inside the same curve keeps the line, the other direction for long enough clears it
    self._run(cc, make_model(25., 0.1, 0.0), make_cs(25.), 30)
    assert abs(self._run(cc, md, make_cs(25.), 300)) < 0.01
    self._run(cc, make_model(25., -1.2, 0.0), make_cs(25.), 60)
    assert self._run(cc, md, make_cs(25.), 500) < -0.15
    # lateral off clears it too
    self._run(cc, md, press, 100)
    cc.update(False, md, True, make_cs(25.))
    assert self._run(cc, md, make_cs(25.), 500) < -0.15

  def test_driver_steering_out_clears_the_line(self):
    cc, md = CurveCentering(), make_model(25., 1.2, 0.1)
    full = self._run(cc, md, make_cs(25.), 500)
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    self._run(cc, md, press, 100)
    assert abs(self._run(cc, md, make_cs(25.), 300)) < 0.01
    out = make_cs(25.)
    out.steeringPressed, out.steeringTorque = True, 200.
    # back with the next model frame, not over TAU: what the driver steering out had without the line
    assert abs(self._run(cc, md, out, 6) - full) < 0.01
    assert abs(self._run(cc, md, make_cs(25.), 500) - full) < 0.01

  def test_press_with_openpilot_sets_no_line(self):
    # driver and openpilot both steering into the curve (b8_2): no conflict, the normal correction comes back
    cc, md = CurveCentering(), make_model(25., 1.2, 0.1)
    full = self._run(cc, md, make_cs(25.), 500)
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    self._run(cc, md, press, 100, op_torque=-0.3)
    assert abs(self._run(cc, md, make_cs(25.), 500) - full) < 0.01
    # a line from an earlier press against openpilot survives a later one with it, a conflict does not carry over
    self._run(cc, md, press, 100)
    self._run(cc, md, make_cs(25.), 100)
    line = cc.driver_line
    assert line > 0.05
    self._run(cc, make_model(25., 1.2, 0.2), press, 100, op_torque=-0.3)
    self._run(cc, md, make_cs(25.), 100)
    assert cc.driver_line == line

  def test_driver_line_is_bounded(self):
    # released far inside: the allowance taken from the driver is capped, so the correction comes back beyond it
    cc = CurveCentering()
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    self._run(cc, make_model(25., 1.2, 0.8), press, 100)
    assert self._run(cc, make_model(25., 1.2, 0.8), make_cs(25.), 500) < -0.2
    assert cc.driver_line == DRIVER_LINE_MAX

  def test_driver_outward_press_sets_no_line(self):
    cc, md = CurveCentering(), make_model(25., 1.2, 0.3)
    full = self._run(cc, md, make_cs(25.), 500)
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, 200.
    self._run(cc, md, press, 100)
    assert abs(self._run(cc, md, make_cs(25.), 300) - full) < 0.01

  def test_driver_steering_outward_keeps_correction(self):
    cc, md = CurveCentering(), make_model(25., 1.2, 0.3)
    full = self._run(cc, md, make_cs(25.), 500)
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, 200.
    assert abs(self._run(cc, md, press, 150) - full) < 0.01

  def test_inward_press_before_correction_builds(self):
    # driver turns in while the car is still centred: no correction yet, and none may build while pressed
    cc = CurveCentering()
    press = make_cs(25.)
    press.steeringPressed, press.steeringTorque = True, -200.
    self._run(cc, make_model(25., 1.2, 0.3, car_offset=0.0), press, 100)
    assert abs(self._run(cc, make_model(25., 1.2, 0.3), press, 100)) < 0.05


def test_adaptive_shift_is_a_frame_conversion():
  # modeld's learned shift a moves the model frame like CameraOffset (model inside = road inside + direction * a):
  # the same road position must give the same correction with and without it
  for lat_accel in (1.0, -1.0):
    direction = 1. if lat_accel > 0 else -1.
    for road_inside in (0.05, 0.15, 0.3):
      for bsm in (False, True):
        cs = make_cs(25., left_bsm=bsm and direction < 0, right_bsm=bsm and direction > 0)
        ref = settle(CurveCentering(camera_offset=0.07), make_model(25., lat_accel, (road_inside + direction * 0.07) * direction), cs)
        cc = CurveCentering(camera_offset=0.07)
        cc.set_adaptive_shift(0.15)
        out = settle(cc, make_model(25., lat_accel, (road_inside + direction * 0.22) * direction), cs)
        assert abs(out - ref) < 1e-6, (lat_accel, road_inside, bsm)


def test_invalid_model_sample_cannot_poison_curve_filter():
  nan = float('nan')
  for bad in ('path', 'speed', 'confidence', 'curvature', 'lane'):
    cc = CurveCentering()
    cc.set_adaptive_shift(0.02)
    md = make_model(22., 1., 0.25)
    cs = make_cs(22.)
    if bad == 'path':
      md.position.y = [nan] * len(md.position.y)
    elif bad == 'speed':
      cs.vEgo = nan
    elif bad == 'confidence':
      md.laneLineProbs = [1., 0.8, nan, 1.]
    elif bad == 'curvature':
      md.action.desiredCurvature = float('inf')
    else:
      md.laneLines[1].y = [-1.85] + [nan] * (len(md.laneLines[1].y) - 1)
    assert cc.update(True, md, True, cs) == 0., bad
    assert cc.update(True, make_model(22., 1., 0.25), True, make_cs(22.)) < 0., bad
