"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.transformations.camera import DEVICE_CAMERAS, view_frame_from_device_frame
from openpilot.common.transformations.model import get_warp_matrix, medmodel_intrinsics, sbigmodel_intrinsics
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import CameraOffsetHelper


class MockStruct:
  def __init__(self, **kwargs):
    for k, v in kwargs.items():
      setattr(self, k, v)

  def __getitem__(self, item):
    return getattr(self, item)


class TestCameraOffset:
  def setup_method(self):
    self.camera_offset = CameraOffsetHelper()
    self.dc = DEVICE_CAMERAS[('mici', 'os04c10')]

  def test_load_offset_resets_out_of_range(self):
    class Params:
      def __init__(self, v): self.v = v
      def get(self, key, return_default=False): return self.v
      def put(self, key, v): self.v = v

    for stored, used in ((0.2, 0.2), (-0.35, -0.35), (4.0, 0.0), (-35.0, 0.0), (float('nan'), 0.0), (None, 0.0)):
      params = Params(stored)
      self.camera_offset.load_offset(params)
      assert self.camera_offset.camera_offset == used
      assert params.v == (stored if stored is None or used == stored else 0.0)

  def test_smoothing(self):
    self.camera_offset.set_offset(0.2)

    sm = MockStruct(
      deviceState=MockStruct(deviceType='mici'),
      roadCameraState=MockStruct(sensor='os04c10'),
      liveCalibration=MockStruct(rpyCalib=[0.0, 0.0, 0.0], height=[1.22])
    )

    intrinsics_main = self.dc.fcam.intrinsics
    intrinsics_extra = self.dc.ecam.intrinsics
    device_from_calib_euler = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    main_transform = get_warp_matrix(device_from_calib_euler, intrinsics_main, False).astype(np.float32)
    extra_transform = get_warp_matrix(device_from_calib_euler, intrinsics_extra, True).astype(np.float32)

    self.camera_offset.update(main_transform, extra_transform, sm, False)
    np.testing.assert_almost_equal(self.camera_offset.actual_camera_offset, 0.02)
    self.camera_offset.update(main_transform, extra_transform, sm, False)
    np.testing.assert_almost_equal(self.camera_offset.actual_camera_offset, 0.038)

  def test_camera_offset_(self):
    intrinsics = self.dc.fcam.intrinsics
    transform = np.eye(3, dtype=np.float32)
    height = 1.22
    offset = 0.1

    cy = intrinsics[1, 2]
    expected_shear = np.eye(3, dtype=np.float32)
    expected_shear[0, 1] = offset / height
    expected_shear[0, 2] = -offset / height * cy

    result = CameraOffsetHelper.apply_camera_offset(transform, height, offset, CameraOffsetHelper.get_v_horizon(intrinsics, []))
    np.testing.assert_array_almost_equal(result, expected_shear)

  def test_update(self):
    sm = MockStruct(
      deviceState=MockStruct(deviceType='mici'),
      roadCameraState=MockStruct(sensor='os04c10'),
      liveCalibration=MockStruct(rpyCalib=[0.0, 0.0, 0.0], height=[1.22])
    )
    intrinsics_main = self.dc.fcam.intrinsics
    intrinsics_extra = self.dc.ecam.intrinsics
    device_from_calib_euler = np.array([0.0, 0.0, 0.0], dtype=np.float32)
    main_transform = get_warp_matrix(device_from_calib_euler, intrinsics_main, False).astype(np.float32)
    extra_transform = get_warp_matrix(device_from_calib_euler, intrinsics_extra, True).astype(np.float32)

    self.camera_offset.set_offset(0.0)  # test default offset doesn't change transformation
    main_out, extra_out = self.camera_offset.update(main_transform, extra_transform, sm, False)
    np.testing.assert_array_equal(main_out, main_transform)
    np.testing.assert_array_equal(extra_out, extra_transform)

    self.camera_offset.set_offset(0.2)  # test valid offset changes transformation
    main_out, extra_out = self.camera_offset.update(main_transform, extra_transform, sm, False)
    assert not np.array_equal(main_out, main_transform)
    assert not np.array_equal(extra_out, extra_transform)
    assert main_out[0, 1] != 0.0
    assert main_out[0, 2] != 0.0

  def test_invalid_height_and_shift_leave_both_transforms_finite(self):
    sm = MockStruct(deviceState=MockStruct(deviceType='mici'), roadCameraState=MockStruct(sensor='os04c10'),
                    liveCalibration=MockStruct(height=[], rpyCalib=[]))
    transform = np.eye(3, dtype=np.float32)
    self.camera_offset.set_offset(0.01)
    for bad in (float('nan'), float('inf'), 0., -1.):
      sm.liveCalibration.height = [bad]
      self.camera_offset.adaptive_offset = float('nan')
      main, extra = self.camera_offset.update(transform, transform, sm, False)
      for out in (main, extra):
        assert np.isfinite(out).all()
        np.testing.assert_almost_equal(out[0, 1], self.camera_offset.actual_base_offset / 1.22)
    sm.liveCalibration.height = [1.4]
    self.camera_offset.adaptive_offset = 0.1
    self.camera_offset.update(transform, transform, sm, True)
    np.testing.assert_almost_equal(self.camera_offset.applied_adaptive(), 0.01)

  def test_bad_rotation_skips_frame_and_recovers_without_advancing_filter(self):
    sm = MockStruct(deviceState=MockStruct(deviceType='mici'), roadCameraState=MockStruct(sensor='os04c10'),
                    liveCalibration=MockStruct(height=[1.22]))
    for wide in (False, True):
      helper = CameraOffsetHelper()
      helper.adaptive_offset = 0.18
      for rpy in ([], [0., 0.], [0., float('nan'), 0.], [float('inf'), 0., 0.]):
        sm.liveCalibration.rpyCalib = rpy
        assert helper.build_transforms(sm, wide) is None
        assert helper.applied_adaptive() == 0.
      sm.liveCalibration.rpyCalib = [0., 0.02, -0.01]
      main, extra = helper.build_transforms(sm, wide)
      rpy = np.array(sm.liveCalibration.rpyCalib, dtype=np.float32)
      base_main = get_warp_matrix(rpy, (self.dc.ecam if wide else self.dc.fcam).intrinsics, False).astype(np.float32)
      base_extra = get_warp_matrix(rpy, self.dc.ecam.intrinsics, True).astype(np.float32)
      reference = CameraOffsetHelper()
      reference.adaptive_offset = 0.18
      expected = reference.update(base_main, base_extra, sm, wide)
      np.testing.assert_array_equal((main, extra), expected)
      np.testing.assert_almost_equal(helper.applied_adaptive(), 0.018)

  def test_ground_moves_by_the_offset_at_every_distance(self):
    height = 1.385
    for pitch in (0.0383, 0., -0.05):  # the WK2's 2.2 deg nose-down mount first
      for yaw in (0.027, -0.03):
        rpy = [-0.0002, pitch, yaw]
        sm = MockStruct(deviceState=MockStruct(deviceType='mici'), roadCameraState=MockStruct(sensor='os04c10'),
                        liveCalibration=MockStruct(rpyCalib=rpy, height=[height]))
        for offset in (0.25, -0.1):
          helper = CameraOffsetHelper()
          helper.set_offset(offset)
          helper.actual_camera_offset = offset
          transforms = helper.build_transforms(sm, False)
          cameras = ((self.dc.fcam.intrinsics, medmodel_intrinsics), (self.dc.ecam.intrinsics, sbigmodel_intrinsics))
          for transform, (camera, model) in zip(transforms, cameras, strict=True):
            for x in (8., 25., 60.):
              for y in (-1.8, 0., 1.8):
                pixel = camera @ view_frame_from_device_frame @ rot_from_euler(rpy) @ np.array([x, y, height])
                ray = np.linalg.inv(transform.astype(np.float64) @ model) @ pixel  # what the model takes the point for
                seen_x, seen_y = height * ray[2] / ray[1], height * ray[0] / ray[1]
                np.testing.assert_allclose(seen_y, y - offset, atol=0.01)
                np.testing.assert_allclose(seen_x, x, rtol=0.002)
