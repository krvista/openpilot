from openpilot.common.parameterized import parameterized

from cereal import car, log
from opendbc.car.car_helpers import interfaces
from opendbc.car.chrysler.values import CAR as CHRYSLER
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.nissan.values import CAR as NISSAN
from opendbc.car.gm.values import CAR as GM
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_livePose
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0


class TestLatControl:

  @parameterized.expand([(HONDA.HONDA_CIVIC, LatControlPID), (TOYOTA.TOYOTA_RAV4, LatControlTorque),
                         (NISSAN.NISSAN_LEAF, LatControlAngle), (GM.CHEVROLET_BOLT_EUV, LatControlTorque)])
  def test_saturation(self, car_name, controller):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
    CI = CarInterface(CP, CP_SP)
    sunnypilot_interfaces.setup_interfaces(CI)
    CP_SP = convert_to_capnp(CP_SP)
    VM = VehicleModel(CP)

    controller = controller(CP.as_reader(), CP_SP.as_reader(), CI, DT_CTRL)

    CS = car.CarState.new_message()
    CS.vEgo = 30
    CS.steeringPressed = False

    params = log.LiveParametersData.new_message()

    lp = generate_livePose()
    pose = Pose.from_live_pose(lp.livePose)

    # Saturate for curvature limited and controller limited
    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, pose, True, 0.2)
    assert lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, pose, False, 0.2)
    assert not lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 1, pose, False, 0.2)
    assert lac_log.saturated

  @parameterized.expand([(LatControlTorque,), (LatControlTorqueV0,)])
  def test_press_yield_blend(self, controller_cls):
    def make(car_name):
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CarInterface.configure_torque_tune(car_name, CP.lateralTuning)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI)
      return controller_cls(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL), VehicleModel(CP)

    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def run(controller, VM, pressed, frames):
      CS = car.CarState.new_message(vEgo=30, steeringPressed=pressed)
      blends = []
      for _ in range(frames):
        controller.update(True, CS, VM, params, False, 0.002, pose, False, 0.2)
        blends.append(controller.release_blend)
      return blends

    # Chrysler: the error term goes 10% down while pressed (at the 0.3 s rate) and back in at the 0.4 s rate
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    assert run(controller, VM, False, 10)[-1] == 1.
    b = run(controller, VM, True, 40)
    assert abs(b[1] - (1. - 2 * DT_CTRL / 0.3)) < 1e-6 and abs(b[-1] - 0.9) < 1e-9 and min(b) >= 0.9 - 1e-9
    assert all(x >= y for x, y in zip(b, b[1:], strict=False))
    b = run(controller, VM, False, 20)
    assert abs(b[1] - (0.9 + 2 * DT_CTRL / 0.4)) < 1e-6 and b[-1] == 1.
    # other brands: full correction while pressed, restart from 0 on release (unchanged)
    controller, VM = make(TOYOTA.TOYOTA_RAV4)
    assert set(run(controller, VM, True, 40)) == {1.}
    b = run(controller, VM, False, 41)
    assert b[0] == 0. and b[-1] == 1.

  @parameterized.expand([(LatControlTorque,), (LatControlTorqueV0,)])
  def test_hand_torque_yield(self, controller_cls):
    def make(car_name):
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CarInterface.configure_torque_tune(car_name, CP.lateralTuning)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI)
      return controller_cls(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL), VehicleModel(CP)

    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def run(controller, VM, drv, frames):
      CS = car.CarState.new_message(vEgo=30, steeringTorque=drv, steeringPressed=False)
      blends = []
      for _ in range(frames):
        controller.update(True, CS, VM, params, False, 0.002, pose, False, 0.2)
        blends.append(controller.release_blend)
      return blends

    # WK2: a resting hand (below steeringPressed) takes nothing off
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    assert set(run(controller, VM, 110, 100)) == {1.}
    # the mechanism, for a brand that sets a band (60 -> 120 units, 20% off at most)
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    controller.hand_yield = (60., 120., 0.2)
    assert run(controller, VM, 40, 50)[-1] == 1.
    assert abs(run(controller, VM, 90, 100)[-1] - 0.9) < 0.005
    assert abs(run(controller, VM, 119, 100)[-1] - 0.8) < 0.005
    assert abs(run(controller, VM, 200, 100)[-1] - 0.8) < 0.005   # never below 0.8 without steeringPressed
    # it never rises while the hand pushes harder or holds; letting go brings it back at the release rate (0.4 s)
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    controller.hand_yield = (60., 120., 0.2)
    b = run(controller, VM, 70, 50) + run(controller, VM, 90, 100) + run(controller, VM, 100, 50)
    assert all(x >= y - 1e-9 for x, y in zip(b, b[1:], strict=False))
    b = run(controller, VM, 0, 60)
    assert b[0] < 0.9 and b[-1] == 1.
    assert all(y - x <= DT_CTRL / 0.4 + 1e-9 for x, y in zip(b, b[1:], strict=False))
    # other brands: hand torque below steeringPressed changes nothing
    controller, VM = make(TOYOTA.TOYOTA_RAV4)
    assert set(run(controller, VM, 110, 100)) == {1.}

  @parameterized.expand([(LatControlTorque,), (LatControlTorqueV0,)])
  def test_friction_ff_error_yields_while_pressed(self, controller_cls):
    def make(car_name):
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CarInterface.configure_torque_tune(car_name, CP.lateralTuning)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI)
      return controller_cls(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL), VehicleModel(CP)

    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def ff_while_pressed(car_name, angle, press_yield=True):
      controller, VM = make(car_name)
      controller.press_yield = controller.press_yield and press_yield
      for pressed, frames in ((False, 50), (True, 60)):
        CS = car.CarState.new_message(vEgo=25, steeringPressed=pressed, steeringTorque=150 if pressed else 0,
                                      steeringAngleDeg=angle if pressed else 0.)
        for _ in range(frames):
          _, _, lac_log = controller.update(True, CS, VM, params, False, 0., pose, False, 0.2)
      return lac_log.f

    # Chrysler: the friction push back from the error yields with P (10% while pressed), so it is smaller than unyielded
    wk2 = CHRYSLER.JEEP_GRAND_CHEROKEE_2019
    # small offset: the friction term saturates at larger errors
    yielded = abs(ff_while_pressed(wk2, 0.1) - ff_while_pressed(wk2, 0.))
    full = abs(ff_while_pressed(wk2, 0.1, press_yield=False) - ff_while_pressed(wk2, 0., press_yield=False))
    assert 0. < yielded < full
    # other brands: unchanged, the friction term still answers the error
    assert abs(ff_while_pressed(TOYOTA.TOYOTA_RAV4, 3.) - ff_while_pressed(TOYOTA.TOYOTA_RAV4, 0.)) > 1e-3

  def test_nnlc_ff_error_yields_while_pressed(self):
    import numpy as np
    from cereal import messaging
    from openpilot.common.params import Params
    from openpilot.selfdrive.modeld.constants import ModelConstants

    car_name = CHRYSLER.JEEP_GRAND_CHEROKEE_2019
    v = 25.
    T = np.array(ModelConstants.T_IDXS)
    m = messaging.new_message('modelV2').modelV2
    zeros = [0.] * len(T)
    m.position = log.XYZTData.new_message(x=[float(x) for x in v * T], y=zeros, z=zeros)
    m.orientation = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.orientationRate = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.velocity = log.XYZTData.new_message(x=[v] * len(T), y=zeros, z=zeros)
    m.acceleration = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def ff_while_pressed(angle, press_yield=True):
      p = Params()
      p.put_bool("NeuralNetworkLateralControl", True)
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI, p)
      controller = LatControlTorqueV0(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL)
      controller.press_yield = press_yield
      VM = VehicleModel(CP)
      for pressed, frames in ((False, 100), (True, 60)):
        CS = car.CarState.new_message(vEgo=v, steeringPressed=pressed, steeringTorque=150 if pressed else 0,
                                      steeringAngleDeg=angle if pressed else 0.)
        for _ in range(frames):
          controller.extension.update_model_v2(m)
          controller.extension.update_lateral_lag(0.3)
          _, _, lac_log = controller.update(True, CS, VM, params, False, 0., pose, False, 0.3)
      assert controller.extension._nnlc_enabled and abs(controller.release_blend - (0.9 if press_yield else 1.)) < 1e-9
      return lac_log.f

    # WK2 with NNLC: the NN's error input yields with P, so holding the wheel 10 deg off does not change the push
    yielded = abs(ff_while_pressed(-10.) - ff_while_pressed(0.))
    full = abs(ff_while_pressed(-10., press_yield=False) - ff_while_pressed(0., press_yield=False))
    assert 0. < yielded < full

  def test_nnlc_integrator_seed(self):
    import numpy as np
    from cereal import messaging
    from openpilot.common.params import Params
    from openpilot.selfdrive.modeld.constants import ModelConstants

    v = 25.
    T = np.array(ModelConstants.T_IDXS)
    m = messaging.new_message('modelV2').modelV2
    zeros = [0.] * len(T)
    m.position = log.XYZTData.new_message(x=[float(x) for x in v * T], y=zeros, z=zeros)
    m.orientation = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.orientationRate = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.velocity = log.XYZTData.new_message(x=[v] * len(T), y=zeros, z=zeros)
    m.acceleration = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def make(car_name):
      p = Params()
      p.put_bool("NeuralNetworkLateralControl", True)
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI, p)
      return LatControlTorqueV0(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL), VehicleModel(CP)

    def run(controller, VM, frames, active=True):
      CS = car.CarState.new_message(vEgo=v)
      lac_log = None
      for _ in range(frames):
        controller.extension.update_model_v2(m)
        controller.extension.update_lateral_lag(0.3)
        _, _, lac_log = controller.update(active, CS, VM, params, False, 0., pose, False, 0.3)
      return lac_log

    # WK2: the first NNLC frame starts the integrator at its learned straight-line value, only once per process
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    assert controller.extension.has_nn_model
    run(controller, VM, 5, active=False)
    nn_pid = controller.extension._pid
    assert nn_pid.i == 0.
    lac_log = run(controller, VM, 1)
    assert controller.extension._nnlc_enabled and abs(lac_log.i - 0.12) < 0.01
    nn_pid.i = 0.
    assert abs(run(controller, VM, 1).i) < 0.01

    # NNLC runs its own torque-space PID (sunnypilot dev): the base controller's PID is a separate object, the
    # output clamp is +-steer_max (not +-latAccelFactor), P keeps the base speed schedule, and one frame moves
    # NNLC's integrator once, by KI * dt * error
    assert nn_pid is not controller.pid
    assert nn_pid.pos_limit == controller.steer_max and nn_pid.neg_limit == -controller.steer_max
    assert nn_pid._k_p == controller.pid._k_p
    nn_pid.i = 0.
    lac_log = run(controller, VM, 1)
    assert abs(lac_log.i - nn_pid.k_i * DT_CTRL * lac_log.error) < 1e-9
    # another car with an NN model: no seed
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE)
    assert controller.extension.has_nn_model
    assert abs(run(controller, VM, 1).i) < 0.01

  def test_nnlc_delayed_error_setpoint(self):
    import numpy as np
    from cereal import messaging
    from openpilot.common.params import Params
    from openpilot.selfdrive.modeld.constants import ModelConstants

    v = 25.
    T = np.array(ModelConstants.T_IDXS)
    m = messaging.new_message('modelV2').modelV2
    zeros = [0.] * len(T)
    m.position = log.XYZTData.new_message(x=[float(x) for x in v * T], y=zeros, z=zeros)
    m.orientation = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.orientationRate = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    m.velocity = log.XYZTData.new_message(x=[v] * len(T), y=zeros, z=zeros)
    m.acceleration = log.XYZTData.new_message(x=zeros, y=zeros, z=zeros)
    params = log.LiveParametersData.new_message()
    pose = Pose.from_live_pose(generate_livePose().livePose)

    def run(car_name, delayed):
      p = Params()
      p.put_bool("NeuralNetworkLateralControl", True)
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI, p)
      controller = LatControlTorque(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL)
      VM = VehicleModel(CP)
      if delayed is not None:
        controller.extension.delayed_error_setpoint = delayed
      CS = car.CarState.new_message(vEgo=v)
      # straight, then a step in the request: for the first lat_delay the delayed request is still 0
      for curvature in [0.] * 50 + [0.001] * 5:
        controller.extension.update_model_v2(m)
        controller.extension.update_lateral_lag(0.3)
        _, _, lac_log = controller.update(True, CS, VM, params, False, curvature, pose, False, 0.3)
      return controller, lac_log

    # WK2 has it on by default; other cars keep the undelayed error
    assert run(CHRYSLER.JEEP_GRAND_CHEROKEE_2019, None)[0].extension.delayed_error_setpoint
    assert not run(CHRYSLER.JEEP_GRAND_CHEROKEE, None)[0].extension.delayed_error_setpoint

    on, log_on = run(CHRYSLER.JEEP_GRAND_CHEROKEE_2019, True)
    off, log_off = run(CHRYSLER.JEEP_GRAND_CHEROKEE_2019, False)
    # the car is still straight: against the delayed request there is (almost) no error yet, against the undelayed
    # request there is; the feedforward and the setpoint the friction input uses are the same either way
    assert abs(log_on.error) < 0.2 * abs(log_off.error)
    assert on.extension._ff == off.extension._ff
    assert on.extension._setpoint == off.extension._setpoint

  @parameterized.expand([(LatControlTorque,), (LatControlTorqueV0,)])
  def test_driver_torque_holds_integrator(self, controller_cls):
    def make(car_name):
      CarInterface = interfaces[car_name]
      CP = CarInterface.get_non_essential_params(car_name)
      CarInterface.configure_torque_tune(car_name, CP.lateralTuning)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
      CI = CarInterface(CP, CP_SP)
      sunnypilot_interfaces.setup_interfaces(CI)
      return controller_cls(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL), VehicleModel(CP)

    def integrator_moves(controller, VM, steering_torque, pressed=False):
      controller.pid.reset()
      CS = car.CarState.new_message(vEgo=30, steeringTorque=steering_torque, steeringPressed=pressed)
      params = log.LiveParametersData.new_message()
      pose = Pose.from_live_pose(generate_livePose().livePose)
      # small desired curvature: a saturated command would stop the integrator by itself (anti-windup)
      _, _, first = controller.update(True, CS, VM, params, False, 0.0002, pose, False, 0.2)
      for _ in range(100):
        _, _, lac_log = controller.update(True, CS, VM, params, False, 0.0002, pose, False, 0.2)
      return abs(lac_log.i - first.i) > 1e-4

    # Chrysler: hand torque above 40 column-torque units holds the integrator, below steeringPressed's 120
    controller, VM = make(CHRYSLER.JEEP_GRAND_CHEROKEE_2019)
    assert integrator_moves(controller, VM, 0)
    assert integrator_moves(controller, VM, 30)
    assert not integrator_moves(controller, VM, 60)
    assert not integrator_moves(controller, VM, -60)
    assert not integrator_moves(controller, VM, 0, pressed=True)
    # other brands: only steeringPressed holds it
    controller, VM = make(TOYOTA.TOYOTA_RAV4)
    assert integrator_moves(controller, VM, 60)
    assert not integrator_moves(controller, VM, 60, pressed=True)
