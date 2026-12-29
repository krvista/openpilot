"""Replay of one commit's own code. evaluate.py starts this in a fresh process per exported commit, so nothing of
the working tree or of another commit can leak in (checked below).

  worker.py ROOT driven|variant JOB.pkl OUT_DIR

driven:  the code that drove the log. Gives the learned shift and the curve correction that are already in the log.
variant: a baseline or candidate. Its difference to `driven` moves the car through a first-order response, which moves
         the lane lines and the plan it sees.
Signs: lane y, curvature and "right" are +; torque and learned shift + = left."""
import inspect
import os
import pickle
import sys
import types
from multiprocessing import Pool

import numpy as np

import stubs
from extract import CTRL, LANE, TI, XI

ROOT = os.path.realpath(sys.argv[1])
stubs.install(ROOT)

from cereal import car, log
import openpilot.sunnypilot.modeld_v2.camera_offset_helper as coh
import openpilot.selfdrive.controls.lib.curve_centering as cc
from openpilot.selfdrive.modeld.constants import ModelConstants

NS = types.SimpleNamespace
CAR = "JEEP_GRAND_CHEROKEE_2019"
STEER_MAX, DELTA_UP, DELTA_DOWN = 261, 3, 8
CENTERING_TAU = 1.5  # s, and 1 m per m/s^2: the car following a change of the curve correction
SHIFT_TAU = 1.5      # s, the car following a change of the learned shift
T_IDXS = np.array(ModelConstants.T_IDXS)
LANE_X = [float(ModelConstants.X_IDXS[i]) for i in XI]
LCS = log.LaneChangeState


def load(path):
  z = np.load(path)
  c = {n: z["ctrl"][:, i].astype(float) for i, n in enumerate(CTRL)}
  m = {n: z["lane"][:, i].astype(float) for i, n in enumerate(LANE)}
  c["t"], m["t"] = z["tc"], z["tl"]
  return c, m


def car_state(v, left, right, lbsm, rbsm, pressed, torque):
  return NS(vEgo=v, leftBlinker=left, rightBlinker=right, leftBlindspot=lbsm, rightBlindspot=rbsm,
            steeringPressed=pressed, steeringTorque=torque, canValid=True)


def lane_change(raw):
  return LCS.off if raw < .5 else LCS.laneChangeStarting


def learned_shift(route, driven=None):
  """AdaptiveOffset over a whole route at 20 Hz -> per segment (applied shift, how much of it the car has followed)."""
  ao = None
  out = {}
  applied = follow = 0.
  before = (0., 0.)  # driven's (applied, follow) that the previous frame ended with
  last_t, last_filter = -1e9, -1e9
  for seg, path in route:
    _, m = load(path)
    r = np.zeros((len(m["t"]), 2))
    for k, t in enumerate(m["t"]):
      if ao is None or t - last_t > 2.:
        ao, applied, follow, before = coh.AdaptiveOffset(), 0., 0., (0., 0.)
      last_t = t
      shift = 0. if driven is None else (follow - applied) - (before[1] - before[0])
      model = NS(laneLineProbs=[.9, m["pr1"][k], m["pr2"][k], .9],
                 laneLines=[NS(y=[-5.]), NS(y=[m["ll1_0"][k] + shift]), NS(y=[m["ll2_0"][k] + shift]), NS(y=[5.])],
                 action=NS(desiredCurvature=m["mcurv"][k]), meta=NS(laneChangeState=lane_change(m["lcs"][k])))
      CS = car_state(m["v"][k], m["lblink"][k] > .5, m["rblink"][k] > .5, m["lbsm"][k] > .5, m["rbsm"][k] > .5,
                     m["pressed"][k] > .5, m["storque"][k])
      target = ao.update(model, CS, m["lat"][k] > .5, applied)
      if t - last_filter >= .25:  # CameraOffsetHelper's filter runs with liveCalibration (4 Hz)
        applied, last_filter = .9 * applied + .1 * target, t
      follow += (applied - follow) * .05 / SHIFT_TAU
      r[k] = applied, follow
      if driven is not None:
        before = driven[seg][k]
    out[seg] = r
  return out


def frames(c, m):
  """Index of the newest model frame at each control step, and where a new one arrives."""
  j = np.clip(np.searchsorted(m["t"], c["t"], side="right") - 1, 0, len(m["t"]) - 1)
  return j, np.r_[True, j[1:] != j[:-1]]


def centering(c, m, shift, driven=None):
  """CurveCentering at 100 Hz -> (correction in m/s^2 + right, car moved left of the logged position in m)."""
  j, new = frames(c, m)
  ctl = cc.CurveCentering(True, 0.)
  takes_torque = "op_torque" in inspect.signature(ctl.update).parameters
  n = len(c["t"])
  out, moved, x = np.zeros(n), np.zeros(n), 0.
  model = None
  for k in range(n):
    i = j[k]
    if new[k]:
      ctl.set_camera_offset(m["camoff"][i])
      ctl.set_adaptive_shift(shift[i, 0])
      y = x
      if driven is not None:
        y += (shift[i, 1] - shift[i, 0]) - (driven["shift"][i, 1] - driven["shift"][i, 0])
      line = lambda n: NS(x=LANE_X, y=[m[f"ll{n}_{q}"][i] + y for q in XI])  # noqa: E731, B023
      model = NS(laneLineProbs=[.9, m["pr1"][i], m["pr2"][i], .9], laneLines=[None, line(1), line(2), None],
                 position=NS(x=np.interp(T_IDXS, T_IDXS[list(TI)], [m[f"px{q}"][i] for q in TI]),
                             y=np.interp(T_IDXS, T_IDXS[list(TI)], [m[f"py{q}"][i] + y for q in TI])),
                 action=NS(desiredCurvature=c["mcurv"][k]), meta=NS(laneChangeState=lane_change(m["lcs"][i])))
    CS = car_state(c["v"][k], c["lblink"][k] > .5, c["rblink"][k] > .5, m["lbsm"][i] > .5, m["rbsm"][i] > .5,
                   c["pressed"][k] > .5, c["storque"][k])
    lat = c["lat"][k] > .5
    extra = (c["tq_out"][k],) if takes_torque else ()
    out[k] = ctl.update(lat, model, bool(new[k]), CS, *extra) * max(c["v"][k], 12.) ** 2
    if driven is not None:
      x += .01 / CENTERING_TAU * ((driven["accel"][k] - out[k] if lat else 0.) - x)
    moved[k] = x
  return out, moved


def torque(c, curvature):
  """The commit's torque controller with NNLC on the logged car state, through the CAN rate limits (CAN units)."""
  from opendbc.car.car_helpers import interfaces
  from opendbc.car.vehicle_model import VehicleModel
  from openpilot.common.params import Params
  from openpilot.common.realtime import DT_CTRL
  from openpilot.selfdrive.car.helpers import convert_to_capnp
  from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
  from openpilot.sunnypilot.selfdrive.car import interfaces as sp_interfaces
  CP = interfaces[CAR].get_non_essential_params(CAR)
  CP_SP = interfaces[CAR].get_non_essential_params_sp(CP, CAR)
  CI = interfaces[CAR](CP, CP_SP)
  sp_interfaces.setup_interfaces(CI, Params())
  ctl = LatControlTorque(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL)
  VM, lp = VehicleModel(CP), log.LiveParametersData.new_message()
  n = len(c["t"])
  c = {k: v.tolist() for k, v in c.items()}  # capnp takes no numpy scalars
  out, last = np.zeros(n), 0
  for k in range(n):
    if not (c["lat"][k] > .5 and c["v"][k] > 5):
      ctl.reset()
      last = 0
      continue
    VM.update_params(max(c["stiff"][k], .1), max(c["sr"][k], .1))
    ctl.extension.update_lateral_lag(c["lag"][k])
    lp.roll, lp.angleOffsetDeg = c["roll"][k], c["angoff"][k]
    CS = car.CarState.new_message(vEgo=c["v"][k], aEgo=c["a"][k], steeringAngleDeg=c["angle"][k], steeringRateDeg=c["rate"][k],
                                  steeringPressed=bool(c["pressed"][k] > .5), steeringTorque=c["storque"][k])
    pose = NS(orientation=NS(pitch=c["pitch"][k]))
    steer, _, _ = ctl.update(True, CS, VM, lp, abs(last) >= STEER_MAX, float(curvature[k]), pose, False, c["lag"][k])
    if k % 2 == 0:
      new = round(float(np.clip(steer, -1, 1)) * STEER_MAX)
      if last > 0:
        last = int(np.clip(new, max(last - DELTA_DOWN, -DELTA_UP), last + DELTA_UP))
      else:
        last = int(np.clip(new, last - DELTA_UP, min(last + DELTA_DOWN, DELTA_UP)))
    out[k] = last
  return out


def segment(job):
  mode, path, shift, driven, need_torque = job
  c, m = load(path)
  accel, moved = centering(c, m, shift, driven)
  r = {"shift": shift, "accel": accel}
  if mode == "variant":
    r["moved"] = moved.astype(np.float32)
    if need_torque:
      v2 = np.maximum(c["v"], 1.) ** 2
      other = (c["dcurv"] - c["mcurv"]) * v2 - driven["accel"]  # curve exit lead and rate limit, as driven
      r["torque"] = torque(c, c["mcurv"] + (accel + other) / v2).astype(np.float32)
  check_isolation()
  return r


def check_isolation():
  names = ("openpilot", "opendbc", "cereal", "sunnypilot", "selfdrive", "msgq")
  for name, mod in list(sys.modules.items()):
    f = getattr(mod, "__file__", None)
    if f and name.split(".")[0] in names and not os.path.realpath(f).startswith(ROOT + os.sep):
      raise RuntimeError(f"{name} was loaded from {f}, outside {ROOT}")


def route_job(a):
  return a[0], learned_shift(a[1], a[2])


def main():
  mode, job_path, out_dir = sys.argv[2:5]
  with open(job_path, "rb") as f:
    routes = pickle.load(f)  # {route: [(seg, path, need_torque, driven or None)]}
  with Pool(os.cpu_count()) as pool:
    todo = []
    for route, segs in routes.items():
      dr = None if mode == "driven" else {s[0]: s[3]["shift"] for s in segs}
      todo.append((route, [(s[0], s[1]) for s in segs], dr))
    shifts = dict(pool.imap_unordered(route_job, todo))
    keys = [(r, s) for r, segs in routes.items() for s in segs]
    jobs = [(mode, s[1], shifts[r][s[0]], s[3], s[2]) for r, s in keys]
    for (r, s), res in zip(keys, pool.imap(segment, jobs), strict=True):
      np.savez_compressed(os.path.join(out_dir, f"{r}_{s[0]:03d}.npz"), **res)


if __name__ == "__main__":
  main()
