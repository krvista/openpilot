"""Phase 166: controlsd -> car controller chain replay of a route npz.

The real controlsd.Controls.state_control (e184 mk_controls: real LatControlAngle and VehicleModel, a synthetic model
message every 5 frames built from the logged model curvature and the factory-camera lane lines) drives the real
CarController (the e184 Car harness, the inputs of replay_cc.py), 100 Hz, open loop on the logged car signals. What
card.py and controlsd hand each other is carried both ways:
  car -> controlsd   carStateSP.handFlags (with the HOD bit), steerGuardFlags, rainWeight, mdpsZeroFastDeg / CompDeg /
                     BusDeg, and the logged yaw rate as liveLocationKalman (the slip guard's input)
  controlsd -> car   the command, and CarControlSP.pressFadeDeg / cornerAhead / cornerAheadAddDeg / slipHoldSide (and
                     Phase 183's laneAvoidWithheldDeg, column wh) as controlsd_ext.state_control_ext fills them
                     (--no-carry drops the fields, which is what the earlier chain replay did: controlsd computed the
                     press fade and the car never saw it)
Per tick: crc = crc32 of CarControl, the lateral log, the curvature state and the four fields; ccrc / sth = the car
controller's message CRC and state hash (replay_cc.py); dt = state_control time (ns); cmd, lat, fade, corner, add, slip.
Phase 198 (log only): sh_wh / sh_in / sh_why = the two parts of wh and the inner share's reasons (controlsd LIS_*), sh_bus /
sh_flags = the lane share on the bus (deg) and the car's reasons (carcontroller LSB_*).
Phase 205 (log only): lg_bits = controlsd's LLF_* bits (the request on the lateral-acceleration limit, the lane opens left /
right), lg_pitch = CarControlSP.pitchChange1s, gst / gwy = the car controller's gain stages and GC_* / HB_* bits (as
replay_cc.py).
Phase 210 (log only): sh_wk = sh_in times the weight fraction of the lower schedule (CarControlSP.laneShareWeakDeg); bus_on / bus / gain = the LKAS_ALT
of the tick as replay_cc.lkas_alt decodes it (active, bus angle in deg, ACI gain; False / NaN / 0 without one).
Phase 212 (log only): pm_id / pm_flags / pm_passes / pm_iv / pm_bias / pm_conf = the place memory's six carControlSP
values as controlsd_ext.place_memory_step returns them (an empty table at the start, the archive's GPS position every
10th tick as the fix; the lane lines it sees are the synthetic model's, i.e. the factory camera's; pm_conf is the raw
field: bit 7 = the table is not persisted), dt_pm = the time of
that step (ns). They are outside crc / ccrc / sth: the step runs after state_control and feeds nothing back.

  PYTHONPATH=.:opendbc_repo python tools/i6nv3_bench/replay_chain.py ROUTE.npz OUT.npz [--win a:b] [--no-carry]
                                                                    [--mdps-zero none|learn|DEG|FILE.npy]
Run it from the root of the tree to replay (as replay_cc.py). Two outputs are compared per tick with
  python tools/i6nv3_bench/replay_chain.py --cmp A.npz B.npz"""
import argparse
import math
import os
import sys
import time
import types
import zlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_cc as rc  # noqa: E402

KEYS = ("crc", "ccrc", "sth")


def ccsp_fields(s):
  """(pressFadeDeg, cornerAhead, cornerAheadAddDeg, slipHoldSide) of a Controls object, as
  sunnypilot/selfdrive/controls/controlsd_ext.py state_control_ext publishes them."""
  fade = float(getattr(s, "press_fade_deg", 0.0))
  ca = float(getattr(s, "_ant_firm", 0.0) or 0.0)
  ad = float(getattr(s, "_ant_add_deg", 0.0) or 0.0)
  try:
    sh = int(getattr(s, "slip_hold_side", 0) or 0)
  except (TypeError, ValueError):
    sh = 0
  return (fade if math.isfinite(fade) else 0.0, min(max(ca, 0.0), 1.0) if math.isfinite(ca) else 0.0,
          min(max(ad, -5.0), 5.0) if math.isfinite(ad) else 0.0, sh if sh in (-1, 1) else 0)


def ccsp_withheld(s):
  """Phase 183: CarControlSP.laneAvoidWithheldDeg of a Controls object, as controlsd_ext.state_control_ext publishes it
  (kept out of ccsp_fields and the tick CRC, so the controlsd CRC compares with trees from before the field)."""
  wh = float(getattr(s, "_lc_wh_deg", 0.0) or 0.0)
  return min(max(wh, -5.0), 5.0) if math.isfinite(wh) else 0.0


def ccsp_first(s):
  """Phase 221: CarControlSP.laneAvoidFirstPct of a Controls object, as controlsd_ext.state_control_ext publishes it; 0 for a
  tree without it."""
  return max(0, min(int(round(100.0 * (1.0 - float(getattr(s, "_lc_wh_af", 1.0))))), 100))


def ccsp_gap(s):
  """Phase 263: CarControlSP.handGapCdeg of a Controls object, as controlsd_ext.state_control_ext publishes it; 0 for a tree
  without it."""
  x = float(getattr(s, "hand_gap_deg", 0.0))
  return max(1, min(int(round(x * 100.0)), 65535)) if x > 0.0 and math.isfinite(x) else 0


def ccsp_share(s):
  """Phase 198 (log only): CarControlSP.laneShareWithheldDeg / laneShareInnerDeg / laneShareInnerFlags of a Controls
  object, as controlsd_ext.state_control_ext publishes them; (0.0, 0.0, 0) for a tree without them."""
  out = []
  for attr in ("_lc_wh_part", "_lc_wh_inner"):
    x = float(getattr(s, attr, 0.0) or 0.0)
    out.append(min(max(x, -5.0), 5.0) if math.isfinite(x) else 0.0)
  return out[0], out[1], int(getattr(s, "_lc_wh_why", 0) or 0) & 0xFFFF


def ccsp_weak(s):
  """Phase 210 (log only): CarControlSP.laneShareWeakDeg of a Controls object, as controlsd_ext.state_control_ext
  publishes it; 0.0 for a tree without it."""
  x = float(getattr(s, "_lc_wh_weak", 0.0) or 0.0)
  return min(max(x, -5.0), 5.0) if math.isfinite(x) else 0.0


def ccsp_log(s):
  """Phase 205 (log only): the LLF_* bits (13-15 of CarControlSP.laneShareInnerFlags) and CarControlSP.pitchChange1s of a
  Controls object, as controlsd_ext.state_control_ext publishes them; (0, 0) for a tree without them."""
  lg = getattr(s, "_lg", None)
  try:
    pc = max(-127, min(127, int(getattr(lg, "pitch", 0) or 0)))
  except (TypeError, ValueError, OverflowError):
    pc = 0
  return int(getattr(lg, "bits", 0) or 0) & 0xE000, pc


_EXT = None   # controlsd_ext.place_memory_step, once imported (False = this tree has none)


def ccsp_place(s, pitch=0):
  """Phase 212 (log only): the place memory's six values of a Controls object, as controlsd_ext.state_control_ext
  publishes them; zeros for a tree without it."""
  global _EXT
  if _EXT is None:
    try:
      from openpilot.sunnypilot.selfdrive.controls import controlsd_ext as ext
      _EXT = getattr(ext, "place_memory_step", False)
    except ImportError:
      _EXT = False
  return _EXT(s, s.sm, pitch) if _EXT else (0, 0, 0, 0, 0, 0)


def run(route_npz, win=None, carry=True, mdps_zero="none", models=None, replay_can_valid=False, trace=None):
  """Optional models=(sample times relative to archive start, modelV2 readers), held causally."""
  e = rc.load_e184()
  R = rc.Route(route_npz)
  d, n = R.d, R.n
  s, cd, log = e.mk_controls(real_vm=True)
  fin = lambda x: x is not None and math.isfinite(x)  # noqa: E731
  n0, n1 = rc.parse_wins(win, n, None)[0] if win not in (None, "", "full") else (0, n)
  mz = rc.mdps_zero_source(R, mdps_zero)
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": "yaw" in R.series}
  s.sm.seen = dict(s.sm.alive)
  s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  sp = s.sm["carStateSP"] = types.SimpleNamespace(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0,
                                                  mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  llk = s.sm["liveLocationKalman"] = types.SimpleNamespace(angularVelocityCalibrated=types.SimpleNamespace(value=[0.0, 0.0, 0.0], valid=False))
  s.desired_curvature = float(d["k_ctrl"][n0]) if "k_ctrl" in R.series else 0.0
  car = e.Car()
  fl, fr = d["fcam_l"].astype(float), d["fcam_r"].astype(float)
  L = n1 - n0
  out = dict(crc=np.zeros(L, np.uint32), ccrc=np.zeros(L, np.uint32), sth=np.zeros(L, np.uint32), dt=np.zeros(L, np.uint32),
             cmd=np.zeros(L), lat=np.zeros(L, np.int8), fade=np.zeros(L, np.float32), corner=np.zeros(L, np.float32),
             add=np.zeros(L, np.float32), slip=np.zeros(L, np.int8), wh=np.zeros(L, np.float32), idx=np.arange(n0, n1),
             sh_wh=np.zeros(L, np.float32), sh_in=np.zeros(L, np.float32), sh_why=np.zeros(L, np.uint16),   # Phase 198 (log only)
             sh_bus=np.zeros(L, np.float32), sh_flags=np.zeros(L, np.uint8),
             lg_bits=np.zeros(L, np.uint16), lg_pitch=np.zeros(L, np.int8), gst=np.zeros(L, np.uint32),   # Phase 205 (log only)
             gwy=np.zeros(L, np.uint16),
             sh_wk=np.zeros(L, np.float32), bus_on=np.zeros(L, bool), bus=np.full(L, np.nan, np.float32),   # Phase 210 (log only)
             gain=np.zeros(L, np.float32),
             pm_id=np.zeros(L, np.uint16), pm_flags=np.zeros(L, np.uint8), pm_passes=np.zeros(L, np.uint8),   # Phase 212 (log only)
             pm_iv=np.zeros(L, np.uint8), pm_bias=np.zeros(L, np.int8), pm_conf=np.zeros(L, np.uint8), dt_pm=np.zeros(L, np.uint32))
  out["driver_pressed"] = np.zeros(L, bool)
  out["pf_on"] = np.zeros(L, bool)
  out["pf_return"] = np.zeros(L, bool)
  gla, glo = (d["gps_lat"].astype(float), d["gps_lon"].astype(float)) if "gps_lat" in R.series and "gps_lon" in R.series else (None, None)
  gps = s.sm["gpsLocationExternal"] = types.SimpleNamespace(latitude=0.0, longitude=0.0, hasFix=False)
  model, mi, hod = None, 0, -1
  for k in range(n0, n1):
    j = k - n0
    kw, wm, hod_k = R.inputs(k, e.GEAR)
    if models is not None:
      mi = int(np.searchsorted(models[0], d["T"][k], side="right"))
      if mi == 0:
        raise ValueError("start the replay window at or after the first modelV2")
      model = models[1][mi - 1]
    elif j % 5 == 0 or model is None:
      ok = fin(fl[k]) and fin(fr[k]) and fl[k] < -0.5 and fr[k] > 0.5
      km = float(d["k_model"][k]) if fin(float(d["k_model"][k])) else 0.0
      lcs = R.get("lcs", k, 0)
      lp = kw["lane_prob_min"] if ok else 0.0
      st = dict(k=km, dk=0.0, e=(fl[k] + fr[k]) / 2.0 if ok else 0.0, psi=0.0, py=0.0, kl_ratio=1.0,
                width=(fr[k] - fl[k]) if ok else 3.5, wgrow=0.0, xscale=1.0, act_off=0.0, fault=None, fidx=3,
                lcs=int(lcs) if fin(lcs) else 0, lcd=0, pl=lp, pr=lp, ystd=0.01)
      model = e.synth_model(None, log, st, kw["v"]); mi += 1
    cs = s.sm["carState"]
    if replay_can_valid:
      cs.canValid = bool(d["can_valid"][k])
    cs.vEgo = kw["v"]; cs.steeringAngleDeg = kw["wheel"]; cs.steeringPressed = kw["pressed"]; cs.steeringTorque = kw["tq"]
    cs.leftBlinker = kw["blinker"]; cs.rightBlinker = kw["blinker_right"]
    cs.leftBlindspot = kw["bs_l"]; cs.rightBlindspot = kw["bs_r"]
    s.get_lat_active = (lambda sm, aa=kw["lat_active"]: aa)
    s.sm["modelV2"] = model; s.sm.logMonoTime["modelV2"] = mi
    # card.py -> carStateSP of the previous car step
    cc = car.cc
    sp.handFlags = (int(cc.hand_flags) | ((1 << 2) if 1 <= hod <= 4 else 0)) & 0xFF
    sp.steerGuardFlags = int(cc.guard_flags) & 0xFF
    sp.rainWeight = min(1.0, max(0.0, float(cc.rain_w)))
    fz = mz[k - 1] if (mz is not None and k > 0) else None
    sp.mdpsZeroFastDeg = float(fz[0]) if fz is not None else 0.0
    sp.mdpsZeroCompDeg = sp.mdpsZeroFastDeg if cc.mdps_zero_comp_on() else 0.0
    sp.mdpsZeroBusDeg = float(cc.mdps_zero_bus_deg())
    y = R.get("yaw", k)
    if y is not None:
      llk.angularVelocityCalibrated.value = [0.0, 0.0, math.radians(float(y))]
      llk.angularVelocityCalibrated.valid = bool(R.get("yaw_valid", k, -1) == 1)
    s.sm.frame = j; s.sm.recv_frame["liveLocationKalman"] = j
    t = time.thread_time_ns()
    CC, lg = cd.Controls.state_control(s)
    out["dt"][j] = time.thread_time_ns() - t
    f4 = ccsp_fields(s)
    h = zlib.crc32(CC.to_bytes())
    try:
      h = zlib.crc32(lg.to_bytes(), h)
    except Exception:  # noqa: BLE001 - a lateral log that is not a capnp builder
      h = zlib.crc32(repr(lg).encode(), h)
    out["crc"][j] = zlib.crc32(repr((s.desired_curvature, s.curvature, *f4)).encode(), h)
    cmd = float(CC.actuators.steeringAngleDeg)
    out["cmd"][j] = cmd; out["lat"][j] = kw["lat_active"]
    out["fade"][j], out["corner"][j], out["add"][j], out["slip"][j] = f4
    x = dict(kw, cmd=cmd if math.isfinite(cmd) else kw["wheel"], wiper_mode=wm, hod_state=hod_k)
    out["wh"][j] = wh = ccsp_withheld(s)
    out["sh_wh"][j], out["sh_in"][j], out["sh_why"][j] = ccsp_share(s)
    out["lg_bits"][j], out["lg_pitch"][j] = ccsp_log(s)
    out["sh_wk"][j] = ccsp_weak(s)
    s.sm.updated["gpsLocationExternal"] = gla is not None and j % 10 == 0
    if s.sm.updated["gpsLocationExternal"]:
      gps.latitude, gps.longitude, gps.hasFix = float(gla[k]), float(glo[k]), bool(R.get("gps_fix", k, 1 if gla[k] != 0 else 0) == 1)
    t = time.thread_time_ns()
    pmv = ccsp_place(s, int(out["lg_pitch"][j]))
    out["dt_pm"][j] = time.thread_time_ns() - t
    out["pm_id"][j], out["pm_flags"][j], out["pm_passes"][j], out["pm_iv"][j], out["pm_bias"][j], out["pm_conf"][j] = pmv
    if carry:
      x.update(press_fade_deg=f4[0], corner_ahead=f4[1], corner_ahead_add_deg=f4[2], slip_hold_side=f4[3])
      x["lane_avoid_withheld_deg"] = wh   # Phase 183
      x["lane_avoid_first"] = ccsp_first(s)   # Phase 221
      x["hand_gap_cdeg"] = ccsp_gap(s)   # Phase 263
    if mz is not None:
      x["mdps_zero_fast"] = mz[k]
    if replay_can_valid:
      x["can_valid"] = cs.canValid
    car.step(**x)
    if trace is not None:
      trace(x, car.cc)
    out["driver_pressed"][j] = car.cc.driver_pressed
    out["pf_on"][j] = bool(getattr(car.cc, "pf_on", False))
    out["pf_return"][j] = not out["pf_on"][j] and getattr(car.cc, "pf_hold", None) is not None
    hod = hod_k
    out["ccrc"][j] = rc.msg_crc(car.msgs); out["sth"][j] = rc.state_hash(car.cc)
    out["sh_bus"][j] = int(getattr(car.cc, "la_q", 0) or 0) / 10.0; out["sh_flags"][j] = int(getattr(car.cc, "la_why", 0) or 0) & 0xFF
    out["gst"][j], out["gwy"][j] = getattr(car.cc, "gain_log", (0, 0))
    out["bus_on"][j], out["bus"][j], out["gain"][j] = rc.lkas_alt(car.msgs)
  return out


def compare(pa, pb):
  a, b = np.load(pa), np.load(pb)
  if len(a["idx"]) != len(b["idx"]) or (a["idx"] != b["idx"]).any():
    raise SystemExit("different frames")
  row = {k: int((a[k] != b[k]).sum()) for k in KEYS}
  return dict(frames=int(len(a["idx"])), **row), not any(row.values())


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("route", nargs="?"); ap.add_argument("out", nargs="?")
  ap.add_argument("--cmp", nargs=2, metavar=("A", "B")); ap.add_argument("--win", default="full")
  ap.add_argument("--no-carry", action="store_true"); ap.add_argument("--mdps-zero", default="none")
  a = ap.parse_args()
  if a.cmp:
    row, equal = compare(*a.cmp)
    print(row, "EQUAL" if equal else "DIFFERENT")
    raise SystemExit(0 if equal else 1)
  if not a.route or not a.out:
    ap.error("ROUTE.npz OUT.npz needed")
  o = run(a.route, win=a.win, carry=not a.no_carry, mdps_zero=a.mdps_zero)
  np.savez_compressed(a.out, **o)
  x = o["dt"] / 1000.0; la = o["lat"].astype(bool)
  print(f"{os.path.basename(a.route)}: {len(x)} ticks ({int(la.sum())} lateral), carry {not a.no_carry}, state_control mean "
        f"{x.mean():.1f} us p99 {np.percentile(x, 99):.1f}; fade != 0 {int((o['fade'] != 0).sum())}, corner != 0 "
        f"{int((o['corner'] != 0).sum())}, add != 0 {int((o['add'] != 0).sum())}, slip != 0 {int((o['slip'] != 0).sum())}; "
        f"place memory step mean {o['dt_pm'].mean() / 1000.0:.2f} us p99 {np.percentile(o['dt_pm'], 99) / 1000.0:.2f} max "
        f"{o['dt_pm'].max() / 1000.0:.1f}, with a position {int((o['pm_flags'] & 0x60 != 0).sum())}, a place ahead {int((o['pm_id'] != 0).sum())}")


if __name__ == "__main__":
  main()
