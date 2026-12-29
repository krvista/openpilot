"""The closed loop: controlsd's lateral code and the car controller of a tree on one road (used by run.py).

Car: bus angle -> transport delay and first-order lag -> wheel angle; + the recorded slow remainder (what the fitted chain
does not explain, below about 0.3 Hz: offsets, twist, road). Wheel angle -> delay and lag -> vehicle model curvature +
its slow remainder. Place: dy, dpsi = the car beside the recorded path and its heading against it (+ right),
  d dy = v dpsi, d dpsi = v (curvature - recorded curvature).
Model: the recorded action plus its fitted answer to dy and dpsi at the camera frame's time, -(a dy + b v dpsi) / v^2.
The plan behind the action: the curvature the recorded car drove afterwards plus (action - that curvature at the action
time) with the fitted growth around the action time and a fade of 1/s beyond it (an assumption: not in the logs).
The lines ahead come from the fused lane seen from the simulated car, plus the
model's own reading errors at 0 / 12 / 18.75 m (held beyond)."""
import inspect
import math
import types
import zlib

import numpy as np

import common as C

END_S = 3.0                # the last seconds of a road are only looked at
ACTION_S = 0.42
FAR = np.array([0.0, 12.0, 18.75])
OPTIONS = dict(delay_ms=0.0, jump=0.0, slow=0.0, weak=0.0, push=0.0, weak_std=0.0, weak_err=0.0)
EVERY_S, FIRST_S = 15.0, 7.0      # disturbances start FIRST_S into a road and repeat


def fill(x):
  x = np.asarray(x, float)
  ok = np.isfinite(x)
  return np.interp(np.arange(len(x)), np.flatnonzero(ok), x[ok]) if ok.any() else np.zeros(len(x))


class Road:
  def __init__(self, path, fit, seed):
    d = self.d = dict(np.load(path))
    n = self.n = len(d["T"])
    from fit import lag, vm
    self.v = np.maximum(d["v_raw"].astype(float), 1.0)
    self.bus, self.mdps, self.ang = fill(d["tx_step_angle"]), fill(d["mdps_ang2_hold"]), d["ang"].astype(float)
    w, t = fit["wheel"], fit["turn"]
    self.kv = vm(d)
    self.res_w = C.smooth(self.mdps - w["gain"] * lag(self.bus, w["delay"], w["tau"]), 0.5)
    self.k_path = d["lane_k_path"].astype(float)
    self.res_k = C.smooth(self.k_path - t["gain"] * lag(self.mdps * self.kv, t["delay"], t["tau"]), 0.5)
    self.twist = C.smooth(self.ang - self.mdps, 0.3)
    self.yl, self.yr = d["lane_yl"].astype(float), d["lane_yr"].astype(float)
    self.k_lane = d["lane_k_lane"].astype(float)
    # the recorded path as a map
    m = 1200
    ks = np.r_[C.smooth(self.k_path, 0.2), np.full(m, self.k_lane[-100:].mean())]
    vv = np.r_[self.v, np.full(m, self.v[-1])]
    self.vv = vv
    self.psi = np.cumsum(ks * vv) * C.DT
    self.X, self.Y = np.cumsum(np.cos(self.psi) * vv) * C.DT, np.cumsum(np.sin(self.psi) * vv) * C.DT
    self.s = np.cumsum(vv) * C.DT
    self.kref = ks
    e = lambda y: np.r_[y, np.full(m, y[-1])]  # noqa: E731
    self.L = e(self.yl), e(self.yr)
    age = np.nan_to_num(d["frame_age_ms"].astype(float), nan=60.0)
    # model frames: the row that sees the frame first, the action, the row of the camera image
    t20, k20 = d["t20"], d["k20"]
    self.row = np.searchsorted(d["T"], t20)
    ok = self.row < n
    self.row, self.k20 = self.row[ok], k20[ok].astype(float)
    a = age[self.row]
    a = np.where((a > 20) & (a < 200), a, 60.0)
    self.img = np.maximum(self.row - np.round(a / 10).astype(int), 0)
    self.noise = self._noise(seed)

  def lines(self, f, dy, dpsi, xs):
    """y of the left / right true line at xs ahead of the car standing dy beside row f of the path, heading dpsi"""
    s1 = self.s[f] + xs[-1] * 1.15 + 20.0
    j = np.arange(max(f - 40, 0), min(int(np.searchsorted(self.s, s1)) + 2, len(self.s)), 4)
    h = self.psi[f] + dpsi
    x0, y0 = self.X[f] - math.sin(self.psi[f]) * dy, self.Y[f] + math.cos(self.psi[f]) * dy
    c, sn = math.cos(h), math.sin(h)
    out = []
    for q in self.L:
      px, py = self.X[j] - np.sin(self.psi[j]) * q[j] - x0, self.Y[j] + np.cos(self.psi[j]) * q[j] - y0
      out.append(np.interp(xs, np.maximum.accumulate(px * c + py * sn), -px * sn + py * c))
    return out

  def _noise(self, seed):
    d, m = self.d, len(self.row)
    N = np.zeros((m, 2, 3))
    for i, (r, f) in enumerate(zip(self.row, self.img, strict=True)):
      t = self.lines(int(f), 0.0, 0.0, FAR)
      for q, z in ((0, "l"), (1, "r")):
        N[i, q] = [float(d["ll_y_" + z + s][r]) for s in ("", "12", "18")] - t[q]
    N = np.nan_to_num(np.clip(N, -1.0, 1.0))
    if seed:          # the same errors from another moment of the road
      rng = np.random.default_rng([seed, zlib.crc32(np.asarray(d["t20"]).tobytes())])
      N = np.roll(N, int(rng.integers(m // 5, m - m // 5)), axis=0)
    return N


def bump(t, t0, length, ramp):
  x = t - t0
  return 0.0 if x < 0 or x > length else min(1.0, x / ramp if ramp > 0 else 1.0)


def simulate(path, tree, fit, seed=0, opt=None):
  """run one road; tree = run.Tree (the tree's modules)"""
  o = dict(OPTIONS, **(opt or {}))
  R = Road(path, fit, seed)
  d, n, dt, v = R.d, R.n, C.DT, R.v
  rc, ch, e = tree.rc, tree.chain, tree.e184
  route = rc.Route(path)
  s, cd, log = e.mk_controls(real_vm=True)
  car = e.Car()
  s.sm.alive = {"carStateSP": True, "liveLocationKalman": True}
  s.sm.seen = dict(s.sm.alive); s.sm.frame = 0; s.sm.recv_frame = {"liveLocationKalman": 0}
  ns = types.SimpleNamespace
  sp = s.sm["carStateSP"] = ns(handFlags=0, steerGuardFlags=0, rainWeight=0.0, mdpsZeroFastDeg=0.0, mdpsZeroCompDeg=0.0, mdpsZeroBusDeg=0.0)
  llk = s.sm["liveLocationKalman"] = ns(angularVelocityCalibrated=ns(value=[0.0, 0.0, 0.0], valid=False))
  s.desired_curvature = float(d["k_ctrl"][0])
  for nm, q in (("stiffnessFactor", "lp_stiff"), ("steerRatio", "lp_sr"), ("angleOffsetDeg", "lp_ao")):
    setattr(s.sm["vehicleParameters"], nm, float(np.median(d[q])))
  roll = d["lp_roll"].astype(float)
  W, K, M = fit["wheel"], fit["turn"], fit["model_used"]
  dw = W["delay"] / dt + o["delay_ms"] / 1000 / dt
  aw, ak = 1 - math.exp(-dt / W["tau"]), 1 - math.exp(-dt / max(K["tau"], 1e-3))
  dk = K["delay"] / dt
  T_IDX, XS = np.asarray(e._T, float), np.asarray(e._X, float)
  XL = XS.tolist()
  # the part of the plan the car did not follow: small at the car, 1 at the action time, grows on for 0.2 s, then fades
  SHAPE = np.maximum(1.0 + M["grow"] * (np.minimum(T_IDX, ACTION_S + 0.2) - ACTION_S), 0.0) * np.exp(-M["fade"] * np.maximum(T_IDX - ACTION_S - 0.2, 0.0))
  close = int(C.PRE_S / dt)
  N = n - int(END_S / dt)
  bus, wh, kc = R.bus.copy(), R.mdps.copy(), R.k_path.copy()       # recorded values until the loop closes
  dy, dp = np.zeros(n + 1), np.zeros(n + 1)
  gain, cmd, act = np.zeros(n), np.zeros(n), np.zeros(n)
  # sx starts settled on the recorded signal
  xw, xk = R.bus[0], R.mdps[0] * R.kv[0]
  side = 1 if zlib.crc32(np.asarray(d["t20"]).tobytes()) & 1 else -1
  mz = d["mz_fast"].astype(float) if "mz_fast" in d else np.zeros(n)
  nb = d["mz_nb"] if "mz_nb" in d else np.zeros(n)
  # what controlsd hands the car controller beside the command; an older tree has fewer of them
  known = inspect.signature(e.Car.step).parameters
  carry = [(p, getattr(ch, f)) for p, f in (("lane_avoid_withheld_deg", "ccsp_withheld"), ("lane_avoid_first", "ccsp_first"),
                                            ("hand_gap_cdeg", "ccsp_gap")) if hasattr(ch, f) and p in known]
  hod, mi, model, blend = -1, -1, None, 0.0
  lost = False
  pm = np.minimum(d["ll_p_l"], d["ll_p_r"]).astype(float)
  kv, rk, rw = R.kv, R.res_k, R.res_w

  def at(x, i):
    i = max(i, 0.0); j = int(i); f = i - j
    return x[j] * (1 - f) + x[min(j + 1, n - 1)] * f if f else x[j]

  def frame(m, k):
    f = int(R.img[m])
    y_, p_ = float(dy[f]), float(dp[f])
    vf = v[f]
    t = k * dt - C.PRE_S - FIRST_S
    ev = t % EVERY_S if t >= 0 else -1.0
    a_c = float(np.interp(vf * 3.6, M["v_kmh"], M["b"]))
    ka = R.k20[m] - (M["a"] * y_ + a_c * vf * p_) / vf ** 2
    ahead = f + T_IDX * 100
    grid = np.arange(len(R.kref))
    kr = np.interp(ahead, grid, R.kref)
    mis = ka - float(np.interp(f + ACTION_S * 100, grid, R.kref))
    kp = kr + mis * SHAPE
    vx = np.interp(ahead, grid, R.vv)
    psi = np.r_[0.0, np.cumsum(0.5 * (kp[1:] * vx[1:] + kp[:-1] * vx[:-1]) * np.diff(T_IDX))]
    px = np.r_[0.0, np.cumsum(0.5 * (vx[1:] * np.cos(psi[1:]) + vx[:-1] * np.cos(psi[:-1])) * np.diff(T_IDX))]
    py = np.r_[0.0, np.cumsum(0.5 * (vx[1:] * np.sin(psi[1:]) + vx[:-1] * np.sin(psi[:-1])) * np.diff(T_IDX))]
    l, r = R.lines(f, y_, p_, XS)
    gl = gr = 1.0
    if o["weak_err"] and 0 <= ev < 6.0:
      gl, gr = (1.0, o["weak_err"]) if side > 0 else (o["weak_err"], 1.0)
    l = l + gl * np.interp(XS, FAR, R.noise[m, 0]); r = r + gr * np.interp(XS, FAR, R.noise[m, 1])
    false = o["jump"] * bump(ev, 0.0, 1.5, 0.0) + o["slow"] * bump(ev, 0.0, 5.0, 3.0)
    if false:          # one line reads closer to the car than it is
      if side > 0:
        r = r - false
      else:
        l = l + false
    pl, pr = float(d["ll_p_l"][k]), float(d["ll_p_r"][k])
    sl, sr = float(d["ll_std_l"][k]), float(d["ll_std_r"][k])
    if 0 <= ev < 6.0:
      if o["weak"]:
        pl, pr = (pl, min(pr, o["weak"])) if side > 0 else (min(pl, o["weak"]), pr)
      if o["weak_std"]:
        sl, sr = (sl, max(sr, o["weak_std"])) if side > 0 else (max(sl, o["weak_std"]), sr)
    ln = lambda y: ns(x=XL, y=y.tolist())  # noqa: E731
    act_ = float(ka)
    return ns(action=ns(desiredCurvature=act_), position=ns(x=px.tolist(), y=py.tolist(), yStd=[0.01] * 33),
              orientationRate=ns(z=(kp * vx).tolist()), velocity=ns(x=vx.tolist()), orientation=ns(z=psi.tolist()),
              laneLines=[ln(l - 3.5), ln(l), ln(r), ln(r + 3.5)], laneLineProbs=[0.5, pl, pr, 0.5], laneLineStds=[0.2, sl, sr, 0.2],
              meta=ns(laneChangeState=log.LaneChangeState.off, laneChangeDirection=log.LaneChangeDirection.none))

  for k in range(N):
    # the car
    xw += aw * (at(bus, k - 1 - dw) - xw)
    if k >= close:
      blend = min(1.0, (k - close + 1) / 50.0)
      w_ = W["gain"] * xw + rw[k]
      wh[k] = blend * w_ + (1 - blend) * R.mdps[k]
    xk += ak * (at(wh, k - dk) * kv[k] - xk)
    if k >= close:
      kc[k] = blend * (K["gain"] * xk + rk[k]) + (1 - blend) * R.k_path[k]
      dp[k + 1] = dp[k] + v[k] * (kc[k] - R.k_path[k]) * dt
      dy[k + 1] = dy[k] + v[k] * dp[k] * dt
      if o["push"]:
        t = k * dt - C.PRE_S - FIRST_S
        if t >= 0 and t % EVERY_S < 1.0:
          dy[k + 1] += side * o["push"] * dt
      if abs(dy[k + 1]) > 2.0:
        lost = True; N = k; break
    # inputs
    kw, wm, hod_k = route.inputs(k, e.GEAR)
    if k >= close:
      mq = round(wh[k] * 10) / 10.0
      kw["wheel"] = round((wh[k] + R.twist[k]) * 10) / 10.0
      kw["wheel_rate"] = (wh[k] - wh[k - 4]) / (4 * dt)
      kw["mdps_angle_2"] = mq
      kw.pop("mdps_step_can", None)
      if kw["gw_req_angle"] is not None:
        kw["gw_req_angle"] += round((bus[k - 2] - R.bus[k - 2]) * 10) / 10.0
    while mi + 1 < len(R.row) and R.row[mi + 1] <= k:
      mi += 1; model = None
    if model is None:
      model = frame(max(mi, 0), k)
      kw_p = min(model.laneLineProbs[1:3]); act_now = model.action.desiredCurvature
    kw["lane_prob_min"] = kw_p
    cs = s.sm["carState"]
    cs.vEgo = kw["v"]; cs.steeringAngleDeg = kw["wheel"]; cs.steeringPressed = kw["pressed"]; cs.steeringTorque = kw["tq"]
    cs.leftBlinker = kw["blinker"]; cs.rightBlinker = kw["blinker_right"]
    cs.leftBlindspot = kw["bs_l"]; cs.rightBlindspot = kw["bs_r"]
    s.sm["vehicleParameters"].roll = float(roll[k])
    s.get_lat_active = (lambda sm, aa=kw["lat_active"]: aa)
    s.sm["modelV2"] = model; s.sm.logMonoTime["modelV2"] = mi + 2
    cc = car.cc
    sp.handFlags = (int(cc.hand_flags) | ((1 << 2) if 1 <= hod <= 4 else 0)) & 0xFF
    sp.steerGuardFlags = int(cc.guard_flags) & 0xFF
    sp.rainWeight = min(1.0, max(0.0, float(cc.rain_w)))
    sp.mdpsZeroFastDeg = float(mz[k - 1]) if k else 0.0
    sp.mdpsZeroCompDeg = sp.mdpsZeroFastDeg if cc.mdps_zero_comp_on() else 0.0
    sp.mdpsZeroBusDeg = float(cc.mdps_zero_bus_deg())
    llk.angularVelocityCalibrated.value = [0.0, 0.0, float(kc[k]) * v[k]]
    llk.angularVelocityCalibrated.valid = True
    s.sm.frame = k; s.sm.recv_frame["liveLocationKalman"] = k
    CC, _ = cd.Controls.state_control(s)
    f4 = ch.ccsp_fields(s)
    c_ = float(CC.actuators.steeringAngleDeg)
    x = dict(kw, cmd=c_ if math.isfinite(c_) else kw["wheel"], wiper_mode=wm, hod_state=hod_k, press_fade_deg=f4[0], corner_ahead=f4[1],
             corner_ahead_add_deg=f4[2], slip_hold_side=f4[3], mdps_zero_fast=(float(mz[k]), float(mz[k]), int(nb[k])))
    for name, get in carry:
      x[name] = get(s)
    msgs = car.step(**x)
    hod = hod_k
    on, b, g = rc.lkas_alt(msgs)
    cmd[k], act[k], gain[k] = c_, act_now, g if on else 0.0
    if k >= close - int(math.ceil(dw)) - 60:     # the bus of the new code from just before the loop closes
      bus[k] = b if on else bus[k - 1]
  q = slice(0, N)
  y = dy[:N]
  f32 = lambda a: np.asarray(a, np.float32)  # noqa: E731
  return dict(wheel=f32(wh[q]), bus=f32(bus[q]), gain=f32(gain[q]), cmd=f32(cmd[q]), act=f32(act[q]), k_car=np.asarray(kc[q]), v=f32(v[q]),
              dy=f32(y), off=f32(y - 0.5 * (R.yl + R.yr)[q]), yl=f32(R.yl[q] - y), yr=f32(R.yr[q] - y), k_lane=np.asarray(R.k_lane[q]),
              lost=np.array(lost))


def recorded(path):
  """the recording in the form of a run"""
  d = dict(np.load(path))
  N = len(d["T"]) - int(END_S / C.DT)
  q = slice(0, N)
  yl, yr = d["lane_yl"], d["lane_yr"]
  return dict(wheel=fill(d["mdps_ang2_hold"])[q].astype(np.float32), bus=fill(d["tx_step_angle"])[q].astype(np.float32),
              k_car=d["lane_k_path"][q], v=d["v_raw"][q].astype(np.float32),
              off=(-0.5 * (yl + yr))[q].astype(np.float32), yl=yl[q].astype(np.float32), yr=yr[q].astype(np.float32), k_lane=d["lane_k_lane"][q],
              cmd=d["cc_used"][q].astype(np.float32), dy=np.zeros(N, np.float32), lost=np.array(False))
