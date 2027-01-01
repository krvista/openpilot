"""Phase 329 guard tables (tests only - no product code).

Three places where a name has to be entered by hand in more than one list, each pinned as a table that is DERIVED from
the code and compared with a hand-kept verdict per (list, name):

  a. the steps that move the bus angle after the governor (carcontroller.py), their shift registers, and the four lists
     that name shifts one by one: the bus-shift sum for the log / the lag learner (mdps_zero_bus_deg), the relay check
     (_gw_relayed), the relay bit's exemption in the clone comparison (_p145_same) and the single shifts card.py logs;
  b. the blinker / lane-change source sets of the car controller: which reader takes the driver's lamp, op's own
     blinker, op's lane change and the lane-change hold (lc_on) of this frame or of the frame before;
  c. the lane state of controlsd.py against its three hand-written reset lists (lateral off: the block before the
     longitudinal reset and the else of the lane section; the non-finite hold inside the lane section).

A verdict is: in the list, an exemption (EXEMPT_*: the reason, found in the code or its documents) or an open
point (OPEN_*: missing, and no reason is written anywhere - recorded so that it cannot grow unseen; it is not a
statement that the gap is right). A new step, reader or state name fails here until it has a verdict in every list.
"""
import ast
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CC_PATH = os.path.join(ROOT, "opendbc_repo", "opendbc", "car", "hyundai", "carcontroller.py")
VAL_PATH = os.path.join(ROOT, "opendbc_repo", "opendbc", "car", "hyundai", "values.py")
CARD_PATH = os.path.join(ROOT, "openpilot", "selfdrive", "car", "card.py")
CTL_PATH = os.path.join(ROOT, "openpilot", "selfdrive", "controls", "controlsd.py")
EXT_PATH = os.path.join(ROOT, "openpilot", "sunnypilot", "selfdrive", "controls", "controlsd_ext.py")
LAGD_PATH = os.path.join(ROOT, "openpilot", "selfdrive", "locationd", "lagd.py")
REPORT_PATH = os.path.join(ROOT, "tools", "i6nv3_bench", "ROUTE8_REPORT.md")

_CACHE = {}


def text(path):
  if path not in _CACHE:
    with open(path, encoding="utf-8") as f:
      _CACHE[path] = f.read()
  return _CACHE[path]


def tree(path):
  key = ("ast", path)
  if key not in _CACHE:
    _CACHE[key] = ast.parse(text(path))
  return _CACHE[key]


def functions(path):
  """every function of the file by name (methods and module functions; the names are unique where it matters here)"""
  return {n.name: n for n in ast.walk(tree(path)) if isinstance(n, ast.FunctionDef)}


def seg(path, node):
  return ast.get_source_segment(text(path), node)


def self_names(src):
  """attribute names read as self.x or getattr(self, 'x', ...) in a piece of source"""
  return set(re.findall(r"\bself\.([a-z_][a-z0-9_]*)\b(?!\()", src)) | set(re.findall(r"getattr\(self, '([a-z_0-9]+)'", src))


def is_self_attr(n):
  return isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == "self"


# ================================================================ a. the bus-shift table

# step (in call order) -> the register(s) that hold what it has put on the bus angle, None = it never moves the angle
STEPS = (
  ("_mdps_zero_comp", ("mzc_bus_c",)),           # Phase 155
  ("_cmd_catchup_bus", ("cc_q",)),               # Phase 162
  ("_lane_avoid_bus", ("la_q",)),                # Phase 183
  ("_preturn_off_wire", ("pto_c",)),             # Phase 182
  ("_pull_away_cut", None),                      # Phase 203: the gain only
  ("_press_floor", ("pf_last_c", "pf_base_c")),  # Phase 217: the lean is the difference of the two (no register of its own)
  ("_avoid_first_off_wire", ("af_c",)),          # Phase 221
  ("_hand_lane_gap_wire", ("hlg_c",)),           # Phase 263
  ("_letgo_hold_first", ("lgh_c",)),             # Phase 325
)
SHIFTS = ("mzc_bus_c", "cc_q", "la_q", "pto_c", "pf", "af_c", "hlg_c", "lgh_c")   # 'pf' = the press floor's pair
PF_PAIR = ("pf_last_c", "pf_base_c")

EXEMPT_SHIFT = {
  ("sum", "hlg_c"):
    ("written in the Phase 263 section of the report: the lag learner adds this sum to the request to get the angle that "
    "was sent, and this shift only gives back a part of pressFadeDeg, which the sum never held - adding it would make "
    "that angle wrong; the angle really sent on such a frame is logged on its own (finalBusAngleDeg)"),
  ("clone", "pf"):
    ("the relay check does not read the press floor's registers at all, so a clone and the controller cannot come to "
    "different relay bits through them (asserted below: a name the check does not read needs no entry here)"),
}
# card.py logs single parts of the sum for one analysis (Phase 198) and claims no complete list: a shift that is not
# logged there on its own needs its reason here, one by one
EXEMPT_CARD = {
  "mzc_bus_c": "logged on its own as carStateSP.mdpsZeroCompDeg (the zero-offset shift, from the car controller's own accessor)",
  "cc_q": "a part of the sum only: no message field of its own was made for it (Phase 162)",
  "af_c": "a part of the sum only; it is a part of la_q, which is logged, taken off again (Phase 221)",
  "hlg_c": "not in the sum for its written reason; the angle really sent is logged on its own (finalBusAngleDeg)",
  "pf": "not in the sum (open point above); the angle really sent is logged on its own (finalBusAngleDeg)",
  "lgh_c": ("in the sum (mdpsZeroBusDeg) and in the angle really sent (finalBusAngleDeg); no message field of its own: the "
            "stage shows in the log as the sum less its logged parts on frames after a let-go below 60 km/h"),
}
OPEN_SHIFT = {
  ("sum", "pf"):
    ("the press floor's lean is on the bus and not in the sum; the lag learner drops estimates near a press by "
    "carState.steeringPressed only, the floor also opens on the car controller's own press test (driver_pressed)"),
  ("relay", "pf"):
    ("the relay check compares the car's request with angles that do not carry the press floor's lean: beyond the "
    "tolerance the relay bit reads 'not relayed' on such a frame (the bit is log only)"),
  ("clone", "mzc_bus_c"): "read by the relay check, not in the clone comparison's exemption (a clone never steps it)",
  ("clone", "cc_q"): "as mzc_bus_c",
  ("clone", "af_c"): "as mzc_bus_c (it is a part of la_q, which is named, but travels back on its own frames)",
  ("clone", "hlg_c"): "as mzc_bus_c",
}


def _frame_function():
  return functions(CC_PATH)["create_canfd_msgs"]


def _bus_assignments():
  """every assignment to the local bus_tx in the frame function, in source order: (line, the called method or None, node)"""
  out = []
  for n in ast.walk(_frame_function()):
    if isinstance(n, ast.Assign):
      names = [t.id for tgt in n.targets for t in (tgt.elts if isinstance(tgt, ast.Tuple) else [tgt]) if isinstance(t, ast.Name)]
      if "bus_tx" in names:
        call = n.value.func.attr if isinstance(n.value, ast.Call) and is_self_attr(n.value.func) else None
        out.append((n.lineno, call, n))
  return sorted(out, key=lambda x: x[0])


def _shift_table():
  """the car controller's table of bus shifts and the lists it makes from it, evaluated from the source"""
  ns = {}
  for n in tree(CC_PATH).body:
    if isinstance(n, ast.Assign) and seg(CC_PATH, n.targets[0]) in ("_BUS_SHIFTS", "_SHIFTS_SUM", "_SHIFTS_RELAY", "_SHIFTS_CLONE"):
      exec(seg(CC_PATH, n), ns)  # noqa: S102 (the repository's own source)
  return ns["_BUS_SHIFTS"], ns


def _lists():
  """the hand-kept lists, read from the code: list name -> the set of shift names it holds"""
  fn = functions(CC_PATH)
  ret = [n for n in ast.walk(fn["mdps_zero_bus_deg"]) if isinstance(n, ast.Return)]
  assert len(ret) == 1
  # the one table and the three lists made from it; each reader uses its own list and names no other shift
  rows, made = _shift_table()
  assert len({r[0] for r in rows}) == len(rows)
  assert seg(CC_PATH, ret[0]) == "return sum(getattr(self, n, 0) for n in _SHIFTS_SUM if n != 'mzc_bus_c' or self.mdps_zero_comp_on()) / 10.0"
  relay_src = seg(CC_PATH, fn["_gw_relayed"])
  assert "first, second = ([getattr(self, n, 0) for n in names] for names in _SHIFTS_RELAY)\n    if any(first):\n" in relay_src
  assert re.findall(r"req -= ([^#\n]*[^# \n])", relay_src) == ["sum(first) / 10.0", "sum(second) / 10.0"]
  same_src = seg(CC_PATH, fn["_p145_same"])
  assert re.search(r"if k in \('gw_relay', 'gw_flags'\) and any\(getattr\(self, n, None\) is not None if how == 'runs' else getattr\(self, n, 0\)\n"
                   r" +for n, how in _SHIFTS_CLONE\):\n", same_src), "the relay bit's exemption in the clone comparison"
  for name in ("mdps_zero_bus_deg", "_gw_relayed", "_p145_same"):
    assert not self_names(seg(CC_PATH, fn[name])) & ({r[0] for r in rows} | set(PF_PAIR)), name
  total, relay, clone = set(made["_SHIFTS_SUM"]), set(sum(made["_SHIFTS_RELAY"], ())), {n for n, _ in made["_SHIFTS_CLONE"]}
  card = set(re.findall(r"getattr\(self\.CI\.CC, '([a-z_0-9]+)'", text(CARD_PATH)))

  def fold(names):
    return {("pf" if x in PF_PAIR else x) for x in names if x in SHIFTS or x in PF_PAIR}

  return {"sum": fold(total), "relay": fold(relay), "clone": fold(clone), "card": fold(card)}, relay


def test_the_steps_that_set_the_bus_angle_are_the_table():
  got = _bus_assignments()
  calls = [c for _, c, _ in got if c is not None]
  assert calls == [s for s, _ in STEPS], calls
  # the only other writer is the output check's passive frame (Phase 327): the wheel angle, after every step
  plain = [(line, n) for line, c, n in got if c is None]
  assert [seg(CC_PATH, n) for _, n in plain] == ["_oc_wire, gain_tx, bus_tx = False, 0.0, meas_angle_for_panda"]
  assert plain[0][0] > max(line for line, c, _ in got if c is not None)
  fn = functions(CC_PATH)
  for step, regs in STEPS:
    src = seg(CC_PATH, fn[step])
    if regs is None:
      # it hands the angle back as it came: every return's angle is the argument itself
      rets = [n for n in ast.walk(fn[step]) if isinstance(n, ast.Return)]
      assert rets and all(isinstance(r.value, ast.Tuple) and seg(CC_PATH, r.value.elts[1]) == "bus_tx" for r in rets), step
    else:
      for r in regs:
        assert re.search(rf"\bself\.{r}\b|'{r}'", src), (step, r)
  assert set(SHIFTS) == {("pf" if r in PF_PAIR else r) for _, regs in STEPS if regs for r in regs}


def test_the_output_check_sits_after_the_last_step_and_before_the_packer():
  src, fn = text(CC_PATH), _frame_function()
  body = seg(CC_PATH, fn)
  last_step = max(body.index(f"self.{s}(") for s, _ in STEPS)
  grab, check, log, pack = (body.index(s) for s in (
    "gain_tx = self._grab_gain_fall(", "if (CarControllerParams.OUTPUT_CHECK and", "# Phase 205 (log only, card.py -> carStateSP)",
    "hyundaicanfd.create_steering_messages(self.packer"))
  assert last_step < grab < check < log < pack
  # between the grab step's call and the check nothing else touches the two values
  between = body[grab:check]
  assert between.count("gain_tx =") == 1 and "bus_tx =" not in between and "bus_tx, " not in between.split("_grab_gain_fall(")[0]
  # the packer gets the checked values and the checked active bit
  tail = body[pack:pack + 700]
  assert "apply_angle=bus_tx" in tail and "effective_aci_gain=gain_tx" in tail and "wire_active=_oc_wire" in tail
  assert src.count("wire_active=_oc_wire") == 1


def test_every_shift_has_a_verdict_in_every_list():
  lists, _ = _lists()
  assert lists == {"sum": {"mzc_bus_c", "cc_q", "la_q", "pto_c", "af_c", "lgh_c"},
                   "relay": {"mzc_bus_c", "cc_q", "la_q", "pto_c", "af_c", "hlg_c", "lgh_c"},
                   "clone": {"la_q", "pto_c", "lgh_c"},
                   "card": {"la_q", "pto_c"}}, lists
  for name in ("sum", "relay", "clone"):
    for s in SHIFTS:
      verdicts = [s in lists[name], (name, s) in EXEMPT_SHIFT, (name, s) in OPEN_SHIFT]
      assert sum(verdicts) == 1, (name, s, verdicts)
  for (name, s), why in list(EXEMPT_SHIFT.items()) + list(OPEN_SHIFT.items()):
    assert name in lists and s in SHIFTS and s not in lists[name] and (len(why) > 20 or why.startswith("as ")), (name, s)
  # card.py logs single steps of the sum on their own; it claims no complete list, only that each is a part of the sum
  assert lists["card"] <= lists["sum"]
  for s in SHIFTS:
    assert (s in lists["card"]) != (s in EXEMPT_CARD), s
  assert all(len(why) > 20 for why in EXEMPT_CARD.values())
  assert "CS_SP.mdpsZeroCompDeg" in text(CARD_PATH) and "sp.finalBusAngleDeg = " in text(os.path.join(os.path.dirname(CARD_PATH), "steering_log.py"))
  assert "two of the steps in mdpsZeroBusDeg on their own" in text(CARD_PATH)


def test_the_table_makes_the_lists_as_they_were_typed():
  """the order and the two subtractions of the relay check, and which registers count while they are not 0 / while they exist"""
  rows, made = _shift_table()
  assert [r[0] for r in rows] == [s for s in SHIFTS if s != "pf"]      # every shift with a register of its own, in call order
  assert made["_SHIFTS_SUM"] == ("mzc_bus_c", "cc_q", "la_q", "pto_c", "af_c", "lgh_c")
  assert made["_SHIFTS_RELAY"] == (("mzc_bus_c", "cc_q", "la_q", "pto_c"), ("af_c", "hlg_c", "lgh_c"))
  assert made["_SHIFTS_CLONE"] == (("la_q", "moves"), ("pto_c", "moves"), ("lgh_c", "runs"))


def test_the_reasons_of_the_shift_exemptions_still_hold():
  lists, relay_names = _lists()
  # (clone, *): the clone comparison's exemption is about the relay bit, so only names the relay check reads count
  assert not set(PF_PAIR) & relay_names
  for s in SHIFTS:
    if s != "pf" and s not in relay_names:
      assert ("clone", s) not in OPEN_SHIFT
  # the relay bit is log only: one writer of gw_relay, one reader (the flags word)
  src = text(CC_PATH)
  assert len(re.findall(r"self\.gw_relay\b(?! *=)", src)) == 1 and "(self.gw_relay, GW_RELAY)" in src
  # (sum, hlg_c): the documented reason is still in the report, and the sum is still what the lag learner reads
  assert "`carStateSP.mdpsZeroBusDeg` 에는 이 단계의 이동량이 없다" in text(REPORT_PATH)
  assert 'getattr(msg, "mdpsZeroBusDeg", 0.0)) - float(getattr(msg, "mdpsZeroCompDeg", 0.0))' in text(LAGD_PATH)
  # (sum, pf) is open because the two press tests differ: the lag learner's is carState.steeringPressed, the floor's
  # context also takes the car controller's own press test
  assert "if msg.steeringPressed:\n        self.last_press_raw_t = t" in text(LAGD_PATH)
  assert "fr_grip = bool(CS.out.steeringPressed) or self.driver_pressed" in src


# ================================================================ b. the blinker / lane-change source sets

LAMP, OP_BLINKER, OP_LC, LC_ON = "driver's lamp", "op's blinker", "op's lane change", "lane-change hold"
# reader -> (the sources it takes, which frame's lc_on it sees: None = it does not read it)
SOURCE_SETS = {
  "ay_bl_age": ((LAMP, OP_BLINKER, OP_LC), None),                 # Phase 176: the yield curve's keep test
  "lgl_bl_age": ((LAMP, OP_BLINKER, OP_LC, LC_ON), "last"),       # Phase 264: the let-go lift
  "_press_floor": ((LAMP, OP_BLINKER, OP_LC, LC_ON), "this"),     # Phase 217
  "_hand_lane_gap_wire": ((LAMP, OP_BLINKER, OP_LC, LC_ON), "this"),   # Phase 263
  "_letgo_hold_first": ((LAMP, OP_BLINKER, OP_LC, LC_ON), "this"),     # Phase 325 (and Phase 264's age of the same sources)
  "_grab_gain_fall": ((LAMP, OP_BLINKER, OP_LC, LC_ON), "this"),  # Phase 319 / 326
}
FULL_SET = "bool(blinker_on or CC.leftBlinker or CC.rightBlinker or self.lc_on or op_lc_active)"


def _sources(expr):
  out = []
  for name, pat in ((LAMP, r"\bblinker_on\b|\bturn\b"), (OP_BLINKER, r"CC\.leftBlinker\b.*CC\.rightBlinker\b"),
                    (OP_LC, r"\bop_lc_active\b|lateralLaneChangeActive|\bturn\b"), (LC_ON, r"self\.lc_on\b")):
    if re.search(pat, expr, re.S):
      out.append(name)
  return tuple(out)


def test_the_blinker_source_sets_are_the_table():
  src, fn = text(CC_PATH), functions(CC_PATH)
  body = seg(CC_PATH, _frame_function())
  # the two names every set is built from
  assert "    blinker_on = bool(CS.out.leftBlinker or CS.out.rightBlinker)\n" in body
  assert "    op_lc_active = bool(getattr(self._cc_sp, 'lateralLaneChangeActive', False))\n" in body
  got = {}
  # set 1 (no lc_on): the yield curve's blinker age, written in the frame function itself
  m = re.search(r"_bl = \((blinker_on[^\n]*\n[^\n]*)\)\n\s+self\.ay_bl_age = 0 if _bl else", body)
  assert m, "ay_bl_age"
  got["ay_bl_age"] = (_sources(m.group(1)), None)
  # set 2 (lc_on of the frame before): the let-go lift's age; 'turn' is the lamp or op's lane change, handed in by the caller
  lift = seg(CC_PATH, fn["_letgo_lift"])
  m = re.search(r"self\.lgl_bl_age = 0 if \(([^\n]*)\) else", lift)
  assert m, "lgl_bl_age"
  assert "self._letgo_lift(CC, fr_clean, fr_grip, _tqa, blinker_on or op_lc_active," in body
  got["lgl_bl_age"] = (_sources(m.group(1)), "last" if body.index("self._letgo_lift(") < body.index("self._gain_caps(") else "this")
  # set 3 (lc_on of this frame): the four last steps get one and the same value, made right after the step that writes lc_on
  assert body.count(FULL_SET) == 1 and src.count(FULL_SET) == 1
  assert re.search(r"self\._gain_caps\([^#]*?\)\n    _turn_any = bool\(", body)
  assert len(re.findall(r"\b_turn_any\b", src)) == 5
  for step in ("_press_floor", "_hand_lane_gap_wire", "_letgo_hold_first", "_grab_gain_fall"):
    at = body.index(f"self.{step}(")
    call = body[at:body.index("_turn_any", at) + len("_turn_any")]
    # (the expression belongs to this call: no other step's call lies between; the panda window helper is no step)
    assert call.count("self._") - call.count("self._press_floor_window(") == 1 or step == "_press_floor", step
    got[step] = (_sources(FULL_SET), "this" if at > body.index("self._gain_caps(") else "last")
  assert got == SOURCE_SETS, got
  # no further reader of op's own blinker: these six, the blind-spot side test of op's lane change, and the side of the
  # lamp the grab step's hand-over gets (Phase 326: the driver's lamp or op's, per side)
  left = [ln.strip() for ln in src.splitlines()
          if re.search(r"\bCC\.(left|right)Blinker\b", ln) and not ln.strip().startswith("#") and FULL_SET not in ln]
  assert left == [
    "self.lgl_bl_age = 0 if (turn or CC.leftBlinker or CC.rightBlinker or self.lc_on) else min(self.lgl_bl_age + 1, 10**6)",
    "op_lc_toward_bsm = op_lc_active and ((bool(CC.leftBlinker) and self.blind_left_hold > 0)",
    "or (bool(CC.rightBlinker) and self.blind_right_hold > 0))",
    "_bl = (blinker_on or bool(CC.leftBlinker) or bool(CC.rightBlinker)",
    "int(bool(CS.out.leftBlinker or CC.leftBlinker)) - int(bool(CS.out.rightBlinker or CC.rightBlinker)),",
    # (the two packers that put op's blinker into other messages: not readers of a manoeuvre)
    "can_sends.extend(hyundaicanfd.create_ccnc(self.packer, self.CAN, self.CP.openpilotLongitudinalControl, CC.enabled, CC.hudControl, CC.leftBlinker,",
    "CC.rightBlinker, CS.msg_161, CS.msg_162, CS.msg_1b5, CS.is_metric, CS.out, CS.main_cruise_enabled,",
    "can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))",
  ], left


def test_the_lane_change_hold_is_written_in_one_step_only():
  """'this frame' and 'last frame' above mean: before or after the one step that writes lc_on"""
  fn = functions(CC_PATH)
  writers = set()
  for name, f in fn.items():
    for n in ast.walk(f):
      if isinstance(n, (ast.Assign, ast.AugAssign)):
        tgts = n.targets if isinstance(n, ast.Assign) else [n.target]
        for t in tgts:
          for e in (t.elts if isinstance(t, ast.Tuple) else [t]):
            if is_self_attr(e) and e.attr == "lc_on":
              writers.add(name)
  assert writers == {"__init__", "_gain_caps"}, writers
  assert seg(CC_PATH, _frame_function()).count("self._gain_caps(") == 1
  # the readers before that call see the frame before: the let-go lift's two reads, and the keep of that lift
  body = seg(CC_PATH, _frame_function())
  cut = body.index("self._gain_caps(")
  assert len(re.findall(r"self\.lc_on\b", body[:cut])) == 1 and "self.lgl_keep = bool(blinker_on and solo and not fr_grip and not self.lc_on" in body[:cut]
  assert len(re.findall(r"self\.lc_on\b", body[cut:])) == 1
  assert len(re.findall(r"self\.lc_on\b", seg(CC_PATH, fn["_letgo_lift"]))) == 2
  # each of the five readers before Phase 325 keeps its own 'frames since' register and its own hold length; the let-go
  # window's first stage (Phase 325) has none: it reads Phase 264's (lgl_bl_age)
  val = text(VAL_PATH)
  for reg, const in (("ay_bl_age", "ACCEL_YIELD_CURVE_BLINKER_FRAMES"), ("lgl_bl_age", "LETGO_LIFT_BLINKER_FRAMES"),
                     ("pf_blink", "PRESS_FLOOR_BLINKER_FRAMES"), ("hlg_blink", "HAND_LANE_GAP_BLINKER_FRAMES"),
                     ("ggf_blink", "GRAB_GAIN_FALL_BLINKER_FRAMES")):
    assert reg in text(CC_PATH) and re.search(rf"^  {const} *= *\d+", val, re.M), (reg, const)


# ================================================================ c. the lane state and its three reset lists

# missing from the lateral-off reset (the else of the lane section), each with its reason
EXEMPT_LANE_OFF = {
  "_ant_pkey": "the key of a cache: the plan profile is computed again whenever the model frame is another one",
  "_ant_kp": "the cached profile of that key",
  "_ant_entry": "the cached curve entry of that key",
  "_ant_hold": ("frames left of the hold-off after a press; a fresh controller has 0, the least restrictive value - a "
               "count kept over a lateral-off period can only keep the anticipation terms at 0 for its rest"),
  "_lc_rs": ("the smoothed line confidence of the road, kept warm on purpose (its docstring); a fresh controller has "
            "1.0, the least restrictive value - a kept one can only lower the lane weight until it has risen again"),
  "_lc_wh_afu": ("written before it is read on every frame with the weight at 1, and the reset puts the weight "
                "(_lc_wh_af) to 1"),
  "_lc_wh_bsl": ("frames since a vehicle in the left blind spot: counted on every frame, whatever the lateral state is "
                "(its docstring) - it is a fact about the road, not about op's steering"),
  "_lc_wh_bsr": "as _lc_wh_bsl, right side",
  "lane_oneside": ("the factory-camera mismatch record (Phase 130): one object, made once, stepped on every frame "
                  "whatever the lateral state is; log only as shipped (LANE_ONESIDE_LOG off)"),
  "_lc_whn_side": ("set to 0 by the inner share itself on its first frame after the reset (the reset empties "
                  "_lc_whn_past, and a share without that history starts over)"),
}
# read by the publisher and missing from the non-finite hold's ramp
EXEMPT_LANE_HOLD = {
  "_side_room": "log only (sideShiftCm): the shift itself stays for the next good frame",
  "_lc_wh_af": ("a weight on the share, not an amount: the car takes that percentage of the share it has on the bus, "
               "and the share itself follows the ramp"),
}
# every other lane state is not in the ramp by one rule, written at the hold itself
HOLD_RULE = "the held command already contains the term; states kept as they are"
# the dropout hold's state and the lateral-off block before the longitudinal reset
EXEMPT_DROPOUT_OFF = {
  "lane_dropout_armed": "written at the block: a one-frame steer fault must not grant a second hold",
  "lane_dropout_rearm_frames": ("the count toward arming again; it belongs to lane_dropout_armed (set to 0 wherever "
                               "that is cleared, read only while it is False)"),
  "lane_dropout_hold_k": "set when a hold starts, read only while one is on (the block ends the hold)",
  "lane_dropout_out": "as lane_dropout_hold_k",
  "lane_dropout_unwind_frames": "as lane_dropout_hold_k",
  "lane_dropout_v_max": "as lane_dropout_hold_k",
}


def _me(f):
  """the names the controller goes by inside a function: self, or the first parameter of a module function"""
  return {"self"} | ({f.args.args[0].arg} if isinstance(f, ast.FunctionDef) and f.args.args else set())


def _is_attr(n, me):
  return isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in me


def _stores(node, me=("self",)):
  """controller attributes written under a node: plain / augmented / tuple assignments, and x.clear() on one"""
  out = set()
  for n in ast.walk(node):
    if _is_attr(n, me) and isinstance(n.ctx, (ast.Store, ast.Del)):
      out.add(n.attr)
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "clear" and _is_attr(n.func.value, me):
      out.add(n.func.value.attr)
  return out


def _calls(node, fn, me=("self",)):
  out = set()
  for n in ast.walk(node):
    if isinstance(n, ast.Call):
      f = n.func
      if _is_attr(f, me) and f.attr in fn:
        out.add(f.attr)
      elif isinstance(f, ast.Name) and f.id in fn and n.args and isinstance(n.args[0], ast.Name) and n.args[0].id in me:
        out.add(f.id)
  return out


def _lane_nodes():
  """the lane section of state_control (the if on CC.latActive that calls _lane_center), the non-finite hold inside it,
  and the lateral-off block before the longitudinal reset"""
  sc = functions(CTL_PATH)["state_control"]
  ifs = [n for n in ast.walk(sc) if isinstance(n, ast.If)]
  lane = [n for n in ifs if seg(CTL_PATH, n.test) == "CC.latActive" and "self._lane_center(" in seg(CTL_PATH, n)]
  assert len(lane) == 1
  hold = [n for n in ast.walk(lane[0]) if isinstance(n, ast.If) and "self._model_nonfinite_frames > 0" in seg(CTL_PATH, n.test)]
  assert len(hold) == 1
  off = [n for n in ifs if seg(CTL_PATH, n.test) == "not CC.latActive" and "self.LaC.reset()" in seg(CTL_PATH, n)]
  assert len(off) == 1
  return sc, lane[0], hold[0], off[0]


def _share_reset(kind):
  """the statements _lane_share_reset runs for one kind of reset (hold / off / fault)"""
  fn = functions(CTL_PATH)["_lane_share_reset"]
  top = [n for n in fn.body if isinstance(n, ast.If)]
  assert len(top) == 1 and len(fn.body) == 2               # (the docstring and one if / elif / else)
  hold, off = top[0], top[0].orelse[0]
  assert seg(CTL_PATH, hold.test) == 'kind == "hold"' and seg(CTL_PATH, off.test) == 'kind == "off"'
  return {"hold": hold.body, "off": off.body, "fault": off.orelse}[kind]


def _with_share_reset(stmts, kind):
  """what a reset block writes, the lane share's part included; and that it asks for its own kind"""
  src = "\n".join(seg(CTL_PATH, s) for s in stmts)
  assert re.findall(r'_lane_share_reset\(self, "(\w+)"', src) == [kind]
  out = set()
  for s in stmts:
    out |= _stores(s)
  for s in _share_reset(kind):
    out |= _stores(s)
  return out


def _lane_state():
  """the lane state, from the code: every self attribute written by the lane section and by the functions it calls
  (to any depth), by the _lane_* methods state_control calls beside it, and the names the two shares build from a prefix"""
  fn = functions(CTL_PATH)
  sc, lane, _, _ = _lane_nodes()
  todo = list(_calls(ast.Module(body=lane.body, type_ignores=[]), fn) | {c for c in _calls(sc, fn) if c.startswith("_lane_")})
  seen, names = set(), set()
  for stmt in lane.body:
    names |= _stores(stmt)
  prefixes, suffixes = set(), set()
  while todo:
    f = todo.pop()
    if f in seen:
      continue
    seen.add(f)
    names |= _stores(fn[f], _me(fn[f]))
    todo += list(_calls(fn[f], fn, _me(fn[f])))
    args = fn[f].args
    for a, d in zip(args.args[len(args.args) - len(args.defaults):], args.defaults, strict=True):
      if a.arg == "st":
        prefixes.add(d.value)
    for n in ast.walk(fn[f]):
      if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "setattr":
        m = re.match(r"st \+ ['\"](\w+)['\"]", seg(CTL_PATH, n.args[1]))
        assert m, seg(CTL_PATH, n)
        suffixes.add(m.group(1))
  # the second prefix is handed over at the one call site of the inner share
  prefixes |= set(re.findall(r'self\._lane_share_deg\([^\n]*, "(_lc_\w+)"\)', seg(CTL_PATH, fn["_lane_share"])))
  names |= {p + s for p in prefixes for s in suffixes}
  return names, seen


def test_the_lane_state_is_what_the_table_knows():
  names, seen = _lane_state()
  assert {"_lane_center", "_lane_inner_share", "_lane_avoid_first", "_lane_share_deg", "_lane_withheld_curve", "_lane_bsm_sides", "_lane_share",
          "_entry_lead", "_anticipate"} <= seen
  assert {"_lc_wh_g", "_lc_wh_cut", "_lc_whn_g", "_lc_whn_cut"} <= names        # (the names built from a prefix)
  assert all(n.startswith(("_lc_", "_lcb_", "_ant_", "_entry_lead_", "_press_", "_opening_", "_side_room")) or n == "lane_oneside" for n in names), sorted(names)
  assert 40 <= len(names) <= 60, len(names)


def test_every_lane_state_is_reset_at_lateral_off_or_has_a_reason():
  names, _ = _lane_state()
  _, lane, _, off = _lane_nodes()
  reset = _with_share_reset(lane.orelse, "off")
  missing = names - reset
  assert missing == set(EXEMPT_LANE_OFF), (sorted(missing - set(EXEMPT_LANE_OFF)), sorted(set(EXEMPT_LANE_OFF) - missing))
  assert reset <= names, sorted(reset - names)             # (the list resets nothing that is not lane state)
  assert all(len(why) > 20 or why.startswith("as ") or "cached" in why for why in EXEMPT_LANE_OFF.values())
  # the two lateral-off lists run on the same frames; the first one holds none of these names (they are all in the second)
  assert not _stores(off) & names
  # the reasons, where the code can say them
  ctl, fn = text(CTL_PATH), functions(CTL_PATH)
  assert 'if getattr(self, "_ant_pkey", None) != key:' in ctl
  assert "ok = (usable_ctx and hold == 0 and" in seg(CTL_PATH, fn["_anticipate"])
  assert "self._lc_rs = 1.0" in seg(CTL_PATH, fn["__init__"]) or "self._lc_rs = 1.0" in ctl
  assert "so rain entry has a warm estimate" in seg(CTL_PATH, fn["_lane_rain_fade"])
  first = seg(CTL_PATH, fn["_lane_avoid_first"])
  assert first.index("if w >= 1.0:") < first.index("self._lc_wh_afu = ") < first.index("side * self._lc_wh_afu")
  share_off = "\n".join(seg(CTL_PATH, n) for n in _share_reset("off"))
  assert "self._lc_wh_af = 1.0" in share_off
  assert "Run on every frame, whatever the share" in seg(CTL_PATH, fn["_lane_bsm_sides"])
  assert "self._lane_bsm_sides(CS)" not in seg(CTL_PATH, lane)
  inner = seg(CTL_PATH, fn["_lane_inner_share"])
  assert inner.index("if past is None or kp is None") < inner.index("self._lc_whn_side = 0") < inner.index("side != self._lc_whn_side")
  assert "self._lc_whn_past, self._lc_whn_d = None, []" in share_off
  one = seg(CTL_PATH, fn["_lane_oneside_update"])
  assert 'if not hasattr(self, "lane_oneside"):' in one and re.search(r"^LANE_ONESIDE_LOG = False$", ctl, re.M)
  assert "self._lane_oneside_update(model_v2)" in seg(CTL_PATH, fn["state_control"]) and "self._lane_oneside_update(" not in seg(CTL_PATH, lane)


def test_the_non_finite_hold_ramps_what_is_published():
  names, _ = _lane_state()
  _, lane, hold, _ = _lane_nodes()
  ramp = _with_share_reset(hold.body, "hold")
  assert ramp == {"_ant_firm", "_ant_add_deg", "_lc_wh_deg", "_lc_wh_part", "_lc_wh_inner", "_lc_wh_weak", "_lc_wh_why"}, sorted(ramp)
  assert ramp <= names
  # (the amounts follow the ramp itself)
  assert "self._ant_add_deg = float(getattr(self, '_ant_add_deg', 0.0)) * float(_nf_ramp)" in seg(CTL_PATH, hold)
  assert '_lane_share_reset(self, "hold", float(_nf_ramp))' in seg(CTL_PATH, hold)
  held = "\n".join(seg(CTL_PATH, n) for n in _share_reset("hold"))
  for n in ("_lc_wh_deg", "_lc_wh_part", "_lc_wh_inner", "_lc_wh_weak"):
    assert f"self.{n} = float(getattr(self, '{n}', 0.0)) * x" in held, n
  # what leaves the process: the lane state the publisher reads
  published = set(re.findall(r"getattr\(self, '(_[a-z_]+)'", text(EXT_PATH))) | set(re.findall(r"\('\w+', '(_lc_\w+)'\)", text(EXT_PATH)))
  published &= names
  assert published == ramp | set(EXEMPT_LANE_HOLD), sorted(published ^ (ramp | set(EXEMPT_LANE_HOLD)))
  assert not ramp & set(EXEMPT_LANE_HOLD)
  # every other state stays, by the rule written at the hold
  assert HOLD_RULE in seg(CTL_PATH, hold)
  cc = text(CC_PATH)
  assert "off = int(round(min(pct, 100) * self.la_q / 100.0))" in cc and "'laneAvoidFirstPct'" in cc


def test_the_dropout_state_and_the_first_lateral_off_list():
  fn = functions(CTL_PATH)
  _, _, _, off = _lane_nodes()
  cls = [n for n in ast.walk(tree(CTL_PATH)) if isinstance(n, ast.ClassDef) and "state_control" in {f.name for f in n.body if isinstance(f, ast.FunctionDef)}]
  assert len(cls) == 1
  state = {n for n in _stores(cls[0]) if n.startswith("lane_dropout")}
  assert len(state) == 12, sorted(state)
  reset = {n for n in _stores(off) if n.startswith("lane_dropout")}
  assert state - reset == set(EXEMPT_DROPOUT_OFF), sorted((state - reset) ^ set(EXEMPT_DROPOUT_OFF))
  sc = seg(CTL_PATH, fn["state_control"])
  assert "# lane_dropout_armed is deliberately NOT reset: a one-frame steer fault must not grant a second hold" in seg(CTL_PATH, off) or \
         "# lane_dropout_armed is deliberately NOT reset: a one-frame steer fault must not grant a second hold" in sc
  # the pair: wherever armed is cleared the count is cleared with it, and the count is only advanced while not armed
  assert sc.count("self.lane_dropout_armed = False") == sc.count("self.lane_dropout_armed = False; self.lane_dropout_rearm_frames = 0") == 2
  assert "if not self.lane_dropout_armed:\n          self.lane_dropout_rearm_frames = " in sc
  # the hold's own values: all four are set in the branch that starts a hold, and read only under 'self.lane_dropout'
  start = sc[sc.index("          self.lane_dropout = True\n"):]
  start = start[:start.index("elif self.lane_dropout:")]
  for n in ("lane_dropout_hold_k", "lane_dropout_out", "lane_dropout_unwind_frames", "lane_dropout_v_max"):
    assert f"self.{n} = " in start, n
  assert "counter = self.lane_dropout and self.lane_dropout_hold_k" in sc
  assert "self.lane_dropout = False   # Phase 39" in seg(CTL_PATH, off)
