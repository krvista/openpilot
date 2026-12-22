"""Phase 167: tools/i6nv3_bench/STEERING_RULES.md against the code, both directions.

  document -> code : every backticked CAPITAL_NAME in the document exists in the code (a whole word in the sources
                     below) or is listed in DOC_ONLY; a `NAME = value` the document marks '(출하 값)' (= the shipped
                     value) equals the value in the code.
  code -> document : every boolean switch of CarControllerParams (values.py) and of controlsd is named in the document
                     or listed in LEFT_OUT, with the reason it has no line there.

Keeping it current: the failure message names the entries to add or remove. A switch that gets a line in the document
is REMOVED from LEFT_OUT (the test fails until it is: the list is the record of what the document does not cover); a
new undocumented switch is either documented or added to LEFT_OUT with its group."""
import ast
import os
import re

import phase_tests.harness  # noqa: F401 (sys.path for opendbc)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOC = "tools/i6nv3_bench/STEERING_RULES.md"
VALUES = "opendbc_repo/opendbc/car/hyundai/values.py"
CONTROLSD = "openpilot/selfdrive/controls/controlsd.py"
# where a name in the document may live (python sources and the DBC of the car's bus)
CODE_DIRS = ("opendbc_repo/opendbc/car/hyundai", "opendbc_repo/opendbc/sunnypilot/car/hyundai", "openpilot/selfdrive/controls",
             "openpilot/selfdrive/car", "openpilot/selfdrive/selfdrived", "openpilot/selfdrive/ui", "openpilot/selfdrive/modeld",
             "openpilot/sunnypilot/selfdrive", "openpilot/sunnypilot/modeld_v2", "openpilot/system/hardware",
             "tools/i6nv3_bench/sim", "tools/i6nv3_bench/roadsim_cal")
CODE_FILES = ("opendbc_repo/opendbc/dbc/generator/hyundai/hyundai_canfd.dbc", "opendbc_repo/opendbc/car/lateral.py",
              "openpilot/selfdrive/monitoring/policy.py", "openpilot/common/session_gates.py",
              "openpilot/sunnypilot/models/tuned_alert.py", "openpilot/system/ubloxd/pigeond.py",
              "openpilot/common/hardware/comma/hardware.py", "openpilot/system/manager/manager.py",
              "openpilot/selfdrive/pandad/pandad.cc", "openpilot/sunnypilot/mads/mads.py",
              "openpilot/selfdrive/pandad/panda_safety.cc", "openpilot/selfdrive/locationd/lagd.py")

# names the document uses that are not identifiers in the code: the two road-simulator gate rows of section 10
# (roadsim_cal presets CAL_HI_G1 / CAL_SMALL_G1 with the step input)
DOC_ONLY = frozenset({"CAL_HI_G1_STEP", "CAL_SMALL_G1_STEP"})

# boolean switches without a line in STEERING_RULES.md, by the reason. (33 of 93 at Phase 168; 32 of 88 at Phase 170, which
# removed LFA_HANDOFF, RAIN_LATCH, CURVE_YIELD_CY160, LC_HOLD_TURN_GATE and LC_HOLD_TIMEOUT_RAMP; 29 of 76 after its part 2,
# which removed twelve more, three of them listed here: CURVE_ADVISORY_RATIO, PARKING_V2_GPS_CLEAR_ON_ROAD and
# PARKING_V2_GPS_SIGNATURE; 29 of 78 with CMD_CATCHUP and TX_ENVELOPE_PASSIVE of Phases 162 and 172; 28 of 78 with
# LANE_AVOID_RELEASE documented with Phase 181.)
LEFT_OUT = {
  # CAN / relay plumbing of the solo profile (Phase 72-75): not a steering rule the driver can feel as a rule
  "plumbing": ("ACI_HOLD_ZERO_UNRELAYED", "FIRST_FRAME_ANCHOR", "GW_FOLLOW_EXIT_TAPER", "GW_FOLLOW_MDPS_REF", "LAT_GRANT_GATE",
               "PASSIVE_INDICATE_CAM_FAULT", "TX_GOVERNOR_MIRROR", "WHEEL_OUTRUN_NEEDS_DRIVER",
               "WHEEL_OUTRUN_PASSIVE"),
  # inputs and parsing (no output of their own)
  "inputs": ("BLINKERS_ALT_STATE", "HOD_PARSE", "MDPS_ZERO_FAST_HOD_GRIP_GATE", "LEARN_FREEZE_HOD"),
  # sub-switches of a feature whose main switch is in the document
  "sub-switch": ("ANT_FIRM", "ANT_GAIN_SHADOW", "ANT_JERK", "ANT_UNWIND", "BSM_BLINKER_NO_CONCESSION", "CONF_BLEND_LC_EXEMPT",
                 "GRIP_FLOOR_EPS_PRESSED", "HAND_LANE_GAP_PRESS", "LANE_DROPOUT_EXIT_ON_ONE_LINE",
                 "LANE_DROPOUT_HANDS_OFF", "PARKING_STALE_SIGNATURE_CLEAR", "ROAD_STOP_NO_PARKING", "TURN_EXIT_SOFT_EXEMPT"),
  # structure / efficiency / robustness switches: outputs identical or a guard for inputs that do not occur
  "structure": ("LANE_CENTER_NONFINITE_GUARD", "LANE_STATE_RESET"),
}
_LEFT = frozenset(n for names in LEFT_OUT.values() for n in names)


def _read(rel):
  with open(os.path.join(ROOT, rel), encoding="utf-8", errors="replace") as f:
    return f.read()


def _bool_assigns(body):
  return {s.targets[0].id: s.value.value for s in body
          if isinstance(s, ast.Assign) and len(s.targets) == 1 and isinstance(s.targets[0], ast.Name)
          and isinstance(s.value, ast.Constant) and isinstance(s.value.value, bool)}


def switches():
  """{name: shipped value} of every boolean switch of CarControllerParams and of controlsd (module level)"""
  out = {}
  for n in ast.parse(_read(VALUES)).body:
    if isinstance(n, ast.ClassDef) and n.name == "CarControllerParams":
      out.update(_bool_assigns(n.body))
  out.update(_bool_assigns(ast.parse(_read(CONTROLSD)).body))
  return out


def _doc_words():
  return set(re.findall(r"[A-Za-z_][A-Za-z0-9_]*", _read(DOC)))


def _code_words():
  words = set()
  for d in CODE_DIRS:
    for base, _, files in os.walk(os.path.join(ROOT, d)):
      for f in files:
        if f.endswith(".py"):
          words.update(re.findall(r"[A-Z][A-Z0-9_]{3,}", _read(os.path.join(base, f))))
  for f in CODE_FILES:
    words.update(re.findall(r"[A-Z][A-Z0-9_]{3,}", _read(f)))
  return words


def _value(name):
  """the shipped value of a constant: CarControllerParams, else a module-level assignment under CODE_DIRS"""
  from opendbc.car.hyundai.values import CarControllerParams as P
  if hasattr(P, name):
    return getattr(P, name)
  pat = re.compile(r"^%s\s*=\s*(.+?)\s*(?:#.*)?$" % re.escape(name), re.M)
  for d in CODE_DIRS:
    for base, _, files in os.walk(os.path.join(ROOT, d)):
      for f in files:
        if f.endswith(".py"):
          m = pat.search(_read(os.path.join(base, f)))
          if m:
            return ast.literal_eval(m.group(1))
  raise KeyError(name)


def test_every_name_in_the_document_exists_in_the_code():
  ids = set(re.findall(r"`([A-Z][A-Z0-9_]{3,})\b", _read(DOC)))
  assert len(ids) > 100                                          # (the document's switch table is being read at all)
  code = _code_words()
  missing = sorted(n for n in ids if n not in code and n not in DOC_ONLY)
  assert not missing, f"named in {DOC} but not in the code (fix the document, or add to DOC_ONLY): {missing}"
  stale = sorted(n for n in DOC_ONLY if n in code or n not in ids)
  assert not stale, f"remove from DOC_ONLY: {stale}"


def test_values_the_document_marks_as_shipped_match_the_code():
  marked = re.findall(r"`([A-Z][A-Z0-9_]{3,})\s*=\s*([^`]+)`\s*\(출하 값", _read(DOC))
  assert len(marked) >= 1   # (4 until Phase 170, which removed the LANE_CENTER_I_* switches shipped at their kill value)
  for name, val in marked:
    assert _value(name) == ast.literal_eval(val.strip()), f"{DOC}: `{name} = {val}` is marked as the shipped value; the code has {_value(name)!r}"


def test_every_boolean_switch_is_in_the_document_or_left_out_on_purpose():
  sw = switches()
  assert len(sw) >= 73   # the scan finds them (76 since Phase 170 part 2 removed twelve more; 88 after part 1)
  doc = _doc_words()
  undocumented = sorted(n for n in sw if n not in doc and n not in _LEFT)
  assert not undocumented, f"boolean switches with no line in {DOC}: document them or add them to LEFT_OUT: {undocumented}"
  now_documented = sorted(n for n in _LEFT if n in doc)
  assert not now_documented, f"now named in {DOC}: remove from LEFT_OUT: {now_documented}"
  gone = sorted(n for n in _LEFT if n not in sw)
  assert not gone, f"no longer a boolean switch in the code: remove from LEFT_OUT: {gone}"
  assert sum(len(v) for v in LEFT_OUT.values()) == len(_LEFT)    # (one group per name)
