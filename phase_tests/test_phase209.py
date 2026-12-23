"""Phase 209 (log and tool only): the lane-open bits take the growth lane_opening_scan.py asks for, and the scan says
how far the car had moved after 2 s, who made the growth, how long a rule on that growth would have had before the hand,
and which gates of the lane terms closed.

controlsd: LANE_OPEN_LOG_M 0.5 -> 0.4. The road case (a lane that widened 0.9 m over 2.5 s, never 0.5 m within a
second) sets a bit now and set none before; with the kill value the bits are those of the build before on every frame;
a bit set with 0.5 is set with 0.4, for the same side; nothing but _lane_open_side reads the constant.
lane_opening_scan.py: the new values on constructed archives, the totals, and the Phase 205 values unchanged."""
import importlib.util
import inspect
import os
import types

import numpy as np
import pytest

import openpilot.selfdrive.controls.controlsd as cd

HERE = os.path.dirname(os.path.abspath(__file__))


def _load(name, path):
  spec = importlib.util.spec_from_file_location(name, path)
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


los = _load("lane_opening_scan_p209", os.path.join(os.path.dirname(HERE), "tools", "i6nv3_bench", "lane_opening_scan.py"))
t205 = _load("test_phase205_tools_p209", os.path.join(HERE, "test_phase205_tools.py"))   # its constructed archives

# The road case, 12-23 evening: the model's two inner lines at the car (y left, y right, p left, p right) on 69 model
# frames (3.4 s at 20 Hz) at 86 -> 79 km/h. The left line moves out first, then the right one; both probabilities fall.
ROAD = [
  (-1.21, 1.42, 0.97, 0.99), (-1.21, 1.41, 0.97, 0.99), (-1.21, 1.40, 0.97, 0.99), (-1.23, 1.39, 0.97, 0.98), (-1.22, 1.40, 0.96, 0.98),
  (-1.20, 1.40, 0.96, 0.98), (-1.18, 1.39, 0.95, 0.96), (-1.19, 1.37, 0.94, 0.95), (-1.20, 1.35, 0.95, 0.95), (-1.21, 1.36, 0.95, 0.95),
  (-1.21, 1.34, 0.95, 0.95), (-1.23, 1.32, 0.95, 0.97), (-1.24, 1.33, 0.95, 0.97), (-1.27, 1.34, 0.95, 0.98), (-1.27, 1.31, 0.94, 0.97),
  (-1.25, 1.33, 0.94, 0.96), (-1.28, 1.33, 0.95, 0.96), (-1.30, 1.32, 0.94, 0.97), (-1.31, 1.32, 0.95, 0.98), (-1.33, 1.33, 0.95, 0.97),
  (-1.35, 1.32, 0.93, 0.93), (-1.33, 1.33, 0.91, 0.91), (-1.35, 1.33, 0.92, 0.90), (-1.37, 1.33, 0.91, 0.88), (-1.39, 1.33, 0.93, 0.91),
  (-1.41, 1.32, 0.89, 0.88), (-1.40, 1.32, 0.90, 0.90), (-1.42, 1.33, 0.85, 0.85), (-1.43, 1.32, 0.89, 0.88), (-1.43, 1.33, 0.90, 0.92),
  (-1.45, 1.33, 0.89, 0.90), (-1.47, 1.35, 0.88, 0.87), (-1.45, 1.36, 0.82, 0.82), (-1.47, 1.37, 0.76, 0.74), (-1.49, 1.37, 0.73, 0.73),
  (-1.49, 1.40, 0.73, 0.74), (-1.47, 1.42, 0.71, 0.73), (-1.47, 1.46, 0.64, 0.64), (-1.48, 1.47, 0.63, 0.65), (-1.49, 1.49, 0.62, 0.64),
  (-1.50, 1.52, 0.56, 0.57), (-1.52, 1.54, 0.62, 0.64), (-1.54, 1.55, 0.69, 0.73), (-1.54, 1.56, 0.66, 0.72), (-1.53, 1.59, 0.62, 0.68),
  (-1.52, 1.61, 0.62, 0.70), (-1.52, 1.63, 0.57, 0.66), (-1.51, 1.64, 0.57, 0.65), (-1.52, 1.66, 0.63, 0.72), (-1.53, 1.68, 0.61, 0.68),
  (-1.53, 1.69, 0.54, 0.64), (-1.53, 1.69, 0.54, 0.62), (-1.55, 1.71, 0.62, 0.71), (-1.55, 1.73, 0.55, 0.60), (-1.56, 1.76, 0.52, 0.58),
  (-1.53, 1.75, 0.47, 0.54), (-1.54, 1.75, 0.51, 0.60), (-1.54, 1.74, 0.47, 0.57), (-1.51, 1.77, 0.48, 0.60), (-1.49, 1.78, 0.48, 0.61),
  (-1.46, 1.81, 0.57, 0.67), (-1.44, 1.82, 0.53, 0.63), (-1.42, 1.82, 0.56, 0.66), (-1.42, 1.81, 0.54, 0.65), (-1.41, 1.81, 0.52, 0.61),
  (-1.38, 1.82, 0.47, 0.53), (-1.39, 1.82, 0.43, 0.50), (-1.37, 1.82, 0.45, 0.52), (-1.38, 1.92, 0.51, 0.47)]


def _mf(key, row):
  return types.SimpleNamespace(key=key, bsm_lane=row)


def _bits(rows, per=1):
  s = types.SimpleNamespace()
  out = []
  for i, row in enumerate(rows):
    for _ in range(per):
      cd._log_step(s, _mf(i, row), False)
    out.append(s._lg.bits)
  return out


# ---- controlsd -----------------------------------------------------------------------------------------------------------

def test_constants():
  assert (cd.LANE_OPEN_LOG_M, cd.LANE_OPEN_LOG_S, cd.LANE_OPEN_LOG_PROB, cd.LANE_OPEN_LOG_FRAMES) == (0.4, 1.0, 0.8, 21)
  assert los.DEPART_M == cd.LANE_OPEN_LOG_M and los.KEEP_P == cd.LANE_OPEN_LOG_PROB          # the tool's own growth and probability
  assert (los.GATE_WIDTH_M, los.GATE_PROB) == (cd.LANE_CENTER_WIDTH_M[1], cd.LANE_CENTER_PROB[0])
  assert (los.SF_LANE_CENTER, los.SF_LANE_AVOID) == (cd.STEER_FLAG_LANE_CENTER, cd.STEER_FLAG_LANE_AVOID)


def test_the_road_case_sets_a_bit_now(monkeypatch):
  w = [r[1] - r[0] for r in ROAD]
  grow = [w[i] - min(w[max(0, i - 20):i + 1]) for i in range(len(w))]
  assert max(grow) == pytest.approx(0.46) and w[-1] - w[0] == pytest.approx(0.67)          # never 0.5 m within a second
  out = _bits(ROAD)
  on = [i for i, b in enumerate(out) if b]
  assert on == [42, 44, 45, 46, 48, 49, 50, 51, 52] and all(grow[i] > 0.4 for i in on)
  # both lines moved out, the left one first; by the time the width is 0.4 m above the narrowest frame of the last second
  # the right line has moved more since that frame: the bit names the right side
  assert [out[i] for i in on] == [cd.LLF_OPEN_RIGHT] * 9
  assert out == _bits(ROAD, per=5)                                                          # 100 Hz: the same per model frame
  monkeypatch.setattr(cd, "LANE_OPEN_LOG_M", 0.5)
  assert not any(_bits(ROAD))                                                               # the build before: no bit


def _random_rows(seed, n=4000):
  r = np.random.default_rng(seed)
  rows, yl, yr, ep = [], -1.6, 1.6, [0, 0]
  for _ in range(n):
    for side in (0, 1):
      if ep[side] == 0 and r.random() < 0.02:
        ep[side] = int(r.integers(5, 25)) * (1 if r.random() < 0.7 else -1)
    yl += 0.02 * float(r.normal()) - 0.05 * np.sign(ep[0])
    yr += 0.02 * float(r.normal()) + 0.05 * np.sign(ep[1])
    ep = [x - int(np.sign(x)) for x in ep]
    yl, yr = min(yl, -1.0), max(yr, 1.0)
    if r.random() < 0.02:
      yl, yr = -1.6, 1.6
    rows.append(None if r.random() < 0.004 else (yl, yr, 0.95 if r.random() < 0.9 else 0.5, 0.95 if r.random() < 0.9 else 0.5))
  return rows


def test_kill_value_gives_the_bits_of_the_build_before(monkeypatch):
  def before(h):
    """_lane_open_side of the build before, written out with its 0.5"""
    yl, yr = h[-1][0], h[-1][1]
    j = min(range(len(h)), key=lambda i: (h[i][1] - h[i][0], i))
    if not (yr - yl) - (h[j][1] - h[j][0]) > 0.5:
      return 0
    left = (h[j][0] - yl) > (yr - h[j][1])
    if not h[j][3 if left else 2] >= 0.8:
      return 0
    return cd.LLF_OPEN_LEFT if left else cd.LLF_OPEN_RIGHT
  rows = _random_rows(5)
  new = _bits(rows)
  monkeypatch.setattr(cd, "LANE_OPEN_LOG_M", 0.5)
  old, win, n = _bits(rows), [], 0
  for i, row in enumerate(rows):
    win = [] if row is None else (win + [row])[-cd.LANE_OPEN_LOG_FRAMES:]
    want = before(win) if win else 0
    assert old[i] == want, i
    assert not old[i] or new[i] == old[i], i          # a bit of the build before is set now as well, for the same side
    n += bool(new[i]) and not old[i]
  assert sum(map(bool, old)) > 100 and n > 50          # ... and more frames carry one


def test_nothing_else_reads_the_growth():
  src = inspect.getsource(cd)
  code = [ln.split("#")[0] for ln in src.splitlines()]
  uses = [ln for ln in code if "LANE_OPEN_LOG_M" in ln]
  assert len(uses) == 2 and uses[0].startswith("LANE_OPEN_LOG_M = ") and "if not (yr - yl) - w0 > LANE_OPEN_LOG_M:" in uses[1]
  # the bits are written by the log step alone and published in the log word alone (Phase 205's own test holds the rest)
  assert sum("_lane_open_side(" in ln for ln in code) == 2


# ---- lane_opening_scan.py ------------------------------------------------------------------------------------------------

def test_new_values_of_an_opening():
  d = t205._opening()                                   # the right line leaves from row 2000; the hand comes at row 2180
  e = los.scan(d)["events"][0]
  assert e["i"] == 2027 and e["hand_s"] == pytest.approx(2.53)
  # 2 s after t0 (row 2127; the hand comes later): the car had moved 0.30 x 127 / 150 m (0.25 x the same by the camera)
  assert e["moved2"] == pytest.approx(0.30 * 127 / 150, abs=2e-3) and e["moved2_f"] == pytest.approx(0.25 * 127 / 150, abs=2e-3)
  # the growth of 0.414 m at row 2027: 0.36 m by the departing line, 0.054 m by the car's own move
  assert e["by"] == pytest.approx(0.36 / (0.36 + 0.30 * 27 / 150), abs=1e-3)
  assert e["lead_s"] == pytest.approx(1.53)             # from row 2027 to the hand
  g = e["gates"]
  assert all(np.isnan(g[k]) for k in ("centre", "release", "wide", "p"))      # no flag column, 4.3 m, probability 0.5 (not under)
  # the hand before the 2 s are over: the move is read at the hand
  e = los.scan(t205._opening(hand=2060))["events"][0]
  assert e["lead_s"] == pytest.approx(0.33) and e["moved2"] == pytest.approx(0.30 * 60 / 150, abs=5e-3)
  # no hand: no lead, the move at 2 s
  e = los.scan(t205._opening(hand=None))["events"][0]
  assert np.isnan(e["lead_s"]) and e["moved2"] == pytest.approx(0.30 * 127 / 150, abs=2e-3)
  # the mirror image gives the same values
  e = los.scan(t205._opening(side="L", push=-200.0))["events"][0]
  assert e["by"] == pytest.approx(0.36 / 0.414, abs=1e-3) and e["moved2"] == pytest.approx(0.254, abs=2e-3) and e["lead_s"] == pytest.approx(1.53)


def test_gates():
  d = t205._opening()
  i = np.arange(len(d["T"]))
  d["sf_ctl"] = np.where(i < 2050, los.SF_LANE_CENTER, 0) | np.where(i >= 2010, los.SF_LANE_AVOID, 0)
  d["ll_p_r"] = np.where(i >= 2100, 0.4, d["ll_p_r"])                    # the departing line under 0.5 from row 2100
  d["ll_y_r"] = np.where(i >= 2140, 3.2, d["ll_y_r"])                    # ... and 4.8 m wide from row 2140
  g = los.scan(d)["events"][0]["gates"]                                  # t0 = row 1927
  assert g == dict(centre=pytest.approx(1.23), release=pytest.approx(0.83), wide=pytest.approx(2.13), p=pytest.approx(1.73))
  d["sf_ctl"] = np.where(i >= 1900, los.SF_LANE_AVOID, 0)                # the centre flag off and the release on before t0
  g = los.scan(d)["events"][0]["gates"]
  assert g["centre"] == 0.0 and g["release"] == 0.0
  d["sf_ctl"] = np.full(len(i), los.SF_LANE_CENTER)                      # neither within 3 s
  g = los.scan(d)["events"][0]["gates"]
  assert np.isnan(g["centre"]) and np.isnan(g["release"])


def test_totals(capsys):
  runs = [los.scan(t205._opening()),                                      # 72 km/h, hand back, moved 0.254 m after 2 s
          los.scan(t205._opening(push=-200.0)),                           # hand with
          los.scan(t205._opening(hand=None)),                             # nothing
          los.scan(t205._arch())]                                         # no opening
  for R in runs:
    assert R["free_band_s"][0] == R["free_band_s"][1] == R["free_band_s"][3] == 0.0 and sum(R["free_band_s"]) == pytest.approx(R["free_s"])
  Tt = los.totals(runs, move_m=0.25)
  assert Tt["n"] == 3 and [b["n"] for b in Tt["bands"]] == [0, 0, 3, 0]
  b = Tt["bands"][2]
  assert (b["lo"], b["hi"]) == (70.0, 95.0) and (b["hand back"], b["hand with"], b["blinker"], b["none"]) == (1, 1, 0, 1)
  assert b["per_hour"] == pytest.approx(3 / b["hours"]) and b["hours"] == pytest.approx(sum(R["free_s"] for R in runs) / 3600.0)
  assert Tt["moved"] == {"n": 3, "hand back": 1, "hand with": 1, "blinker": 0, "none": 1}
  assert Tt["moved_cam"]["n"] == 0                                        # 0.21 m by the camera
  assert Tt["lead_n"] == 2 and Tt["lead_median_s"] == pytest.approx(1.53) and Tt["lead_under_half"] == 0
  assert los.totals(runs)["moved"]["n"] == 0                              # 0.30 m by default: none of the three
  los.print_totals(Tt)
  los.print_gates(runs[0])
  out = capsys.readouterr().out
  assert "70-95 km/h: 3 openings" in out and "hand back 1, hand with 1, blinker 0, nothing 1" in out and "lead" in out


def test_phase205_values_are_unchanged():
  e = los.scan(t205._opening())["events"][0]
  assert e["moved"] == pytest.approx(0.30) and e["moved_f"] == pytest.approx(0.25) and e["peak"] == pytest.approx(0.30)
  assert e["req"] == pytest.approx(3.0) and e["bend"] == pytest.approx(2.0) and e["what"] == "hand back" and e["log"] is None
  a = t205._opening()
  R = los.scan(a)
  assert set(R) >= {"events", "signalled", "free_s", "has_model", "logged", "log_s", "commit", "free_band_s"}
