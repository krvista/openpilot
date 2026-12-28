"""Phase 321: route_extract.py v30 - the rest of the factory camera's 0x1B5 (heading, curvature, curvature rate, departure) and
the model's outer lane lines, own lines and road edges at 0 / 12 / 18.75 m."""
import importlib.util
import os

import numpy as np
import pytest

from opendbc.can.packer import CANPacker
from openpilot.cereal import log

_spec = importlib.util.spec_from_file_location(
  "route_extract", os.path.join(os.path.dirname(__file__), "..", "tools", "i6nv3_bench", "route_extract.py"))
rx = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rx)

PACKER = CANPacker("hyundai_canfd_generated")
GRID = [192.0 * (i / 32) ** 2 for i in range(33)]
CAM = {"Info_LftLnPosVal": -1.71, "Info_RtLnPosVal": 1.52, "Info_LftLnQualSta": 3, "Info_RtLnQualSta": 2,
       "Info_LftLnHdingAnglVal": -0.021, "Info_RtLnHdingAnglVal": 0.034, "Info_LftLnCvtrVal": -0.0025, "Info_RtLnCvtrVal": 0.0031,
       "Info_LftLnCrvtrDrvtvVal": -4.4e-5, "Info_RtLnCrvtrDrvtvVal": 5.2e-5, "Info_LftLnDptSta": 1, "Info_RtLnDptSta": 2}
HELD = ("fcam_hd_l", "fcam_hd_r", "fcam_k_l", "fcam_k_r", "fcam_dk_l", "fcam_dk_r", "ol_y_l0", "ol_y_l12", "ol_y_l18", "ol_y_r0",
        "ol_y_r12", "ol_y_r18", "ol_p_l", "ol_p_r", "ll_y_l12", "ll_y_l18", "ll_y_r12", "ll_y_r18", "re_y_l12", "re_y_l18",
        "re_y_r12", "re_y_r18")


def ev(t, which, n=None):
  e = log.Event.new_message()
  e.logMonoTime = int(round(t * 1e9))
  return e, (e.init(which) if n is None else e.init(which, n))


def route(cam=((0.1, 1, 1.0),), points=33, model_t=(0.1, 0.2), edges=True):
  """0.4 s of carState at 100 Hz; cam: (time, bus, factor on the shape values); lines y = base + slope * distance."""
  msgs = []
  for i in range(40):
    e, s = ev(10.0 + i * 0.01, "carState")
    s.vEgo = 20.0
    msgs.append(e)
  for t, bus, f in cam:
    addr, dat, _ = PACKER.make_can_msg("FR_CMR_03_50ms", 0, {k: v * f if abs(v) < 1 else v for k, v in CAM.items()})
    e, c = ev(10.0 + t, "can", 1)
    c[0].address, c[0].dat, c[0].src = addr, dat, bus
    msgs.append(e)
  for n, t in enumerate(model_t):
    e, d = ev(10.0 + t, "modelV2")
    for line, base in zip(d.init("laneLines", 4), (-5.2, -1.7, 1.8, 5.4), strict=True):
      line.x = GRID[:points]
      line.y = [base + n + 0.01 * x for x in GRID[:points]]
    d.laneLineProbs = [0.85, 0.9, 0.95, 0.15]
    if edges:
      for line, base in zip(d.init("roadEdges", 2), (-6.0, 7.0), strict=True):
        line.x = GRID[:points]
        line.y = [base + n - 0.02 * x for x in GRID[:points]]
      d.roadEdgeStds = [0.3, 0.6]
    msgs.append(e)
  return rx.extract(sorted(msgs, key=lambda m: m.logMonoTime))


def test_grid_points():
  assert [GRID[i] for i in rx.ROAD_PTS] == [0.0, 12.0, 18.75]


def test_factory_camera_shape():
  d = route()
  for key, sig, res in (("hd", "HdingAnglVal", 0.000976563), ("k", "CvtrVal", 1e-6), ("dk", "CrvtrDrvtvVal", 4e-9)):
    for side, name in (("l", "Lft"), ("r", "Rt")):
      assert d[f"fcam_{key}_{side}"][20] == pytest.approx(CAM[f"Info_{name}Ln{sig}"], abs=res)
  assert (d["fcam_dpt_l"][20], d["fcam_dpt_r"][20]) == (1, 2)
  assert (d["fcam_ql"][20], d["fcam_qr"][20]) == (3, 2) and d["fcam_l"][20] == pytest.approx(-1.71, abs=0.004)
  assert d["version"] == 30


def test_bus_1_wins():
  """After the first frame of bus 1 the copies on the other buses are ignored, as for the positions."""
  d = route(cam=((0.1, 0, 0.5), (0.2, 1, 1.0), (0.3, 0, 0.5)))
  assert d["fcam_k_l"][15] == pytest.approx(-0.00125, abs=1e-6)
  assert d["fcam_k_l"][25] == d["fcam_k_l"][35] == pytest.approx(-0.0025, abs=1e-6)


def test_lines_and_edges_held():
  d = route()
  for row, n in ((15, 0), (25, 1)):   # held, not interpolated between the two model frames
    for key, base, slope in (("ol_y_l", -5.2, 0.01), ("ol_y_r", 5.4, 0.01), ("ll_y_l", -1.7, 0.01), ("ll_y_r", 1.8, 0.01),
                             ("re_y_l", -6.0, -0.02), ("re_y_r", 7.0, -0.02)):
      for sfx, x in (("0", 0.0), ("12", 12.0), ("18", 18.75)):
        if key + sfx in d:
          assert d[key + sfx][row] == pytest.approx(base + n + slope * x, abs=1e-5), key + sfx
  assert d["ol_p_l"][20] == pytest.approx(0.85) and d["ol_p_r"][20] == pytest.approx(0.15)


def test_missing_data_is_nan():
  d = route()
  for k in HELD:
    assert len(d[k]) == len(d["T"]) and np.isnan(d[k][:9]).all() and np.isfinite(d[k][11:]).all(), k
  assert (d["fcam_dpt_l"][:9] == -1).all()
  for d in (route(cam=(), model_t=()), route(cam=(), points=2)):
    assert all(np.isnan(d[k]).all() for k in HELD) and (d["fcam_dpt_r"] == -1).all()
  d = route(edges=False)
  assert np.isnan(d["re_y_l12"]).all() and np.isfinite(d["ol_y_l12"][20])
