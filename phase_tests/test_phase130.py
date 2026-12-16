"""Phase 130 (report §152, t173 lens r2_lineswap gate F; c7 12-05 00:49:12-21): FACTORY-CAMERA ONE-SIDED MISMATCH FLAG.
CarState reads the factory camera's own lane lines (FR_CMR_03_50ms 0x1B5, published natively on the ECAN on this HDA2-ALT
CCNC car; input only, never gates canValid, stale -> unknown), card.py mirrors them into carStateSP.fcamLane*, controlsd
latches controlsState.laneOneSide when one model line lies > 0.4 m outside the factory line while the other side agrees
within 0.15 m for 0.3 s, and logs the per-side mismatch. LOG ONLY as shipped (LANE_ONESIDE_GATE = False): steering is
bit-identical; with the gate on the lane-centre terms are zeroed while latched and come back over 1.5 s.
Kill: FCAM_LINES_PARSE = False (values.py), LANE_ONESIDE_LOG = False (controlsd.py); LANE_ONESIDE_GATE = False (shipped)."""
import math
import types

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
from phase_tests.harness import make_cp
from phase_tests.harness_noncontrol import FakeParams  # noqa: F401 (stub install side effect)
from phase_tests import test_noncontrol_controlsd_state as H
from phase_tests.test_phase89 import ctl_model
import openpilot.selfdrive.controls.controlsd as cd
import openpilot.selfdrive.controls.lib.lane_oneside as lo

# real 10 Hz samples from the route extracts (model lines at the car and the factory camera's FR_CMR_03 lines)
C7_0049 = [  # 000000c7 T 2459.83-2477.13, 10 Hz: model yl, yr, pl, pr, stdl, stdr, factory yl, yr, min quality
  (-1.60, 1.60, 0.99, 1.00, 0.06, 0.05, -1.62, 1.58, 3), (-1.59, 1.59, 0.99, 1.00, 0.06, 0.05, -1.59, 1.56, 3),
  (-1.61, 1.60, 1.00, 1.00, 0.05, 0.04, -1.58, 1.57, 3), (-1.55, 1.57, 0.99, 1.00, 0.05, 0.04, -1.57, 1.55, 3),
  (-1.55, 1.57, 0.99, 1.00, 0.05, 0.04, -1.59, 1.54, 3), (-1.52, 1.55, 0.99, 1.00, 0.05, 0.04, -1.61, 1.52, 3),
  (-1.55, 1.57, 0.99, 1.00, 0.05, 0.04, -1.61, 1.53, 3), (-1.55, 1.56, 0.99, 1.00, 0.05, 0.04, -1.59, 1.53, 3),
  (-1.57, 1.57, 0.99, 1.00, 0.05, 0.04, -1.57, 1.53, 3), (-1.56, 1.57, 0.99, 1.00, 0.05, 0.04, -1.56, 1.54, 3),
  (-1.56, 1.58, 1.00, 1.00, 0.05, 0.04, -1.58, 1.55, 3), (-1.56, 1.59, 1.00, 1.00, 0.04, 0.04, -1.59, 1.57, 3),
  (-1.55, 1.62, 1.00, 1.00, 0.04, 0.04, -1.57, 1.57, 3), (-1.53, 1.62, 0.99, 1.00, 0.05, 0.04, -1.58, 1.60, 3),
  (-1.55, 1.62, 0.99, 1.00, 0.04, 0.04, -1.56, 1.62, 3), (-1.55, 1.63, 0.99, 1.00, 0.05, 0.04, -1.55, 1.60, 3),
  (-1.54, 1.66, 1.00, 1.00, 0.05, 0.04, -1.52, 1.62, 3), (-1.51, 1.64, 1.00, 1.00, 0.04, 0.04, -1.51, 1.63, 3),
  (-1.52, 1.65, 1.00, 1.00, 0.04, 0.04, -1.49, 1.62, 3), (-1.49, 1.64, 1.00, 1.00, 0.04, 0.04, -1.54, 1.61, 3),
  (-1.51, 1.66, 0.99, 1.00, 0.05, 0.04, -1.52, 1.63, 3), (-1.50, 1.64, 0.99, 1.00, 0.05, 0.04, -1.51, 1.64, 3),
  (-1.56, 1.67, 1.00, 1.00, 0.05, 0.04, -1.53, 1.62, 3), (-1.54, 1.65, 1.00, 1.00, 0.05, 0.04, -1.53, 1.62, 3),
  (-1.56, 1.67, 1.00, 1.00, 0.04, 0.04, -1.53, 1.62, 3), (-1.54, 1.64, 1.00, 1.00, 0.04, 0.04, -1.52, 1.62, 3),
  (-1.55, 1.65, 1.00, 1.00, 0.05, 0.04, -1.54, 1.60, 3), (-1.53, 1.62, 1.00, 1.00, 0.04, 0.04, -1.55, 1.60, 3),
  (-1.53, 1.64, 1.00, 1.00, 0.05, 0.04, -1.53, 1.60, 3), (-1.53, 1.61, 1.00, 1.00, 0.05, 0.04, -1.53, 1.60, 3),
  (-1.57, 1.63, 0.99, 1.00, 0.05, 0.04, -1.52, 1.59, 3), (-1.54, 1.61, 1.00, 1.00, 0.04, 0.04, -1.52, 1.59, 3),
  (-1.56, 1.63, 1.00, 1.00, 0.05, 0.04, -1.52, 1.58, 3), (-1.54, 1.61, 1.00, 1.00, 0.04, 0.04, -1.53, 1.58, 3),
  (-1.56, 1.62, 1.00, 1.00, 0.05, 0.04, -1.56, 1.57, 3), (-1.55, 1.60, 1.00, 1.00, 0.05, 0.04, -1.55, 1.55, 3),
  (-1.59, 1.60, 1.00, 1.00, 0.05, 0.04, -1.57, 1.56, 3), (-1.58, 1.57, 1.00, 1.00, 0.05, 0.04, -1.59, 1.54, 3),
  (-1.60, 1.59, 1.00, 1.00, 0.05, 0.04, -1.56, 1.52, 3), (-1.59, 1.57, 1.00, 1.00, 0.05, 0.04, -1.57, 1.51, 3),
  (-1.60, 1.55, 1.00, 1.00, 0.05, 0.04, -1.58, 1.50, 3), (-1.61, 1.55, 1.00, 1.00, 0.05, 0.04, -1.65, 1.53, 3),
  (-1.62, 1.55, 1.00, 1.00, 0.05, 0.04, -1.67, 1.52, 3), (-1.63, 1.55, 1.00, 1.00, 0.05, 0.04, -1.66, 1.51, 3),
  (-1.67, 1.53, 1.00, 1.00, 0.05, 0.04, -1.65, 1.50, 3), (-1.67, 1.54, 1.00, 1.00, 0.04, 0.04, -1.59, 1.49, 3),
  (-1.66, 1.53, 1.00, 1.00, 0.04, 0.04, -1.66, 1.48, 3), (-1.66, 1.53, 1.00, 1.00, 0.04, 0.04, -1.65, 1.48, 3),
  (-1.65, 1.52, 1.00, 1.00, 0.05, 0.04, -1.65, 1.46, 3), (-1.64, 1.54, 1.00, 1.00, 0.05, 0.04, -1.68, 1.48, 3),
  (-1.64, 1.55, 1.00, 1.00, 0.05, 0.04, -1.68, 1.49, 3), (-1.67, 1.55, 1.00, 1.00, 0.05, 0.04, -1.65, 1.50, 3),
  (-1.67, 1.54, 1.00, 1.00, 0.05, 0.04, -1.64, 1.49, 3), (-1.67, 1.55, 1.00, 1.00, 0.05, 0.04, -1.65, 1.47, 3),
  (-1.66, 1.54, 1.00, 1.00, 0.05, 0.04, -1.62, 1.48, 3), (-1.65, 1.54, 1.00, 1.00, 0.05, 0.04, -1.61, 1.47, 3),
  (-1.63, 1.54, 1.00, 1.00, 0.05, 0.04, -1.62, 1.49, 3), (-1.62, 1.54, 0.99, 1.00, 0.05, 0.04, -1.62, 1.50, 3),
  (-1.65, 1.54, 0.99, 1.00, 0.05, 0.04, -1.63, 1.49, 3), (-1.66, 1.53, 0.99, 1.00, 0.05, 0.04, -1.65, 1.47, 3),
  (-1.66, 1.55, 1.00, 1.00, 0.05, 0.04, -1.65, 1.49, 3), (-1.64, 1.54, 1.00, 1.00, 0.05, 0.04, -1.64, 1.50, 3),
  (-1.64, 1.55, 1.00, 1.00, 0.05, 0.04, -1.65, 1.49, 3), (-1.61, 1.54, 1.00, 1.00, 0.05, 0.04, -1.65, 1.46, 3),
  (-1.64, 1.54, 0.99, 1.00, 0.05, 0.04, -1.67, 1.45, 3), (-1.64, 1.50, 0.99, 1.00, 0.05, 0.04, -1.66, 1.44, 3),
  (-1.68, 1.50, 0.99, 1.00, 0.05, 0.04, -1.67, 1.43, 3), (-1.64, 1.50, 0.99, 1.00, 0.05, 0.04, -1.69, 1.41, 3),
  (-1.65, 1.50, 0.99, 1.00, 0.05, 0.04, -1.70, 1.42, 3), (-1.66, 1.48, 0.99, 1.00, 0.05, 0.04, -1.63, 1.42, 3),
  (-1.67, 1.51, 0.99, 0.99, 0.05, 0.04, -1.66, 1.43, 3), (-1.62, 1.50, 0.98, 0.99, 0.06, 0.04, -1.63, 1.46, 3),
  (-1.68, 1.54, 0.98, 0.99, 0.07, 0.04, -1.67, 1.47, 3), (-1.68, 1.51, 0.98, 0.99, 0.08, 0.04, -1.64, 1.45, 3),
  (-1.67, 1.54, 0.99, 1.00, 0.06, 0.04, -1.62, 1.46, 3), (-1.62, 1.54, 0.99, 1.00, 0.06, 0.04, -1.62, 1.50, 3),
  (-1.61, 1.55, 0.99, 1.00, 0.06, 0.05, -1.62, 1.51, 3), (-1.61, 1.55, 0.99, 0.99, 0.07, 0.04, -1.67, 1.52, 3),
  (-1.63, 1.57, 0.97, 0.99, 0.07, 0.05, -1.64, 1.55, 3), (-1.68, 1.58, 0.96, 0.99, 0.10, 0.04, -1.63, 1.56, 3),
  (-1.76, 1.59, 0.94, 0.99, 0.12, 0.05, -1.61, 1.56, 3), (-1.68, 1.59, 0.94, 0.99, 0.11, 0.04, -1.59, 1.55, 3),
  (-1.65, 1.60, 0.95, 0.99, 0.11, 0.05, -1.56, 1.53, 3), (-1.66, 1.59, 0.91, 0.98, 0.18, 0.05, -1.55, 1.54, 3),
  (-1.64, 1.61, 0.94, 0.98, 0.15, 0.05, -1.58, 1.52, 3), (-1.64, 1.59, 0.91, 0.98, 0.24, 0.06, -1.59, 1.53, 3),
  (-2.00, 1.57, 0.77, 0.97, 0.59, 0.08, -1.62, 1.51, 3), (-1.90, 1.58, 0.78, 0.98, 0.62, 0.07, -1.57, 1.53, 3),
  (-2.03, 1.60, 0.79, 0.98, 0.71, 0.07, -1.58, 1.53, 3), (-1.93, 1.60, 0.81, 0.98, 0.86, 0.08, -1.58, 1.53, 3),
  (-1.90, 1.62, 0.81, 0.97, 0.93, 0.09, -1.59, 1.53, 3), (-1.99, 1.61, 0.77, 0.97, 1.05, 0.12, -1.58, 1.53, 3),
  (-2.19, 1.62, 0.81, 0.98, 0.87, 0.09, -1.64, 1.53, 3), (-2.44, 1.59, 0.77, 0.94, 0.75, 0.17, -1.58, 1.61, 3),
  (-2.29, 1.63, 0.77, 0.96, 0.83, 0.14, -1.66, 1.62, 3), (-2.28, 1.64, 0.78, 0.97, 0.76, 0.13, -1.52, 1.62, 3),
  (-2.18, 1.66, 0.81, 0.98, 0.78, 0.12, -1.50, 1.65, 3), (-2.06, 1.67, 0.80, 0.98, 0.72, 0.14, -1.53, 1.66, 3),
  (-2.32, 1.67, 0.73, 0.97, 0.75, 0.15, -1.49, 1.67, 3), (-2.36, 1.68, 0.73, 0.96, 0.75, 0.21, -1.49, 1.69, 3),
  (-2.29, 1.67, 0.72, 0.96, 0.81, 0.24, -1.50, 1.71, 3), (-2.20, 1.61, 0.71, 0.96, 0.75, 0.21, -1.50, 1.74, 3),
  (-2.13, 1.69, 0.77, 0.98, 0.80, 0.13, -1.48, 1.72, 3), (-2.05, 1.72, 0.81, 0.98, 0.66, 0.13, -1.44, 1.70, 3),
  (-1.80, 1.72, 0.84, 0.99, 0.60, 0.13, -1.43, 1.70, 3), (-1.77, 1.74, 0.87, 0.99, 0.52, 0.13, -1.48, 1.69, 3),
  (-1.88, 1.78, 0.86, 0.98, 0.59, 0.13, -1.49, 1.71, 3), (-2.08, 1.76, 0.84, 0.98, 0.51, 0.15, -1.46, 1.70, 3),
  (-2.05, 1.73, 0.83, 0.98, 0.49, 0.13, -1.46, 1.70, 3), (-1.74, 1.76, 0.89, 0.99, 0.44, 0.11, -1.45, 1.69, 3),
  (-1.73, 1.79, 0.88, 0.99, 0.49, 0.11, -1.45, 1.70, 3), (-1.90, 1.76, 0.86, 0.99, 0.51, 0.12, -1.45, 1.73, 3),
  (-1.96, 1.81, 0.87, 0.99, 0.53, 0.13, -1.45, 1.72, 3), (-1.95, 1.80, 0.80, 0.98, 0.63, 0.13, -1.45, 1.78, 3),
  (-2.02, 1.81, 0.79, 0.96, 0.59, 0.23, -1.41, 1.76, 3), (-2.20, 1.77, 0.81, 0.97, 0.51, 0.15, -1.46, 1.74, 3),
  (-2.07, 1.77, 0.84, 0.98, 0.49, 0.16, -1.47, 1.74, 3), (-2.01, 1.79, 0.84, 0.98, 0.52, 0.14, -1.46, 1.76, 3),
  (-1.98, 1.81, 0.87, 0.99, 0.49, 0.12, -1.46, 1.78, 3), (-2.03, 1.81, 0.82, 0.98, 0.58, 0.17, -1.45, 1.78, 3),
  (-2.28, 1.85, 0.80, 0.98, 0.60, 0.17, -1.45, 1.80, 3), (-2.24, 1.84, 0.81, 0.98, 0.56, 0.13, -1.43, 1.79, 3),
  (-2.29, 1.84, 0.82, 0.97, 0.47, 0.26, -1.42, 1.79, 3), (-2.10, 1.83, 0.83, 0.98, 0.50, 0.16, -1.42, 1.80, 3),
  (-2.04, 1.86, 0.79, 0.98, 0.64, 0.18, -1.41, 1.81, 3), (-2.01, 1.89, 0.88, 0.99, 0.53, 0.12, -1.39, 1.81, 3),
  (-2.07, 1.90, 0.88, 0.99, 0.48, 0.14, -1.39, 1.83, 3), (-2.26, 1.91, 0.83, 0.99, 0.50, 0.14, -1.38, 1.85, 3),
  (-2.39, 1.92, 0.83, 0.98, 0.45, 0.18, -1.37, 1.86, 3), (-2.52, 1.91, 0.86, 0.97, 0.36, 0.25, -1.38, 1.87, 3),
  (-2.45, 1.94, 0.82, 0.97, 0.39, 0.23, -1.37, 1.88, 3), (-2.29, 1.91, 0.85, 0.98, 0.42, 0.16, -1.36, 1.89, 3),
  (-2.20, 1.92, 0.84, 0.98, 0.51, 0.16, -1.33, 1.89, 3), (-2.08, 1.95, 0.90, 0.98, 0.42, 0.13, -1.32, 1.89, 3),
  (-2.19, 1.95, 0.88, 0.98, 0.45, 0.15, -1.32, 1.90, 3), (-2.35, 1.94, 0.84, 0.97, 0.37, 0.20, -1.34, 1.93, 3),
  (-2.51, 1.97, 0.84, 0.97, 0.38, 0.20, -1.32, 1.93, 3), (-2.46, 1.94, 0.88, 0.97, 0.31, 0.22, -1.32, 1.93, 3),
  (-2.32, 1.92, 0.85, 0.96, 0.37, 0.26, -1.32, 1.93, 3), (-2.18, 1.93, 0.87, 0.97, 0.37, 0.20, -1.31, 1.92, 3),
  (-2.22, 1.92, 0.87, 0.98, 0.43, 0.15, -1.29, 1.91, 3), (-2.11, 1.94, 0.88, 0.98, 0.38, 0.14, -1.29, 1.93, 3),
  (-2.21, 1.82, 0.84, 0.97, 0.41, 0.22, -1.29, 1.92, 3), (-2.03, 1.89, 0.83, 0.96, 0.49, 0.24, -1.30, 1.94, 3),
  (-2.43, 1.78, 0.89, 0.97, 0.33, 0.24, -1.25, 1.93, 3), (-2.44, 1.82, 0.91, 0.97, 0.29, 0.27, -1.25, 1.96, 3),
  (-2.25, 1.90, 0.87, 0.96, 0.35, 0.28, -1.24, 1.95, 3), (-2.16, 1.95, 0.89, 0.97, 0.35, 0.19, -1.22, 1.95, 3),
  (-2.00, 1.93, 0.86, 0.97, 0.44, 0.19, -1.20, 1.94, 3), (-1.91, 1.87, 0.84, 0.97, 0.49, 0.20, -1.19, 1.98, 3),
  (-1.95, 1.85, 0.82, 0.95, 0.52, 0.30, -1.20, 1.97, 3), (-2.07, 1.80, 0.84, 0.92, 0.55, 0.38, -1.20, 1.99, 3),
  (-2.27, 1.72, 0.85, 0.93, 0.43, 0.42, -1.19, 1.99, 3), (-2.34, 1.70, 0.81, 0.92, 0.49, 0.43, -1.19, 2.01, 3),
  (-1.98, 1.92, 0.86, 0.95, 0.55, 0.39, -1.09, 2.02, 3), (-2.22, 1.88, 0.85, 0.96, 0.49, 0.30, -1.10, 2.02, 3),
  (-2.47, 1.55, 0.84, 0.93, 0.35, 0.40, -1.11, 2.02, 3), (-2.53, 1.64, 0.81, 0.92, 0.39, 0.38, -1.07, 2.02, 3),
  (-2.33, 1.47, 0.78, 0.86, 0.41, 0.58, -1.13, 2.02, 3), (-2.33, 1.60, 0.78, 0.85, 0.47, 0.62, -1.11, 2.02, 3),
  (-2.38, 1.54, 0.76, 0.85, 0.51, 0.74, -1.10, 2.02, 3), (-2.50, 1.62, 0.81, 0.89, 0.44, 0.52, -1.08, 2.02, 3),
  (-2.44, 1.72, 0.80, 0.87, 0.47, 0.62, -1.05, 2.02, 3), (-2.54, 1.45, 0.77, 0.86, 0.39, 0.58, -1.04, 2.02, 3),
  (-2.64, 1.15, 0.69, 0.80, 0.42, 0.74, -1.01, 2.02, 3), (-2.72, 0.97, 0.75, 0.79, 0.28, 0.72, -1.01, 2.02, 3),
  (-2.63, 0.90, 0.77, 0.75, 0.27, 0.89, -1.00, 2.02, 3), (-2.66, 1.15, 0.76, 0.73, 0.32, 0.89, -1.01, 2.02, 3),
  (-2.32, 1.49, 0.75, 0.81, 0.58, 0.80, -0.99, 2.02, 3), (-1.84, 1.92, 0.77, 0.81, 0.66, 0.71, -0.98, 2.02, 3),
  (-2.15, 1.35, 0.64, 0.71, 0.81, 1.25, -0.97, 2.02, 3), (-2.21, 1.16, 0.66, 0.76, 0.69, 1.08, -0.97, 2.02, 3),
]
B6_6041 = [  # 000000b6 T 6036.01-6044.01, 10 Hz: model yl, yr, pl, pr, stdl, stdr, factory yl, yr, min quality
  (-1.70, 1.73, 0.99, 0.97, 0.04, 0.14, -1.73, 1.59, 3), (-1.70, 1.73, 0.99, 0.97, 0.04, 0.14, -1.74, 1.67, 3),
  (-1.71, 1.68, 0.99, 0.97, 0.04, 0.14, -1.74, 1.58, 3), (-1.72, 1.65, 0.99, 0.98, 0.04, 0.11, -1.74, 1.57, 3),
  (-1.71, 1.64, 0.99, 0.97, 0.04, 0.11, -1.74, 1.57, 3), (-1.71, 1.63, 0.99, 0.97, 0.04, 0.09, -1.74, 1.67, 3),
  (-1.69, 1.62, 0.99, 0.98, 0.04, 0.07, -1.73, 1.54, 1), (-1.69, 1.63, 1.00, 0.99, 0.04, 0.06, -1.73, 1.62, 3),
  (-1.69, 1.62, 1.00, 0.99, 0.04, 0.05, -1.74, 1.61, 3), (-1.69, 1.62, 1.00, 0.99, 0.04, 0.05, -1.75, 1.60, 3),
  (-1.69, 1.61, 1.00, 0.99, 0.04, 0.05, -1.76, 1.58, 3), (-1.69, 1.61, 1.00, 0.99, 0.04, 0.04, -1.76, 1.58, 3),
  (-1.69, 1.60, 1.00, 0.99, 0.03, 0.04, -1.76, 1.56, 3), (-1.70, 1.60, 1.00, 0.99, 0.03, 0.04, -1.76, 1.57, 3),
  (-1.68, 1.60, 1.00, 0.99, 0.03, 0.04, -1.77, 1.57, 3), (-1.69, 1.60, 1.00, 0.99, 0.03, 0.04, -1.78, 1.57, 3),
  (-1.69, 1.61, 1.00, 0.99, 0.03, 0.04, -1.78, 1.58, 3), (-1.69, 1.61, 0.99, 0.98, 0.03, 0.04, -1.78, 1.58, 3),
  (-1.69, 1.61, 0.99, 0.98, 0.03, 0.04, -1.78, 1.59, 3), (-1.69, 1.63, 0.99, 0.98, 0.03, 0.04, -1.78, 1.60, 3),
  (-1.69, 1.63, 0.99, 0.98, 0.03, 0.04, -1.76, 1.60, 3), (-1.70, 1.62, 0.99, 0.98, 0.03, 0.04, -1.76, 1.61, 3),
  (-1.68, 1.64, 0.99, 0.97, 0.03, 0.04, -1.75, 1.61, 3), (-1.69, 1.66, 0.99, 0.97, 0.04, 0.04, -1.76, 1.61, 3),
  (-1.69, 1.64, 0.99, 0.97, 0.04, 0.04, -1.75, 1.61, 3), (-1.70, 1.65, 0.99, 0.97, 0.04, 0.05, -1.75, 1.61, 3),
  (-1.68, 1.66, 0.99, 0.98, 0.04, 0.05, -1.74, 1.61, 3), (-1.69, 1.63, 0.99, 0.98, 0.04, 0.05, -1.73, 1.60, 3),
  (-1.68, 1.64, 0.99, 0.98, 0.04, 0.05, -1.72, 1.60, 3), (-1.68, 1.62, 0.99, 0.98, 0.04, 0.05, -1.71, 1.60, 3),
  (-1.64, 1.64, 0.99, 0.98, 0.04, 0.05, -1.69, 1.60, 3), (-1.65, 1.63, 0.99, 0.98, 0.04, 0.05, -1.68, 1.60, 3),
  (-1.65, 1.63, 0.99, 0.99, 0.04, 0.05, -1.68, 1.59, 3), (-1.65, 1.61, 0.99, 0.99, 0.04, 0.05, -1.68, 1.60, 3),
  (-1.65, 1.62, 0.99, 0.98, 0.04, 0.05, -1.68, 1.58, 3), (-1.68, 1.61, 0.99, 0.98, 0.05, 0.05, -1.70, 1.58, 3),
  (-1.69, 1.61, 0.99, 0.99, 0.05, 0.05, -1.70, 1.58, 3), (-1.72, 1.60, 0.99, 0.98, 0.05, 0.05, -1.71, 1.57, 3),
  (-1.73, 1.58, 0.99, 0.98, 0.05, 0.05, -1.72, 1.57, 3), (-1.73, 1.58, 0.99, 0.97, 0.05, 0.05, -1.74, 1.54, 3),
  (-1.74, 1.56, 0.98, 0.96, 0.05, 0.05, -1.77, 1.53, 3), (-1.75, 1.55, 0.99, 0.97, 0.05, 0.05, -1.76, 1.51, 3),
  (-1.77, 1.52, 0.98, 0.94, 0.05, 0.05, -1.77, 1.49, 3), (-1.78, 1.51, 0.98, 0.95, 0.05, 0.05, -1.78, 1.47, 3),
  (-1.79, 1.53, 0.98, 0.95, 0.05, 0.05, -1.78, 1.46, 3), (-1.77, 1.56, 0.98, 0.96, 0.05, 0.06, -1.76, 1.43, 3),
  (-1.77, 1.58, 0.98, 0.95, 0.06, 0.06, -1.75, 1.43, 3), (-1.76, 1.63, 0.97, 0.93, 0.06, 0.07, -1.74, 1.45, 3),
  (-1.74, 1.70, 0.98, 0.95, 0.06, 0.08, -1.72, 1.46, 3), (-1.70, 1.80, 0.98, 0.95, 0.06, 0.09, -1.68, 1.49, 3),
  (-1.66, 1.92, 0.99, 0.95, 0.06, 0.11, -1.64, 1.55, 3), (-1.63, 2.03, 0.99, 0.97, 0.07, 0.11, -1.59, 1.63, 3),
  (-1.58, 2.16, 0.99, 0.98, 0.07, 0.12, -1.57, 1.69, 3), (-1.54, 2.26, 0.99, 0.98, 0.07, 0.12, -1.56, 1.79, 3),
  (-1.52, 2.37, 0.99, 0.98, 0.07, 0.12, -1.54, 1.76, 3), (-1.50, 2.43, 0.99, 0.98, 0.07, 0.13, -1.54, 2.02, 3),
  (-1.49, 2.47, 0.99, 0.98, 0.07, 0.13, -1.53, 2.02, 3), (-1.47, 2.46, 0.99, 0.98, 0.07, 0.14, -1.55, 2.02, 3),
  (-1.46, 2.45, 0.99, 0.98, 0.07, 0.14, -1.56, 2.02, 3), (-1.45, 2.47, 0.99, 0.97, 0.08, 0.16, -1.58, 2.02, 3),
  (-1.46, 2.47, 0.99, 0.98, 0.07, 0.14, -1.60, 2.02, 3), (-1.49, 2.49, 0.99, 0.98, 0.07, 0.14, -1.59, 2.02, 3),
  (-1.50, 2.45, 0.99, 0.98, 0.07, 0.13, -1.59, 2.02, 3), (-1.45, 2.45, 0.99, 0.97, 0.08, 0.17, -1.57, 2.02, 3),
  (-1.43, 2.42, 0.99, 0.98, 0.08, 0.16, -1.57, 2.02, 3), (-1.42, 2.40, 0.99, 0.98, 0.08, 0.15, -1.61, 2.02, 3),
  (-1.44, 2.35, 0.99, 0.99, 0.08, 0.14, -1.62, 2.02, 3), (-1.41, 2.29, 0.99, 0.99, 0.09, 0.14, -1.60, 2.02, 3),
  (-1.37, 2.25, 1.00, 0.99, 0.08, 0.13, -1.57, 2.02, 3), (-1.37, 2.21, 1.00, 1.00, 0.08, 0.13, -1.56, 2.02, 3),
  (-1.39, 2.20, 1.00, 1.00, 0.07, 0.11, -1.53, 2.02, 3), (-1.41, 2.19, 0.99, 0.99, 0.08, 0.13, -1.51, 2.02, 3),
  (-1.43, 2.19, 1.00, 0.99, 0.08, 0.12, -1.46, 2.02, 3), (-1.39, 2.16, 0.99, 0.99, 0.08, 0.12, -1.45, 2.02, 3),
  (-1.39, 2.16, 1.00, 1.00, 0.07, 0.10, -1.45, 2.02, 3), (-1.40, 2.15, 1.00, 1.00, 0.07, 0.11, -1.47, 2.02, 3),
  (-1.44, 2.20, 1.00, 1.00, 0.07, 0.11, -1.49, 2.02, 3), (-1.44, 2.18, 1.00, 1.00, 0.07, 0.11, -1.51, 2.02, 3),
  (-1.44, 2.23, 1.00, 1.00, 0.08, 0.12, -1.51, 2.02, 3), (-1.45, 2.23, 1.00, 1.00, 0.08, 0.12, -1.54, 2.02, 3),
]


def gate_run(trace, hold=10):
  """each 10 Hz row held for `hold` 100 Hz frames -> per-row (latched, weight, err_l, err_r) at the row's last frame"""
  g = lo.LaneOneSideGate(0.01); out = []
  for yl, yr, pl, pr, sl, sr, fl, fr, q in trace:
    for _ in range(hold):
      w = g.update(yl, yr, pl, pr, sl, sr, fl, fr, q, q)
    out.append((g.latched, w, g.err_l, g.err_r))
  return out


def test_shipped_values():
  assert P.FCAM_LINES_PARSE is True and P.FCAM_LINES_STALE_NS == int(0.5e9)
  assert cd.LANE_ONESIDE_LOG is False and cd.LANE_ONESIDE_GATE is False   # Phase 148: log cleanup (was True)
  assert (lo.BAD_M, lo.GOOD_M, lo.ON_S, lo.RELEASE_S, lo.FCAM_Q_MIN, lo.FCAM_ABS_M) == (0.4, 0.15, 0.3, 1.5, 2, (0.3, 1.99))


# ------------------------------------------------------------------ carstate: FR_CMR_03_50ms on the ECAN
def cs_and_parsers(parse=True):
  from opendbc.car.hyundai.carstate import CarState
  old = P.FCAM_LINES_PARSE
  try:
    P.FCAM_LINES_PARSE = parse
    CP = make_cp(); CP_SP = structs.CarParamsSP(); cs = CarState(CP, CP_SP)
    return cs, cs.get_can_parsers(CP, CP_SP)
  finally:
    P.FCAM_LINES_PARSE = old


def test_dbc_message():
  from opendbc import get_generated_dbcs
  dbc = get_generated_dbcs()["hyundai_canfd_generated"]
  assert "BO_ 437 FR_CMR_03_50ms: 32" in dbc
  assert "Info_LftLnPosVal : 29|14@1- (0.0039625,0)" in dbc and "Info_RtLnPosVal : 101|14@1- (0.0039625,0)" in dbc
  assert "Info_LftLnQualSta : 24|3@1+" in dbc and "Info_RtLnQualSta : 96|3@1+" in dbc


def test_ecan_parser_only_and_never_gates_can_valid():
  _, ps = cs_and_parsers()
  st = ps[Bus.pt].message_states[0x1B5]
  assert st.ignore_alive and st.ignore_counter              # a silent / odd-counter FR_CMR_03 never makes canValid False
  assert 0x1B5 not in ps[Bus.cam].message_states            # the camera-bus capture stays skipped on HDA2-ALT


def test_real_values_decode_and_stale():
  from opendbc.car.hyundai.carstate import CarState
  _, ps = cs_and_parsers(); cp = ps[Bus.pt]
  pk = CANPacker(DBC['HYUNDAI_IONIQ_6_N'][Bus.pt])
  assert CarState.read_fcam_lines(cp, 10 ** 9) == (0.0, 0.0, -1, -1)          # never received -> unknown
  t = 10 ** 9
  # c7 00:49:17.1 (left line pulled in, the car drifting left) and a clean c7 00:49:05 row
  for fl, fr, ql, qr in ((-1.37, 1.88, 3, 3), (-1.58, 1.55, 3, 2)):
    t += 50_000_000
    m = pk.make_can_msg("FR_CMR_03_50ms", cp.bus, {"Info_LftLnPosVal": fl, "Info_RtLnPosVal": fr,
                                                   "Info_LftLnQualSta": ql, "Info_RtLnQualSta": qr})
    cp.update([(t, [m])])
    l, r, a, b = CarState.read_fcam_lines(cp, t + 10_000_000)
    assert l == pytest.approx(fl, abs=0.004) and r == pytest.approx(fr, abs=0.004) and (a, b) == (ql, qr)
  assert CarState.read_fcam_lines(cp, t + P.FCAM_LINES_STALE_NS)[2] == 3
  assert CarState.read_fcam_lines(cp, t + P.FCAM_LINES_STALE_NS + 1) == (0.0, 0.0, -1, -1)   # stale -> unknown


def test_parse_kill_switch():
  from opendbc.car.hyundai.carstate import CarState
  cs, ps = cs_and_parsers(parse=False)
  assert 0x1B5 not in ps[Bus.pt].message_states
  assert CarState.read_fcam_lines(ps[Bus.pt], 10 ** 9) == (0.0, 0.0, -1, -1)
  assert cs.fcam_lines == (0.0, 0.0, -1, -1)


def test_card_mirror_fields():
  from openpilot.cereal import custom
  m = custom.CarStateSP.new_message()
  m.fcamLaneLeftM, m.fcamLaneRightM, m.fcamLaneQualLeft, m.fcamLaneQualRight = -1.6, 1.7, -1, 7
  assert (m.fcamLaneQualLeft, m.fcamLaneQualRight) == (-1, 7) and m.fcamLaneLeftM == pytest.approx(-1.6)
  from openpilot.cereal import log
  c = log.ControlsState.new_message()
  c.laneOneSide = True; c.laneOneSideErrLeftM = float('nan')
  assert c.laneOneSide and math.isnan(c.laneOneSideErrLeftM)


# ------------------------------------------------------------------ the flag on real frames
def test_c7_0049_flags_before_the_press():
  out = gate_run(C7_0049)
  row = lambda s: int(round((s - 4.0) * 10))  # noqa: E731   (row of 00:49:ss.s)
  assert not any(o[0] for o in out[:row(13.0)])                        # clean lane and the first wobble: no flag
  assert out[row(14.0)][0] and out[row(14.0)][1] == 0.0                # the left line has migrated outward
  assert all(o[0] for o in out[row(14.0):row(21.0)])                   # held through the drift
  on = next(i for i, o in enumerate(out) if o[0])
  assert out[on][2] < -lo.BAD_M and abs(out[on][3]) < lo.GOOD_M         # left side outside, right side agrees
  assert max(o[1] for o in out[row(14.0):row(21.0)]) == 0.0


def test_b6_counter_case_is_flagged_too():
  """the known caveat: b6 T6041.4-6042.8 latches although the removed lane term pointed toward the factory centre"""
  out = gate_run(B6_6041)
  assert not any(o[0] for o in out[:50])
  assert any(o[0] for o in out[54:68])
  assert not out[-1][0]                                                 # released when the cameras agree again


def test_no_flag_when_the_factory_camera_cannot_judge():
  rows = [r[:8] + (q,) for r in C7_0049 for q in (1,)]                 # quality 1 (weak): never comparable
  assert not any(o[0] for o in gate_run(rows))
  assert all(math.isnan(o[2]) for o in gate_run(rows))
  clipped = [r[:7] + (1.99, r[8]) for r in C7_0049]                     # right line at the camera's clip
  assert not any(o[0] for o in gate_run(clipped))


def test_needs_the_full_on_time_and_releases_slowly():
  clean = (-1.60, 1.60, 0.99, 1.0, 0.05, 0.05, -1.60, 1.60, 3)
  bad = (-2.20, 1.62, 0.8, 0.97, 0.6, 0.1, -1.60, 1.60, 3)
  g = lo.LaneOneSideGate(0.01)
  for _ in range(400):
    g.update(*clean[:8], 3, 3)
  for i in range(29):
    g.update(*bad[:8], 3, 3)
  assert not g.latched                                                  # 0.29 s: not yet
  g.update(*bad[:8], 3, 3)
  assert g.latched and g.weight == 0.0                                  # 0.30 s
  ws = []
  for _ in range(400):
    ws.append(g.update(*clean[:8], 3, 3))
  assert not g.latched and all(b >= a for a, b in zip(ws, ws[1:]))
  assert 0.55 < ws[149] < 0.7 and ws[-1] > 0.9                           # back over RELEASE_S (first-order 1.5 s)
  inward = (-1.10, 1.62, 0.9, 0.97, 0.1, 0.1, -1.60, 1.60, 3)          # model lane NARROWER: never flags
  g = lo.LaneOneSideGate(0.01)
  for _ in range(200):
    g.update(*inward[:8], 3, 3)
  assert not g.latched


# ------------------------------------------------------------------ controlsd: log only as shipped, the gate when on
def ctl(gate, fcam, n=700, migrate_at=300, log=True):
  """the car in a straight lane; from `migrate_at` the model's left line lies 0.6 m outside (std 0.6) while the
  factory camera keeps both lines (fcam False: the factory camera unknown). Per frame: (curvature, angle, latched,
  err_l)."""
  keep = cd.LANE_ONESIDE_GATE, cd.LEARN_FREEZE_HANDS, cd.LANE_ONESIDE_LOG
  cd.LANE_ONESIDE_GATE = gate
  cd.LANE_ONESIDE_LOG = log    # Phase 148 ships it off (log cleanup): the Phase 130 mechanism is tested switched on
  try:
    s = H.mk_controls(); cs = s.sm['carState']; cs.vEgo = 25.0
    s.get_fcam_lines = (lambda sm: (-1.8, 1.8, 3, 3)) if fcam else (lambda sm: (0.0, 0.0, -1, -1))
    out = []
    clean = ctl_model(0.0005); clean.laneLineStds = [0.05] * 4
    bad = ctl_model(0.0005); bad.laneLineStds = [0.05, 0.6, 0.05, 0.05]; bad.laneLineProbs = [0.9, 0.8, 0.95, 0.9]
    bad.laneLines[1] = type("L", (), dict(x=list(H.XS), y=[y - 0.6 for y in bad.laneLines[1].y]))
    for i in range(n):
      m = clean if i < migrate_at else bad
      s.sm.logMonoTime['modelV2'] = i // 5
      s.sm['modelV2'] = m
      CC, _ = cd.Controls.state_control(s)
      g = getattr(s, "lane_oneside", None)
      out.append((float(CC.actuators.curvature), float(CC.actuators.steeringAngleDeg), bool(g and g.latched),
                  g.err_l if g is not None else float('nan')))
    return out
  finally:
    cd.LANE_ONESIDE_GATE, cd.LEARN_FREEZE_HANDS, cd.LANE_ONESIDE_LOG = keep


def test_shipped_steering_is_bit_identical_with_and_without_the_flag():
  flagged, unknown = ctl(False, True), ctl(False, False)
  assert any(o[2] for o in flagged) and not any(o[2] for o in unknown)
  assert [o[:2] for o in flagged] == [o[:2] for o in unknown]          # log only
  assert flagged[-1][3] == pytest.approx(-0.6, abs=1e-6) and math.isnan(unknown[-1][3])


def test_gate_on_zeroes_the_lane_centre_terms_while_latched():
  off, on = ctl(False, True), ctl(True, True)
  lat = next(i for i, o in enumerate(on) if o[2])
  assert [o[:2] for o in on[:lat]] == [o[:2] for o in off[:lat]]       # identical until it latches
  assert abs(off[-1][0] - 0.0005) > 2e-5                                # HEAD follows the wrong centre
  assert on[-1][0] == pytest.approx(0.0005, abs=1e-9)                  # gate on: the model's curvature only
  assert all(abs(o[0] - 0.0005) <= abs(f[0] - 0.0005) + 1e-12 for o, f in zip(on[lat:], off[lat:]))   # authority only removed


def test_publish_fields(monkeypatch):
  s = H.mk_controls()
  s.lane_oneside = lo.LaneOneSideGate(0.01)
  s.lane_oneside.latched, s.lane_oneside.err_l, s.lane_oneside.err_r = True, -0.55, 0.05
  cs = types.SimpleNamespace()
  _os = getattr(s, "lane_oneside", None)
  cs.laneOneSide = bool(_os.latched); cs.laneOneSideErrLeftM, cs.laneOneSideErrRightM = float(_os.err_l), float(_os.err_r)
  assert cs.laneOneSide and cs.laneOneSideErrLeftM == -0.55
  src = open(cd.__file__).read()
  assert "cs.laneOneSide = bool(_os.latched)" in src and "self._lane_oneside_update(model_v2)" in src


def test_log_kill_switch():
  out = ctl(False, True, log=False)   # (Phase 148: also the shipped value)
  assert not any(o[2] for o in out) and math.isnan(out[-1][3])
