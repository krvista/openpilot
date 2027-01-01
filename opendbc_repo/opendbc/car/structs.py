from dataclasses import dataclass as _dataclass, field, is_dataclass
from enum import Enum, StrEnum as _StrEnum, auto
from typing import dataclass_transform, get_origin

import os
import capnp
from opendbc.car.common.basedir import BASEDIR

capnp.remove_import_hook()
car = capnp.load(os.path.join(BASEDIR, "car.capnp"), imports=[BASEDIR])

CarState = car.CarState
RadarData = car.RadarData
CarControl = car.CarControl
CarParams = car.CarParams

CarStateT = capnp.lib.capnp._StructModule
RadarDataT = capnp.lib.capnp._StructModule
CarControlT = capnp.lib.capnp._StructModule
CarParamsT = capnp.lib.capnp._StructModule

# sunnypilot structs

AUTO_OBJ = object()


def auto_field():
  return AUTO_OBJ


@dataclass_transform()
def auto_dataclass(cls=None, /, **kwargs):
  cls_annotations = cls.__dict__.get('__annotations__', {})
  for name, typ in cls_annotations.items():
    current_value = getattr(cls, name)
    if current_value is AUTO_OBJ:
      origin_typ = get_origin(typ) or typ
      if isinstance(origin_typ, str):
        raise TypeError(f"Forward references are not supported for auto_field: '{origin_typ}'. Use a default_factory with lambda instead.")
      elif origin_typ in (int, float, str, bytes, list, tuple, bool) or is_dataclass(origin_typ):
        setattr(cls, name, field(default_factory=origin_typ))
      elif issubclass(origin_typ, Enum):  # first enum is the default
        setattr(cls, name, field(default=next(iter(origin_typ))))
      else:
        raise TypeError(f"Unsupported type for auto_field: {origin_typ}")

  # TODO: use slots, this prevents accidentally setting attributes that don't exist
  return _dataclass(cls, **kwargs)


class StrEnum(_StrEnum):
  @staticmethod
  def _generate_next_value_(name, *args):
    # auto() defaults to name.lower()
    return name


@auto_dataclass
class CarParamsSP:
  flags: int = auto_field()        # flags for car specific quirks
  safetyParam: int = auto_field()  # flags for custom safety flags
  pcmCruiseSpeed: bool = auto_field()
  intelligentCruiseButtonManagementAvailable: bool = auto_field()
  enableGasInterceptor: bool = auto_field()

  neuralNetworkLateralControl: 'CarParamsSP.NeuralNetworkLateralControl' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl())

  @auto_dataclass
  class NeuralNetworkLateralControl:
    model: 'CarParamsSP.NeuralNetworkLateralControl.Model' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl.Model())
    fuzzyFingerprint: bool = auto_field()

    @auto_dataclass
    class Model:
      path: str = auto_field()
      name: str = auto_field()


@auto_dataclass
class ModularAssistiveDrivingSystem:
  state: 'ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState' = field(
    default_factory=lambda: ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.disabled
  )
  enabled: bool = auto_field()
  active: bool = auto_field()
  available: bool = auto_field()

  class ModularAssistiveDrivingSystemState(StrEnum):
    disabled = auto()
    paused = auto()
    enabled = auto()
    softDisabling = auto()
    overriding = auto()


@auto_dataclass
class IntelligentCruiseButtonManagement:
  state: 'IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState.inactive
  )
  sendButton: 'IntelligentCruiseButtonManagement.SendButtonState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.SendButtonState.none
  )
  vTarget: float = auto_field()

  class IntelligentCruiseButtonManagementState(StrEnum):
    inactive = auto()
    preActive = auto()
    increasing = auto()
    decreasing = auto()
    holding = auto()

  class SendButtonState(StrEnum):
    none = auto()
    increase = auto()
    decrease = auto()


@auto_dataclass
class LeadData:
  dRel: float = auto_field()
  yRel: float = auto_field()
  vRel: float = auto_field()
  aRel: float = auto_field()
  vLead: float = auto_field()
  dPath: float = auto_field()
  vLat: float = auto_field()
  vLeadK: float = auto_field()
  aLeadK: float = auto_field()
  fcw: bool = auto_field()
  status: bool = auto_field()
  aLeadTau: float = auto_field()
  modelProb: float = auto_field()
  radar: bool = auto_field()
  radarTrackId: int = auto_field()

  aLeadDEPRECATED: float = auto_field()


@auto_dataclass
class CarControlSP:
  mads: 'ModularAssistiveDrivingSystem' = field(default_factory=lambda: ModularAssistiveDrivingSystem())
  params: list['CarControlSP.Param'] = auto_field()
  leadOne: 'LeadData' = field(default_factory=lambda: LeadData())
  leadTwo: 'LeadData' = field(default_factory=lambda: LeadData())
  intelligentCruiseButtonManagement: 'IntelligentCruiseButtonManagement' = field(default_factory=lambda: IntelligentCruiseButtonManagement())
  lateralLaneChangeActive: bool = auto_field()   # Phase 37b-2: model laneChangeStarting
  laneLineProbMin: float = auto_field()          # Phase 45: min inner lane-line prob (0.0 = unknown)
  stockLfaWithOp: bool = auto_field()            # Phase 72 profile switch; unused since Phase 89 (always False, kept in step with custom.capnp)
  latGranted: bool = True                        # Phase 75e: the panda allows lateral control (absent / default = True)
  gpsFixSeen: bool = True                        # Phase 76: GPS has had a fix since start (absent / default = True)
  cornerAhead: float = auto_field()              # Phase 107c: corner-ahead firm-up weight 0..1 (absent / default = 0.0)
  cornerAheadAddDeg: float = auto_field()        # Phase 107: anticipation add in the request, wheel deg (default 0.0)
  pressFadeDeg: float = auto_field()             # Phase 106: wire may move this far off the request toward the wheel (0 = none)
  slipHoldSide: int = auto_field()               # Phase 151: slip guard's held side (+1 / -1 wheel-angle sign, 0 = none)
  laneAvoidWithheldDeg: float = auto_field()     # Phase 183 / 189: lane share for the hands-off bus angle, wheel deg (0 = none)
  laneShareWithheldDeg: float = auto_field()     # Phase 198 (log only): its withheld part (Phases 183 / 186)
  laneShareInnerDeg: float = auto_field()        # Phase 198 (log only): its inner margin part (Phase 189)
  laneShareInnerFlags: int = auto_field()        # Phase 198 (log only): why the inner part is 0 or reduced (controlsd LIS_*)
  pitchChange1s: int = auto_field()              # Phase 205 (log only): the car's pitch now minus 1 s ago, 0.05 deg
  laneShareWeakDeg: float = auto_field()         # Phase 210 (log only): the inner part times the weight fraction of LANE_WEAK_PROB
  placeId: int = auto_field()                    # Phase 212 (log only): the place memory's shadow - serial number of the place ahead
  placeFlags: int = auto_field()                 # Phase 212 (log only): would-act / bend / position bits
  placePasses: int = auto_field()                # Phase 212 (log only): torque-free passes there
  placeInterventions: int = auto_field()         # Phase 212 (log only): interventions there (hand left << 4 | hand right)
  placeBias: int = auto_field()                  # Phase 212 (log only): learned lateral move, 0.02 m, + = left
  placeConfidence: int = auto_field()            # Phase 212 (log only): 0-100
  laneAvoidFirstPct: int = auto_field()          # Phase 221: % of the lane share taken off the bus on frames without a hand (0 = none)
  handGapCdeg: int = auto_field()                # Phase 263: the hand-lane gap the bus angle may have to the wheel, 0.01 deg (0 = none)
  sideShiftCm: int = auto_field()                # Phase 332 (log only): the shift of the lane-centre place beside a vehicle being passed, cm

  @auto_dataclass
  class Param:
    key: str = auto_field()
    value: bytes = auto_field()
    type: 'CarControlSP.ParamType' = field(
      default_factory=lambda: CarControlSP.ParamType.string
    )

  class ParamType(StrEnum):
    string = auto()
    bool = auto()
    int = auto()
    float = auto()
    time = auto()
    json = auto()
    bytes = auto()


@auto_dataclass
class CarStateSP:
  speedLimit: float = auto_field()
  # i6n Phase 27: mirrored from the CarController by card.py (not set by
  # carstate) — True while lateral is intentionally passive with latActive on.
  lateralControlPaused: bool = auto_field()
  steerFlags: int = auto_field()            # i6n Phase 46: CarController steering flags (carcontroller.py SF_*)
