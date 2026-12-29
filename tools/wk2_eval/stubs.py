"""Stand-ins for the device-only compiled modules, so controller code runs on a PC without a build."""
import enum
import sys
import types

VALUES = {"NeuralNetworkLateralControl": True}


class Params:
  def __init__(self, *a, **k):
    pass

  def get_bool(self, key, *a, **k):
    return bool(VALUES.get(key, False))

  def get(self, key, *a, **k):
    return VALUES.get(key, k.get("default"))

  def check_key(self, key):
    return True

  def get_param_path(self, key=""):
    return "/nonexistent/d/" + str(key)

  def _ignore(self, *a, **k):
    pass

  put = put_bool = put_nonblocking = put_bool_nonblocking = remove = _ignore


class ParamKeyFlag(enum.IntFlag):
  PERSISTENT = 1
  CLEAR_ON_MANAGER_START = 2
  CLEAR_ON_ONROAD_TRANSITION = 4
  CLEAR_ON_OFFROAD_TRANSITION = 8
  DONT_LOG = 16
  DEVELOPMENT_ONLY = 32
  CLEAR_ON_IGNITION_ON = 64
  BACKUP = 128
  ALL = 0xffff


class ParamKeyType(enum.IntEnum):
  STRING = 0
  BOOL = 1
  INT = 2
  FLOAT = 3
  TIME = 4
  JSON = 5
  BYTES = 6


class UnknownKeyName(Exception):
  pass


def install(root):
  p = types.ModuleType("openpilot.common.params_pyx")
  p.Params, p.ParamKeyFlag, p.ParamKeyType, p.UnknownKeyName = Params, ParamKeyFlag, ParamKeyType, UnknownKeyName
  sys.modules[p.__name__] = p
  ipc = types.ModuleType("msgq.ipc_pyx")
  for n in ("Context", "Poller", "SubSocket", "PubSocket", "SocketEventHandle"):
    setattr(ipc, n, type(n, (), {"__init__": lambda self, *a, **k: None}))
  for n in ("IpcError", "MultiplePublishersError"):
    setattr(ipc, n, type(n, (Exception,), {}))
  for n in ("toggle_fake_events", "set_fake_prefix", "get_fake_prefix", "delete_fake_prefix", "wait_for_one_event"):
    setattr(ipc, n, lambda *a, **k: None)
  sys.modules[ipc.__name__] = ipc
  sys.path[:0] = [root, f"{root}/opendbc_repo", f"{root}/msgq_repo"]
