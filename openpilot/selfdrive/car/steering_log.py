"""i6nv3 Phase 222. Observe a packed sendcan request once, before the next CI.apply."""


def lkas_payload(cc, sends):
  # BASELINE_VM is initialized on the Hyundai CCNC angle path only.
  if not hasattr(cc, "BASELINE_VM") or not hasattr(cc, "la_q"):
    return None
  acan = getattr(getattr(cc, "CAN", None), "ACAN", None)
  for addr, data, bus in sends:
    if addr == 0x110 and bus == acan and isinstance(data, (bytes, bytearray)) and len(data) == 32:
      return data
  return None


def publish_steering(sp, cc, data):
  if data is None:
    return
  # Hyundai CAN FD LKAS_ALT: signed little-endian 82|14, 96|8, Motorola 77|2.
  active = (data[9] & 0x30) == 0x20
  sp.finalBusValid = True
  sp.finalBusCounterValid = True
  sp.finalBusCounter = data[2]
  sp.finalBusActive = active
  sp.finalBusAngleDeg = (int.from_bytes(data[10:12], "little", signed=True) >> 2) / 10.0
  sp.finalBusGain = data[12] * 0.004
  if active:
    af = getattr(cc, "af_c", 0)
    sp.laneAvoidFirstAppliedDeg = af / 10.0
    sp.laneShareNetDeg = (cc.la_q + af) / 10.0
    sp.pressFloorActive = bool(getattr(cc, "pf_on", False))
    sp.pressFloorCapped = getattr(cc, "pf_cap", None) is not None
    sent, base = getattr(cc, "pf_last_c", None), getattr(cc, "pf_base_c", None)
    if sent is not None and base is not None:
      sp.pressFloorDeltaDeciDeg = int(sent - base)
    # pf_hold also survives an assisted return when pf_on is false.
    if getattr(cc, "pf_hold", None) is not None:
      sp.pressFloorTarget = cc.pf_hold
      sp.pressFloorGain = cc.pf_gain
