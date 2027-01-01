"""i6n Phase 332: the factory unit's list of road users ahead and beside (HDA2-ALT CCNC; camera bus, 0x235-0x248, one slot
each, about 32 cycles a second).

A reader with the interface of a CANParser for the can_parsers dict. It never takes part in canValid / canTimeout: with the
list missing, stale or unreadable it reports "no list" and nothing else changes. The layout was worked out from recordings
(tools/i6nv3_bench/route_extract.py parse_front_obj, Phase 328)."""
import binascii

FIRST, SLOTS = 0x235, 20
LIST_STALE_NS = 300_000_000     # no message of the list for this long: no list
SLOT_STALE_NS = 150_000_000     # a slot not refreshed for this long is empty


def decode(addr: int, dat: bytes):
  """(type, distance ahead of the front bumper m, lateral of its centre m (+ = left), relative speed m/s, width m) of an
  occupied slot; None for an empty slot; False for a frame that is not one (length, checksum)."""
  if len(dat) != 32 or (binascii.crc_hqx(dat[2:] + bytes((addr & 0xFF, addr >> 8)), 0) ^ 0x9F5B) != dat[0] | (dat[1] << 8):
    return False
  if dat[3] == 0:
    return None
  w = int.from_bytes(dat, "little")
  return ((w >> 52) & 0xF, ((w >> 64) & 0x3FFF) * 0.05, ((w >> 78) & 0xFFF) * 0.05 - 102.4,
          ((w >> 91) & 0xFFF) * 0.05 - 100.0, ((w >> 161) & 0x3F) * 0.05)


class FrontObjects:
  can_valid = True
  bus_timeout = False

  def __init__(self, dbc_name: str, bus: int):
    self.dbc_name, self.bus = dbc_name, bus
    self.addresses: set[int] = set()
    self.message_states: dict = {}
    self.slots: list = [None] * SLOTS      # (time ns, decoded)
    self.seen_ns = 0
    self.now_ns = 0
    self.cycle = 0                         # counts the updates that changed something

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]
    bus, last, new = self.bus, FIRST + SLOTS, False
    for entry in strings:
      t = entry[0]
      for address, dat, src in entry[1]:
        if FIRST <= address < last and src == bus:
          x = decode(address, bytes(dat))
          if x is not False:
            self.slots[address - FIRST] = (t, x) if x is not None else None
            self.seen_ns, new = t, True
      self.now_ns = t
    self.cycle += new
    return set()

  def objects(self):
    """the decoded objects of the list as it stands; None = no list"""
    if not self.seen_ns or self.now_ns - self.seen_ns > LIST_STALE_NS:
      return None
    return [s[1] for s in self.slots if s is not None and self.now_ns - s[0] <= SLOT_STALE_NS]
