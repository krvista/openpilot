"""Phase 212 (log only): a place memory that learns and records, and steers nothing.

Steering trouble on the owner's routes is bound to places: most driver interventions, inside-line cuts, wide exits and
crest swings come back at the same few spots drive after drive. This module recognises a spot the car has had trouble
at before and writes down what a place memory would know and would propose there, so that the proposals can be judged
offline against what the driver then did. Nothing here is read by any control law.

The table. One record per cell: CELL_M metres square on the ground by HEADINGS directions of travel, from the GPS fixes
controlsd already receives (gpsLocationExternal, about 10 Hz; the direction of travel is the bearing between two fixes
HEADING_BASE_M apart, so no compass and no bearing field is needed and an archive replays the same way). Per cell and
per pass, torque-free driving only (lateral on, no press flag in the last second, 0.5 s mean |torque| under TF_TORQUE,
moving): passes, the driver interventions that began there by hand direction, the lateral move the driver made in the
MOVE_S after the press, the smallest margin to each lane line by the model's lines (and the factory camera's where the
caller has them), the lowest line probability, the largest 1 s swing of the lateral-acceleration request, crests, the
speed and the curvature. The car's hands-on-detection label is not an input: the module has no parameter for it.

Without a fix (a tunnel) x / y dead reckoning from speed and yaw rate is useless after about 10 s on this car's logs
(median error 7 m at 10 s, 40 m at 30 s, 150 m at 60 s; the bearing just before the fix is lost is the weak part), but
the DISTANCE driven since the last fix repeats within about +-15 m over a 1.3-1.5 km tunnel on 13 drives. So after
FIX_LOST_S without a fix the cell is (the coarse cell and heading where the fix was lost, the distance since in CELL_M
bins), for at most NOFIX_MAX_S; after that there is no position, nothing is learned and nothing proposed until the
next fix.

The shadow. For the cell LOOK_S ahead along the heading (and its neighbours: one cell and one heading to each side) the
record block says how many torque-free passes and interventions there were, the learned lateral bias (the median of the
driver's moves) and whether a place memory 'would act' under the rule of would_act() below. The proposal is held until
the car has passed; every place with an intervention is published, with or without the rule's bit. The six values of `out` are what controlsd_ext publishes in carControlSP; the place is named by
an opaque serial number, never by a position.

The table itself holds cell indices, which are positions. It lives in one Params value on the device and is neither
logged nor backed up; nothing of it is in any message.

Cost: step() is O(1) with no allocation beyond small tuples, no I/O and no exception leaving it; fix() (10 Hz) does
the cell arithmetic; a cell change (about once a second) reads and writes one record and looks up at most 81 cells.
dump() copies the fixed-size table once (called by the owner of the object outside the control step).
"""
import math
import struct
import zlib
from collections import OrderedDict

import numpy as np

DT = 0.01                 # the control step, s
CELL_M = 30.0             # cell size on the ground
HEADINGS = 8              # directions of travel per cell
HEADING_BASE_M = 10.0     # the bearing is taken between two fixes this far apart
FIX_JUMP_M = 80.0         # a larger step between two fixes is a jump: no bearing from it
FIX_LOST_S = 2.0          # without a fix for this long: count distance instead
NOFIX_MAX_S = 120.0       # ... for at most this long, then no position
ANCHOR_SHIFT = 2          # the cell where the fix was lost, in units of 2 ** ANCHOR_SHIFT cells
LOOK_S = 2.5              # the shadow looks this far ahead
HOLD_S = LOOK_S + 1.0     # a proposal is held this long after the look-ahead point last saw its place
MAX_CELLS = 4096          # records in the table (fixed memory)
MAX_EVENT_CELLS = 1024    # of them, records with an intervention (the last to be evicted)
MIN_PASS_KPH = 20.0       # a pass counts from this mean speed
TF_TORQUE = 60.0          # torque-free: 0.5 s mean |torque| below this
TF_PRESS_S = 1.0          # ... and no press flag in the last second
TORQUE_WIN = 50           # frames of the torque mean
IV_FREE_FROM_S = 3.2      # an intervention: a press edge whose time from 3.2 s to 1.05 s before it was torque-free,
IV_FREE_TO_S = 1.05
IV_FREE_SHARE = 0.95
IV_LAT_S = 2.0            # lateral on for the 2 s before, at IV_MIN_KPH or more,
IV_MIN_KPH = 20.0
IV_MERGE_S = 3.0          # not within 3 s of the last press,
IV_BLINK_S = 3.0          # and no blinker or lane change within 3 s on either side
IV_HAND_S = 0.3           # the hand's direction: the sign of the torque sum over the first 0.3 s
MOVE_S = 1.5              # the driver's lateral move: lane-centre offset this long after the press minus at the press
MOVE_UNIT_M = 0.02
MOVE_MAX_M = 1.0          # a larger move is another lane: not kept
MOVE_KEEP = 5             # moves kept per cell (the newest)
HALF_WIDTH_M = 0.94       # half the car's width, for the margins
LINE_PROB = 0.5           # a line counts from this probability
LANE_WIDTH_M = (2.5, 4.3)
MARGIN_SHORT_M = 0.2      # a short margin
BEND_K = 1.5e-3           # a bend: |mean curvature of the cell| at or above this (1/m, + = right)
CREST_DEG = 1.0           # a crest or sag: |pitch change over 1 s| at or above this
SWING_EVERY = 5           # the request swing is sampled every 5 steps over 1 s
# The rule of 'would act' (chosen from the replay table of place_memory_replay.py, see the Phase 212 notes):
# RULE_MIN_PASSES torque-free passes or more, RULE_MIN_IV interventions or more in one hand direction, at least
# RULE_SAME_DIR of all interventions there in that direction, and at least RULE_MIN_RATE interventions per pass; or
# (RULE_MARGIN) a short margin on the same side in RULE_MARGIN_OF[0] of the last RULE_MARGIN_OF[1] torque-free passes.
RULE_MIN_PASSES = 3
RULE_MIN_IV = 2
RULE_SAME_DIR = 0.67
RULE_MIN_RATE = 0.5
RULE_MARGIN = False
RULE_MARGIN_OF = (2, 3)
RULE = (RULE_MIN_PASSES, RULE_MIN_IV, RULE_SAME_DIR, RULE_MIN_RATE, RULE_MARGIN)

# flag bits of out[1] (CarControlSP.placeFlags)
PF_WOULD_ACT = 1 << 0     # the rule is met for the place ahead
PF_BY_IV = 1 << 1         # ... by its interventions
PF_BY_MARGIN = 1 << 2     # ... by its short margins
PF_BEND_LEFT = 1 << 3     # the place is a left bend
PF_BEND_RIGHT = 1 << 4    # the place is a right bend
PF_FIX = 1 << 5           # the position is from a fix
PF_COUNTED = 1 << 6       # the position is the distance since the last fix
PF_LEARNED = 1 << 7       # an intervention was written to the table on this step

MAGIC = b"PLM1"
VERSION = 1
NONE16 = 32767
REC = np.dtype([
  ("key", "<i8"), ("pid", "<u2"), ("seen", "<u4"), ("passes", "<u2"), ("allp", "<u2"),
  ("iv_l", "u1"), ("iv_r", "u1"), ("iv_in", "u1"), ("iv_out", "u1"),
  ("h_ml", "u1"), ("h_mr", "u1"), ("h_iv", "u1"), ("mv_n", "u1"),
  ("mv0", "i1"), ("mv1", "i1"), ("mv2", "i1"), ("mv3", "i1"), ("mv4", "i1"), ("crest", "u1"),
  ("ml_last", "<i2"), ("mr_last", "<i2"), ("ml_min", "<i2"), ("mr_min", "<i2"),
  ("fl_min", "<i2"), ("fr_min", "<i2"),
  ("p_last", "u1"), ("p_min", "u1"), ("sw_last", "u1"), ("sw_max", "u1"),
  ("v_avg", "u1"), ("mv_hand", "u1"), ("k_avg", "<i2"),
])
HEAD = struct.Struct("<4sHHIIII")   # magic, version, record size, records, next serial, clock, crc32 of the records
MAX_BLOB = HEAD.size + MAX_CELLS * REC.itemsize

_M21 = (1 << 21) - 1
_TUNNEL = 1 << 45
_FIX_FRAMES = int(round(FIX_LOST_S / DT))
_NOFIX_FRAMES = int(round(NOFIX_MAX_S / DT))
_HOLD_FRAMES = int(round(HOLD_S / DT))
_MOVE_FRAMES = int(round(MOVE_S / DT))
_BLINK_FRAMES = int(round(IV_BLINK_S / DT))
_FREE_A = int(round(IV_FREE_FROM_S / DT))
_FREE_B = int(round(IV_FREE_TO_S / DT))
_FREE_MIN = int(math.ceil(IV_FREE_SHARE * (_FREE_A - _FREE_B)))
_RING = 512
_ZERO = (0, 0, 0, 0, 0, 0)
# A record is read as one tuple and written back as one (two array calls per update instead of one per field).
_F = {name: i for i, name in enumerate(REC.names)}
(F_KEY, F_PID, F_SEEN, F_PASSES, F_ALLP, F_IV_L, F_IV_R, F_IV_IN, F_IV_OUT, F_H_ML, F_H_MR, F_H_IV, F_MV_N, F_MV, F_CREST,
 F_ML_LAST, F_MR_LAST, F_ML_MIN, F_MR_MIN, F_FL_MIN, F_FR_MIN, F_P_LAST, F_P_MIN, F_SW_LAST, F_SW_MAX, F_V_AVG, F_MV_HAND,
 F_K_AVG) = (_F[x] for x in ("key", "pid", "seen", "passes", "allp", "iv_l", "iv_r", "iv_in", "iv_out", "h_ml", "h_mr", "h_iv", "mv_n",
                             "mv0", "crest", "ml_last", "mr_last", "ml_min", "mr_min", "fl_min", "fr_min", "p_last", "p_min",
                             "sw_last", "sw_max", "v_avg", "mv_hand", "k_avg"))
_ZERO_REC = (0,) * len(REC.names)
_BLANK = [0] * len(REC.names)
for _name in ("ml_last", "mr_last", "ml_min", "mr_min", "fl_min", "fr_min"):
  _BLANK[_F[_name]] = NONE16
_BLANK[F_P_LAST] = _BLANK[F_P_MIN] = 255


def cell_key(ix: int, iy: int, h: int) -> int:
  return ((ix & _M21) << 24) | ((iy & _M21) << 3) | (h % HEADINGS)


def counted_key(anchor: int, b: int) -> int:
  """the cell b distance bins after the fix was lost at the coarse cell `anchor` (a cell_key of coarse indices)"""
  return _TUNNEL | ((b & 0x7F) << 46) | anchor


def _unpack(key: int):
  ix, iy = (key >> 24) & _M21, (key >> 3) & _M21
  return (ix - (1 << 21) if ix >> 20 else ix), (iy - (1 << 21) if iy >> 20 else iy), key & 7


def neighbours(key: int):
  """the keys of the block around a cell: itself, one cell and one heading to each side (and, for a counted cell, one
  distance bin to each side)"""
  ix, iy, h = _unpack(key)
  out = []
  if key & _TUNNEL:
    b = (key >> 46) & 0x7F
    for db in (0, -1, 1):
      if 0 <= b + db <= 0x7F:
        for dx in (0, -1, 1):
          for dy in (0, -1, 1):
            for dh in (0, -1, 1):
              out.append(counted_key(cell_key(ix + dx, iy + dy, h + dh), b + db))
  else:
    for dx in (0, -1, 1):
      for dy in (0, -1, 1):
        for dh in (0, -1, 1):
          out.append(cell_key(ix + dx, iy + dy, h + dh))
  return out


def _ones(x: int, last: int) -> int:
  return bin(x & ((1 << last) - 1)).count("1")


def would_act(look, rule=RULE) -> int:
  """PF_* bits of the rule for one look-ahead summary (passes, hand-left interventions, hand-right interventions,
  short-left passes of the last RULE_MARGIN_OF[1], short-right passes, ...): 0 = would not act."""
  if look is None:
    return 0
  passes, n_l, n_r, s_l, s_r = look[0], look[1], look[2], look[3], look[4]
  min_passes, min_iv, same, rate, margin = rule
  bits = 0
  n = max(n_l, n_r)
  if passes >= min_passes and n >= min_iv and n >= same * (n_l + n_r) and n >= rate * passes:
    bits |= PF_BY_IV
  if margin and passes >= RULE_MARGIN_OF[1] and max(s_l, s_r) >= RULE_MARGIN_OF[0]:
    bits |= PF_BY_MARGIN
  return (bits | PF_WOULD_ACT) if bits else 0


class PlaceMemory:
  """The table, the per-pass learning and the shadow. fix() on every GPS message, step() on every control step;
  `out` = (place id, flags, passes, interventions as two 4-bit counts (hand left << 4 | hand right), bias in
  MOVE_UNIT_M with + = left, confidence 0-100) after each step; all 0 with no place with an intervention ahead (the
  flags keep the position bits)."""

  def __init__(self, blob=None, record: bool = False):
    self.tab = np.zeros(MAX_CELLS, REC)
    self.once: OrderedDict = OrderedDict()    # key -> slot, least recently seen first: cells passed once
    self.plain: OrderedDict = OrderedDict()   # cells passed more than once
    self.event: OrderedDict = OrderedDict()   # cells with an intervention
    self.free = list(range(MAX_CELLS - 1, -1, -1))
    self.next_pid = 1
    self.clock = 0
    self.dirty = False
    self.loaded = 0                           # records taken from the blob (-1 = a blob was given and refused)
    self.events = [] if record else None      # (step, kind, ...) rows for the offline replay; None on the device
    self.hook = None                          # the replay's callback on every look-ahead summary
    self.model = None                         # for the caller: the model frame its lane-change state was read on,
    self.lane_change = False                  # and that state
    self.unsaved = False                      # for the caller: the table could not be read from or written to its store
    self.errors = 0                           # faults caught in fix() and step() (stops at 255)
    self.reported = False                     # for the caller: it has reported them
    # step state
    self.n = 0
    self.v = 0.0
    self.ring = [0] * TORQUE_WIN
    self.tq_sum = 0
    self.bad = bytearray(b"\x01" * _RING)    # 1 = that frame was not torque-free
    self.bad_n = _FREE_A - _FREE_B            # of the frames from 3.2 s to 1.05 s ago (nothing is known yet: all)
    self.last_press = -10 ** 9
    self.last_edge = -10 ** 9
    self.last_blink = -10 ** 9
    self.lat_run = 0
    self.prev_pressed = False
    self.sw = [0.0] * (int(round(1.0 / (SWING_EVERY * DT))) + 1)
    self.sw_i = 0
    self.swing = 0.0
    self.lines = None
    self.m_l = self.m_r = self.off = math.nan
    self.prob = math.nan
    # position state
    self.x = self.y = 0.0
    self.ax = self.ay = 0.0
    self.have_anchor = False
    self.head = -1                            # heading index, -1 = unknown
    self.cs = 0.0
    self.sn = 0.0
    self.fix_n = -10 ** 9                     # step of the last good fix
    self.odo = 0.0                            # metres since the last good fix
    self.counted = False
    self.anchor = 0
    self.cos_band = None
    self.cos_val = 1.0
    self.key = None                           # the cell the car is in
    self.recent = [None] * 8                  # the cells left last (a cell re-entered at once is the same pass)
    self.recent_i = 0
    self._pass_reset()
    # shadow state
    self.look_key = None
    self.look = None
    self.prop = None                          # (place id, flags, passes, interventions, bias, confidence)
    self.prop_until = 0
    self.pend = None                          # an intervention waiting for its MOVE_S
    self.learned = False
    self.out = _ZERO
    if blob is not None:
      self._load(blob)

  # ---- persistence ----------------------------------------------------------------------------------------------------

  def dump(self) -> bytes:
    """the table as bytes (header + all records); clears `dirty`"""
    body = self.tab.tobytes()
    self.dirty = False
    return HEAD.pack(MAGIC, VERSION, REC.itemsize, MAX_CELLS, self.next_pid, self.clock, zlib.crc32(body)) + body

  def _load(self, blob) -> None:
    self.loaded = -1
    try:
      blob = bytes(blob)
      if len(blob) != MAX_BLOB:
        return
      magic, version, size, count, next_pid, clock, crc = HEAD.unpack_from(blob)
      body = blob[HEAD.size:]
      if magic != MAGIC or version != VERSION or size != REC.itemsize or count != MAX_CELLS or zlib.crc32(body) != crc:
        return
      tab = np.frombuffer(body, REC).copy()
      used = np.flatnonzero(tab["pid"] != 0)
      keys = tab["key"][used]
      if len(np.unique(keys)) != len(used) or not 1 <= next_pid <= 0xFFFF:
        return
      once, plain, event = OrderedDict(), OrderedDict(), OrderedDict()
      order = used[np.argsort(tab["seen"][used], kind="stable")]
      is_event = (tab["iv_l"] != 0) | (tab["iv_r"] != 0)
      is_plain = tab["allp"] > 1
      for slot in order.tolist():
        (event if is_event[slot] else plain if is_plain[slot] else once)[int(tab["key"][slot])] = slot
      if len(event) > MAX_EVENT_CELLS:
        return
      taken = set(used.tolist())
      self.tab, self.once, self.plain, self.event = tab, once, plain, event
      self.free = [s for s in range(MAX_CELLS - 1, -1, -1) if s not in taken]
      self.next_pid, self.clock, self.loaded = int(next_pid), int(clock) & 0xFFFFFFFF, len(used)
    except Exception:
      self.loaded = -1

  # ---- the table -------------------------------------------------------------------------------------------------------

  def cells(self) -> int:
    return len(self.once) + len(self.plain) + len(self.event)

  def _slot(self, key: int, make: bool):
    slot = self.event.get(key)
    if slot is not None:
      self.event.move_to_end(key)
      return slot
    slot = self.plain.get(key)
    if slot is not None:
      self.plain.move_to_end(key)
      return slot
    slot = self.once.get(key)
    if slot is not None:
      self.once.move_to_end(key)
      return slot
    if not make:
      return None
    if self.free:
      slot = self.free.pop()
    elif self.once:                              # the least recently seen of the cells passed once goes first,
      slot = self.once.popitem(last=False)[1]
    elif self.plain:                             # then of the cells passed more often,
      slot = self.plain.popitem(last=False)[1]
    else:                                        # then of the cells with an intervention
      slot = self.event.popitem(last=False)[1]
    rec = list(_BLANK)
    rec[F_KEY], rec[F_PID] = key, self.next_pid
    self.tab[slot] = tuple(rec)
    self.next_pid = self.next_pid + 1 if self.next_pid < 0xFFFF else 1
    self.once[key] = slot
    return slot

  def _to_event(self, key: int, slot: int) -> None:
    if key not in self.event:
      self.once.pop(key, None)
      self.plain.pop(key, None)
      if len(self.event) >= MAX_EVENT_CELLS:
        old = self.event.popitem(last=False)[1]
        self.tab[old] = _ZERO_REC
        self.free.append(old)
      self.event[key] = slot

  # ---- one pass through a cell -------------------------------------------------------------------------------------------

  def _pass_reset(self) -> None:
    self.c_n = 0
    self.c_tf = 0
    self.c_v = 0.0
    self.c_k = 0.0
    self.c_ml = self.c_mr = self.c_fl = self.c_fr = math.inf
    self.c_p = math.inf
    self.c_sw = 0.0
    self.c_crest = False
    self.c_iv = False

  def _pass_write(self) -> None:
    """the pass through self.key is over: one record update"""
    key, n = self.key, self.c_n
    if key is None or n == 0:
      return
    v_kph = 3.6 * self.c_v / n
    if v_kph < MIN_PASS_KPH:
      return
    again = key in self.recent
    slot = self._slot(key, True)
    rec = list(self.tab[slot].item())
    self.clock = (self.clock + 1) & 0xFFFFFFFF
    rec[F_SEEN] = self.clock
    if not again:
      rec[F_ALLP] = min(rec[F_ALLP] + 1, 0xFFFF)
      if rec[F_ALLP] == 2 and key in self.once:
        del self.once[key]
        self.plain[key] = slot
      self.recent[self.recent_i] = key
      self.recent_i = (self.recent_i + 1) % len(self.recent)
    tf = self.c_tf >= 0.9 * n or (self.c_iv and self.c_tf > 0)
    if tf:
      ml = int(round(100 * self.c_ml)) if self.c_ml < 300 else NONE16
      mr = int(round(100 * self.c_mr)) if self.c_mr < 300 else NONE16
      short_l, short_r = int(ml < 100 * MARGIN_SHORT_M), int(mr < 100 * MARGIN_SHORT_M)
      sw = int(min(255, round(self.c_sw / 0.02)))
      if again:   # the same pass, cut in two by position noise: no new pass, the worse values
        rec[F_H_ML] |= short_l
        rec[F_H_MR] |= short_r
        if ml != NONE16:
          rec[F_ML_LAST] = min(rec[F_ML_LAST], ml)
        if mr != NONE16:
          rec[F_MR_LAST] = min(rec[F_MR_LAST], mr)
      else:
        rec[F_PASSES] = min(rec[F_PASSES] + 1, 0xFFFF)
        rec[F_H_ML] = ((rec[F_H_ML] << 1) | short_l) & 0xFF
        rec[F_H_MR] = ((rec[F_H_MR] << 1) | short_r) & 0xFF
        rec[F_H_IV] = (rec[F_H_IV] << 1) & 0xFF
        rec[F_ML_LAST], rec[F_MR_LAST] = ml, mr
        first = rec[F_PASSES] == 1
        rec[F_V_AVG] = int(min(255, round(v_kph if first else 0.7 * rec[F_V_AVG] + 0.3 * v_kph)))
        k = max(-32000, min(32000, int(round(1e5 * self.c_k / n))))
        rec[F_K_AVG] = k if first else int(round(0.7 * rec[F_K_AVG] + 0.3 * k))
        if self.c_crest:
          rec[F_CREST] = min(rec[F_CREST] + 1, 255)
        rec[F_P_LAST] = int(round(250 * min(max(self.c_p, 0.0), 1.0))) if self.c_p <= 1.0 else 255
        rec[F_SW_LAST] = sw
      rec[F_ML_MIN] = max(-32000, min(rec[F_ML_MIN], ml))
      rec[F_MR_MIN] = max(-32000, min(rec[F_MR_MIN], mr))
      rec[F_ML_LAST] = max(-32000, rec[F_ML_LAST])
      rec[F_MR_LAST] = max(-32000, rec[F_MR_LAST])
      if self.c_fl < 300:
        rec[F_FL_MIN] = max(-32000, min(rec[F_FL_MIN], int(round(100 * self.c_fl))))
      if self.c_fr < 300:
        rec[F_FR_MIN] = max(-32000, min(rec[F_FR_MIN], int(round(100 * self.c_fr))))
      rec[F_P_MIN] = min(rec[F_P_MIN], rec[F_P_LAST])
      rec[F_SW_MAX] = max(rec[F_SW_MAX], sw)
    self.tab[slot] = tuple(rec)
    self.dirty = True

  def _enter(self, key) -> None:
    if key == self.key:
      return
    try:
      self._pass_write()
    except Exception:   # a value no record takes (a non-finite input): that pass is dropped
      pass
    self.key = key
    self._pass_reset()

  # ---- interventions ----------------------------------------------------------------------------------------------------

  def _commit(self) -> None:
    """the press of IV_BLINK_S ago was an intervention: write it to the cell it began in"""
    key, hand, off0, k0, n0, off1 = self.pend
    self.pend = None
    if self.last_blink >= n0 - _BLINK_FRAMES or hand == 0:
      return                                     # a blinker or lane change around it, or no torque direction
    move = off0 - off1                           # + = the driver moved the car to the left
    if not abs(move) <= MOVE_MAX_M:              # not readable, or another lane
      move = math.nan
    slot = self._slot(key, True)
    rec = list(self.tab[slot].item())
    left = hand > 0
    i = F_IV_L if left else F_IV_R
    rec[i] = min(rec[i] + 1, 255)
    if abs(k0) >= BEND_K:                        # + curvature = a right bend: a hand to the right goes inside
      i = F_IV_IN if (k0 > 0) != left else F_IV_OUT
      rec[i] = min(rec[i] + 1, 255)
    rec[F_H_IV] |= 1
    if math.isfinite(move):
      i = rec[F_MV_N]
      rec[F_MV + i % MOVE_KEEP] = max(-127, min(127, int(round(move / MOVE_UNIT_M))))
      bit = 1 << (i % MOVE_KEEP)
      rec[F_MV_HAND] = (rec[F_MV_HAND] | bit) if left else (rec[F_MV_HAND] & ~bit & 0xFF)
      rec[F_MV_N] = i + 1 if i < 250 else 250 - MOVE_KEEP + (i + 1) % MOVE_KEEP
    self.tab[slot] = tuple(rec)
    self._to_event(key, slot)
    self.dirty = True
    self.learned = True
    if self.events is not None:
      self.events.append((n0, "iv", rec[F_PID], 1 if left else -1, move, k0))

  # ---- the shadow -------------------------------------------------------------------------------------------------------

  def _look(self, key) -> None:
    """the summary of the block around the cell ahead"""
    self.look_key = key
    best = None
    passes = n_l = n_r = s_l = s_r = 0
    moves_l, moves_r = [], []
    keys = () if key is None or not (self.event or RULE_MARGIN or self.hook is not None) else neighbours(key)
    if keys and not (RULE_MARGIN or self.hook is not None):
      ev = self.event
      for nk in keys:
        if nk in ev:
          break
      else:
        keys = ()                                # no cell with an intervention around the cell ahead: nothing to say
    if keys:
      get, get2 = self.event.get, self.plain.get
      tab = self.tab
      for nk in keys:
        slot = get(nk)
        if slot is None:
          slot = get2(nk)
          if slot is None:
            continue
        rec = tab[slot].item()
        a, b = rec[F_IV_L], rec[F_IV_R]
        passes = max(passes, rec[F_PASSES])
        n_l += a
        n_r += b
        s_l = max(s_l, _ones(rec[F_H_ML], RULE_MARGIN_OF[1]))
        s_r = max(s_r, _ones(rec[F_H_MR], RULE_MARGIN_OF[1]))
        m = min(rec[F_MV_N], MOVE_KEEP)
        if m:
          hands = rec[F_MV_HAND]
          for j in range(m):
            (moves_l if (hands >> j) & 1 else moves_r).append(rec[F_MV + j])
        rank = (a + b, -rec[F_PID])
        if best is None or rank > best[0]:
          best = (rank, rec[F_PID], rec[F_ML_LAST], rec[F_MR_LAST], rec[F_K_AVG])
    if best is None:
      self.look = None
    else:
      moves = moves_l if n_l > n_r else moves_r if n_r > n_l else moves_l + moves_r   # of the hand direction that leads
      if moves:
        moves.sort()
        h = len(moves) // 2
        bias = moves[h] if len(moves) % 2 else (moves[h - 1] + moves[h]) // 2
      else:   # no move learned: away from the line that was close, by what was missing
        ml, mr = best[2], best[3]
        short = 100 * MARGIN_SHORT_M
        bias = int(round(((short - mr if mr < short else 0) - (short - ml if ml < short else 0)) / (100 * MOVE_UNIT_M)))
      n = max(n_l, n_r)
      conf = int(round(100.0 * n / (n + 2.0) * (n / float(n_l + n_r)))) if n else 0
      bend = PF_BEND_RIGHT if best[4] >= 1e5 * BEND_K else PF_BEND_LEFT if best[4] <= -1e5 * BEND_K else 0
      self.look = (passes, n_l, n_r, s_l, s_r, best[1], max(-127, min(127, bias)), conf, bend)
    if self.hook is not None:
      self.hook(self.n, self.look)
    lk = self.look
    if lk is not None and (lk[1] or lk[2]):       # a place with an intervention is ahead: published, with the rule's bits
      self.prop = (lk[5], would_act(lk) | lk[8], min(lk[0], 255), (min(lk[1], 15) << 4) | min(lk[2], 15), lk[6], lk[7])
      self.prop_until = self.n + _HOLD_FRAMES

  # ---- inputs -----------------------------------------------------------------------------------------------------------

  def fix(self, lat: float, lon: float, ok: bool) -> None:
    """a GPS message arrived: ok = it has a fix"""
    try:
      if not ok or not (math.isfinite(lat) and math.isfinite(lon)) or (lat == 0.0 and lon == 0.0) or abs(lat) > 85.0:
        return
      band = round(lat * 4.0)
      if band != self.cos_band:
        self.cos_band, self.cos_val = band, math.cos(math.radians(band / 4.0))
      x, y = lon * 111320.0 * self.cos_val, lat * 110540.0
      self.x, self.y = x, y
      if self.n - self.fix_n > _FIX_FRAMES:      # the first fix, or the first after a gap: the bearing starts again
        self.have_anchor = False
        self.head = -1
      self.fix_n, self.odo, self.counted = self.n, 0.0, False
      if not self.have_anchor:
        self.ax, self.ay, self.have_anchor = x, y, True
      else:
        dx, dy = x - self.ax, y - self.ay
        d = math.hypot(dx, dy)
        if d >= HEADING_BASE_M:
          if d < FIX_JUMP_M and self.v > 2.0:
            self.cs, self.sn = dx / d, dy / d
            self.head = int(round(math.atan2(dy, dx) / (2.0 * math.pi / HEADINGS))) % HEADINGS
          else:
            self.head = -1
          self.ax, self.ay = x, y
      if self.head < 0:
        self._enter(None)
        if self.look_key is not None:
          self._look(None)
        return
      self._enter(cell_key(math.floor(x / CELL_M), math.floor(y / CELL_M), self.head))
      d = self.v * LOOK_S
      ahead = cell_key(math.floor((x + d * self.cs) / CELL_M), math.floor((y + d * self.sn) / CELL_M), self.head)
      if ahead != self.look_key:
        self._look(ahead)
    except Exception:
      self.key = None
      self.errors = min(self.errors + 1, 255)

  def step(self, v: float, lat_on: bool, pressed: bool, torque: float, blink: bool, k_car: float, k_req: float,
           pitch_deg: float, lines, fcam=None) -> tuple:
    """one control step. v m/s; torque as carState.steeringTorque (+ = toward the left); blink = a blinker or a lane
    change; k_car the car's curvature and k_req the request's (1/m, + = right); pitch_deg the pitch change over 1 s;
    lines = the model's two inner lines at the car (y left, y right, p left, p right; y + = right) or None;
    fcam = the factory camera's (y left, y right) or None. Returns `out`."""
    try:
      n = self.n = self.n + 1
      if not 0.0 <= v < 200.0:                   # (a non-finite or absurd speed counts as standing)
        v = 0.0
      if k_car != k_car:
        k_car = 0.0
      self.v = v
      self.learned = False
      a = int(abs(torque)) if torque == torque else 0
      i = n % TORQUE_WIN
      self.tq_sum += a - self.ring[i]
      self.ring[i] = a
      tf = (lat_on and v > 0.2778 and not pressed and self.tq_sum < TF_TORQUE * TORQUE_WIN
            and n - self.last_press > TF_PRESS_S / DT)
      # the share of torque-free frames from 3.2 s to 1.05 s ago
      bad = self.bad
      bad[n % _RING] = 0 if tf else 1
      self.bad_n += bad[(n - _FREE_B) % _RING] - bad[(n - _FREE_A) % _RING]
      if blink:
        self.last_blink = n
      self.lat_run = self.lat_run + 1 if lat_on else 0
      if lines is not self.lines:                # a new model frame: margins, offset, probability
        self.lines = lines
        self.m_l = self.m_r = self.off = self.prob = math.nan
        if lines is not None:
          yl, yr, pl, pr = lines
          if yl == yl and yr == yr and pl == pl and pr == pr:
            self.prob = pl if pl < pr else pr
            if LANE_WIDTH_M[0] < yr - yl < LANE_WIDTH_M[1] and self.prob >= LINE_PROB:
              self.m_l, self.m_r, self.off = -yl - HALF_WIDTH_M, yr - HALF_WIDTH_M, -0.5 * (yl + yr)
      if pressed:
        if not self.prev_pressed:
          if (self.pend is None and n - self.last_press > IV_MERGE_S / DT and self.key is not None
              and self.lat_run > IV_LAT_S / DT and v * 3.6 >= IV_MIN_KPH
              and (_FREE_A - _FREE_B) - self.bad_n >= _FREE_MIN and n - self.last_blink > _BLINK_FRAMES):
            self.pend = [self.key, 0.0, self.off, self.c_k / self.c_n if self.c_n else k_car, n, math.nan]
            self.c_iv = True
          self.last_edge = n
        self.last_press = n
        if self.pend is not None and n - self.pend[4] < IV_HAND_S / DT:
          self.pend[1] += torque
      self.prev_pressed = pressed
      if self.pend is not None:
        if n - self.pend[4] == _MOVE_FRAMES:
          self.pend[5] = self.off
        elif n - self.pend[4] >= _BLINK_FRAMES:
          self._commit()
      # the request's swing over the last second
      if n % SWING_EVERY == 0:
        sw = self.sw
        sw[self.sw_i] = k_req * v * v
        self.sw_i = (self.sw_i + 1) % len(sw)
        self.swing = max(sw) - min(sw)
      # the distance since the last fix, and the cell while there is none
      self.odo += v * DT
      gap = n - self.fix_n
      if gap > _FIX_FRAMES:
        if gap > _NOFIX_FRAMES or self.head < 0:
          if self.key is not None or self.look_key is not None:
            self._enter(None)
            self._look(None)
            self.head = -1
        else:
          if not self.counted:
            self.counted = True
            ix, iy, h = _unpack(self.key) if self.key is not None else (0, 0, self.head)
            self.anchor = cell_key(ix >> ANCHOR_SHIFT, iy >> ANCHOR_SHIFT, h)
          b = int(self.odo / CELL_M)
          key = counted_key(self.anchor, b)
          if key != self.key:
            self._enter(key)
          ahead = counted_key(self.anchor, int((self.odo + v * LOOK_S) / CELL_M))
          if ahead != self.look_key:
            self._look(ahead)
      # the pass through this cell
      if self.key is not None:
        self.c_n += 1
        self.c_v += v
        self.c_k += k_car
        if tf:
          self.c_tf += 1
          if self.m_l < self.c_ml:
            self.c_ml = self.m_l
          if self.m_r < self.c_mr:
            self.c_mr = self.m_r
          if self.prob < self.c_p:
            self.c_p = self.prob
          if self.swing > self.c_sw:
            self.c_sw = self.swing
          if pitch_deg >= CREST_DEG or pitch_deg <= -CREST_DEG:
            self.c_crest = True
          if fcam is not None:
            fl, fr = -fcam[0] - HALF_WIDTH_M, fcam[1] - HALF_WIDTH_M
            if fl < self.c_fl:
              self.c_fl = fl
            if fr < self.c_fr:
              self.c_fr = fr
      # what is published
      pos = 0 if self.key is None else PF_COUNTED if self.counted else PF_FIX
      if self.learned:
        pos |= PF_LEARNED
      prop = self.prop
      if prop is not None and n > self.prop_until:
        prop = self.prop = None
      if prop is None:
        self.out = (0, pos, 0, 0, 0, 0)
      else:
        self.out = (prop[0], prop[1] | pos, prop[2], prop[3], prop[4], prop[5])
    except Exception:
      self.out = _ZERO
      self.errors = min(self.errors + 1, 255)
    return self.out

  def close(self) -> None:
    """the drive is over (or the table is about to be saved): write the open pass"""
    try:
      self._pass_write()
      self._pass_reset()
      self.key = None
    except Exception:
      pass
