import math

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal, SignalType


class CANPacker:
  def __init__(self, dbc_name: str):
    self.dbc = DBC(dbc_name)
    self.counters: dict[int, int] = {}
    # per-address write plans (pure functions of the DBC; shared by shallow copies of the packer)
    self._plans: dict[int, tuple] = {}

  def _plan(self, address: int):
    """The byte writes of every signal of a message, as set_value() does them for this message size: per signal
    (sig, offset, factor, size, mask of size bits or None for 64, counter?, ((byte, shift, size, mask), ...)), plus the
    counter and checksum signals pack() looks up. Built once per address."""
    plan = self._plans.get(address)
    if plan is None:
      msg = self.dbc.addr_to_msg.get(address)
      if msg is None:
        return None
      sigs = {}
      for name, sig in msg.sigs.items():
        sigs[name] = (sig, sig.offset, sig.factor, sig.size, ((1 << sig.size) - 1) if sig.size < 64 else None,
                      sig.type == SignalType.COUNTER or sig.name == "COUNTER", _byte_ops(sig, msg.size))
      sig_counter = next((s for s in msg.sigs.values() if s.type == SignalType.COUNTER or s.name == "COUNTER"), None)
      sig_checksum = next((s for s in msg.sigs.values() if s.type > SignalType.COUNTER), None)
      plan = self._plans[address] = (msg, sigs, sig_counter, sig_checksum)
    return plan

  def pack(self, address: int, values: dict[str, float]) -> bytearray:
    plan = self._plan(address)
    if plan is None:
      carlog.error(f"msg not found for {address=}")
      return bytearray()
    msg, sigs, sig_counter, sig_checksum = plan
    dat = bytearray(msg.size)
    counter_set = False
    floor = math.floor
    for name, value in values.items():
      p = sigs.get(name)
      if p is None:
        carlog.error(f"unknown signal {name=} in {msg.name}")
        continue
      _, offset, factor, size, smask, is_counter, ops = p
      ival = int(floor((value - offset) / factor + 0.5))
      if ival < 0:
        ival = (1 << size) + ival
      if smask is not None:
        ival &= smask
      for i, shift, bsize, mask in ops:
        dat[i] = (dat[i] & ~mask) | ((ival & ((1 << bsize) - 1)) << shift)
        ival >>= bsize
      if is_counter:
        self.counters[address] = int(value)
        counter_set = True
    if sig_counter and not counter_set:
      if address not in self.counters:
        self.counters[address] = 0
      set_value(dat, sig_counter, self.counters[address])
      self.counters[address] = (self.counters[address] + 1) % (1 << sig_counter.size)
    if sig_checksum and sig_checksum.calc_checksum:
      checksum = sig_checksum.calc_checksum(address, sig_checksum, dat)
      set_value(dat, sig_checksum, checksum)
    return dat

  def make_can_msg(self, name_or_addr, bus: int, values: dict[str, float]):
    if isinstance(name_or_addr, int):
      addr = name_or_addr
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        carlog.error(f"msg not found for {name_or_addr=}")
        return 0, b'', bus
      addr = msg.address
    dat = self.pack(addr, values)
    if len(dat) == 0:
      return 0, b'', bus
    return addr, bytes(dat), bus


def set_value(msg: bytearray, sig: Signal, ival: int) -> None:
  i = sig.lsb // 8
  bits = sig.size
  if sig.size < 64:
    ival &= (1 << sig.size) - 1
  while 0 <= i < len(msg) and bits > 0:
    shift = sig.lsb % 8 if (sig.lsb // 8) == i else 0
    size = min(bits, 8 - shift)
    mask = ((1 << size) - 1) << shift
    msg[i] &= ~mask
    msg[i] |= (ival & ((1 << size) - 1)) << shift
    bits -= size
    ival >>= size
    i = i + 1 if sig.is_little_endian else i - 1


def _byte_ops(sig: Signal, msg_size: int) -> tuple:
  """The (byte, shift, size, mask) writes set_value() makes for this signal in a message of msg_size bytes."""
  ops = []
  i = sig.lsb // 8
  bits = sig.size
  while 0 <= i < msg_size and bits > 0:
    shift = sig.lsb % 8 if (sig.lsb // 8) == i else 0
    size = min(bits, 8 - shift)
    ops.append((i, shift, size, ((1 << size) - 1) << shift))
    bits -= size
    i = i + 1 if sig.is_little_endian else i - 1
  return tuple(ops)
