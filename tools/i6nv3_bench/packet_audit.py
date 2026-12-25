"""Phase 227. Match each carStateSP to the preceding LKAS_ALT without resampling or guessing a row shift."""
import argparse
from collections import Counter
import json

import zstandard
from openpilot.cereal import log
from tools.i6nv3_bench.route_extract import parse_lkas_alt


def audit(events, bus=0):
  counts = Counter()
  pending = []
  # Logger service queues interleave. Sort just the two relevant streams within a segment.
  relevant = (e for e in events if e.which() in ('sendcan', 'carStateSP'))
  for event in sorted(relevant, key=lambda e: e.logMonoTime):
    if event.which() == 'sendcan':
      for frame in event.sendcan:
        if frame.address == 272 and frame.src == bus and len(frame.dat) == 32:
          counts['packets'] += 1
          pending.append((event.logMonoTime, bytes(frame.dat)))
    elif event.which() == 'carStateSP':
      sp = event.carStateSP
      if len(pending) != 1 or not 0 < event.logMonoTime - pending[0][0] <= 50_000_000:
        counts['unpaired_packets'] += len(pending)
        counts['unpaired_valid_reports'] += int(sp.finalBusValid)
        pending.clear()
        continue
      _, data = pending.pop()
      angle, gain, mode = parse_lkas_alt(data)[:3]
      active = mode == 2
      counts['paired'] += 1
      if not active:
        counts[f'passive_reason_{sp.lateralPausedReason}'] += 1
      if not sp.finalBusValid:
        counts['no_diagnostics'] += 1
        continue
      if sp.finalBusCounterValid and sp.finalBusCounter != data[2]:
        counts['counter_mismatch'] += 1
        continue
      if not (sp.finalBusActive == active and abs(sp.finalBusAngleDeg - angle) < .001 and abs(sp.finalBusGain - gain) < .0001):
        counts['payload_mismatch'] += 1
        continue
      counts['verified_counter' if sp.finalBusCounterValid else 'verified_payload_only'] += 1
      if active:
        counts['primary'] += int(sp.pressFloorActive)
        counts['assisted'] += int(not sp.pressFloorActive and sp.pressFloorTarget > 0)
        if sp.finalBusCounterValid:
          counts['capped'] += int(sp.pressFloorCapped)
          counts['floor_angle_changed'] += int(sp.pressFloorDeltaDeciDeg != 0)
  counts['unpaired_packets'] += len(pending)
  return dict(counts)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog')
  parser.add_argument('--bus', type=int, default=0, help='ACAN bus number')
  args = parser.parse_args()
  with open(args.rlog, 'rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as reader:
    print(json.dumps(audit(log.Event.read_multiple_bytes(reader.read()), args.bus), sort_keys=True))
