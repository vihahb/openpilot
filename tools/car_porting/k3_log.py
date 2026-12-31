"""Check recorded K3 switch edges without a device or the Panda test harness."""
import argparse
import bz2
import json
from collections import Counter
from pathlib import Path

import zstandard

from opendbc.car import structs
from openpilot.cereal import log


def events(path: Path):
  with path.open("rb") as src:
    if src.peek(3).startswith(b"BZh"):
      data = bz2.decompress(src.read())
    else:
      with zstandard.ZstdDecompressor().stream_reader(src) as reader:
        data = reader.read()
  for msg in log.Event.read_multiple_bytes(data):
    try:
      key = msg.which()
    except Exception:  # unknown union members from other log schema versions
      continue
    yield key, msg


def inspect_lfa_button(stream):
  """Count only complete observed low-high-low pulses. Don't bridge gaps in a qlog."""
  frames = high = idle = held = gaps = 0
  start = previous = down = None
  pulses = []
  faults = Counter()
  decoded = Counter()
  for key, msg in stream:
    if key == 'pandaStates' and msg.valid:
      for panda in msg.pandaStates:
        if panda.safetyModel == structs.CarParams.SafetyModel.hyundai:
          faults.update(str(f) for f in panda.faults)
    if key == 'carState' and msg.valid and msg.carState.canValid:
      for b in msg.carState.buttonEvents:
        if b.type == structs.CarState.ButtonEvent.Type.lkas:
          decoded['press' if b.pressed else 'release'] += 1
    if key != 'can':
      continue
    t = msg.logMonoTime
    if start is None:
      start = t
    if not msg.valid:
      previous = down = None
      idle = held = 0
      continue
    for p in msg.can:
      if p.src != 0 or p.address != 0x391:
        continue
      if len(p.dat) != 8 or (previous is not None and not 0 < t - previous <= 60_000_000):
        gaps += 1
        down = None
        idle = held = 0
      previous = t
      if len(p.dat) != 8:
        continue
      frames += 1
      if p.dat[0] & 16:
        high += 1
        if idle:
          down = t
        idle = 0
        held += 1
      else:
        if down is not None:
          pulses.append({'press_s': round((down - start) / 1e9, 3), 'held_ms': round((t - down) / 1e6, 1), 'high_frames': held})
        idle += 1
        held = 0
        down = None
  return {'frames': frames, 'high_frames': high, 'gaps_or_bad_length': gaps, 'complete_pulses': pulses,
          'decoded_lkas_edges': dict(decoded), 'hyundai_panda_fault_samples': dict(faults)}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('rlog', type=Path)
  print(json.dumps(inspect_lfa_button(events(parser.parse_args().rlog)), indent=2))
