"""Compare K3 LFA button intent with one known sunnypilot qlog format, offline.

No controls are generated. The recorded permissions and commands are observations,
never inputs to the button model or permissions to drive a vehicle.
"""
import argparse
import json
import math
from bisect import bisect_left
from collections import Counter
from enum import Enum
from operator import attrgetter
from pathlib import Path

from opendbc.can.parser import CANParser
from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.k3 import matches_k3_vn_firmware
from opendbc.car.hyundai.values import CAR
from openpilot.selfdrive.car.k3_lfa import Button, LfaButton, valid_lfa_motion
from tools.car_porting.k3_log import events

# PandaState field @38 is reserved locally. Only this checked release defines
# its meaning for this comparison. Never infer lateral permission in other logs.
SUNNY_REVISION = "6a17f75c6bcb67c85f252a1acc342d94d5b8a4d2"
MAX_SKEW_NS = 75_000_000
TIME = attrgetter('logMonoTime')


class BrakeMode(Enum):
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


class ButtonStudy:
  """What a button-only request would do, independent of SCC and measured actuation."""
  def __init__(self, mode: BrakeMode):
    self.mode = mode
    self.button = LfaButton()

  def sample(self, cs: structs.CarState, frame: int, presses: list[bool]) -> bool:
    if not valid_lfa_motion(cs) or (cs.brakePressed and (not self.button.requested or self.mode == BrakeMode.DISENGAGE)):
      self.button.reset()
      return False
    requested = self.button.update_button(presses, frame)
    return requested and not (cs.brakePressed and self.mode == BrakeMode.PAUSE)


def nearest(messages, time_ns: int):
  """Diagnostic alignment only. Never skip over an invalid nearest sample."""
  i = bisect_left(messages, time_ns, key=TIME)
  pair = messages[max(0, i - 1):i + 1]
  if not pair:
    return None
  msg = min(pair, key=lambda e: abs(e.logMonoTime - time_ns))
  return msg if msg.valid and abs(msg.logMonoTime - time_ns) <= MAX_SKEW_NS else None


def read_segment(path: Path):
  streams = {k: [] for k in ('initData', 'carParams', 'carState', 'carControl', 'carOutput', 'pandaStates', 'sendcan')}
  for key, msg in events(path):
    if key in streams:
      streams[key].append(msg)
  for messages in streams.values():
    messages.sort(key=TIME)
  if len(streams['initData']) != 1 or not streams['initData'][0].valid:
    raise ValueError("Expected one segment with initData")
  init = streams['initData'][0].initData
  if init.gitCommit != SUNNY_REVISION:
    raise ValueError("Unknown log schema. Refusing to interpret the reserved Panda field")
  params = {p.key: p.value for p in init.params.entries if p.key.startswith('Mads')}
  if params.get('Mads') != b'1' or params.get('MadsSteeringMode') != b'0':
    raise ValueError("Expected a Remain Active MADS recording")
  if not streams['carParams'] or not streams['carState']:
    raise ValueError("Missing vehicle data")
  for message in streams['carParams']:
    cp = message.carParams
    if (not message.valid or cp.brand != 'hyundai' or cp.carFingerprint != CAR.KIA_FORTE or not cp.pcmCruise
        or cp.openpilotLongitudinalControl or not matches_k3_vn_firmware(cp.carFw)):
      raise ValueError("Expected K3 VN firmware and stock longitudinal control")
  return streams


def brake_measurements(streams):
  """Report only recorded data, unaffected by any virtual button presses."""
  counts = Counter(brake_samples=0, unpaired=0, lateral_only=0, nonzero_output=0, panda_fault_on_lateral=0)
  faults = Counter()
  points = []
  start = streams['initData'][0].logMonoTime
  max_skew = 0
  for event in streams['carState']:
    cs = event.carState
    if not (event.valid and cs.canValid and not cs.canTimeout and cs.brakePressed):
      continue
    counts['brake_samples'] += 1
    t = event.logMonoTime
    control, output, pandas = (nearest(streams[k], t) for k in ('carControl', 'carOutput', 'pandaStates'))
    if control is None or output is None or pandas is None or len(pandas.pandaStates) != 1:
      counts['unpaired'] += 1
      continue
    ps = pandas.pandaStates[0]
    if ps.safetyModel != structs.CarParams.SafetyModel.hyundai:
      counts['unpaired'] += 1
      continue
    max_skew = max(max_skew, *(abs(m.logMonoTime - t) for m in (control, output, pandas)))
    cc = control.carControl
    if cc.latActive and ps.controlsAllowedRESERVED1 and not (cs.cruiseState.enabled or cc.longActive or ps.controlsAllowed):
      counts['lateral_only'] += 1
      counts['nonzero_output'] += int(output.carOutput.actuatorsOutput.torqueOutputCan != 0)
      if ps.faultStatus.raw or len(ps.faults):
        counts['panda_fault_on_lateral'] += 1
        faults.update(str(f) for f in ps.faults)
      points.append({'t_s': round((t - start) / 1e9, 3), 'speed_kph': round(cs.vEgo * 3.6, 1)})

  # Read the recorded CAN requests separately. qlog samples sendcan sparsely.
  parser = CANParser("hyundai_can_generated", [("LKAS11", 0)], 0)
  requests = []
  for msg in streams['sendcan']:
    if not msg.valid:
      continue
    state = nearest(streams['carState'], msg.logMonoTime)
    if state is None or not state.carState.canValid or state.carState.canTimeout or not state.carState.brakePressed:
      continue
    for packet in msg.sendcan:
      if packet.src != 0 or packet.address != 0x340 or len(packet.dat) != 8:
        continue
      if packet.address in parser.update([(msg.logMonoTime, [(packet.address, packet.dat, packet.src)])]):
        values = parser.vl['LKAS11']
        if values['CF_Lkas_ActToi'] and values['CR_Lkas_StrToqReq']:
          requests.append({'t_s': round((msg.logMonoTime - start) / 1e9, 3), 'torque_can': int(values['CR_Lkas_StrToqReq'])})
  return {**counts, 'faults': dict(faults), 'max_skew_ms': round(max_skew / 1e6, 2),
          'first': points[0] if points else None, 'last': points[-1] if points else None, 'recorded_lkas_requests': requests}


def compare_buttons(streams, taps: list[float]):
  """Quantize synthetic taps to a press sample and a release on the following sample."""
  start = streams['initData'][0].logMonoTime
  samples = streams['carState']
  injected = {}
  for second in taps:
    if not math.isfinite(second) or second < 0:
      raise ValueError("Tap times must be finite and non-negative")
    t = start + round(second * 1e9)
    i = bisect_left(samples, t, key=TIME)
    if i + 1 >= len(samples) or samples[i].logMonoTime - t > 150_000_000 or i in injected or i + 1 in injected:
      raise ValueError("Synthetic taps must fall within the recording and not overlap")
    injected.update({i: True, i + 1: False})

  modes = {mode: ButtonStudy(mode) for mode in BrakeMode}
  counts = {mode.name: 0 for mode in modes}
  transitions = []
  previous = []
  last_time = None
  recorded_presses = 0
  for i, event in enumerate(samples):
    cs = event.carState
    t = event.logMonoTime
    if not event.valid or (last_time is not None and not 0 < t - last_time <= 200_000_000):
      for study in modes.values():
        study.button.reset()
    last_time = t
    edges = [b.pressed for b in cs.buttonEvents if b.type == Button.lkas] if event.valid else []
    recorded_presses += sum(edges)
    if taps:
      edges = [injected[i]] if i in injected else []
    frame = round((t - start) / (DT_CTRL * 1e9))
    requests = [mode.name for mode, study in modes.items() if event.valid and study.sample(cs, frame, edges)]
    if cs.brakePressed:
      for name in requests:
        counts[name] += 1
    if requests != previous:
      transitions.append({'t_s': round((t - start) / 1e9, 3), 'brake': cs.brakePressed, 'requesting': requests})
      previous = requests
  return {'recorded_lfa_presses': recorded_presses, 'synthetic_taps_s': taps, 'requested_brake_samples': counts, 'transitions': transitions}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("qlog", type=Path)
  parser.add_argument("--taps", type=float, nargs="*", default=[], help="Replace logged LFA edges in the study only, in seconds from initData")
  args = parser.parse_args()
  segment = read_segment(args.qlog)
  print(json.dumps({'observed': brake_measurements(segment), 'button_study': compare_buttons(segment, args.taps)}, indent=2))
