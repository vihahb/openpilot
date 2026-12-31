"""Offline sensitivity study for a K3 tracking too far inside right bends.

Positive y and curvature point right. The simulation uses a delayed, linearized
planar vehicle and an artificial path tracker. It cannot validate road behavior.
"""
import argparse
import math
from collections import deque
from pathlib import Path

import numpy as np

from opendbc.car import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature


class RightBendStudy:
  def __init__(self):
    self.history: deque[float] = deque(maxlen=5)
    self.trim = 0.

  def update(self, speed: float, curvature: float, left_y: float, right_y: float, confidence: float, inhibited: bool) -> float:
    # Only study well-observed bends in the reported speed range. Never turn left in response to this signal.
    if (inhibited or not 40 / 3.6 <= speed <= 60 / 3.6 or not 0.80 <= confidence <= 1. or not 2.8 <= right_y - left_y <= 4.2
        or not left_y < 0 < right_y or not 0.001 < curvature < 0.02):
      self.history.clear()
      self.trim = 0.
      return curvature

    accel = curvature * speed ** 2
    self.history.append(accel)
    inside = -(right_y + left_y) / 2
    # Ignore the first 10 cm of asymmetry for the sustained correction.
    # Limit the transient correction to the last 50 ms of commands and
    # fade it out if we move towards the outside of the turn.
    error = max(0., inside - 0.10)
    target = min(0.12, 2 * error / 1.6**2)
    self.trim += float(np.clip(target - self.trim, -0.25 * DT_CTRL, 0.25 * DT_CTRL))
    ripple = accel - sum(self.history) / len(self.history)
    blend = min(1., max(0., (inside + 0.10) / 0.15))
    correction = blend * (self.trim + ripple)
    correction = float(np.clip(correction, 0., min(0.15, 0.10 * accel)))
    return curvature - correction / speed ** 2


def inspect_log(path: Path):
  """Find qualifying recorded turns without injecting LFA presses or changing model outputs."""
  from tools.car_porting.k3_log import events

  state = control = None
  samples = {"modelV2": [], "drivingModelData": []}
  # The logger can flush a model frame after a newer CAN event. Match samples by time.
  stream = ((key, msg) for key, msg in events(path) if key in ("carState", "carControl", *samples))
  for key, event in sorted(stream, key=lambda item: item[1].logMonoTime):
    if key == "carState":
      state = event if event.valid else None
    elif key == "carControl":
      control = event if event.valid else None
    elif key in samples and event.valid and state is not None and control is not None:
      if not all(0 <= event.logMonoTime - msg.logMonoTime <= 150_000_000 for msg in (state, control)):
        continue
      cs = state.carState
      model = getattr(event, key)
      if key == "modelV2":
        if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3 or not all(len(model.laneLines[i].y) for i in (1, 2)):
          continue
        left, right = model.laneLines[1].y[0], model.laneLines[2].y[0]
        confidence = min(model.laneLineProbs[1], model.laneLineProbs[2])
      else:
        lines = model.laneLineMeta
        left, right = lines.leftY, lines.rightY
        confidence = min(lines.leftProb, lines.rightProb)
      active = control.carControl.latActive and cs.canValid
      inhibited = cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or model.meta.laneChangeState != 0
      right_turn = 40 / 3.6 <= cs.vEgo <= 60 / 3.6 and 0.001 < model.action.desiredCurvature < 0.02
      usable = active and right_turn and not inhibited and confidence >= 0.8 and left < 0 < right and 2.8 <= right - left <= 4.2
      samples[key].append((active, active and right_turn, -(left + right) / 2 if usable else None))

  rows = samples["modelV2"] or samples["drivingModelData"]
  offsets = [r[2] for r in rows if r[2] is not None]
  return {"paired": len(rows), "steering_active": sum(r[0] for r in rows), "right_40_60": sum(r[1] for r in rows),
          "qualified": len(offsets), "median_right_offset_m": float(np.median(offsets)) if offsets else None}


def simulate(speed_kph: int, radius: float, delay: float, bias: float, study: bool) -> tuple[float, float, float]:
  """Peak inside error, RMS lateral jerk on entry, peak outside error."""
  speed = speed_kph / 3.6
  candidate = RightBendStudy()
  pipeline = deque([0.] * round(delay / DT_CTRL))
  offset = velocity = curvature = target = 0.
  errors = []
  commands = []
  for step in range(1200):
    t = step * DT_CTRL
    # Gradual entry, constant radius, exit. Inject a known inside bias and a
    # small periodic error in the synthetic tracker updated at 20 Hz.
    bend = min(1., max(0., t - 1.) / 2, max(0., 10. - t) / 2)
    road_accel = bend * speed ** 2 / radius
    if step % 5 == 0:
      correction = (bias * bend - offset) - 1.55 * velocity
      target = (road_accel + correction + bend * 0.035 * math.sin(2 * math.pi * 3 * t)) / speed ** 2
    desired = candidate.update(speed, target, -1.75 - offset, 1.75 - offset, 0.95, False) if study else target
    curvature, _ = clip_curvature(speed, curvature, desired, 0.)
    pipeline.append(curvature * speed ** 2)
    applied = pipeline.popleft()
    velocity += (applied - road_accel) * DT_CTRL
    offset += velocity * DT_CTRL
    errors.append(offset)
    if 1.0 <= t < 3.5:
      commands.append(applied)
  jerk = np.diff(commands) / DT_CTRL
  return max(errors), float(np.sqrt(np.mean(jerk ** 2))), -min(errors)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--logs", nargs="+", type=Path, help="Inspect local rlog or qlog files separately from the synthetic study")
  for i, path in enumerate(parser.parse_args().logs or [], start=1):
    print("Log", i, inspect_log(path))
  print("Synthetic right bends only. Peak inside error (m), RMS entry jerk (m/s^3), peak outside error (m)")
  results = []
  for kph in (40, 50, 60):
    for radius in (130., 220.):
      for delay in (0.26, 0.30):
        baseline, study = [simulate(kph, radius, delay, 0.30, enabled) for enabled in (False, True)]
        results.append((baseline, study))
        print(kph, radius, delay, np.round(baseline, 3), np.round(study, 3))
  print("Means (baseline, study)", np.round(np.mean(results, axis=0), 4))
