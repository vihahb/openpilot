from collections import deque
from dataclasses import dataclass
import math
import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.k3 import CurveMarginMode
from openpilot.cereal import log

LaneChangeState = log.LaneChangeState


@dataclass(frozen=True)
class _MarginPreset:
  deadband_m: float
  gain: float
  slew_up: float
  max_accel_corr: float
  max_ratio: float
  ripple_weight: float


PRESETS: dict[CurveMarginMode, _MarginPreset] = {
  CurveMarginMode.NORMAL: _MarginPreset(deadband_m=0.07, gain=0.85, slew_up=0.35, max_accel_corr=0.22, max_ratio=0.14, ripple_weight=0.8),
  CurveMarginMode.STRONG: _MarginPreset(deadband_m=0.03, gain=1.25, slew_up=0.55, max_accel_corr=0.32, max_ratio=0.20, ripple_weight=1.0),
}


class K3CurveMargin:
  """Symmetric left/right inside-curve margin guard for narrow lanes.

  Positive y and positive curvature point right. When the vehicle tracks too close
  to the inside lane line of an active left or right bend, gently reduce turn-in
  demand without ever inverting turn direction or offsetting straight driving.
  """
  def __init__(self):
    self.history: deque[float] = deque(maxlen=5)
    self.trim: float = 0.0
    self.turn_sign: float = 0.0

  def reset(self):
    self.history.clear()
    self.trim = 0.0
    self.turn_sign = 0.0

  def update(self, mode: CurveMarginMode, lat_active: bool, speed: float, curvature: float,
             left_y: float, right_y: float, confidence: float, inhibited: bool) -> float:
    if mode == CurveMarginMode.OFF or not lat_active:
      self.reset()
      return curvature
    if not all(math.isfinite(v) for v in (speed, curvature, left_y, right_y, confidence)):
      self.reset()
      return curvature

    preset = PRESETS.get(mode)
    if preset is None or inhibited:
      self.reset()
      return curvature

    sign = 1.0 if curvature > 0.0 else (-1.0 if curvature < 0.0 else 0.0)
    if sign == 0.0 or (self.turn_sign != 0.0 and sign != self.turn_sign):
      self.history.clear()
      self.trim = 0.0
    self.turn_sign = sign

    abs_curv = abs(curvature)
    lane_width = right_y - left_y
    qualified = (5.0 <= speed <= 28.0 and 0.0008 < abs_curv < 0.04 and 0.42 <= confidence <= 1.0
                 and left_y < -0.5 and right_y > 0.5 and 2.45 <= lane_width <= 4.3)

    if not qualified:
      self.history.clear()
      self.trim = max(0.0, self.trim - 0.50 * DT_CTRL)
      if self.trim == 0.0 or speed < 1.0 or abs_curv <= 1e-4:
        return curvature
      abs_accel = abs_curv * (speed ** 2)
      corr = min(self.trim, preset.max_accel_corr, preset.max_ratio * abs_accel)
      return curvature - sign * (corr / (speed ** 2))

    abs_accel = abs_curv * (speed ** 2)
    self.history.append(abs_accel)
    conf_weight = min(1.0, (confidence - 0.42) / 0.28)

    # Positive inside_offset means the car sits closer to the inside lane line of the bend.
    inside_offset = -sign * (left_y + right_y) / 2.0
    narrow_bonus = max(0.0, (3.3 - lane_width) * 0.12)
    eff_deadband = max(0.01, preset.deadband_m - narrow_bonus)

    error = max(0.0, inside_offset - eff_deadband)
    target = min(preset.max_accel_corr, preset.gain * error) * conf_weight
    self.trim += float(np.clip(target - self.trim, -0.35 * DT_CTRL, preset.slew_up * DT_CTRL))

    ripple = conf_weight * preset.ripple_weight * max(0.0, abs_accel - sum(self.history) / len(self.history))
    blend = min(1.0, max(0.0, (inside_offset + 0.08) / 0.14))
    correction = float(np.clip(blend * (self.trim + ripple), 0.0, min(preset.max_accel_corr, preset.max_ratio * abs_accel)))
    return curvature - sign * (correction / (speed ** 2))

  def update_from_model(self, mode: CurveMarginMode, lat_active: bool, CS, model_v2, curvature: float) -> float:
    if mode == CurveMarginMode.OFF or not lat_active:
      self.reset()
      return curvature
    if (len(model_v2.laneLines) < 3 or len(model_v2.laneLineProbs) < 3
        or not len(model_v2.laneLines[1].y) or not len(model_v2.laneLines[2].y)):
      self.reset()
      return curvature
    left_y = float(model_v2.laneLines[1].y[0])
    right_y = float(model_v2.laneLines[2].y[0])
    confidence = float(min(model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]))
    inhibited = bool(CS.steeringPressed or CS.leftBlinker or CS.rightBlinker
                     or model_v2.meta.laneChangeState != LaneChangeState.off)
    return self.update(mode, lat_active, float(CS.vEgo), float(curvature), left_y, right_y, confidence, inhibited)
