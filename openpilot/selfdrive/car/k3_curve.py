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
  road_edge_floor_m: float
  edge_gain: float
  max_edge_accel: float
  apex_gap_floor_m: float
  apex_ratio: float
  unwind_gap_floor_m: float
  unwind_gain: float


PRESETS: dict[CurveMarginMode, _MarginPreset] = {
  CurveMarginMode.NORMAL: _MarginPreset(
    deadband_m=0.07, gain=0.85, slew_up=0.35, max_accel_corr=0.24, max_ratio=0.14, ripple_weight=0.8,
    road_edge_floor_m=1.12, edge_gain=0.90, max_edge_accel=0.22,
    apex_gap_floor_m=0.98, apex_ratio=0.09, unwind_gap_floor_m=1.00, unwind_gain=0.30,
  ),
  CurveMarginMode.STRONG: _MarginPreset(
    deadband_m=0.03, gain=1.20, slew_up=0.50, max_accel_corr=0.35, max_ratio=0.20, ripple_weight=1.0,
    road_edge_floor_m=1.20, edge_gain=1.05, max_edge_accel=0.32,
    apex_gap_floor_m=1.06, apex_ratio=0.13, unwind_gap_floor_m=1.08, unwind_gain=0.42,
  ),
}


class K3CurveMargin:
  """Smooth, non-sign-reversing symmetric left/right curve margin & corner-exit unwind assist.

  Positive y and positive curvature point right. Preserves 100% of stock openpilot straight-line
  and turn-in tracking smoothness by never hallucinating lane confidence on unmarked straights and
  never reversing the sign of an active curve (|curvature| >= 0.0025):
  1. Painted-lane inside-curve margin (prob >= 0.42, 16-100 km/h, max 14% NORMAL / 20% STRONG).
  2. Tight-corner inside-apex relief & steering-rack exit-unwind assist (11-38 km/h, symmetric L/R).
  3. High-confidence physical roadEdge proximity guard (1 - roadEdgeStds >= 0.55, gentle & bounded).
  """
  def __init__(self):
    self.history: deque[float] = deque(maxlen=5)
    self.trim: float = 0.0
    self.edge_trim: float = 0.0    # signed lateral accel from confident physical roadEdges
    self.unwind_trim: float = 0.0  # signed curvature delta assisting wheel unwind on tight corner exit
    self.apex_trim: float = 0.0    # unsigned ratio relief at tight unpainted corner apex
    self.turn_sign: float = 0.0

  def reset(self):
    self.history.clear()
    self.trim = 0.0
    self.edge_trim = 0.0
    self.unwind_trim = 0.0
    self.apex_trim = 0.0
    self.turn_sign = 0.0

  def _apply_physical_road_edge(self, preset: _MarginPreset, speed: float, curvature: float, lane_width: float,
                                re_left_y: float | None, re_left_conf: float,
                                re_right_y: float | None, re_right_conf: float) -> float:
    if not (3.5 <= speed <= 28.0):
      self.edge_trim += float(np.clip(0.0 - self.edge_trim, -0.60 * DT_CTRL, 0.60 * DT_CTRL))
      if abs(self.edge_trim) < 1e-4:
        self.edge_trim = 0.0
      return 0.0

    half_cap = max(0.95, 0.5 * lane_width - 0.10) if 2.15 <= lane_width <= 4.50 else preset.road_edge_floor_m
    eff_floor = min(preset.road_edge_floor_m, half_cap)

    push_right = 0.0
    if re_left_y is not None and math.isfinite(re_left_y) and re_left_conf >= 0.55 and -eff_floor < re_left_y <= -0.35:
      push_right = min(1.0, (re_left_conf - 0.55) / 0.25) * preset.edge_gain * (eff_floor + re_left_y)

    push_left = 0.0
    if re_right_y is not None and math.isfinite(re_right_y) and re_right_conf >= 0.55 and 0.35 <= re_right_y < eff_floor:
      push_left = min(1.0, (re_right_conf - 0.55) / 0.25) * preset.edge_gain * (eff_floor - re_right_y)

    target_accel = float(np.clip(push_right - push_left, -preset.max_edge_accel, preset.max_edge_accel))
    slew = 0.90 * DT_CTRL if abs(target_accel) > abs(self.edge_trim) else 0.70 * DT_CTRL
    self.edge_trim += float(np.clip(target_accel - self.edge_trim, -slew, slew))
    if abs(self.edge_trim) < 1e-5:
      self.edge_trim = 0.0
      return 0.0

    v_eff = max(speed, 4.5)
    raw_dc = self.edge_trim / (v_eff ** 2)
    abs_curv = abs(curvature)
    if abs_curv >= 0.0025:
      # Only soften an inward turn by at most 15%; never fight a turn already steering away from the edge
      if curvature > 0.0:
        return float(np.clip(raw_dc, -0.15 * abs_curv, 0.0))
      return float(np.clip(raw_dc, 0.0, 0.15 * abs_curv))
    return float(np.clip(raw_dc, -0.0025, 0.0025))

  def _apply_unpainted_corner_assist(self, preset: _MarginPreset, speed: float, curvature: float,
                                     left_y: float, right_y: float, confidence: float,
                                     actual_curvature: float | None) -> tuple[float, float]:
    lane_width = right_y - left_y
    sign = 1.0 if curvature > 0.0 else (-1.0 if curvature < 0.0 else 0.0)
    abs_curv = abs(curvature)

    apex_target = 0.0
    unwind_target = 0.0
    if (3.0 <= speed <= 10.6 and confidence < 0.42 and sign != 0.0
        and left_y < -0.45 and right_y > 0.45 and 2.30 <= lane_width <= 4.30):
      inside_gap = right_y if sign > 0.0 else -left_y
      inside_offset = -sign * (left_y + right_y) / 2.0

      if abs_curv >= 0.025 and inside_gap < preset.apex_gap_floor_m and inside_offset > 0.25:
        prox = min(1.0, (preset.apex_gap_floor_m - inside_gap) / 0.22)
        apex_target = preset.apex_ratio * prox

      if actual_curvature is not None and math.isfinite(actual_curvature) and inside_gap < preset.unwind_gap_floor_m:
        prox = min(1.0, (preset.unwind_gap_floor_m - inside_gap) / 0.22)
        if sign > 0.0 and actual_curvature > 0.025 and (actual_curvature - curvature) > 0.010:
          unwind_target = -min(0.85 * curvature, preset.unwind_gain * prox * (actual_curvature - curvature))
        elif sign < 0.0 and actual_curvature < -0.025 and (curvature - actual_curvature) > 0.010:
          unwind_target = min(0.85 * abs_curv, preset.unwind_gain * prox * (curvature - actual_curvature))

    self.apex_trim += float(np.clip(apex_target - self.apex_trim, -0.35 * DT_CTRL, 0.45 * DT_CTRL))
    if self.apex_trim < 1e-5:
      self.apex_trim = 0.0
    apex_dc = -sign * self.apex_trim * abs_curv

    uw_slew = 0.05 * DT_CTRL if abs(unwind_target) > abs(self.unwind_trim) else 0.04 * DT_CTRL
    self.unwind_trim += float(np.clip(unwind_target - self.unwind_trim, -uw_slew, uw_slew))
    if abs(self.unwind_trim) < 1e-5:
      self.unwind_trim = 0.0
    # Never allow decaying unwind_trim to reverse the sign of curvature
    if sign > 0.0:
      uw_dc = float(np.clip(self.unwind_trim, -0.85 * curvature, 0.0))
    elif sign < 0.0:
      uw_dc = float(np.clip(self.unwind_trim, 0.0, 0.85 * abs_curv))
    else:
      uw_dc = 0.0
    return apex_dc, uw_dc

  def update(self, mode: CurveMarginMode, lat_active: bool, speed: float, curvature: float,
             left_y: float, right_y: float, confidence: float, inhibited: bool,
             *, re_left_y: float | None = None, re_left_conf: float = 0.0,
             re_right_y: float | None = None, re_right_conf: float = 0.0,
             actual_curvature: float | None = None) -> float:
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
      self.apex_trim = 0.0
      self.unwind_trim = 0.0
    self.turn_sign = sign

    lane_width = right_y - left_y
    edge_dc = self._apply_physical_road_edge(preset, speed, curvature, lane_width,
                                             re_left_y, re_left_conf, re_right_y, re_right_conf)
    apex_dc, uw_dc = self._apply_unpainted_corner_assist(preset, speed, curvature,
                                                         left_y, right_y, confidence, actual_curvature)

    abs_curv = abs(curvature)
    qualified = (4.5 <= speed <= 28.0 and 0.001 < abs_curv < 0.06 and 0.42 <= confidence <= 1.0
                 and left_y < -0.5 and right_y > 0.5 and 2.4 <= lane_width <= 4.3)

    v_eff = max(speed, 4.5)
    l1_dc = 0.0
    if not qualified:
      self.history.clear()
      self.trim = max(0.0, self.trim - 0.45 * DT_CTRL)
      if self.trim > 0.0 and speed >= 1.0 and abs_curv > 1e-4:
        abs_accel = abs_curv * (v_eff ** 2)
        corr = min(self.trim, preset.max_accel_corr, preset.max_ratio * abs_accel)
        l1_dc = -sign * (corr / (v_eff ** 2))
    else:
      abs_accel = abs_curv * (v_eff ** 2)
      self.history.append(abs_accel)
      conf_weight = min(1.0, (confidence - 0.42) / 0.28)

      inside_offset = -sign * (left_y + right_y) / 2.0
      narrow_bonus = max(0.0, (3.3 - lane_width) * 0.12)
      eff_deadband = max(0.01, preset.deadband_m - narrow_bonus)

      error = max(0.0, inside_offset - eff_deadband)
      target = min(preset.max_accel_corr, preset.gain * error) * conf_weight
      self.trim += float(np.clip(target - self.trim, -0.35 * DT_CTRL, preset.slew_up * DT_CTRL))

      ripple = conf_weight * preset.ripple_weight * max(0.0, abs_accel - sum(self.history) / len(self.history))
      blend = min(1.0, max(0.0, (inside_offset + 0.08) / 0.14))
      correction = float(np.clip(blend * (self.trim + ripple), 0.0, min(preset.max_accel_corr, preset.max_ratio * abs_accel)))
      l1_dc = -sign * (correction / (v_eff ** 2))

    adj = curvature + l1_dc + apex_dc + uw_dc + edge_dc
    if curvature >= 0.0025:
      return max(0.15 * curvature, adj)
    if curvature <= -0.0025:
      return min(0.15 * curvature, adj)
    return adj

  def update_from_model(self, mode: CurveMarginMode, lat_active: bool, CS, model_v2, curvature: float,
                        actual_curvature: float | None = None) -> float:
    if mode == CurveMarginMode.OFF or not lat_active:
      self.reset()
      return curvature
    if (len(model_v2.laneLines) < 3 or len(model_v2.laneLineProbs) < 3
        or not len(model_v2.laneLines[1].y) or not len(model_v2.laneLines[2].y)):
      self.reset()
      return curvature

    inhibited = bool(CS.steeringPressed or CS.leftBlinker or CS.rightBlinker
                     or model_v2.meta.laneChangeState != LaneChangeState.off)
    if inhibited:
      self.reset()
      return curvature

    left_y = float(model_v2.laneLines[1].y[0])
    right_y = float(model_v2.laneLines[2].y[0])
    confidence = min(float(model_v2.laneLineProbs[1]), float(model_v2.laneLineProbs[2]))

    re_ly: float | None = None
    re_ry: float | None = None
    re_lconf = 0.0
    re_rconf = 0.0
    if len(model_v2.roadEdges) >= 2 and len(model_v2.roadEdgeStds) >= 2:
      if len(model_v2.roadEdges[0].y):
        re_ly = float(model_v2.roadEdges[0].y[0])
      if len(model_v2.roadEdges[1].y):
        re_ry = float(model_v2.roadEdges[1].y[0])
      re_lconf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[0]), 0.0, 1.0))
      re_rconf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[1]), 0.0, 1.0))

    return self.update(
      mode, lat_active, float(CS.vEgo), float(curvature),
      left_y, right_y, confidence, False,
      re_left_y=re_ly, re_left_conf=re_lconf,
      re_right_y=re_ry, re_right_conf=re_rconf,
      actual_curvature=actual_curvature,
    )
