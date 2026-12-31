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
  lane_edge_floor_m: float
  edge_gain: float
  max_edge_accel: float


PRESETS: dict[CurveMarginMode, _MarginPreset] = {
  CurveMarginMode.NORMAL: _MarginPreset(
    deadband_m=0.07, gain=0.85, slew_up=0.35, max_accel_corr=0.26, max_ratio=0.18, ripple_weight=0.8,
    road_edge_floor_m=1.26, lane_edge_floor_m=1.05, edge_gain=1.45, max_edge_accel=0.62,
  ),
  CurveMarginMode.STRONG: _MarginPreset(
    deadband_m=0.03, gain=1.25, slew_up=0.55, max_accel_corr=0.38, max_ratio=0.26, ripple_weight=1.0,
    road_edge_floor_m=1.36, lane_edge_floor_m=1.12, edge_gain=1.80, max_edge_accel=0.82,
  ),
}


def _lookahead_clearance(line_x, line_y, path_x, path_y, is_right: bool) -> float | None:
  """Predicted lateral clearance (m) from planned trajectory ~3-5m ahead, free of road-curvature bias."""
  try:
    if len(line_y) == 0:
      return None
    cur_y = float(line_y[0])
    if not math.isfinite(cur_y):
      return None
    cur_dist = cur_y if is_right else -cur_y
    if len(line_x) >= 6 and len(line_y) >= 6 and len(path_x) >= 6 and len(path_y) >= 6:
      px = np.asarray(path_x, dtype=np.float64)
      py = np.asarray(path_y, dtype=np.float64)
      if np.all(np.isfinite(px[:8])) and np.all(np.isfinite(py[:8])) and px[5] > 1.0:
        min_look = cur_dist
        for idx in (4, 5):  # ~3.0m and ~4.7m ahead
          lx = float(line_x[idx])
          ly = float(line_y[idx])
          if math.isfinite(lx) and math.isfinite(ly):
            planned_y = float(np.interp(lx, px, py))
            dist = (ly - planned_y) if is_right else (planned_y - ly)
            min_look = min(min_look, dist)
        return min(cur_dist, 0.45 * cur_dist + 0.55 * min_look)
    return cur_dist
  except Exception:
    return None


class K3CurveMargin:
  """Symmetric left/right inside-curve margin & physical road-edge/curb guard.

  Positive y and positive curvature point right. Combines two symmetric layers:
  1. Inside-curve margin trim when lane/road boundaries show the car hugging the inside of a turn.
  2. Direct curb/road-edge proximity repulsion (using ModelDataV2.roadEdges + lookahead along
     ModelDataV2.position) so unlined concrete curbs or hedges never get clipped on tight urban bends.
  """
  def __init__(self):
    self.history: deque[float] = deque(maxlen=5)
    self.trim: float = 0.0
    self.edge_trim: float = 0.0  # signed lateral accel (+ pushes right away from left edge, - pushes left away from right edge)
    self.turn_sign: float = 0.0

  def reset(self):
    self.history.clear()
    self.trim = 0.0
    self.edge_trim = 0.0
    self.turn_sign = 0.0

  def _apply_edge_guard(self, preset: _MarginPreset, speed: float,
                        left_edge_dist: float | None, left_edge_conf: float, left_is_curb: bool,
                        right_edge_dist: float | None, right_edge_conf: float, right_is_curb: bool) -> float:
    if not (3.0 <= speed <= 30.0):
      self.edge_trim = float(np.clip(0.0 - self.edge_trim, -0.80 * DT_CTRL, 0.80 * DT_CTRL)) + self.edge_trim
      if abs(self.edge_trim) < 1e-4:
        self.edge_trim = 0.0
      return 0.0

    def side_push(dist: float | None, conf: float, is_curb: bool) -> float:
      if dist is None or not math.isfinite(dist) or not math.isfinite(conf):
        return 0.0
      min_conf = 0.30 if is_curb else 0.45
      if conf < min_conf or not (0.25 <= dist <= 2.60):
        return 0.0
      floor = preset.road_edge_floor_m if is_curb else preset.lane_edge_floor_m
      if dist >= floor:
        return 0.0
      weight = min(1.0, (conf - min_conf) / 0.30)
      return weight * preset.edge_gain * (floor - dist)

    push_right = side_push(left_edge_dist, left_edge_conf, left_is_curb)   # away from left boundary (+curv)
    push_left = side_push(right_edge_dist, right_edge_conf, right_is_curb)  # away from right boundary (-curv)
    target_accel = float(np.clip(push_right - push_left, -preset.max_edge_accel, preset.max_edge_accel))
    slew = 2.40 * DT_CTRL if abs(target_accel) > abs(self.edge_trim) else 1.10 * DT_CTRL
    self.edge_trim += float(np.clip(target_accel - self.edge_trim, -slew, slew))
    if abs(self.edge_trim) < 1e-5:
      self.edge_trim = 0.0
      return 0.0
    v_eff = max(speed, 4.5)
    return self.edge_trim / (v_eff ** 2)

  def update(self, mode: CurveMarginMode, lat_active: bool, speed: float, curvature: float,
             left_y: float, right_y: float, confidence: float, inhibited: bool,
             *, left_edge_dist: float | None = None, left_edge_conf: float = 0.0, left_is_curb: bool = False,
             right_edge_dist: float | None = None, right_edge_conf: float = 0.0, right_is_curb: bool = False) -> float:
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

    # Layer 2: symmetric physical curb / close-edge repulsion (works on sharp bends and corner exits)
    l_dist = left_edge_dist if left_edge_dist is not None else (-left_y if left_y < 0.0 else None)
    l_conf = left_edge_conf if left_edge_dist is not None else confidence
    r_dist = right_edge_dist if right_edge_dist is not None else (right_y if right_y > 0.0 else None)
    r_conf = right_edge_conf if right_edge_dist is not None else confidence
    edge_curv_delta = self._apply_edge_guard(preset, speed, l_dist, l_conf, left_is_curb, r_dist, r_conf, right_is_curb)

    # Layer 1: proportional inside-curve margin trim
    sign = 1.0 if curvature > 0.0 else (-1.0 if curvature < 0.0 else 0.0)
    if sign == 0.0 or (self.turn_sign != 0.0 and sign != self.turn_sign):
      self.history.clear()
      self.trim = 0.0
    self.turn_sign = sign

    abs_curv = abs(curvature)
    lane_width = right_y - left_y
    qualified = (3.5 <= speed <= 28.0 and 0.0008 < abs_curv < 0.14 and 0.38 <= confidence <= 1.0
                 and left_y < -0.45 and right_y > 0.45 and 2.35 <= lane_width <= 4.4)

    v_eff = max(speed, 4.5)
    if not qualified:
      self.history.clear()
      self.trim = max(0.0, self.trim - 0.50 * DT_CTRL)
      if self.trim == 0.0 or speed < 1.0 or abs_curv <= 1e-4:
        return curvature + edge_curv_delta
      abs_accel = abs_curv * (v_eff ** 2)
      corr = min(self.trim, preset.max_accel_corr, preset.max_ratio * abs_accel)
      return curvature - sign * (corr / (v_eff ** 2)) + edge_curv_delta

    abs_accel = abs_curv * (v_eff ** 2)
    self.history.append(abs_accel)
    conf_weight = min(1.0, (confidence - 0.38) / 0.32)

    # Positive inside_offset means the car sits closer to the inside lane line of the bend.
    inside_offset = -sign * (left_y + right_y) / 2.0
    narrow_bonus = max(0.0, (3.3 - lane_width) * 0.12)
    eff_deadband = max(0.01, preset.deadband_m - narrow_bonus)

    error = max(0.0, inside_offset - eff_deadband)
    target = min(preset.max_accel_corr, preset.gain * error) * conf_weight
    self.trim += float(np.clip(target - self.trim, -0.35 * DT_CTRL, preset.slew_up * DT_CTRL))

    ripple = conf_weight * preset.ripple_weight * max(0.0, abs_accel - sum(self.history) / len(self.history))
    blend = min(1.0, max(0.0, (inside_offset + 0.08) / 0.14))
    max_ratio = 0.20 if (not left_is_curb and not right_is_curb and preset is PRESETS[CurveMarginMode.STRONG]) else preset.max_ratio
    if not left_is_curb and not right_is_curb and preset is PRESETS[CurveMarginMode.NORMAL]:
      max_ratio = 0.14
    correction = float(np.clip(blend * (self.trim + ripple), 0.0, min(preset.max_accel_corr, max_ratio * abs_accel)))
    return curvature - sign * (correction / (v_eff ** 2)) + edge_curv_delta

  def update_from_model(self, mode: CurveMarginMode, lat_active: bool, CS, model_v2, curvature: float) -> float:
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

    ll_left = model_v2.laneLines[1]
    ll_right = model_v2.laneLines[2]
    left_y = float(ll_left.y[0])
    right_y = float(ll_right.y[0])
    ll_left_prob = float(model_v2.laneLineProbs[1])
    ll_right_prob = float(model_v2.laneLineProbs[2])

    path_x = model_v2.position.x if hasattr(model_v2, "position") else []
    path_y = model_v2.position.y if hasattr(model_v2, "position") else []

    # Fuse painted lane lines with physical roadEdges (curbs/hedges/walls without white paint)
    left_edge_dist = _lookahead_clearance(ll_left.x, ll_left.y, path_x, path_y, is_right=False)
    left_edge_conf = ll_left_prob
    left_is_curb = False
    eff_left_y, eff_left_conf = left_y, ll_left_prob

    right_edge_dist = _lookahead_clearance(ll_right.x, ll_right.y, path_x, path_y, is_right=True)
    right_edge_conf = ll_right_prob
    right_is_curb = False
    eff_right_y, eff_right_conf = right_y, ll_right_prob

    if len(model_v2.roadEdges) >= 2 and len(model_v2.roadEdgeStds) >= 2:
      re_left, re_right = model_v2.roadEdges[0], model_v2.roadEdges[1]
      re_left_conf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[0]), 0.0, 1.0))
      re_right_conf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[1]), 0.0, 1.0))

      if len(re_left.y):
        re_ly = float(re_left.y[0])
        re_l_dist = _lookahead_clearance(re_left.x, re_left.y, path_x, path_y, is_right=False)
        if re_left_conf >= 0.30 and -2.60 <= re_ly <= -0.25:
          if ll_left_prob < 0.40 or (re_l_dist is not None and (left_edge_dist is None or re_l_dist < left_edge_dist + 0.15)):
            left_edge_dist = re_l_dist
            left_edge_conf = max(re_left_conf, ll_left_prob)
            left_is_curb = True
          if re_left_conf > eff_left_conf and -2.50 <= re_ly <= -0.45:
            eff_left_y, eff_left_conf = re_ly, re_left_conf

      if len(re_right.y):
        re_ry = float(re_right.y[0])
        re_r_dist = _lookahead_clearance(re_right.x, re_right.y, path_x, path_y, is_right=True)
        if re_right_conf >= 0.30 and 0.25 <= re_ry <= 2.60:
          if ll_right_prob < 0.40 or (re_r_dist is not None and (right_edge_dist is None or re_r_dist < right_edge_dist + 0.15)):
            right_edge_dist = re_r_dist
            right_edge_conf = max(re_right_conf, ll_right_prob)
            right_is_curb = True
          if re_right_conf > eff_right_conf and 0.45 <= re_ry <= 2.50:
            eff_right_y, eff_right_conf = re_ry, re_right_conf

    confidence = min(eff_left_conf, eff_right_conf)
    return self.update(
      mode, lat_active, float(CS.vEgo), float(curvature),
      eff_left_y, eff_right_y, confidence, False,
      left_edge_dist=left_edge_dist, left_edge_conf=left_edge_conf, left_is_curb=left_is_curb,
      right_edge_dist=right_edge_dist, right_edge_conf=right_edge_conf, right_is_curb=right_is_curb,
    )
