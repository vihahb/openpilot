from collections import deque
from dataclasses import dataclass
import math
import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.k3 import CurveMarginMode
from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LOW_SPEED_TURN_DESIRE_MAX = 20.0 * CV.MPH_TO_MS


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
  unwind_gain: float
  base_escape_curv: float
  envelope_ratio: float


PRESETS: dict[CurveMarginMode, _MarginPreset] = {
  CurveMarginMode.NORMAL: _MarginPreset(
    deadband_m=0.07, gain=0.85, slew_up=0.35, max_accel_corr=0.26, max_ratio=0.18, ripple_weight=0.8,
    road_edge_floor_m=1.22, lane_edge_floor_m=1.08, edge_gain=1.40, max_edge_accel=0.56,
    unwind_gain=0.42, base_escape_curv=0.0075, envelope_ratio=0.16,
  ),
  CurveMarginMode.STRONG: _MarginPreset(
    deadband_m=0.03, gain=1.25, slew_up=0.55, max_accel_corr=0.38, max_ratio=0.26, ripple_weight=1.0,
    road_edge_floor_m=1.32, lane_edge_floor_m=1.16, edge_gain=1.80, max_edge_accel=0.78,
    unwind_gain=0.58, base_escape_curv=0.0105, envelope_ratio=0.22,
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


def _corridor_confidence(v_ego: float, left_y: float, right_y: float, ll_left_prob: float, ll_right_prob: float,
                         ll_left_std: float | None = None, ll_right_std: float | None = None) -> tuple[float, float]:
  """Effective left/right ego-corridor confidence on unpainted urban roads (tapers out above 34-46 km/h)."""
  urban_scale = float(np.clip((12.8 - v_ego) / (12.8 - 9.4), 0.0, 1.0))
  lane_w = right_y - left_y
  geom_conf = 0.0
  if urban_scale > 0.0 and -3.30 <= left_y <= -0.35 and 0.35 <= right_y <= 3.30 and 2.15 <= lane_w <= 4.45:
    if 2.40 <= lane_w <= 3.85:
      geom_conf = 0.60
    elif lane_w < 2.40:
      geom_conf = 0.42 + 0.18 * ((lane_w - 2.15) / 0.25)
    else:
      geom_conf = 0.42 + 0.18 * ((4.45 - lane_w) / 0.60)
    geom_conf *= urban_scale
  l_std_f = 1.0 if ll_left_std is None or not math.isfinite(ll_left_std) else float(np.clip(1.65 - 0.65 * ll_left_std, 0.50, 1.0))
  r_std_f = 1.0 if ll_right_std is None or not math.isfinite(ll_right_std) else float(np.clip(1.65 - 0.65 * ll_right_std, 0.50, 1.0))
  return max(ll_left_prob, geom_conf * l_std_f), max(ll_right_prob, geom_conf * r_std_f)


class K3CurveMargin:
  """Symmetric left/right inside-curve margin, unpainted corner guard, and corner-exit unwind assist.

  Positive y and positive curvature point right. Combines three symmetric mechanisms:
  1. Proportional inside-curve margin when ego-lane/road boundaries show inward corner cutting.
  2. Closest-boundary curb/gutter repulsion (never masked by far walls behind sidewalks, and capped by
     half lane width so narrow streets stay centered without crossing into oncoming traffic).
  3. Corner-exit unwind lead when actual wheel curvature lags behind a straightening curve near the inside edge.
  """
  def __init__(self):
    self.history: deque[float] = deque(maxlen=5)
    self.trim: float = 0.0
    self.edge_trim: float = 0.0    # signed lateral accel (+ pushes right away from left edge, - pushes left away from right edge)
    self.unwind_trim: float = 0.0  # signed curvature delta assisting wheel unwind on corner exit
    self.turn_sign: float = 0.0

  def reset(self):
    self.history.clear()
    self.trim = 0.0
    self.edge_trim = 0.0
    self.unwind_trim = 0.0
    self.turn_sign = 0.0

  def _apply_edge_guard(self, preset: _MarginPreset, speed: float, curvature: float, lane_width: float,
                        left_edge_dist: float | None, left_edge_conf: float, left_is_curb: bool,
                        right_edge_dist: float | None, right_edge_conf: float, right_is_curb: bool,
                        actual_curvature: float | None) -> tuple[float, float, float, float]:
    if not (3.0 <= speed <= 30.0):
      self.edge_trim += float(np.clip(0.0 - self.edge_trim, -0.90 * DT_CTRL, 0.90 * DT_CTRL))
      self.unwind_trim += float(np.clip(0.0 - self.unwind_trim, -0.04 * DT_CTRL, 0.04 * DT_CTRL))
      if abs(self.edge_trim) < 1e-4:
        self.edge_trim = 0.0
      if abs(self.unwind_trim) < 1e-5:
        self.unwind_trim = 0.0
      return 0.0, 0.0, preset.lane_edge_floor_m, preset.lane_edge_floor_m

    half_cap = max(0.92, 0.5 * lane_width - 0.08) if 2.10 <= lane_width <= 4.60 else 2.0
    l_floor = min(preset.road_edge_floor_m if left_is_curb else preset.lane_edge_floor_m, half_cap)
    r_floor = min(preset.road_edge_floor_m if right_is_curb else preset.lane_edge_floor_m, half_cap)

    def side_push(dist: float | None, conf: float, is_curb: bool, floor: float) -> float:
      if dist is None or not math.isfinite(dist) or not math.isfinite(conf):
        return 0.0
      min_conf = 0.30 if is_curb else 0.40
      if conf < min_conf or not (0.25 <= dist <= 2.60) or dist >= floor:
        return 0.0
      weight = min(1.0, (conf - min_conf) / 0.20)
      return weight * preset.edge_gain * (floor - dist)

    push_right = side_push(left_edge_dist, left_edge_conf, left_is_curb, l_floor)   # away from left boundary (+curv)
    push_left = side_push(right_edge_dist, right_edge_conf, right_is_curb, r_floor)  # away from right boundary (-curv)
    target_accel = float(np.clip(push_right - push_left, -preset.max_edge_accel, preset.max_edge_accel))
    slew = 2.40 * DT_CTRL if abs(target_accel) > abs(self.edge_trim) else 1.10 * DT_CTRL
    self.edge_trim += float(np.clip(target_accel - self.edge_trim, -slew, slew))
    if abs(self.edge_trim) < 1e-5:
      self.edge_trim = 0.0

    # Symmetric corner-exit unwind lead when steering rack lags behind dropping desired curvature near inside edge
    unwind_target = 0.0
    if actual_curvature is not None and math.isfinite(actual_curvature):
      if right_edge_dist is not None and right_edge_conf >= 0.30 and right_edge_dist < r_floor:
        if actual_curvature > 0.010 and (actual_curvature - curvature) > 0.004:
          prox = min(1.0, (r_floor - right_edge_dist) / 0.25)
          unwind_target -= preset.unwind_gain * prox * min(0.032, actual_curvature - curvature)
      if left_edge_dist is not None and left_edge_conf >= 0.30 and left_edge_dist < l_floor:
        if actual_curvature < -0.010 and (curvature - actual_curvature) > 0.004:
          prox = min(1.0, (l_floor - left_edge_dist) / 0.25)
          unwind_target += preset.unwind_gain * prox * min(0.032, curvature - actual_curvature)
    uw_slew = 0.09 * DT_CTRL if abs(unwind_target) > abs(self.unwind_trim) else 0.06 * DT_CTRL
    self.unwind_trim += float(np.clip(unwind_target - self.unwind_trim, -uw_slew, uw_slew))
    if abs(self.unwind_trim) < 1e-5:
      self.unwind_trim = 0.0

    v_eff = max(speed, 4.5)
    return self.edge_trim / (v_eff ** 2), self.unwind_trim, l_floor, r_floor

  def update(self, mode: CurveMarginMode, lat_active: bool, speed: float, curvature: float,
             left_y: float, right_y: float, confidence: float, inhibited: bool,
             *, left_edge_dist: float | None = None, left_edge_conf: float = 0.0, left_is_curb: bool = False,
             right_edge_dist: float | None = None, right_edge_conf: float = 0.0, right_is_curb: bool = False,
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

    lane_width = right_y - left_y
    l_dist = left_edge_dist if left_edge_dist is not None else (-left_y if left_y < 0.0 else None)
    l_conf = left_edge_conf if left_edge_dist is not None else confidence
    r_dist = right_edge_dist if right_edge_dist is not None else (right_y if right_y > 0.0 else None)
    r_conf = right_edge_conf if right_edge_dist is not None else confidence
    edge_curv_delta, unwind_delta, _, _ = self._apply_edge_guard(
      preset, speed, curvature, lane_width,
      l_dist, l_conf, left_is_curb,
      r_dist, r_conf, right_is_curb,
      actual_curvature,
    )

    # Layer 1: proportional inside-curve margin trim
    sign = 1.0 if curvature > 0.0 else (-1.0 if curvature < 0.0 else 0.0)
    if sign == 0.0 or (self.turn_sign != 0.0 and sign != self.turn_sign):
      self.history.clear()
      self.trim = 0.0
    self.turn_sign = sign

    abs_curv = abs(curvature)
    qualified = (3.2 <= speed <= 28.0 and 0.0008 < abs_curv < 0.16 and 0.38 <= confidence <= 1.0
                 and left_y < -0.40 and right_y > 0.40 and 2.15 <= lane_width <= 4.45)

    v_eff = max(speed, 4.5)
    l1_delta = 0.0
    if not qualified:
      self.history.clear()
      self.trim = max(0.0, self.trim - 0.50 * DT_CTRL)
      if self.trim > 0.0 and speed >= 1.0 and abs_curv > 1e-4:
        abs_accel = abs_curv * (v_eff ** 2)
        corr = min(self.trim, preset.max_accel_corr, preset.max_ratio * abs_accel)
        l1_delta = -sign * (corr / (v_eff ** 2))
    else:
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
      max_ratio = preset.max_ratio
      if not left_is_curb and not right_is_curb:
        max_ratio = 0.20 if preset is PRESETS[CurveMarginMode.STRONG] else 0.14
      correction = float(np.clip(blend * (self.trim + ripple), 0.0, min(preset.max_accel_corr, max_ratio * abs_accel)))
      l1_delta = -sign * (correction / (v_eff ** 2))

    raw_total = curvature + l1_delta + edge_curv_delta + unwind_delta
    if edge_curv_delta == 0.0 and unwind_delta == 0.0:
      return raw_total

    # Continuous odd-symmetric directional envelope: softens inside corners, frees corner-exit unwind,
    # and never over-sharpens a turn that is already steering away from an outside boundary.
    escape = min((preset.max_edge_accel + 0.10) / (v_eff ** 2), preset.base_escape_curv + 0.65 * abs(unwind_delta))
    ratio = preset.envelope_ratio
    min_c = (1.0 - ratio) * curvature - escape if curvature >= 0.0 else (-escape if curvature >= -escape else curvature)
    max_c = (1.0 - ratio) * curvature + escape if curvature <= 0.0 else (escape if curvature <= escape else curvature)
    return float(np.clip(raw_total, min_c, max_c))

  def update_from_model(self, mode: CurveMarginMode, lat_active: bool, CS, model_v2, curvature: float,
                        actual_curvature: float | None = None) -> float:
    if mode == CurveMarginMode.OFF or not lat_active:
      self.reset()
      return curvature
    if (len(model_v2.laneLines) < 3 or len(model_v2.laneLineProbs) < 3
        or not len(model_v2.laneLines[1].y) or not len(model_v2.laneLines[2].y)):
      self.reset()
      return curvature

    # At highway speed (or during active lane change / driver override), blinker inhibits curve guard completely.
    # Below 20 mph (low-speed intersection turn desire), keep inside-corner curb protection active once turning in the blinker direction.
    v_ego = float(CS.vEgo)
    one_blinker = bool(CS.leftBlinker) != bool(CS.rightBlinker)
    signaled_low_speed_turn = (one_blinker and v_ego < LOW_SPEED_TURN_DESIRE_MAX
                               and ((CS.rightBlinker and curvature >= 0.015) or (CS.leftBlinker and curvature <= -0.015)))
    blinker_inhibit = (bool(CS.leftBlinker or CS.rightBlinker) and not signaled_low_speed_turn)
    inhibited = bool(CS.steeringPressed or blinker_inhibit or model_v2.meta.laneChangeState != LaneChangeState.off)
    if inhibited:
      self.reset()
      return curvature

    ll_left = model_v2.laneLines[1]
    ll_right = model_v2.laneLines[2]
    left_y = float(ll_left.y[0])
    right_y = float(ll_right.y[0])
    ll_left_prob = float(model_v2.laneLineProbs[1])
    ll_right_prob = float(model_v2.laneLineProbs[2])
    ll_stds = model_v2.laneLineStds if hasattr(model_v2, "laneLineStds") and len(model_v2.laneLineStds) >= 3 else None
    ll_l_std = float(ll_stds[1]) if ll_stds is not None else None
    ll_r_std = float(ll_stds[2]) if ll_stds is not None else None

    path_x = model_v2.position.x if hasattr(model_v2, "position") else []
    path_y = model_v2.position.y if hasattr(model_v2, "position") else []

    eff_left_conf, eff_right_conf = _corridor_confidence(v_ego, left_y, right_y, ll_left_prob, ll_right_prob, ll_l_std, ll_r_std)
    left_edge_dist = _lookahead_clearance(ll_left.x, ll_left.y, path_x, path_y, is_right=False)
    left_edge_conf = eff_left_conf
    left_is_curb = False
    eff_left_y = left_y

    right_edge_dist = _lookahead_clearance(ll_right.x, ll_right.y, path_x, path_y, is_right=True)
    right_edge_conf = eff_right_conf
    right_is_curb = False
    eff_right_y = right_y

    # Closest-boundary fusion: physical roadEdges tighten clearance when closer (never letting a far wall hide a close curb/gutter)
    if len(model_v2.roadEdges) >= 2 and len(model_v2.roadEdgeStds) >= 2:
      re_left, re_right = model_v2.roadEdges[0], model_v2.roadEdges[1]
      re_left_conf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[0]), 0.0, 1.0))
      re_right_conf = float(np.clip(1.0 - float(model_v2.roadEdgeStds[1]), 0.0, 1.0))

      if len(re_left.y):
        re_ly = float(re_left.y[0])
        re_l_dist = _lookahead_clearance(re_left.x, re_left.y, path_x, path_y, is_right=False)
        if re_left_conf >= 0.30 and -2.60 <= re_ly <= -0.25 and re_l_dist is not None:
          if left_edge_dist is None or re_l_dist <= left_edge_dist + 0.08:
            left_edge_dist = re_l_dist if left_edge_dist is None else min(left_edge_dist, re_l_dist)
            left_edge_conf = max(left_edge_conf, re_left_conf)
            left_is_curb = True
          if re_left_conf > eff_left_conf and -2.50 <= re_ly <= -0.45 and (re_ly >= eff_left_y - 0.15 or (ll_left_prob < 0.15 and eff_left_conf < 0.40)):
            eff_left_y, eff_left_conf = re_ly, re_left_conf

      if len(re_right.y):
        re_ry = float(re_right.y[0])
        re_r_dist = _lookahead_clearance(re_right.x, re_right.y, path_x, path_y, is_right=True)
        if re_right_conf >= 0.30 and 0.25 <= re_ry <= 2.60 and re_r_dist is not None:
          if right_edge_dist is None or re_r_dist <= right_edge_dist + 0.08:
            right_edge_dist = re_r_dist if right_edge_dist is None else min(right_edge_dist, re_r_dist)
            right_edge_conf = max(right_edge_conf, re_right_conf)
            right_is_curb = True
          if re_right_conf > eff_right_conf and 0.45 <= re_ry <= 2.50 and (re_ry <= eff_right_y + 0.15 or (ll_right_prob < 0.15 and eff_right_conf < 0.40)):
            eff_right_y, eff_right_conf = re_ry, re_right_conf

    confidence = min(eff_left_conf, eff_right_conf)
    return self.update(
      mode, lat_active, v_ego, float(curvature),
      eff_left_y, eff_right_y, confidence, False,
      left_edge_dist=left_edge_dist, left_edge_conf=left_edge_conf, left_is_curb=left_is_curb,
      right_edge_dist=right_edge_dist, right_edge_conf=right_edge_conf, right_is_curb=right_is_curb,
      actual_curvature=actual_curvature,
    )
