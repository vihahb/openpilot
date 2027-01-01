import math
import numpy as np

from opendbc.car.hyundai.k3 import SccCurveMode
from opendbc.car.structs import car
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.selfdrive.car.cruise import K3_CLUSTER_OFFSET_KPH, K3_CLUSTER_SLOPE, V_CRUISE_MAX

ButtonType = car.CarState.ButtonEvent.Type

SCC_MIN_CLUSTER_KPH = 30.0
LOOKAHEAD_MIN_T = 0.5
LOOKAHEAD_MAX_T = 6.0
DEADBAND_KPH = 3.0
DOWN_RATE_KPH_PER_S = 28.0
UP_RATE_KPH_PER_S = 10.0
APEX_HOLD_FRAMES = 120          # 1.2s at 100 Hz before stepping speed back up
DRIVER_OVERRIDE_COOLDOWN = 200  # 2.0s pause after physical wheel SET-/RES+ tap

MODE_MAX_LAT_ACCEL: dict[SccCurveMode, float] = {
  SccCurveMode.COMFORT: 2.0,
  SccCurveMode.SPORT: 2.5,
}


def estimate_lookahead_peak_curvature(model, v_ego: float, current_desired_curv: float = 0.0) -> float:
  peak_curv = abs(current_desired_curv) * 0.85
  ts = model.position.t
  vs = model.velocity.x
  yaws = model.orientationRate.z
  n = min(len(ts), len(vs), len(yaws))
  v_ref = max(float(v_ego), 3.0)
  for i in range(n):
    t = float(ts[i])
    if t < LOOKAHEAD_MIN_T:
      continue
    if t > LOOKAHEAD_MAX_T:
      break
    v_pred = max(float(vs[i]), v_ref * 0.65, 3.0)
    curv = abs(float(yaws[i])) / v_pred
    if curv > peak_curv:
      peak_curv = curv
  return peak_curv


def compute_k3_alpha_curve_accel_offset(model, v_ego: float, roll: float, dt: float, prev_offset: float,
                                        max_lat_accel: float = 2.1) -> float:
  """Smooth proportional deceleration ahead of curves for Kia K3 alpha longitudinal (AI E2E and Classic ACC)."""
  peak_curv = estimate_lookahead_peak_curvature(model, v_ego)
  target = 0.0
  if peak_curv > 1e-4 and v_ego > 3.5:
    bank_allowance = min(abs(float(roll)) * ACCELERATION_DUE_TO_GRAVITY, 0.4)
    v_safe = math.sqrt((max_lat_accel + bank_allowance) / peak_curv)
    if v_ego > v_safe:
      # Decelerate smoothly over ~2.2s lookahead window, up to -1.4 m/s^2
      target = float(np.clip((v_safe - v_ego) / 2.2, -1.4, 0.0))
  down_step = 1.2 * dt
  up_step = 0.6 * dt
  return float(np.clip(target, prev_offset - down_step, prev_offset + up_step))


class K3SccCurveSpeed:
  """Closed-loop vision curve speed controller for Kia K3 stock Radar SCC using virtual CLU11 SET-/RES+ pulses."""

  def __init__(self, dt: float = 0.01) -> None:
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.user_target_kph: float | None = None
    self.filtered_target_kph: float = 0.0
    self.command_kph: float = 0.0
    self.active_reduction: bool = False
    self._hold_frames: int = 0
    self._driver_cooldown: int = 0
    self._adopt_driver_speed: bool = False

  def update(self, mode: SccCurveMode, active: bool, CS, model, roll: float = 0.0,
             desired_curvature: float = 0.0) -> float:
    """Returns desired SCC cluster set speed in m/s (or 0.0 when inactive / no action needed)."""
    if mode == SccCurveMode.OFF or not active or not CS.cruiseState.enabled or CS.cruiseState.standstill:
      self.reset()
      return 0.0

    cur_set_kph = float(round(CS.vCruiseCluster))
    if cur_set_kph < SCC_MIN_CLUSTER_KPH or cur_set_kph > V_CRUISE_MAX:
      self.reset()
      return 0.0

    # Physical steering-wheel SET-/RES+/CANCEL events on bus 0 (src=0) always belong to the human driver
    for b in CS.buttonEvents:
      if b.type in (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise):
        self._driver_cooldown = DRIVER_OVERRIDE_COOLDOWN
        self._adopt_driver_speed = True
      elif b.type == ButtonType.cancel and b.pressed:
        self.reset()
        return 0.0

    if self._driver_cooldown > 0:
      self._driver_cooldown -= 1
      if self._adopt_driver_speed:
        self.user_target_kph = cur_set_kph
        self.filtered_target_kph = cur_set_kph
        self.command_kph = cur_set_kph
        self.active_reduction = False
      return 0.0
    self._adopt_driver_speed = False

    if self.user_target_kph is None:
      self.user_target_kph = cur_set_kph
      self.filtered_target_kph = cur_set_kph
      self.command_kph = cur_set_kph
    elif not self.active_reduction and abs(cur_set_kph - self.user_target_kph) >= 1.0:
      # Sync if stock cluster set speed changed externally while not actively reducing
      self.user_target_kph = cur_set_kph
      self.filtered_target_kph = cur_set_kph
      self.command_kph = cur_set_kph

    a_lat_max = MODE_MAX_LAT_ACCEL.get(mode, 2.0)
    peak_curv = estimate_lookahead_peak_curvature(model, CS.vEgo, desired_curvature)
    safe_clu_kph = self.user_target_kph
    if peak_curv > 1e-4:
      bank_allowance = min(abs(float(roll)) * ACCELERATION_DUE_TO_GRAVITY, 0.4)
      v_safe_true_kph = math.sqrt((a_lat_max + bank_allowance) / peak_curv) * CV.MS_TO_KPH
      raw_clu = K3_CLUSTER_SLOPE * v_safe_true_kph + K3_CLUSTER_OFFSET_KPH
      safe_clu_kph = float(np.clip(round(raw_clu), SCC_MIN_CLUSTER_KPH, self.user_target_kph))

    wants_reduction = safe_clu_kph <= (self.user_target_kph - DEADBAND_KPH)
    if wants_reduction:
      self.active_reduction = True
      self._hold_frames = APEX_HOLD_FRAMES
      desired_kph = safe_clu_kph
    elif self.active_reduction:
      if self._hold_frames > 0:
        self._hold_frames -= 1
        desired_kph = max(self.filtered_target_kph, safe_clu_kph)
      else:
        desired_kph = self.user_target_kph
    else:
      self.filtered_target_kph = self.user_target_kph
      self.command_kph = self.user_target_kph
      return 0.0

    down_step = DOWN_RATE_KPH_PER_S * self.dt
    up_step = UP_RATE_KPH_PER_S * self.dt
    self.filtered_target_kph = float(np.clip(
      desired_kph,
      self.filtered_target_kph - down_step,
      self.filtered_target_kph + up_step,
    ))
    self.command_kph = float(np.clip(round(self.filtered_target_kph), SCC_MIN_CLUSTER_KPH, self.user_target_kph))

    if self.command_kph >= self.user_target_kph and cur_set_kph >= self.user_target_kph and not wants_reduction:
      self.active_reduction = False
      return 0.0

    return float(self.command_kph * CV.KPH_TO_MS)
