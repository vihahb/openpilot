import math
import numpy as np

from opendbc.car.hyundai.k3 import is_k3_vn
from opendbc.car.structs import car
from openpilot.common.constants import CV


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

# Kia K3 (BD PE) CLU15 speedometer transfer function: floor(1.05 * v_wheel_kph + 2.5)
K3_CLUSTER_SLOPE = 1.05
K3_CLUSTER_OFFSET_KPH = 2.5
K3_CLUSTER_BIN_CENTER = 0.45
K3_CLUSTER_TRIM_MAX_KPH = 2.0
K3_CLUSTER_TRIM_ALPHA = 0.005

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self._k3_cluster_match = is_k3_vn(CP)
    self._k3_cluster_trim_kph = 0.0
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.v_cruise_cluster_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def _update_k3_cluster_trim(self, CS) -> None:
    if not self._k3_cluster_match:
      return
    v_true_kph = CS.vEgo * CV.MS_TO_KPH
    v_clu_kph = CS.vEgoCluster * CV.MS_TO_KPH
    if v_true_kph > 14.0 and v_clu_kph > 14.0 and abs(CS.aEgo) < 0.4 and 0.98 <= (v_clu_kph / v_true_kph) <= 1.25:
      err = (v_clu_kph + K3_CLUSTER_BIN_CENTER) - (K3_CLUSTER_SLOPE * v_true_kph + K3_CLUSTER_OFFSET_KPH)
      self._k3_cluster_trim_kph = float(np.clip(
        (1.0 - K3_CLUSTER_TRIM_ALPHA) * self._k3_cluster_trim_kph + K3_CLUSTER_TRIM_ALPHA * err,
        -K3_CLUSTER_TRIM_MAX_KPH, K3_CLUSTER_TRIM_MAX_KPH,
      ))

  def _cluster_to_true_kph(self, cluster_kph: float) -> float:
    if not self._k3_cluster_match or cluster_kph in (V_CRUISE_UNSET, -1):
      return cluster_kph
    true_kph = (cluster_kph + K3_CLUSTER_BIN_CENTER - K3_CLUSTER_OFFSET_KPH - self._k3_cluster_trim_kph) / K3_CLUSTER_SLOPE
    return float(np.clip(round(true_kph, 2), V_CRUISE_MIN, V_CRUISE_MAX))

  def _ego_cluster_kph(self, CS) -> float:
    if self._k3_cluster_match:
      if CS.vEgoCluster > 0:
        return CS.vEgoCluster * CV.MS_TO_KPH
      if CS.vEgo > 0.1:
        return float(math.floor(K3_CLUSTER_SLOPE * (CS.vEgo * CV.MS_TO_KPH) + K3_CLUSTER_OFFSET_KPH + self._k3_cluster_trim_kph))
    return CS.vEgo * CV.MS_TO_KPH

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph
    self.v_cruise_cluster_kph_last = self.v_cruise_cluster_kph
    self._update_k3_cluster_trim(CS)

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        if self._k3_cluster_match:
          self.v_cruise_kph = self._cluster_to_true_kph(self.v_cruise_cluster_kph)
        else:
          self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    cur_cruise = self.v_cruise_cluster_kph if self._k3_cluster_match else self.v_cruise_kph
    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and cur_cruise % v_cruise_delta != 0:  # partial interval
      cur_cruise = CRUISE_NEAREST_FUNC[button_type](cur_cruise / v_cruise_delta) * v_cruise_delta
    else:
      cur_cruise += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      cur_cruise = max(cur_cruise, self._ego_cluster_kph(CS))

    cur_cruise = float(np.clip(round(cur_cruise, 1), V_CRUISE_MIN, V_CRUISE_MAX))
    if self._k3_cluster_match:
      self.v_cruise_cluster_kph = cur_cruise
    else:
      self.v_cruise_kph = cur_cruise

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      if self._k3_cluster_match:
        self.v_cruise_cluster_kph = self.v_cruise_cluster_kph_last
        self.v_cruise_kph = self._cluster_to_true_kph(self.v_cruise_cluster_kph)
      else:
        self.v_cruise_kph = self.v_cruise_kph_last
        self.v_cruise_cluster_kph = self.v_cruise_kph
    else:
      set_kph = int(round(np.clip(max(self._ego_cluster_kph(CS), initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))
      if self._k3_cluster_match:
        self.v_cruise_cluster_kph = float(set_kph)
        self.v_cruise_kph = self._cluster_to_true_kph(self.v_cruise_cluster_kph)
      else:
        self.v_cruise_kph = set_kph
        self.v_cruise_cluster_kph = self.v_cruise_kph
