from collections.abc import Iterable
from enum import Enum, auto

from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.k3 import MadsBrakeMode, k3_mads_brake_mode, k3_mads_safety_param
from openpilot.cereal import log

Button = structs.CarState.ButtonEvent.Type


class LfaAction(Enum):
  OFF = auto()
  ENGAGE = auto()
  ACTIVE = auto()
  PAUSED = auto()
  CANCEL = auto()
  REFUSE = auto()


class LfaButton:
  """Toggle LFA request on button rising edges independently of cruise. A request never grants steering permission."""
  def __init__(self):
    self.requested = False

  def reset(self):
    self.requested = False

  def update_button(self, presses: Iterable[bool], frame: int = 0) -> bool:
    for pressed in presses:
      if pressed:
        if self.requested:
          self.reset()  # cancel immediately, ignore the corresponding release
          break
        self.requested = True
    return self.requested


def valid_lfa_motion(CS: structs.CarState) -> bool:
  return (CS.canValid and not CS.canTimeout and CS.gearShifter == structs.CarState.GearShifter.drive
          and not CS.standstill and CS.vEgo > 0.3 and not CS.parkingBrake and not CS.brakeHoldActive and not CS.regenBraking
          and not CS.steeringDisengage and not CS.steerFaultTemporary and not CS.steerFaultPermanent and not CS.stockAeb
          and not CS.espActive and not CS.espDisabled)


class LfaSwitch(LfaButton):
  def __init__(self, brake_mode: MadsBrakeMode = MadsBrakeMode.REMAIN_ACTIVE):
    super().__init__()
    self.brake_mode = MadsBrakeMode(brake_mode)
    self.cruise_prev = False

  def reset(self):
    super().reset()

  def update(self, CS: structs.CarState, frame: int = 0) -> bool:
    cruise_rising = CS.cruiseState.enabled and not self.cruise_prev
    self.cruise_prev = CS.cruiseState.enabled

    if not valid_lfa_motion(CS) or (CS.brakePressed and (not self.requested or self.brake_mode == MadsBrakeMode.DISENGAGE)):
      self.reset()
      return False

    if cruise_rising:
      if CS.blockPcmEnable:
        self.reset()
        return False
      self.requested = True

    return self.update_button((b.pressed for b in CS.buttonEvents if b.type == Button.lkas), frame)


class K3Lfa:
  """Synchronize Kia K3 MADS (LFA switch + stock SCC + brake modes) with Panda and selfdrived."""
  def __init__(self, CP=None, brake_mode: MadsBrakeMode | None = None):
    if brake_mode is None:
      brake_mode = k3_mads_brake_mode(CP) if CP is not None else MadsBrakeMode.REMAIN_ACTIVE
    self.brake_mode = MadsBrakeMode(brake_mode)
    self.safety_param = k3_mads_safety_param(self.brake_mode)
    self.switch = LfaSwitch(self.brake_mode)
    self.active = False
    self.paused = False
    self.expect_panda_off = False
    self.wait_start: int | None = None

  def reset(self, panda_controls_allowed: bool = False, *, refuse: bool = False) -> LfaAction:
    if self.active:
      action = LfaAction.CANCEL
    elif refuse:
      action = LfaAction.REFUSE
    else:
      action = LfaAction.OFF
    self.switch.reset()
    self.active = False
    self.paused = False
    self.expect_panda_off = panda_controls_allowed
    self.wait_start = None
    return action

  def update(self, CS: structs.CarState, enabled: bool, frame: int, pandas, valid: bool, cs_updated: bool = True) -> LfaAction:
    lkas_pressed = cs_updated and any(b.pressed and b.type == Button.lkas for b in CS.buttonEvents)
    scc_rising_raw = cs_updated and CS.cruiseState.enabled and not self.switch.cruise_prev and not CS.blockPcmEnable
    engage_attempt = not self.active and (lkas_pressed or scc_rising_raw)

    if not CS.canValid or CS.canTimeout:
      self.switch.cruise_prev = False
      return self.reset(refuse=engage_attempt)

    if not valid or len(pandas) != 1:
      if cs_updated:
        self.switch.cruise_prev = CS.cruiseState.enabled
      return self.reset(refuse=engage_attempt)
    ps = pandas[0]
    panda_fault = (ps.faultStatus == log.PandaState.FaultStatus.faultPerm
                   or log.PandaState.FaultType.relayMalfunction in ps.faults)
    if (ps.safetyModel != structs.CarParams.SafetyModel.hyundai or ps.safetyParam != self.safety_param
        or ps.alternativeExperience != 0 or ps.safetyRxChecksInvalid or ps.heartbeatLost or panda_fault):
      if cs_updated:
        self.switch.cruise_prev = CS.cruiseState.enabled
      return self.reset(ps.controlsAllowed, refuse=engage_attempt)

    if not ps.controlsAllowed:
      self.expect_panda_off = False

    # A failed entry, a generic disable or a permission left over from another engagement
    # must never become a delayed enable. Require controlsAllowed to clear before any new request.
    scc_rising_valid = scc_rising_raw and not CS.brakePressed
    if self.active != enabled:
      if cs_updated:
        self.switch.cruise_prev = CS.cruiseState.enabled
      return self.reset(ps.controlsAllowed)
    if self.expect_panda_off or (not self.active and ps.controlsAllowed and not self.switch.requested
                                 and not lkas_pressed and not scc_rising_valid):
      if cs_updated:
        self.switch.cruise_prev = CS.cruiseState.enabled
      return self.reset(ps.controlsAllowed, refuse=engage_attempt)

    requested = self.switch.update(CS, frame) if cs_updated else self.switch.requested
    if not requested:
      return self.reset(ps.controlsAllowed, refuse=engage_attempt)

    if self.active:
      if self.brake_mode == MadsBrakeMode.PAUSE and CS.brakePressed:
        self.paused = True
        self.wait_start = None
        return LfaAction.PAUSED
      if ps.controlsAllowed:
        self.paused = False
        self.wait_start = None
        return LfaAction.ACTIVE
      if self.paused:
        if self.wait_start is None:
          self.wait_start = frame
        if (frame - self.wait_start) * DT_CTRL <= 0.35:
          return LfaAction.ACTIVE
      return self.reset(ps.controlsAllowed)

    # The 10 Hz Panda report can lag the LFA press or SCC rising edge. No retry after one enable event.
    if self.wait_start is None:
      self.wait_start = frame
    if (frame - self.wait_start) * DT_CTRL > 0.35:
      return self.reset(ps.controlsAllowed, refuse=True)
    if ps.controlsAllowed:
      self.active = True
      self.paused = False
      self.wait_start = None
      return LfaAction.ENGAGE
    return LfaAction.OFF
