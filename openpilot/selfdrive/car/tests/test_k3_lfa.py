import unittest
from collections import defaultdict

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.k3 import (K3_VN_FW, CurveMarginMode, MadsBrakeMode, is_k3_lfa, is_k3_vn,
                                    k3_mads_brake_mode, k3_mads_safety_param, matches_k3_vn, supports_k3_lfa)
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.car.k3_curve import K3CurveMargin
from openpilot.selfdrive.car.k3_diag import K3CurveDiagTracker, K3DiagWriter, K3MadsDiagTracker, upload_k3_diag_bundle
from openpilot.selfdrive.car.k3_lfa import K3Lfa, LfaAction, LfaSwitch
from openpilot.selfdrive.selfdrived.state import State, StateMachine
from tools.car_porting.k3_fetch_log import load_bundle_from_text, resolve_urls, summarize_bundle

Event = log.OnroadEvent.EventName


def get_k3():
  fp = gen_empty_fingerprint()
  fp[0] = {0x391: 8, 0x367: 8, 0x421: 8, 0x4f1: 4}
  fp[2] = {0x340: 8, 0x485: 4}
  fw = [structs.CarParams.CarFw(brand='hyundai', ecu=ecu, address=addr, fwVersion=version) for (ecu, addr), version in K3_VN_FW.items()]
  cp = CarInterface.get_params(CAR.KIA_FORTE, fp, fw, False, True, False)
  cp.carFw = fw
  cp.fingerprintSource = 'fw'
  return cp, fp, fw


class TestK3Identity(unittest.TestCase):
  def test_exact_match_only(self):
    cp, fp, fw = get_k3()
    self.assertTrue(is_k3_vn(cp))
    self.assertTrue(supports_k3_lfa(cp))
    self.assertFalse(is_k3_lfa(cp))
    self.assertAlmostEqual(cp.wheelbase, 2.70, places=3)
    generic_cp = CarInterface.get_params(CAR.KIA_FORTE, gen_empty_fingerprint(), [], False, True, False)
    self.assertAlmostEqual(generic_cp.wheelbase, 2.80, places=3)
    for (ecu, addr), version in K3_VN_FW.items():
      self.assertIn(version, FW_VERSIONS[CAR.KIA_FORTE][(ecu, addr, None)])
    for i, entry in enumerate(fw):
      self.assertFalse(matches_k3_vn(fp, fw[:i] + fw[i + 1:]))
      entry.bus = 1
      self.assertFalse(matches_k3_vn(fp, fw))
      entry.bus = 0
      original = entry.fwVersion
      entry.fwVersion = original + b'X'
      self.assertFalse(matches_k3_vn(fp, fw))
      entry.fwVersion = original
    for bus in (0, 2):
      for addr, size in list(fp[bus].items()):
        fp[bus][addr] = size - 1
        self.assertFalse(matches_k3_vn(fp, fw))
        fp[bus][addr] = size

  def test_config_and_brake_modes(self):
    cp, _, _ = get_k3()
    for mode in MadsBrakeMode:
      cp.safetyConfigs[0].safetyParam = k3_mads_safety_param(mode)
      self.assertTrue(is_k3_lfa(cp.as_reader()))
      self.assertEqual(k3_mads_brake_mode(cp.as_reader()), mode)
    cp.safetyConfigs[0].safetyParam = (HyundaiSafetyFlags.K3_LFA | HyundaiSafetyFlags.K3_MADS_PAUSE | HyundaiSafetyFlags.K3_MADS_DISENGAGE).value
    self.assertFalse(is_k3_lfa(cp.as_reader()))

    cp.safetyConfigs[0].safetyParam = k3_mads_safety_param(MadsBrakeMode.REMAIN_ACTIVE)
    for name, value in (('fingerprintSource', 'fixed'), ('fingerprintSource', 'can'), ('passive', True), ('dashcamOnly', True),
                        ('fuzzyFingerprint', True), ('carFingerprint', 'KIA_K5_2021'), ('flags', 0), ('alternativeExperience', 1),
                        ('openpilotLongitudinalControl', True), ('pcmCruise', False)):
      clone = cp.as_reader().as_builder()
      setattr(clone, name, value)
      self.assertFalse(is_k3_lfa(clone), name)
    cp.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.LONG.value
    self.assertFalse(is_k3_lfa(cp))

  def test_controller_only_outputs_steering_and_icon(self):
    cp, _, _ = get_k3()
    ci = CarInterface(cp)
    # Verify real CarInterface.update() + CANParser handles empty & batched BCM_PO_11 frames without KeyError
    cs0 = ci.update([(0, [])])
    self.assertEqual(len(cs0.buttonEvents), 0)
    from opendbc.can import CANPacker
    packer = CANPacker("hyundai_can_generated")
    m_down = packer.make_can_msg("BCM_PO_11", 0, {"LDA_BTN": 1})
    m_up = packer.make_can_msg("BCM_PO_11", 0, {"LDA_BTN": 0})
    cs1 = ci.update([(10_000_000, [m_down, m_up])])
    lkas_edges = [b.pressed for b in cs1.buttonEvents if b.type == structs.CarState.ButtonEvent.Type.lkas]
    self.assertEqual(lkas_edges, [True, False])

    cp.safetyConfigs[0].safetyParam = k3_mads_safety_param(MadsBrakeMode.REMAIN_ACTIVE)  # card sets this after CI creation
    ci.CS.lkas11 = defaultdict(int)
    ci.CS.clu11 = defaultdict(int)
    cc = structs.CarControl(enabled=True, latActive=True)
    cc.actuators.torque = 0.1
    cc.cruiseControl.resume = True
    addresses = set()
    for i in range(60):
      cc.cruiseControl.cancel = i > 30
      _, messages = ci.apply(cc.as_reader(), i * 10_000_000)
      addresses.update(addr for addr, _, _ in messages)
    self.assertEqual(addresses, {0x340, 0x485})
    self.assertFalse(cc.longActive)


class TestK3Lfa(unittest.TestCase):
  def setUp(self):
    self.configure_mode(MadsBrakeMode.REMAIN_ACTIVE)

  def configure_mode(self, mode: MadsBrakeMode):
    self.cp, _, _ = get_k3()
    param = k3_mads_safety_param(mode)
    self.cp.safetyConfigs[0].safetyParam = param
    self.panda = log.PandaState.new_message(safetyModel='hyundai', safetyParam=param)
    self.cs = structs.CarState(gearShifter='drive', canValid=True, vEgo=12.)
    self.prev = structs.CarState()
    self.cc = structs.CarControl()
    self.events = CarEvents(self.cp)
    self.lfa = K3Lfa(self.cp)
    self.sm = StateMachine()
    self.enabled = False
    self.last_action = LfaAction.OFF

  def step(self, frame, press=None, valid=True, extra=None, buttons=None, cs_updated=True):
    if cs_updated:
      if buttons is not None:
        self.cs.buttonEvents = buttons
      else:
        self.cs.buttonEvents = [] if press is None else [{'type': 'lkas', 'pressed': press}]
    self.last_action = self.lfa.update(self.cs, self.enabled, frame, [self.panda], valid, cs_updated)
    events = self.events.update(self.cs, self.prev, self.cc, self.last_action)
    if self.cs.brakePressed and self.last_action not in (LfaAction.ACTIVE, LfaAction.PAUSED) and (
        not self.prev.brakePressed or not self.cs.standstill):
      events.add(Event.pedalPressed)
    if extra is not None:
      events.add(extra)
    self.enabled, active = self.sm.update(events)
    mads_paused = self.lfa.brake_mode == MadsBrakeMode.PAUSE and self.cs.brakePressed
    self.cc.enabled = self.enabled
    self.cc.latActive = active and not mads_paused and not self.cs.standstill
    self.prev = self.cs.as_reader().as_builder()
    return events.names

  def engage(self):
    self.step(0, True)
    self.assertFalse(self.enabled)
    # Missed carState IPC ticks (cs_updated=False) must never drop the pending request or re-fire buttonEvents
    self.step(5, cs_updated=False)
    self.step(12, False)
    self.panda.controlsAllowed = True
    self.assertIn(Event.buttonEnable, self.step(21))
    self.assertTrue(self.cc.latActive)
    self.assertFalse(self.cs.cruiseState.enabled)

  def test_button_without_cruise(self):
    self.cs.gasPressed = True
    self.engage()
    names = self.step(22)
    self.assertTrue(self.enabled)
    for event in (Event.pcmEnable, Event.pcmDisable, Event.buttonEnable, Event.wrongCarMode, Event.gasPressedOverride):
      self.assertNotIn(event, names)
    self.assertIn(Event.buttonCancel, self.step(23, True))
    self.assertFalse(self.enabled)
    self.panda.controlsAllowed = False
    self.step(34, False)
    self.assertFalse(self.enabled)

  def test_three_mads_brake_modes(self):
    # 1) Remain Active: steering stays active across braking; 2nd LFA tap or standstill cancels
    self.configure_mode(MadsBrakeMode.REMAIN_ACTIVE)
    self.engage()
    self.cs.brakePressed = True
    names = self.step(22)
    self.assertNotIn(Event.pedalPressed, names)
    self.assertEqual(self.sm.state, State.enabled)
    self.assertTrue(self.enabled and self.cc.latActive)
    self.cs.brakePressed = False
    self.step(23)
    self.assertTrue(self.enabled and self.cc.latActive)

    # 2) Pause: braking silently overrides/suspends steering (latActive=False) and resumes on brake release
    self.configure_mode(MadsBrakeMode.PAUSE)
    self.engage()
    self.cs.brakePressed = True
    self.panda.controlsAllowed = False  # Panda drops controlsAllowed while paused on brake
    for f in range(22, 40):
      names = self.step(f)
      self.assertEqual(self.last_action, LfaAction.PAUSED)
      self.assertIn(Event.steerOverride, names)
      self.assertNotIn(Event.pedalPressed, names)
      self.assertEqual(self.sm.state, State.overriding)
      self.assertTrue(self.enabled and self.lfa.paused)
      self.assertFalse(self.cc.latActive)
    # Release brake: allow 10 Hz Panda report lag up to 0.25s, then confirm active
    self.cs.brakePressed = False
    self.step(40)
    self.assertEqual(self.sm.state, State.enabled)
    self.assertTrue(self.enabled and self.cc.latActive)
    self.panda.controlsAllowed = True
    self.step(45)
    self.assertFalse(self.lfa.paused)
    self.assertTrue(self.enabled and self.cc.latActive)

    # Pause timeout if Panda does not re-allow controls within 0.35s after brake release
    self.cs.brakePressed = True
    self.panda.controlsAllowed = False
    self.step(50)
    self.cs.brakePressed = False
    self.step(51)
    self.assertTrue(self.enabled)
    self.step(88)  # > 0.35s without controlsAllowed
    self.assertFalse(self.enabled)

    # 3) Disengage: braking immediately disengages MADS and releasing brake never resumes
    self.configure_mode(MadsBrakeMode.DISENGAGE)
    self.engage()
    self.cs.brakePressed = True
    self.panda.controlsAllowed = False
    names = self.step(22)
    self.assertIn(Event.buttonCancel, names)
    self.assertFalse(self.enabled)
    self.assertFalse(self.cc.latActive)
    self.cs.brakePressed = False
    self.step(25)
    self.assertFalse(self.enabled)

  def test_scc_engage_cancel_and_independent_lfa_toggle(self):
    # Direct SCC engagement without prior LFA tap latches MADS, and canceling SCC keeps MADS active
    self.configure_mode(MadsBrakeMode.REMAIN_ACTIVE)
    self.cs.cruiseState.available = self.cs.cruiseState.enabled = True
    self.cs.blockPcmEnable = False
    self.step(10)  # waiting for 10 Hz Panda controlsAllowed
    self.assertFalse(self.enabled)
    self.panda.controlsAllowed = True
    self.assertIn(Event.buttonEnable, self.step(15))
    self.assertTrue(self.enabled and self.cc.latActive)

    # Pressing Cruise CANCEL button and turning SCC off leaves MADS steering active
    self.step(20, buttons=[{'type': 'cancel', 'pressed': True}])
    self.assertTrue(self.enabled and self.cc.latActive)
    self.cs.cruiseState.enabled = False
    names = self.step(21)
    self.assertNotIn(Event.pcmDisable, names)
    self.assertTrue(self.enabled and self.cc.latActive)

    # Turning SCC back ON while MADS is already active stays seamless
    self.cs.cruiseState.enabled = True
    self.step(30)
    self.assertTrue(self.enabled and self.cc.latActive)

    # Pressing LFA while SCC is ON toggles MADS steering OFF; tapping LFA again turns MADS back ON
    self.assertIn(Event.buttonCancel, self.step(35, True))
    self.assertFalse(self.enabled)
    self.assertFalse(self.cc.latActive)
    self.panda.controlsAllowed = False
    self.step(40, False)
    self.assertFalse(self.enabled)

    self.step(50, True)
    self.step(60, False)
    self.panda.controlsAllowed = True
    self.assertIn(Event.buttonEnable, self.step(65))
    self.assertTrue(self.enabled and self.cc.latActive)

  def test_uncommanded_scc_transfer_cancels_mads(self):
    self.configure_mode(MadsBrakeMode.REMAIN_ACTIVE)
    self.engage()
    self.cs.cruiseState.enabled = self.cs.cruiseState.available = True
    self.cs.blockPcmEnable = True  # no recent user cruise button press
    self.panda.controlsAllowed = False
    self.step(22)
    self.assertFalse(self.enabled)
    self.cs.cruiseState.enabled = False
    self.step(23)
    self.assertFalse(self.enabled)

  def test_driver_steering_override_and_release(self):
    self.engage()
    self.cs.steeringPressed = True
    for frame in range(22, 37):
      self.assertIn(Event.steerOverride, self.step(frame))
      self.assertEqual(self.sm.state, State.overriding)
      self.assertTrue(self.lfa.active and self.cc.latActive)
      self.assertFalse(self.cc.longActive)
    self.cs.steeringPressed = False
    names = self.step(37)
    self.assertNotIn(Event.steerOverride, names)
    self.assertNotIn(Event.buttonEnable, names)
    self.assertEqual(self.sm.state, State.enabled)
    self.assertTrue(self.lfa.active and self.cc.latActive)

  def test_opposing_steering_input_limits_controller_in_both_directions(self):
    self.engage()
    self.frame = 22
    for sign in (-1, 1):
      with self.subTest(sign=sign):
        self.check_opposing_torque(sign)

  def check_opposing_torque(self, sign):
    ci = CarInterface(self.cp)
    ci.CS.lkas11 = defaultdict(int)
    ci.CS.clu11 = defaultdict(int)
    ci.CS.out = self.cs
    self.cc.actuators.torque = 0.5 * sign

    # Hold the demand constant. Override alone does not guarantee zero torque.
    def response(hand_torque, count):
      self.cs.steeringTorque = -sign * hand_torque
      result = []
      for _ in range(count):
        self.cs.steeringPressed = ci.CS.update_steering_pressed(hand_torque > ci.CC.params.STEER_THRESHOLD, 5)
        self.step(self.frame)
        output, _ = ci.apply(self.cc.as_reader(), self.frame * 10_000_000)
        result.append(sign * output.torqueOutputCan)
        self.frame += 1
      return result

    baseline = response(0, 50)[-1]
    limited = response(160, 30)
    self.assertEqual(self.sm.state, State.overriding)
    self.assertGreater(limited[-1], 0)
    self.assertLess(limited[-1], baseline)
    self.assertEqual(response(200, 30)[-1], 0)
    self.assertTrue(self.lfa.active)
    recovery = response(0, 50)
    self.assertEqual(self.sm.state, State.enabled)
    self.assertGreater(recovery[-1], 0)
    self.assertLessEqual(recovery[0], ci.CC.params.STEER_DELTA_UP)

  def test_cancel_during_override_does_not_rearm(self):
    for reason in ('button', 'brake', 'steeringDisengage', 'permission'):
      with self.subTest(reason=reason):
        self.configure_mode(MadsBrakeMode.DISENGAGE if reason == 'brake' else MadsBrakeMode.REMAIN_ACTIVE)
        self.engage()
        self.cs.steeringPressed = True
        self.step(22)
        self.assertEqual(self.sm.state, State.overriding)
        self.cs.brakePressed = reason == 'brake'
        self.cs.steeringDisengage = reason == 'steeringDisengage'
        self.panda.controlsAllowed = reason != 'permission'
        self.step(23, True if reason == 'button' else None)
        self.assertEqual(self.sm.state, State.disabled)
        self.assertFalse(self.cc.latActive)
        self.assertFalse(self.lfa.switch.requested)
        self.cs.steeringPressed = self.cs.steeringDisengage = self.cs.brakePressed = False
        self.panda.controlsAllowed = False
        self.step(35, False if reason == 'button' else None)
        self.assertFalse(self.enabled)

  def test_request_and_permission_are_separate(self):
    switch = LfaSwitch(MadsBrakeMode.REMAIN_ACTIVE)
    for frame, pressed, brake, expected in ((0, True, False, True), (10, False, False, True), (20, None, True, True),
                                             (30, None, False, True), (40, True, False, False), (50, False, False, False)):
      self.cs.brakePressed = brake
      self.cs.buttonEvents = [] if pressed is None else [{'type': 'lkas', 'pressed': pressed}]
      self.assertEqual(switch.update(self.cs, frame), expected)
    # Without Panda permission in Disengage mode, braking ends controls permanently
    self.configure_mode(MadsBrakeMode.DISENGAGE)
    self.engage()
    self.cs.brakePressed = True
    self.panda.controlsAllowed = False
    self.step(22)
    self.assertFalse(self.enabled)
    self.cs.brakePressed = False
    self.step(23)
    self.assertFalse(self.enabled)

  def test_recorded_lateral_flag_is_never_live_permission(self):
    self.panda.controlsAllowedRESERVED1 = True
    self.step(0, True)
    self.step(10, False)
    self.step(40)
    self.assertFalse(self.enabled)
    self.assertFalse(self.lfa.switch.requested)
    self.configure_mode(MadsBrakeMode.DISENGAGE)
    self.engage()
    self.panda.controlsAllowedRESERVED1 = True
    self.cs.brakePressed = True
    self.panda.controlsAllowed = False
    self.step(22)
    self.assertFalse(self.enabled)
    self.assertFalse(self.cc.latActive)
    self.cs.brakePressed = False
    self.step(23)
    self.assertFalse(self.enabled)

  def test_benign_can2_temp_fault_allows_mads_while_perm_or_relay_blocks(self):
    # Real Kia K3 logs latch faultTemp + interruptRateCan2 on CAN2; MADS and SCC must engage normally
    self.panda.faultStatus = 'faultTemp'
    self.panda.faults = ['interruptRateCan2']
    self.engage()
    self.step(25, cs_updated=False)  # missed carState sample while active must not cancel MADS
    self.assertTrue(self.enabled and self.cc.latActive)
    # Permanent fault or relayMalfunction must immediately block/cancel
    self.panda.faultStatus = 'faultPerm'
    self.step(26)
    self.assertFalse(self.enabled)

  def test_inhibited_press_emits_no_entry_refuse_feedback(self):
    # Pressing LFA while stopped or braking emits buttonEnable + NO_ENTRY alert instead of silent ignore
    self.cs.standstill = True
    self.cs.vEgo = 0.0
    names = self.step(0, True)
    self.assertEqual(self.last_action, LfaAction.REFUSE)
    self.assertIn(Event.belowEngageSpeed, names)
    self.assertIn(Event.buttonEnable, names)
    self.assertFalse(self.enabled)

    # Unreleased press or delayed ack > 0.35s also times out cleanly without engaging
    self.setUp()
    self.step(0, False)
    self.panda.controlsAllowed = True
    self.step(5)
    self.assertFalse(self.enabled)
    self.setUp()
    self.step(0, True)
    self.step(40)  # > 0.35s without Panda controlsAllowed
    self.panda.controlsAllowed = True
    self.step(41)
    self.assertFalse(self.enabled)

  def test_panda_must_agree(self):
    for attr, value in (('controlsAllowed', False), ('safetyParam', 0), ('safetyModel', 'noOutput'), ('alternativeExperience', 1),
                        ('heartbeatLost', True), ('safetyRxChecksInvalid', True), ('faults', ['relayMalfunction']), ('faultStatus', 'faultPerm')):
      self.setUp()
      self.engage()
      setattr(self.panda, attr, value)
      self.step(22)
      self.assertFalse(self.enabled, attr)
    self.setUp()
    self.engage()
    self.step(22, valid=False)
    self.assertFalse(self.enabled)

  def test_vehicle_inhibits_and_standstill_disengage(self):
    for mode in MadsBrakeMode:
      for field, value in (('canValid', False), ('canTimeout', True), ('steeringDisengage', True), ('gearShifter', 'reverse'),
                           ('parkingBrake', True), ('steerFaultTemporary', True), ('standstill', True), ('stockAeb', True)):
        self.configure_mode(mode)
        self.engage()
        if mode == MadsBrakeMode.PAUSE and field == 'standstill':
          self.cs.brakePressed = True
          self.panda.controlsAllowed = False
          self.step(22)
          self.assertTrue(self.enabled)
        setattr(self.cs, field, value)
        self.step(23)
        self.assertFalse(self.enabled, (mode, field))

  def test_no_retry_after_failed_entry_or_disable(self):
    self.step(0, True)
    self.panda.controlsAllowed = True
    self.step(12, False, extra=Event.tooDistracted)
    self.assertFalse(self.enabled)
    self.step(13)
    self.assertFalse(self.enabled)
    self.setUp()
    self.engage()
    self.step(22, extra=Event.controlsMismatch)
    self.step(23)
    self.assertFalse(self.enabled)


class TestK3CurveMargin(unittest.TestCase):
  def test_exact_left_right_symmetry_and_mode_ordering(self):
    for kph in (30, 50, 70, 90):
      speed = kph / 3.6
      for width in (2.9, 3.5):
        half = width / 2.0
        inside_shift = 0.25  # 25 cm toward inside line
        right_guard_norm = K3CurveMargin()
        left_guard_norm = K3CurveMargin()
        right_guard_strong = K3CurveMargin()
        off_guard = K3CurveMargin()
        curv = 0.008
        for _ in range(40):
          r_norm = right_guard_norm.update(CurveMarginMode.NORMAL, True, speed, curv,
                                           -half - inside_shift, half - inside_shift, 0.92, False)
          l_norm = left_guard_norm.update(CurveMarginMode.NORMAL, True, speed, -curv,
                                          -half + inside_shift, half + inside_shift, 0.92, False)
          r_strong = right_guard_strong.update(CurveMarginMode.STRONG, True, speed, curv,
                                               -half - inside_shift, half - inside_shift, 0.92, False)
          r_off = off_guard.update(CurveMarginMode.OFF, True, speed, curv,
                                   -half - inside_shift, half - inside_shift, 0.92, False)
        self.assertAlmostEqual(r_norm, -l_norm, places=12)
        self.assertEqual(r_off, curv)
        self.assertLess(r_strong, r_norm)
        self.assertLess(r_norm, curv)
        self.assertGreaterEqual(r_strong, curv * 0.80 - 1e-9)

  def test_no_straight_offset_and_narrow_lane_protection(self):
    speed = 50 / 3.6
    guard = K3CurveMargin()
    # Straight driving or outside-of-turn tracking produces zero offset
    for _ in range(50):
      self.assertEqual(guard.update(CurveMarginMode.STRONG, True, speed, 0.0, -2.0, 1.4, 0.95, False), 0.0)
      self.assertAlmostEqual(guard.update(CurveMarginMode.NORMAL, True, speed, 0.006, -1.4, 2.0, 0.95, False), 0.006)

    # Small inside drift (5.5 cm): narrow 2.8m lane triggers gentle margin in NORMAL while wide 3.6m lane stays in deadband
    narrow = K3CurveMargin()
    wide = K3CurveMargin()
    for _ in range(40):
      c_narrow = narrow.update(CurveMarginMode.NORMAL, True, speed, 0.007, -1.455, 1.345, 0.95, False)
      c_wide = wide.update(CurveMarginMode.NORMAL, True, speed, 0.007, -1.855, 1.745, 0.95, False)
    self.assertLess(c_narrow, 0.007)
    self.assertAlmostEqual(c_wide, 0.007)

  def test_inhibits_live_mode_switch_and_smooth_fade(self):
    speed = 55 / 3.6
    guard = K3CurveMargin()
    cs = structs.CarState(vEgo=speed)
    model = log.ModelDataV2.new_message()
    model.init('laneLines', 4)
    model.laneLines[1].y = [-2.0]
    model.laneLines[2].y = [1.4]
    model.laneLineProbs = [0.0, 0.95, 0.95, 0.0]

    for _ in range(30):
      adj = guard.update_from_model(CurveMarginMode.NORMAL, True, cs, model, 0.008)
    self.assertLess(adj, 0.008)
    self.assertGreater(guard.trim, 0.0)

    # Moderate-speed (20 km/h) faded-paint road (prob=0.55) scales margin smoothly, while intersection (prob=0.20) stays untouched
    faded_road = K3CurveMargin()
    intersection = K3CurveMargin()
    low_speed = 20.0 / 3.6
    for _ in range(40):
      c_faded = faded_road.update(CurveMarginMode.STRONG, True, low_speed, 0.010, -2.0, 1.2, 0.55, False)
      c_inter = intersection.update(CurveMarginMode.STRONG, True, low_speed, 0.010, -2.0, 1.2, 0.20, False)
    self.assertLess(c_faded, 0.010)
    self.assertGreater(faded_road.trim, 0.0)
    self.assertEqual(c_inter, 0.010)
    self.assertEqual(intersection.trim, 0.0)

    # Confidence drop below 0.42 fades trim smoothly rather than jumping abruptly in one frame
    prev_trim = guard.trim
    model.laneLineProbs = [0.0, 0.30, 0.95, 0.0]
    faded = guard.update_from_model(CurveMarginMode.NORMAL, True, cs, model, 0.008)
    self.assertLess(faded, 0.008)
    self.assertLess(guard.trim, prev_trim)
    self.assertGreater(guard.trim, 0.0)

    # Driver override, blinker, lane change, or live switch to OFF resets immediately
    model.laneLineProbs = [0.0, 0.95, 0.95, 0.0]
    for reason in ('steer', 'blinker', 'laneChange', 'off', 'inactive'):
      for _ in range(20):
        guard.update_from_model(CurveMarginMode.STRONG, True, cs, model, 0.008)
      cs_mod = cs.as_reader().as_builder()
      cs_mod.steeringPressed = reason == 'steer'
      cs_mod.leftBlinker = reason == 'blinker'
      model.meta.laneChangeState = 'preLaneChange' if reason == 'laneChange' else 'off'
      mode = CurveMarginMode.OFF if reason == 'off' else CurveMarginMode.STRONG
      out = guard.update_from_model(mode, reason != 'inactive', cs_mod, model, 0.008)
      self.assertEqual(out, 0.008, reason)
      self.assertEqual(guard.trim, 0.0, reason)
      self.assertEqual(guard.edge_trim, 0.0, reason)

  def test_unlined_curb_road_edge_repulsion_on_sharp_turn_and_exit(self):
    # Reproduce real fJg52 right-curb scenario: no painted lines (laneLineProbs=0.02),
    # physical concrete curb on right (roadEdges[1].y=0.73m, roadEdgeStds[1]=0.15 -> conf=0.85) at 17.5 km/h
    guard_r = K3CurveMargin()
    guard_l = K3CurveMargin()
    cs = structs.CarState(vEgo=17.5 / 3.6)

    def make_curb_model(ly, ry, std_l, std_r):
      m = log.ModelDataV2.new_message()
      m.init('laneLines', 4)
      m.laneLines[1].y = [ly] * 8
      m.laneLines[2].y = [ry] * 8
      m.laneLines[1].x = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.laneLines[2].x = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.laneLineProbs = [0.0, 0.02, 0.02, 0.0]
      m.init('roadEdges', 2)
      m.roadEdges[0].x = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.roadEdges[1].x = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.roadEdges[0].y = [ly] * 8
      m.roadEdges[1].y = [ry] * 8
      m.roadEdgeStds = [std_l, std_r]
      m.position.x = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.position.y = [0.0] * 8
      return m

    m_right = make_curb_model(-2.34, 0.73, 0.80, 0.15)
    m_left = make_curb_model(-0.73, 2.34, 0.15, 0.80)
    guard_norm = K3CurveMargin()
    for _ in range(35):
      c_norm_turn = guard_norm.update_from_model(CurveMarginMode.NORMAL, True, cs, m_right, 0.055)
      c_right_turn = guard_r.update_from_model(CurveMarginMode.STRONG, True, cs, m_right, 0.055)
      c_left_turn = guard_l.update_from_model(CurveMarginMode.STRONG, True, cs, m_left, -0.055)

    # Symmetric & pushes away from the close curb in both NORMAL and STRONG on sharp turns AND corner exits
    self.assertAlmostEqual(c_right_turn, -c_left_turn, places=12)
    self.assertLess(c_norm_turn, 0.042)
    self.assertGreater(c_right_turn, 0.025)  # never cuts a 90-degree turn so much that the car swings wide
    self.assertLess(c_right_turn, c_norm_turn)
    c_norm_exit = guard_norm.update_from_model(CurveMarginMode.NORMAL, True, cs, m_right, 0.0018, 0.035)
    c_exit = guard_r.update_from_model(CurveMarginMode.STRONG, True, cs, m_right, 0.0018, 0.035)
    self.assertLess(c_norm_exit, -0.006)
    self.assertLess(c_exit, c_norm_exit)  # actively steers left away from 0.60-0.73m right curb on exit!

    # Symmetric narrow alley (1.10m on BOTH sides) cancels out to zero net pull
    alley = K3CurveMargin()
    m_alley = make_curb_model(-1.10, 1.10, 0.15, 0.15)
    for _ in range(30):
      c_alley = alley.update_from_model(CurveMarginMode.STRONG, True, cs, m_alley, 0.0)
    self.assertAlmostEqual(c_alley, 0.0, places=12)

  def test_rhl2f_unpainted_intersection_far_wall_and_exit_unwind(self):
    # Exact paste.rs/rhL2F t=199..209s scenario: unpainted intersection (laneLineProbs=0.01),
    # roadEdges Either points to a far villa wall (+2.25m, std=0.62) or drops out (+3.63m, std=1.50 -> conf=0.00),
    # while ego lane corridor (-2.40m, +0.89m) shows 0.76m inward corner cutting & wheel lag on exit (act=0.0384 vs raw=0.0162).
    cs = structs.CarState(vEgo=18.5 / 3.6)

    def make_rhl2f_model(ly, ry, re_l, re_r, std_l, std_r):
      m = log.ModelDataV2.new_message()
      m.init('laneLines', 4)
      xs = [0., 0.2, 0.8, 1.7, 3.0, 4.7, 6.8, 9.2]
      m.laneLines[1].x = xs
      m.laneLines[2].x = xs
      m.laneLines[1].y = [ly] * 8
      m.laneLines[2].y = [ry] * 8
      m.laneLineProbs = [0.0, 0.01, 0.01, 0.0]
      m.init('roadEdges', 2)
      m.roadEdges[0].x = xs
      m.roadEdges[1].x = xs
      m.roadEdges[0].y = [re_l] * 8
      m.roadEdges[1].y = [re_r] * 8
      m.roadEdgeStds = [std_l, std_r]
      m.position.x = xs
      m.position.y = [0.0] * 8
      return m

    # 1) t=199.25s: far villa wall re_r=+2.25m (conf=0.38) must NOT mask close gutter ry=+0.87m
    m_approach = make_rhl2f_model(-1.75, 0.87, -4.54, 2.25, 1.4, 0.62)
    g_app = K3CurveMargin()
    for _ in range(30):
      c_app = g_app.update_from_model(CurveMarginMode.STRONG, True, cs, m_approach, 0.00215)
    self.assertLess(c_app, -0.004)  # nudges left away from 0.87m gutter before turn entry

    # 2) t=203..206s: mid-corner (re_r=+3.63m, conf=0.00) & exit unwind lag (raw=0.01615, act=0.03839), symmetric L/R
    m_apex_r = make_rhl2f_model(-2.40, 0.89, -5.89, 3.63, 1.5, 1.5)
    m_apex_l = make_rhl2f_model(-0.89, 2.40, -3.63, 5.89, 1.5, 1.5)
    gr, gl = K3CurveMargin(), K3CurveMargin()
    for _ in range(35):
      cr_mid = gr.update_from_model(CurveMarginMode.STRONG, True, cs, m_apex_r, 0.06066, 0.06052)
      cl_mid = gl.update_from_model(CurveMarginMode.STRONG, True, cs, m_apex_l, -0.06066, -0.06052)
    self.assertAlmostEqual(cr_mid, -cl_mid, places=12)
    self.assertLess(cr_mid, 0.048)
    self.assertGreater(cr_mid, 0.030)

    for _ in range(25):
      cr_exit = gr.update_from_model(CurveMarginMode.STRONG, True, cs, m_apex_r, 0.01615, 0.03839)
      cl_exit = gl.update_from_model(CurveMarginMode.STRONG, True, cs, m_apex_l, -0.01615, -0.03839)
    self.assertAlmostEqual(cr_exit, -cl_exit, places=12)
    self.assertLess(cr_exit, 0.002)  # pulls desired curvature near/below zero so MDPS unwinds -82 deg wheel fast!

    # 3) t=209.25s: turning hard LEFT (-0.0487) away from a close right curb (ry=+0.70m) must NOT over-sharpen the left turn
    m_left_away = make_rhl2f_model(-1.88, 0.70, -5.86, 1.64, 1.5, 0.32)
    for _ in range(25):
      c_away = gr.update_from_model(CurveMarginMode.STRONG, True, cs, m_left_away, -0.04869, 0.00603)
    self.assertAlmostEqual(c_away, -0.04869, places=12)

  def test_low_speed_blinker_turn_desire_and_signaled_corner_guard(self):
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

    dh_stock = DesireHelper(turn_desire_enabled=False)
    dh_k3 = DesireHelper(turn_desire_enabled=True)
    cs_low = structs.CarState(vEgo=18.0 / 3.6, rightBlinker=True)

    # Stock ignores blinker below 20 mph; K3 pulses Desire.turnRight without triggering preLaneChange alerts
    dh_stock.update(cs_low, True, 0.0, 0.0)
    dh_k3.update(cs_low, True, 0.0, 0.0)
    self.assertEqual(dh_stock.desire, log.Desire.none)
    self.assertEqual(dh_k3.desire, log.Desire.turnRight)
    self.assertEqual(dh_k3.lane_change_state, log.LaneChangeState.off)

    # If signaled early before intersection (turn_prob < 0.04 for >= 0.5s), drops to none for 1 frame then re-pulses
    dropped = False
    repulsed = False
    for _ in range(15):
      dh_k3.update(cs_low, True, 0.0, 0.01)
      if dh_k3.desire == log.Desire.none:
        dropped = True
      elif dropped and dh_k3.desire == log.Desire.turnRight:
        repulsed = True
    self.assertTrue(dropped)
    self.assertTrue(repulsed)

    # Once model locks onto the turn (turn_prob >= 0.04), holds steady without dropping; blindspot blocks turn desire
    for _ in range(20):
      dh_k3.update(cs_low, True, 0.0, 0.45)
      self.assertEqual(dh_k3.desire, log.Desire.turnRight)
    cs_bs = structs.CarState(vEgo=18.0 / 3.6, leftBlinker=True, leftBlindspot=True)
    dh_k3.update(cs_bs, True, 0.0, 0.0)
    self.assertEqual(dh_k3.desire, log.Desire.none)

    # K3CurveMargin pauses on straight low-speed blinker (allowing pull-over) but stays active once turning into the signaled corner
    m = log.ModelDataV2.new_message()
    m.init('laneLines', 4)
    m.laneLines[1].y = [-2.40] * 8
    m.laneLines[2].y = [0.89] * 8
    m.laneLineProbs = [0.0, 0.02, 0.02, 0.0]
    guard = K3CurveMargin()
    self.assertEqual(guard.update_from_model(CurveMarginMode.STRONG, True, cs_low, m, 0.004), 0.004)
    for _ in range(30):
      c_sig_turn = guard.update_from_model(CurveMarginMode.STRONG, True, cs_low, m, 0.055)
    self.assertLess(c_sig_turn, 0.045)


class TestK3LiveDiagAndUpload(unittest.TestCase):
  def test_diag_trackers_bundle_privacy_upload_and_summary(self):
    import tempfile
    from pathlib import Path

    class DummyParams:
      def __init__(self):
        self.store = {
          "GitBranch": "kia-k3-vn-mads",
          "GitCommit": "9065b7d123456789",
          "Version": "1.0.0",
          "CurrentRoute": "eb260200c85186df/00000012--abcd1234",
          "OpenpilotEnabledToggle": 1,
          "K3LfaEnabled": 1,
          "K3MadsBrakeMode": 0,
          "K3CurveMarginMode": 1,
          "K3LastLogUrl": "",
        }

      def all_keys(self):
        return [k.encode() for k in self.store]

      def get(self, k, return_default=False):
        return self.store.get(k)

      def put(self, k, v, block=False):
        self.store[k] = v

    class FakeResp:
      status_code = 201
      text = "https://paste.rs/K3VNM\n"

    class FakeSession:
      def __init__(self):
        self.last_payload = ""

      def post(self, url, data=b"", **kwargs):
        self.last_payload = data.decode("utf-8") if isinstance(data, bytes) else str(data)
        return FakeResp()

    with tempfile.TemporaryDirectory() as tmp:
      diag_file = Path(tmp) / "k3_diag.jsonl"
      writer = K3DiagWriter(diag_file)
      cp, _, _ = get_k3()
      cp.carVin = "SECRET_VIN_1234567"
      cp.safetyConfigs[0].safetyParam = k3_mads_safety_param(MadsBrakeMode.REMAIN_ACTIVE)

      mads_tracker = K3MadsDiagTracker(cp, writer=writer)
      curve_tracker = K3CurveDiagTracker(writer=writer)
      panda = log.PandaState.new_message(safetyModel='hyundai', safetyParam=cp.safetyConfigs[0].safetyParam,
                                         controlsAllowed=True, faultStatus='faultTemp', faults=['interruptRateCan2'])
      cs = structs.CarState(gearShifter='drive', canValid=True, vEgo=15.0,
                            buttonEvents=[{'type': 'lkas', 'pressed': True}])
      mads_tracker.record(10, cs, LfaAction.ENGAGE, True, True, "enabled", [panda], [Event.buttonEnable])

      model = log.ModelDataV2.new_message()
      model.init('laneLines', 4)
      model.laneLines[1].y = [-1.9]
      model.laneLines[2].y = [1.45]
      model.laneLineProbs = [0.0, 0.95, 0.95, 0.0]
      for _ in range(105):
        curve_tracker.record(CurveMarginMode.NORMAL, True, cs, model, 0.006, 0.0054, 0.0053, 0.08, -0.25, False)
      writer.flush(timeout=1.0)

      params = DummyParams()
      session = FakeSession()
      ok, short, full_url = upload_k3_diag_bundle(params, diag_path=diag_file, CP=cp, session=session)
      self.assertTrue(ok)
      self.assertEqual(short, "paste.rs/K3VNM")
      self.assertEqual(full_url, "https://paste.rs/K3VNM")
      self.assertEqual(params.store["K3LastLogUrl"], "paste.rs/K3VNM")
      # Privacy check: neither VIN nor raw dongleId may appear in uploaded payload
      self.assertNotIn("SECRET_VIN_1234567", session.last_payload)
      self.assertNotIn("eb260200c85186df", session.last_payload)

      bundle = load_bundle_from_text(session.last_payload)
      summary = summarize_bundle(bundle)
      self.assertEqual(summary["counts"]["mads"], 1)
      self.assertGreaterEqual(summary["counts"]["curve"], 1)
      self.assertEqual(summary["curve_inside_clearance"]["right_turns"]["min_m"], 1.45)
      self.assertEqual(resolve_urls("K3VNM")[0], "https://paste.rs/K3VNM")


