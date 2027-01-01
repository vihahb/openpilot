from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py

PARAM_REMAIN = HyundaiSafetyFlags.K3_LFA.value
PARAM_PAUSE = (HyundaiSafetyFlags.K3_LFA | HyundaiSafetyFlags.K3_MADS_PAUSE).value
PARAM_DISENGAGE = (HyundaiSafetyFlags.K3_LFA | HyundaiSafetyFlags.K3_MADS_DISENGAGE).value


class TestK3Lfa(common.SafetyTestBase):
  DBC = "hyundai_can_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundai
  SAFETY_PARAM = PARAM_REMAIN

  def setUp(self):
    super().setUp()
    self.now = 0

  def use_param(self, param):
    self.now = 0
    self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
    self.safety.init_tests()

  def msg(self, name, **values):
    return self.packer.make_can_msg_safety(name, 0, values)

  def sample(self, pressed=False, *, button=0, cruise=False, drive=True, moving=True, brake=False, gap=20000, skip=None):
    self.now += gap
    self.safety.set_timer(self.now)
    speed = 35 if moving else 0
    for name, values in (
      ("EMS16", {}), ("MDPS12", {"CR_Mdps_StrColTq": 0}), ("CLU11", {"CF_Clu_CruiseSwState": button}),
      ("WHL_SPD11", {"WHL_SPD_FL": speed, "WHL_SPD_RR": speed}), ("TCS13", {"DriverOverride": 2 if brake else 0}),
      ("SCC12", {"ACCMode": cruise}), ("LVR12", {"CF_Lvr_Gear": 5 if drive else 7}), ("BCM_PO_11", {"LDA_BTN": pressed}),
    ):
      if name != skip:
        self.assertTrue(self._rx(self.msg(name, **values)), name)

  def sequence(self, samples, **kwargs):
    for pressed in samples:
      self.sample(pressed, **kwargs)

  def engage(self):
    self.sequence([0, 1, 1, 0])
    self.assertTrue(self.safety.get_controls_allowed())

  def torque(self, value):
    return self._tx(self.msg("LKAS11", CR_Lkas_StrToqReq=value, CF_Lkas_ActToi=int(value != 0)))

  def test_press_engage_and_second_press_cancel(self):
    self.assertFalse(self.torque(1))
    self.sample(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.sample(True)  # rising edge engages immediately
    self.assertTrue(self.safety.get_controls_allowed())
    self.sequence([1, 1, 0] + [0] * 25)  # holding and releasing keeps MADS active
    self.assertTrue(self.torque(3))
    self.sample(True)  # second rising edge cancels immediately
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.torque(1))
    self.sequence([1, 1, 0, 0, 0])  # holding and releasing after cancel never re-engages
    self.assertFalse(self.safety.get_controls_allowed())

  def test_boot_held_or_inhibited_held_button_rejected(self):
    # Button held HIGH from boot must never engage, even on release
    self._reset_safety_hooks()
    self.sequence([1, 1, 1, 0])
    self.assertFalse(self.safety.get_controls_allowed())
    # Button pressed while braking must not engage when brake is released while still held
    self._reset_safety_hooks()
    self.sample(False, brake=True)
    self.sample(True, brake=True)
    self.sample(True, brake=False)
    self.sample(False, brake=False)
    self.assertFalse(self.safety.get_controls_allowed())
    # Clean rising edge after idle engages normally (including quick 1-frame tap or long hold)
    self.sample(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_inhibits_and_standstill_disengage(self):
    for param in (PARAM_REMAIN, PARAM_PAUSE, PARAM_DISENGAGE):
      for conditions in (dict(drive=False), dict(moving=False)):
        self.use_param(param)
        self.sequence([0, 0, 0, 1, 1, 0], **conditions)
        self.assertFalse(self.safety.get_controls_allowed())
        self.sequence([0] * 10)
        self.engage()
        self.sample(**conditions)
        self.assertFalse(self.safety.get_controls_allowed())
        self.sequence([0] * 10)
        self.assertFalse(self.torque(1))

  def test_three_brake_modes(self):
    # Cannot start MADS while holding brake in any mode
    for param in (PARAM_REMAIN, PARAM_PAUSE, PARAM_DISENGAGE):
      self.use_param(param)
      self.sequence([0, 0, 0, 1, 1, 0], brake=True)
      self.assertFalse(self.safety.get_controls_allowed())

    # 1) Remain Active: steering stays allowed across braking; 2nd LFA press or standstill cancels
    self.use_param(PARAM_REMAIN)
    self.engage()
    self.sample(brake=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.torque(3))
    self.sample(True, brake=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.sequence([0] * 5)
    self.assertFalse(self.safety.get_controls_allowed())

    # 2) Pause: steering pauses (nonzero torque blocked) on brake and resumes on release unless canceled/stopped
    self.use_param(PARAM_PAUSE)
    self.engage()
    self.assertTrue(self.torque(3))
    self.sample(brake=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.torque(0))
    self.assertFalse(self.torque(3))
    self.sample(brake=False)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.torque(3))
    # Standstill while paused on brake must cancel permanently
    self.sample(brake=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.sample(brake=True, moving=False)
    self.sample(brake=False, moving=True)
    self.assertFalse(self.safety.get_controls_allowed())
    # Second LFA press while paused on brake must cancel permanently
    self.engage()
    self.sample(brake=True)
    self.sample(True, brake=True)
    self.sample(False, brake=False)
    self.assertFalse(self.safety.get_controls_allowed())

    # 3) Disengage: braking immediately ends MADS and releasing brake does not resume
    self.use_param(PARAM_DISENGAGE)
    self.engage()
    self.sample(brake=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.sequence([0] * 10, brake=False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.torque(1))

  def test_scc_and_mads_seamless_coordination(self):
    # Uncommanded SCC rising edge (without recent cruise button) resets MADS
    self.engage()
    self.sample(cruise=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.sample(cruise=False)

    # SCC rising edge rejected when inhibited (not in Drive or braking)
    self.sequence([0, 0, 0])
    self.sample(button=2, drive=False)
    self.sample(cruise=True, drive=False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.use_param(PARAM_REMAIN)
    self.sequence([0, 0, 0])
    self.sample(button=2, brake=True)
    self.sample(cruise=True, brake=True)
    self.assertFalse(self.safety.get_controls_allowed())

    # Direct SCC engagement (SET button -> cruise_engaged) also latches MADS; canceling SCC keeps MADS active
    self.use_param(PARAM_REMAIN)
    self.sequence([0, 0, 0])
    self.sample(button=2)
    self.sample(cruise=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=1)))  # resume allowed while SCC active
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=2)))  # set/decel allowed while SCC active for curve speed
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=4)))  # cancel allowed while SCC active
    self.sample(button=4, cruise=True)  # Cruise CANCEL button must not drop MADS
    self.assertTrue(self.safety.get_controls_allowed())
    self.sample(cruise=False)  # SCC turns off, MADS remains active!
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.torque(3))
    self.assertFalse(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=1)))  # resume blocked once SCC is off
    self.assertFalse(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=2)))  # set/decel blocked once SCC is off

    # LFA button toggles MADS off and back on independently while SCC stays active
    self.sample(button=2)
    self.sample(cruise=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.sample(True, cruise=True)  # LFA press turns MADS steering off while SCC remains active
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=1)))
    self.assertFalse(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=2)))
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=4)))
    self.sequence([0, 0, 0, 1, 1, 0], cruise=True)  # LFA short tap turns MADS steering back on while SCC stays active
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=1)))
    self.assertTrue(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=2)))

  def test_missing_stale_or_invalid_rx(self):
    self.sequence([0, 1, 1, 0], skip="MDPS12")
    self.assertFalse(self.safety.get_controls_allowed())
    # 10 Hz LVR12 (100 ms intervals) stays valid across normal 100ms+ jitter, but drops > 500ms
    self.engage()
    for _ in range(5):
      self.sample(gap=110000)
    self.assertTrue(self.safety.get_controls_allowed())
    self.sequence([0] * 11, gap=50000, skip="LVR12")
    self.assertFalse(self.safety.get_controls_allowed())
    # 0x391 stale > 250ms on RX and on TX (with no intervening RX while base RX <= 500ms)
    self.engage()
    self.sequence([0] * 6, gap=50000, skip="BCM_PO_11")
    self.assertFalse(self.safety.get_controls_allowed())
    self.engage()
    self.safety.set_timer(self.now + 250001)
    self.assertFalse(self.torque(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.now += 250001
    # All RX stale > 500ms on TX
    self.engage()
    self.safety.set_timer(self.now + 500001)
    self.assertFalse(self.torque(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.now += 500001
    self.engage()
    invalid = self.msg("SCC12", ACCMode=0)
    invalid.data[7] ^= 0x10
    self.assertFalse(self._rx(invalid))
    self.assertFalse(self.torque(1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_heartbeat_faults_and_relay(self):
    self.engage()
    self.safety.safety_heartbeat(False)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.sample()
    self.assertFalse(self.safety.get_controls_allowed())
    self.engage()
    self.safety.set_timer(self.now + 2000000)
    self.safety.safety_tick()
    self.assertFalse(self.torque(1))
    self.now += 2000000
    self.sample()
    self.safety.safety_tick()
    self.engage()
    self._rx(self.msg("LKAS11"))
    self.assertFalse(self.torque(1))

  def test_lateral_only_without_scc(self):
    self.engage()
    for button in range(8):
      self.assertFalse(self._tx(self.msg("CLU11", CF_Clu_CruiseSwState=button)))
    for addr in (0x420, 0x421, 0x389, 0x38D, 0x7D0):
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(addr, 0, bytes(8))))
    self.assertTrue(self.torque(0))
    self.assertFalse(self.torque(4))  # rate limit
    self.assertTrue(self.torque(3))

  def test_torque_limit_and_driver_override(self):
    self.engage()
    for sign in (-1, 1):
      for _ in range(common.MAX_SAMPLE_VALS):
        self._rx(self.msg("MDPS12", CR_Mdps_StrColTq=0))
      self.safety.set_desired_torque_last(sign * 381)
      self.safety.set_rt_torque_last(sign * 381)
      self.assertTrue(self.torque(sign * 384))
      self.assertFalse(self.torque(sign * 385))
      for _ in range(common.MAX_SAMPLE_VALS):
        self._rx(self.msg("MDPS12", CR_Mdps_StrColTq=-sign * 250))
      self.assertFalse(self.torque(sign * 1))

  def test_wrong_bus_or_length_does_not_engage(self):
    for bus, length in ((1, 8), (0, 7), (2, 8)):
      self.sequence([0, 0, 0])
      for _ in range(2):
        self.now += 20000
        self.safety.set_timer(self.now)
        self._rx(libsafety_py.make_CANPacket(0x391, bus, b'\x10' + bytes(length - 1)))
      self.sample()
      self.assertFalse(self.safety.get_controls_allowed())

  def test_exclusive_safety_profile(self):
    for model, param in (
      (self.SAFETY_MODEL, 0),
      (self.SAFETY_MODEL, PARAM_REMAIN | 1),
      (self.SAFETY_MODEL, PARAM_PAUSE | PARAM_DISENGAGE),
      (self.SAFETY_MODEL, HyundaiSafetyFlags.K3_MADS_PAUSE.value),
      (CarParams.SafetyModel.hyundaiLegacy, PARAM_REMAIN),
    ):
      self.safety.set_safety_hooks(model, param)
      self.sequence([0, 0, 0, 1, 1, 0])
      self.assertFalse(self.safety.get_controls_allowed())
