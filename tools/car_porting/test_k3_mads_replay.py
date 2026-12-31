import tempfile
import unittest
from pathlib import Path

import zstandard

from opendbc.car import structs
from opendbc.car.hyundai.k3 import K3_VN_FW, MadsBrakeMode
from openpilot.cereal import log
from openpilot.selfdrive.car.k3_lfa import LfaSwitch
from tools.car_porting.k3_log import inspect_lfa_button
from tools.car_porting.k3_mads_replay import (MAX_SKEW_NS, SUNNY_REVISION, BrakeMode, ButtonStudy, brake_measurements,
                                             compare_buttons, nearest, read_segment)


class TestButtonStudy(unittest.TestCase):
  def setUp(self):
    self.cs = structs.CarState(gearShifter='drive', canValid=True, vEgo=15.)

  def enabled_study(self, mode):
    study = ButtonStudy(mode)
    self.assertFalse(study.sample(self.cs, 0, [True]))
    self.assertTrue(study.sample(self.cs, 10, [False]))
    return study

  def test_brake_modes_and_release(self):
    for mode in BrakeMode:
      study = self.enabled_study(mode)
      self.cs.brakePressed = True
      for frame in (20, 30, 40):
        self.assertEqual(study.sample(self.cs, frame, []), mode == BrakeMode.REMAIN_ACTIVE)
      self.cs.brakePressed = False
      self.assertEqual(study.sample(self.cs, 50, []), mode != BrakeMode.DISENGAGE)

  def test_second_press_while_braking_does_not_rearm(self):
    for mode in BrakeMode:
      study = self.enabled_study(mode)
      self.cs.brakePressed = True
      self.assertFalse(study.sample(self.cs, 20, [True]))
      self.assertFalse(study.sample(self.cs, 30, [False]))
      self.cs.brakePressed = False
      self.assertFalse(study.sample(self.cs, 40, []))

  def test_cannot_start_on_brake(self):
    self.cs.brakePressed = True
    for mode in BrakeMode:
      study = ButtonStudy(mode)
      self.assertFalse(study.sample(self.cs, 0, [True]))
      self.assertFalse(study.sample(self.cs, 10, [False]))
      self.assertFalse(study.button.requested)

  def test_cruise_alone_never_starts_button_only_study(self):
    study = ButtonStudy(BrakeMode.REMAIN_ACTIVE)
    for i, cruise in enumerate((False, True, False, True, False)):
      self.cs.cruiseState.available = self.cs.cruiseState.enabled = cruise
      self.assertFalse(study.sample(self.cs, i, []))
    study = self.enabled_study(BrakeMode.REMAIN_ACTIVE)
    self.cs.cruiseState.enabled = True
    self.assertTrue(study.sample(self.cs, 20, []))
    self.cs.cruiseState.enabled = False
    self.cs.brakePressed = True
    self.assertTrue(study.sample(self.cs, 30, []))

  def test_real_switch_mads_modes_and_scc_coordination(self):
    for mode in MadsBrakeMode:
      cs = structs.CarState(gearShifter='drive', canValid=True, vEgo=15.)
      switch = LfaSwitch(mode)
      for frame, pressed in ((0, True), (10, False)):
        cs.buttonEvents = [{'type': 'lkas', 'pressed': pressed}]
        switch.update(cs, frame)
      self.assertTrue(switch.requested)
      # Valid SCC engagement and Cruise CANCEL keep MADS active
      cs.buttonEvents = []
      cs.cruiseState.enabled = True
      self.assertTrue(switch.update(cs, 20))
      cs.buttonEvents = [{'type': 'cancel', 'pressed': True}]
      self.assertTrue(switch.update(cs, 25))
      cs.buttonEvents = []
      cs.cruiseState.enabled = False
      self.assertTrue(switch.update(cs, 30))
      # Braking keeps request in REMAIN_ACTIVE and PAUSE, clears in DISENGAGE
      cs.brakePressed = True
      self.assertEqual(switch.update(cs, 40), mode != MadsBrakeMode.DISENGAGE)
      cs.brakePressed = False
      self.assertEqual(switch.update(cs, 50), mode != MadsBrakeMode.DISENGAGE)

    # Uncommanded SCC rising edge (blockPcmEnable=True) resets MADS request
    cs = structs.CarState(gearShifter='drive', canValid=True, vEgo=15., blockPcmEnable=True)
    switch = LfaSwitch(MadsBrakeMode.REMAIN_ACTIVE)
    for frame, pressed in ((0, True), (10, False)):
      cs.buttonEvents = [{'type': 'lkas', 'pressed': pressed}]
      switch.update(cs, frame)
    self.assertTrue(switch.requested)
    cs.buttonEvents = []
    cs.cruiseState.enabled = True
    self.assertFalse(switch.update(cs, 20))

  def test_fault_or_standstill_ends_study_while_cruise_cancel_keeps_mads(self):
    for field, value in (('canValid', False), ('steerFaultTemporary', True), ('stockAeb', True), ('standstill', True)):
      cs = self.cs.as_reader().as_builder()
      study = self.enabled_study(BrakeMode.REMAIN_ACTIVE)
      cs.brakePressed = True
      setattr(cs, field, value)
      self.assertFalse(study.sample(cs, 20, []))
      self.assertFalse(study.sample(self.cs, 30, []))
    # Cruise cancel button must not terminate MADS lateral request
    cs = self.cs.as_reader().as_builder()
    study = self.enabled_study(BrakeMode.REMAIN_ACTIVE)
    cs.buttonEvents = [{'type': 'cancel', 'pressed': True}]
    self.assertTrue(study.sample(cs, 20, []))


class TestLog(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.path = Path(tmp.name) / 'segment.zst'
    firmware = [{'brand': 'hyundai', 'ecu': ecu, 'address': address, 'fwVersion': fw} for (ecu, address), fw in K3_VN_FW.items()]
    params = [{'key': 'Mads', 'value': b'1'}, {'key': 'MadsSteeringMode', 'value': b'0'}]
    self.init = log.Event.new_message(initData={'gitCommit': SUNNY_REVISION, 'params': {'entries': params}})
    self.cp = log.Event.new_message(carParams={'carFw': firmware, 'brand': 'hyundai', 'carFingerprint': 'KIA_FORTE', 'pcmCruise': True})
    self.states = [log.Event.new_message(logMonoTime=i * 100_000_000, carState={'gearShifter': 'drive', 'canValid': True, 'vEgo': 15.,
                                                                                  'brakePressed': i in (2, 3, 4)}) for i in range(6)]
    self.control = log.Event.new_message(logMonoTime=200_000_000, carControl={'latActive': True})
    self.output = log.Event.new_message(logMonoTime=200_000_000, carOutput={'actuatorsOutput': {'torqueOutputCan': 12}})
    self.panda = log.Event.new_message(logMonoTime=200_000_000, pandaStates=[{'safetyModel': 'hyundai', 'controlsAllowedRESERVED1': True,
                                                                               'faultStatus': 'faultTemp', 'faults': ['interruptRateCan2']}])

  def segment(self):
    messages = [self.init, self.cp, *self.states, self.control, self.output, self.panda]
    self.path.write_bytes(zstandard.ZstdCompressor().compress(b''.join(m.to_bytes() for m in messages)))
    return read_segment(self.path)

  def test_taps_do_not_change_measured_permissions_or_outputs(self):
    streams = self.segment()
    before = brake_measurements(streams)
    self.assertEqual(before['brake_samples'], 3)
    self.assertEqual(before['unpaired'], 2)
    self.assertEqual(before['lateral_only'], 1)
    self.assertEqual(before['nonzero_output'], 1)
    self.assertEqual(before['faults'], {'interruptRateCan2': 1})
    self.assertEqual(compare_buttons(streams, [])['transitions'], [])
    diag = compare_buttons(streams, [0., .3])
    self.assertEqual(diag['requested_brake_samples'], {'REMAIN_ACTIVE': 1, 'PAUSE': 0, 'DISENGAGE': 0})
    self.assertEqual(diag['transitions'][-1], {'t_s': .3, 'brake': True, 'requesting': []})
    self.assertEqual(before, brake_measurements(streams))

  def test_schema_and_firmware_required(self):
    self.init.initData.gitCommit = 'unknown'
    with self.assertRaisesRegex(ValueError, 'schema'):
      self.segment()

  def test_wrong_brake_mode(self):
    self.init.initData.params.entries[1].value = b'2'
    with self.assertRaisesRegex(ValueError, 'Remain Active'):
      self.segment()

  def test_wrong_firmware(self):
    self.cp.carParams.carFw[1].fwVersion = b'other'
    with self.assertRaisesRegex(ValueError, 'firmware'):
      self.segment()

  def test_no_assumption_from_global_permission_or_lateral_activity(self):
    self.panda.pandaStates[0].controlsAllowedRESERVED1 = False
    self.panda.pandaStates[0].controlsAllowed = True
    self.assertEqual(brake_measurements(self.segment())['lateral_only'], 0)

  def test_invalid_nearest_is_not_ignored(self):
    self.states[1].valid = False
    self.assertIsNone(nearest(self.states, 60_000_000))
    self.assertIsNone(nearest([], 0))
    self.assertIsNone(nearest(self.states, self.states[-1].logMonoTime + MAX_SKEW_NS + 1))

  def test_gaps_and_invalid_samples_clear_request(self):
    streams = self.segment()
    for remove in (False, True):
      if remove:
        del streams['carState'][2:4]
      else:
        streams['carState'][2] = log.Event.new_message(logMonoTime=200_000_000, valid=False, carState={})
      self.assertEqual(compare_buttons(streams, [0.])['requested_brake_samples']['REMAIN_ACTIVE'], 0)

  def test_reject_out_of_range_or_overlapping_taps(self):
    streams = self.segment()
    for taps in ([float('nan')], [-.1], [.5], [0., .1]):
      with self.assertRaises(ValueError):
        compare_buttons(streams, taps)


class TestButtonLog(unittest.TestCase):
  @staticmethod
  def event(ms, down, bus=0, length=8, valid=True):
    packet = {'address': 0x391, 'src': bus, 'dat': bytes([16 if down else 0]) + bytes(length - 1)}
    return 'can', log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid, can=[packet])

  def test_complete_and_incomplete_pulses(self):
    levels = [1, 0, 0, 1, 1, 1, 0, 0, 1]
    report = inspect_lfa_button(self.event(i * 20, level) for i, level in enumerate(levels))
    self.assertEqual(report['complete_pulses'], [{'press_s': .06, 'held_ms': 60., 'high_frames': 3}])
    self.assertEqual(report['high_frames'], 5)

  def test_no_inferred_pulse_through_gap_or_invalid_data(self):
    for edge in (self.event(200, 1), self.event(20, 1, bus=2), self.event(20, 1, length=7), self.event(20, 1, valid=False)):
      self.assertFalse(inspect_lfa_button([self.event(0, 0), edge, self.event(40, 0)])['complete_pulses'])

  def test_invalid_sample_during_hold(self):
    stream = [self.event(0, 0), self.event(20, 1), self.event(40, 1, valid=False), self.event(60, 0)]
    self.assertFalse(inspect_lfa_button(stream)['complete_pulses'])
