#!/usr/bin/env python3
"""Offline K3 MADS study. Compare requested lateral assistance to Panda's decisions across brake modes.

This program has no device, socket, CAN send or log writer. Steering effort is computed
from logged perception and motion, so it cannot predict a changed vehicle trajectory.
"""
import argparse
import json
import math
from collections import Counter
from pathlib import Path

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.k3 import MadsBrakeMode, k3_mads_safety_param, supports_k3_lfa
from opendbc.car.hyundai.values import CAR
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.selfdrive.car.k3_lfa import LfaSwitch
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from tools.car_porting.k3_log import events

BRAKE_MODES = {
  "remain": MadsBrakeMode.REMAIN_ACTIVE,
  "pause": MadsBrakeMode.PAUSE,
  "disengage": MadsBrakeMode.DISENGAGE,
}


def identify(rlog, firmware_log, brake_mode: MadsBrakeMode = MadsBrakeMode.REMAIN_ACTIVE):
  saved = next((msg.carParams for key, msg in events(firmware_log) if key == 'carParams' and len(msg.carParams.carFw)), None)
  if saved is None:
    raise ValueError("A log with the K3's firmware responses is required")
  exact, cars = match_fw_to_car(saved.carFw, saved.carVin)
  if not exact or cars != {CAR.KIA_FORTE}:
    raise ValueError("Firmware did not identify exactly one KIA_FORTE")
  fp = gen_empty_fingerprint()
  for key, msg in events(rlog):
    if key == 'can':
      for p in msg.can:
        if p.src in (0, 1, 2):
          fp[p.src][p.address] = len(p.dat)
  cp = CarInterface.get_params(CAR.KIA_FORTE, fp, list(saved.carFw), False, True, False)
  cp.fingerprintSource = 'fw'
  cp.carFw = saved.carFw
  if not supports_k3_lfa(cp):
    raise ValueError("Missing K3 VN firmware or CAN messages")
  cp.safetyConfigs[0].safetyParam = k3_mads_safety_param(brake_mode)
  return cp.as_reader()


def replay(rlog, firmware_log, taps, brake_mode: MadsBrakeMode = MadsBrakeMode.REMAIN_ACTIVE):
  cp = identify(rlog, firmware_log, brake_mode)
  ci = CarInterface(cp)
  controller = LatControlTorque(cp, ci, DT_CTRL)
  vm = VehicleModel(cp)
  switch = LfaSwitch(brake_mode)
  safety = libsafety_py.libsafety
  safety.set_safety_hooks(structs.CarParams.SafetyModel.hyundai, cp.safetyConfigs[0].safetyParam)
  safety.init_tests()
  start = None
  model = params = None
  delay = cp.steerActuatorDelay
  curvature = 0.
  limited = False
  counters = Counter()
  transitions = []
  previous = (False, False, False, False)
  for key, event in events(rlog):
    if key == "modelV2":
      model = event.modelV2 if event.valid else None
    elif key == "vehicleParameters":
      params = event.vehicleParameters if event.valid else None
    elif key == "lateralDelay" and event.valid:
      delay = event.lateralDelay.lateralDelay
    if key != "can":
      continue

    if start is None:
      start = event.logMonoTime
    t = (event.logMonoTime - start) * 1e-9
    safety.set_timer(round(t * 1e6) & 0xffffffff)
    packets = []
    for p in event.can:
      if p.src not in (0, 1, 2):
        continue
      data = p.dat
      if p.src == 0 and p.address == 0x391 and len(data) == 8:
        if data[0] & 16:
          counters["recorded_button_samples"] += 1
        if any(when <= t < when + 0.15 for when in taps):
          data = bytes([data[0] | 16]) + data[1:]
      packets.append((p.address, data, p.src))
      if not safety.safety_rx_hook(libsafety_py.make_CANPacket(p.address, p.src, data)):
        counters["invalid_rx"] += 1

    cs = ci.update([(event.logMonoTime, packets)])
    frame = counters["frames"]
    counters["frames"] += 1
    request = switch.update(cs, frame)
    paused = request and brake_mode == MadsBrakeMode.PAUSE and cs.brakePressed
    lat_active = request and not paused
    allowed = safety.get_controls_allowed()
    if frame % 100 == 99:
      safety.safety_tick()
      safety.safety_heartbeat(request and (allowed or paused))
      safety.safety_heartbeat_check()
      allowed = safety.get_controls_allowed()
    status = (request, paused, cs.brakePressed, allowed)
    if status != previous:
      transitions.append({"t": round(t, 3), "requested": request, "paused": paused, "brake": cs.brakePressed, "panda": allowed})
      previous = status
    if model is None or params is None or not cs.canValid:
      continue

    vm.update_params(max(params.stiffnessFactor, 0.1), max(params.steerRatio, 0.1))
    measured = -vm.calc_curvature(math.radians(cs.steeringAngleDeg - params.angleOffsetDeg), cs.vEgo, params.roll)
    target = model.action.desiredCurvature if lat_active else measured
    curvature, clipped = clip_curvature(cs.vEgo, curvature, target, params.roll)
    if not lat_active:
      controller.reset()
    torque, _, _ = controller.update(lat_active, cs, vm, params, limited, curvature, clipped, delay)
    cc = structs.CarControl(enabled=request, latActive=lat_active, longActive=False)
    cc.actuators.torque = float(torque)
    applied, messages = ci.apply(cc.as_reader(), event.logMonoTime)
    limited = abs(applied.torque - torque) > 0.01
    for addr, data, bus in messages:
      if addr not in (0x340, 0x485) or bus != 0:
        raise ValueError("Unexpected output for a steering-only replay")
      accepted = safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))
      if addr == 0x340 and request:
        counters["requested"] += 1
        if cs.brakePressed:
          counters["braking"] += 1
        if applied.torqueOutputCan:
          counters["nonzero"] += 1
          if accepted:
            counters["accepted_nonzero"] += 1
          if cs.brakePressed:
            counters["braking_nonzero"] += 1
            if accepted and brake_mode != MadsBrakeMode.REMAIN_ACTIVE:
              raise AssertionError("Panda accepted nonzero steering under braking outside Remain Active mode")
  return {"brake_mode": brake_mode.name, "synthetic_taps_s": taps, "counts": dict(counters), "transitions": transitions}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path)
  parser.add_argument("--firmware-log", type=Path, help="Local log from the same K3 if rlog lacks firmware")
  parser.add_argument("--taps", type=float, nargs="*", default=[], help="Add 150 ms LFA presses at these times in seconds")
  parser.add_argument("--brake-mode", choices=tuple(BRAKE_MODES), default="remain", help="MADS brake handling mode")
  args = parser.parse_args()
  print(json.dumps(replay(args.rlog, args.firmware_log or args.rlog, args.taps, BRAKE_MODES[args.brake_mode]), indent=2))
