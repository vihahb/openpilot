import time
from enum import IntEnum

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu


class MadsBrakeMode(IntEnum):
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


class CurveMarginMode(IntEnum):
  OFF = 0
  NORMAL = 1
  STRONG = 2


class SteerMaxMode(IntEnum):
  STOCK = 0
  MEDIUM = 1
  STRONG = 2


class SccCurveMode(IntEnum):
  OFF = 0
  COMFORT = 1
  SPORT = 2


class K3LongMode(IntEnum):
  AI_E2E = 0
  CLASSIC_ACC = 1


K3_BASE_STEER_MAX = 255
K3_STEER_MAX_LOOKUP: dict[SteerMaxMode, int] = {
  SteerMaxMode.STOCK: 255,
  SteerMaxMode.MEDIUM: 300,
  SteerMaxMode.STRONG: 360,
}


K3_MADS_SAFETY_PARAMS: dict[MadsBrakeMode, int] = {
  MadsBrakeMode.REMAIN_ACTIVE: int(HyundaiSafetyFlags.K3_LFA),
  MadsBrakeMode.PAUSE: int(HyundaiSafetyFlags.K3_LFA | HyundaiSafetyFlags.K3_MADS_PAUSE),
  MadsBrakeMode.DISENGAGE: int(HyundaiSafetyFlags.K3_LFA | HyundaiSafetyFlags.K3_MADS_DISENGAGE),
}
K3_MADS_PARAM_TO_MODE: dict[int, MadsBrakeMode] = {param: mode for mode, param in K3_MADS_SAFETY_PARAMS.items()}

# KIA_FORTE also covers cars with different switches, steering racks and cameras.
K3_VN_FW = {
  (Ecu.eps, 0x7d4): b'\xf1\x00BD  MDPS C 1.00 1.02 56310M6610\x00 4BPDC102',
  (Ecu.fwdCamera, 0x7c4): b'\xf1\x00BDP LKAS AT KOR LHD 1.00 1.05 99211-M6500 744',
  (Ecu.fwdRadar, 0x7d0): b'\xf1\x00BDPE_SCC F-CUPC     1.01 1.04 99110-M6500' + b'\x00' * 9,
}


def matches_k3_vn(fingerprint, car_fw, allow_muted_radar: bool = False) -> bool:
  # Check bus and DLC, including the LFA button, selector, cruise and camera messages.
  required_bus0 = {0x391: 8, 0x367: 8, 0x4f1: 4} if allow_muted_radar else {0x391: 8, 0x367: 8, 0x421: 8, 0x4f1: 4}
  required = {0: required_bus0, 2: {0x340: 8, 0x485: 4}}
  for bus, frames in required.items():
    if not isinstance(fingerprint[bus], dict) or not frames.items() <= fingerprint[bus].items():
      return False
  if allow_muted_radar and 0x421 in fingerprint[0] and fingerprint[0][0x421] != 8:
    return False
  return matches_k3_vn_firmware(car_fw)


def matches_k3_vn_firmware(car_fw) -> bool:
  matches = {(fw.ecu.raw, fw.address, fw.fwVersion) for fw in car_fw
             if fw.brand == "hyundai" and not fw.logging and fw.bus == 0 and fw.subAddress == 0 and (fw.ecu.raw, fw.address) in K3_VN_FW}
  return matches == {(ecu, addr, version) for (ecu, addr), version in K3_VN_FW.items()}


def k3_mads_safety_param(mode: int | MadsBrakeMode = MadsBrakeMode.REMAIN_ACTIVE) -> int:
  return K3_MADS_SAFETY_PARAMS[MadsBrakeMode(mode)]


def k3_mads_brake_mode(CP: CarParams) -> MadsBrakeMode:
  if len(CP.safetyConfigs) == 1:
    return K3_MADS_PARAM_TO_MODE.get(CP.safetyConfigs[0].safetyParam, MadsBrakeMode.DISENGAGE)
  return MadsBrakeMode.DISENGAGE


def is_k3_vn(CP: CarParams) -> bool:
  return (CP.brand == "hyundai" and CP.carFingerprint == CAR.KIA_FORTE and bool(CP.flags & HyundaiFlags.K3_LFA_AVAILABLE)
          and CP.fingerprintSource == CarParams.FingerprintSource.fw and not CP.fuzzyFingerprint)


def supports_k3_lfa(CP: CarParams) -> bool:
  return (is_k3_vn(CP)
          and CP.pcmCruise and not CP.openpilotLongitudinalControl and not CP.dashcamOnly and not CP.passive
          and CP.alternativeExperience == 0 and len(CP.safetyConfigs) == 1
          and CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.hyundai
          and CP.safetyConfigs[0].safetyParam in (0, *K3_MADS_PARAM_TO_MODE))


def is_k3_lfa(CP: CarParams) -> bool:
  return supports_k3_lfa(CP) and CP.safetyConfigs[0].safetyParam in K3_MADS_PARAM_TO_MODE


K3_RADAR_UDS_ADDR = 0x7D0
K3_RADAR_SCC_ADDRS = (0x420, 0x421)
K3_RADAR_EXT_DIAG_MSG = b"\x02\x10\x03\x00\x00\x00\x00\x00"
K3_RADAR_ENABLE_RX_TX_MSG = b"\x03\x28\x80\x01\x00\x00\x00\x00"
K3_RADAR_DEFAULT_SESSION_MSG = b"\x02\x10\x01\x00\x00\x00\x00\x00"


def make_k3_radar_wakeup_msgs(bus: int = 0) -> list[CanData]:
  return [
    CanData(K3_RADAR_UDS_ADDR, K3_RADAR_ENABLE_RX_TX_MSG, bus),
    CanData(K3_RADAR_UDS_ADDR, K3_RADAR_DEFAULT_SESSION_MSG, bus),
  ]


def wakeup_k3_radar(can_send, bus: int = 0, delay_s: float = 0.02, include_ext_session: bool = False) -> None:
  steps = [K3_RADAR_ENABLE_RX_TX_MSG, K3_RADAR_DEFAULT_SESSION_MSG]
  if include_ext_session:
    steps.insert(0, K3_RADAR_EXT_DIAG_MSG)
  for idx, payload in enumerate(steps):
    if idx > 0 and delay_s > 0:
      time.sleep(delay_s)
    can_send([CanData(K3_RADAR_UDS_ADDR, payload, bus)])
