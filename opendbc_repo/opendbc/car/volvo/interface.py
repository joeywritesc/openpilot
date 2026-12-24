from opendbc.car import Bus, structs, get_safety_config
from opendbc.car.flexray_box import CANID_HEARTBEAT, HEARTBEAT_LEN, route_forwarded
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.radar_interface import RadarInterface
from opendbc.car.volvo.values import (CAR, DBC, FLEXRAY_BOX_BUS, FLEXRAY_BOX_CONFIG, VolvoC1PlatformConfig, VolvoEUCDPlatformConfig, VolvoFlags,
                                      VolvoSafetyFlags)

TransmissionType = structs.CarParams.TransmissionType

SAFETY_VOLVO = structs.CarParams.SafetyModel.volvo

PSCM_RELATED_ADDR = 0x17
PSCM_RELATED_BUS = 2  # Bus.party


def flexray_box_present(fingerprint) -> bool:
  return fingerprint.get(FLEXRAY_BOX_BUS, {}).get(CANID_HEARTBEAT) == HEARTBEAT_LEN


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface  # Delphi ESR 2.5 on the V60; the others have no radar DBC

  def __init__(self, CP):
    self.is_eucd = isinstance(CAR(CP.carFingerprint).config, VolvoEUCDPlatformConfig)
    if self.is_eucd:
      from opendbc.car.volvo.eucd_carstate import CarStateEUCD
      from opendbc.car.volvo.eucd_carcontroller import CarControllerEUCD
      self.CarState = CarStateEUCD
      self.CarController = CarControllerEUCD
    super().__init__(CP)
    self.flexray_box = bool(CP.flags & VolvoFlags.FLEXRAY_BOX)

  def update(self, can_packets):
    # CANParser only exposes decoded signals; PSCM_RELATED status validation also
    # needs the raw bytes (checksums and length), so keep the newest frame for CarState.
    can_packets = list(can_packets)
    if not self.is_eucd and not self.CS.is_c1:
      for _, frames in can_packets:
        for address, data, bus in frames:
          if address == PSCM_RELATED_ADDR and bus == PSCM_RELATED_BUS:
            self.CS.pscm_related_raw = bytes(data)
    if self.flexray_box:
      self.CS.flexray_box_monitor.update(can_packets) # raw link with heartbeat and CMD_ACKs
      self.CS.capture_radar_info_2_n4(can_packets) # before route_forwarded merges both of frame 32's phases
      can_packets = route_forwarded(can_packets, FLEXRAY_BOX_CONFIG) # forwarded FlexRay frames only
    return super().update(can_packets)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'volvo'
    platform = CAR(candidate).config
    c1 = isinstance(platform, VolvoC1PlatformConfig)
    eucd = isinstance(platform, VolvoEUCDPlatformConfig)
    flexray_box = not (c1 or eucd) and flexray_box_present(fingerprint)
    safety_param = VolvoSafetyFlags.C1.value if c1 else VolvoSafetyFlags.EUCD.value if eucd else 0
    if flexray_box:
      ret.flags |= VolvoFlags.FLEXRAY_BOX.value
      safety_param = VolvoSafetyFlags.FLEXRAY_BOX.value
    ret.safetyConfigs = [get_safety_config(SAFETY_VOLVO, safety_param)]
    ret.dashcamOnly = False
    ret.steerActuatorDelay = 0.2 if (c1 or eucd) else 0.3
    ret.steerLimitTimer = 0.8 if eucd else 0.1
    ret.steerAtStandstill = not c1
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.radarUnavailable = Bus.radar not in DBC[candidate]
    ret.alphaLongitudinalAvailable = eucd or (flexray_box and not FLEXRAY_BOX_CONFIG.record_all)
    if flexray_box and alpha_long and not FLEXRAY_BOX_CONFIG.record_all:
      ret.flags |= VolvoFlags.FLEXRAY_INJECT_DEV.value
      ret.openpilotLongitudinalControl = True
      ret.longitudinalActuatorDelay = 0.5
    if eucd:
      # OP long: stock ACC engages and owns the set speed; OP replaces FSM3
      ret.openpilotLongitudinalControl = alpha_long
      if ret.openpilotLongitudinalControl:
        ret.longitudinalActuatorDelay = 0.5  # FSM3 accel to aEgo delay
        # Integral-only accel loop, the car brakes short of OP's request
        ret.longitudinalTuning.kiBP = [0.]
        ret.longitudinalTuning.kiV = [0.2]
    ret.pcmCruise = True
    if c1:
      ret.transmissionType = TransmissionType.automatic
    return ret
