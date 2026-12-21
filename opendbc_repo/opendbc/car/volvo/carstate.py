from opendbc.car import Bus, ButtonType, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.flexray_box import FlexRayBoxMonitor, SRC_VEHICLE, decode_forward_id
from opendbc.car.interfaces import CarStateBase
from opendbc.car.volvo.helpers import RackAcceptanceMonitor, pscm_status_supported
from opendbc.car.volvo.values import CAR, DBC, FLEXRAY_BOX_BUS, FLEXRAY_LONG_MIN_SET_SPEED, FLEXRAY_RADAR_INFO_2, VolvoC1PlatformConfig, VolvoFlags

GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType

SPEED_TO_MS = 0.003977 # Must match VOLVO_SPEED_TO_MS in opendbc/safety/modes/volvo_cma.h
STEERING_PRESSED_THRESHOLD = 2
FLEXRAY_FRAME_MAX_AGE = 25  # 250 ms without a forwarded FlexRay frame, matching VOLVO_FLEXRAY_BOX_CRUISE_MAX_AGE_US
RELAYED_MAIN = ('LCA', 'LCA_2', 'LCA_3', 'LCA_4', 'LCA_5')
RELAYED_PARTY = ('PSCM', 'PSCM_RELATED')


def frames_since_last_update(cp: CANParser, name: str) -> list[dict[str, float]]:
  values = cp.vl[name]
  all_values = cp.vl_all[name]
  count = len(all_values[next(iter(values))]) if values else 0
  return [{sig: all_values[sig][i] for sig in values} for i in range(count)]


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.is_c1 = isinstance(CAR(CP.carFingerprint).config, VolvoC1PlatformConfig)
    self.flexray_box = bool(CP.flags & VolvoFlags.FLEXRAY_BOX)
    self.flexray_long = bool(CP.flags & VolvoFlags.FLEXRAY_INJECT_DEV)
    if self.flexray_box:
      self.flexray_box_monitor = FlexRayBoxMonitor(FLEXRAY_BOX_BUS)
    self.msg_asdm = {}
    self.asdm_received = False
    self.msg_radar_info = {}
    self.radar_info_received = False
    self.msg_radar_info_2 = {}
    self.radar_info_2_received = False  # cycle % 8 == 2
    self.msg_radar_info_2_n4 = {}
    self.radar_info_2_n4_received = False  # cycle % 4 == 1
    if self.flexray_box:
      self.radar_info_2_n4_parser = CANParser(DBC[CP.carFingerprint][Bus.adas], [('RADAR_INFO_2', float('nan'))], FLEXRAY_BOX_BUS)
    self.flexray_frame_age = dict.fromkeys(("VCU_STATUS_0E", "VCU_STATUS_1C", "ASDM", "SWM", "LIGHTS", "RADAR_INFO", "RADAR_INFO_2"),
                                           FLEXRAY_FRAME_MAX_AGE)
    self.radar_info_2_n4_age = FLEXRAY_FRAME_MAX_AGE
    self.signal_lamps: tuple[bool, bool] | None = None # (left, right) turn signal lamp state
    self.gas_pressed_prev = False
    self.cruise_enabled_prev = False
    self.flexray_set_speed = 0.0  # todo tgf 12/19/26: latched at engagement, find cruise set speed on flexray bus
    self.dispatch_lca_2_msg = False
    self.msg_pscm = {}
    self.msg_lca = {}
    self.msg_lca_2 = {}
    self.msg_lca_3 = {}
    self.pilot_assist_engaged = False
    self.msg_lca_5 = {}
    self.msg_pscm_related = {}
    self.pscm_related_raw = b''
    self.msg_lca_4 = {}
    self.stock_frames: dict[str, list[dict[str, float]]] = {name: [] for name in RELAYED_MAIN + RELAYED_PARTY}
    self.lat_commanding = False
    self.rack_monitor = RackAcceptanceMonitor()
    self.c1_msg_pscm = {}
    self.c1_lka_torque = 0
    self.c1_button_states = {
      "ACCOnOffBtn": False,
      "ACCStopBtn": False,
      "ACCSetBtn": False,
      "ACCResumeBtn": False,
      "ACCMinusBtn": False,
      "TimeGapIncreaseBtn": False,
      "TimeGapDecreaseBtn": False,
    }

  def update(self, can_parsers) -> structs.CarState:
    if self.is_c1:
      return self._update_c1(can_parsers)
    return self._update_spa(can_parsers)

  def capture_radar_info_2_n4(self, can_packets) -> None:
    latest = None
    for nanos, frames in can_packets:
      for address, dat, src in frames:
        if src != FLEXRAY_BOX_BUS:
          continue
        fwd = decode_forward_id(address)
        if fwd is not None and fwd[1] == SRC_VEHICLE and fwd[2] == FLEXRAY_RADAR_INFO_2 and fwd[3] % 4 == 1:
          latest = (nanos, dat)
    if latest is not None:
      nanos, dat = latest
      self.radar_info_2_n4_parser.update([(nanos, [(FLEXRAY_RADAR_INFO_2, dat, FLEXRAY_BOX_BUS)])])
      self.msg_radar_info_2_n4 = dict(self.radar_info_2_n4_parser.vl['RADAR_INFO_2'])
      self.radar_info_2_n4_age = 0
    else:
      self.radar_info_2_n4_age = min(self.radar_info_2_n4_age + 1, FLEXRAY_FRAME_MAX_AGE)
    self.radar_info_2_n4_received = self.radar_info_2_n4_age == 0

  def _update_flexray_frame_ages(self, cp_adas: CANParser) -> dict[str, bool]:
    """Forwarded FlexRay frames have no RX check (CANParser frequency nan): track 100 Hz updates since each last arrived."""
    fresh = {}
    for name, age in self.flexray_frame_age.items():
      received = bool(cp_adas.vl_all[name][next(iter(cp_adas.vl[name]))])
      self.flexray_frame_age[name] = age = 0 if received else min(age + 1, FLEXRAY_FRAME_MAX_AGE)
      fresh[name] = age < FLEXRAY_FRAME_MAX_AGE
    return fresh

  def _update_spa(self, can_parsers):
    cp_main = can_parsers[Bus.main]
    cp_party = can_parsers[Bus.party]

    ret = structs.CarState()
    ret.vEgoRaw = cp_main.vl["SPEED"]["SPEED"] * SPEED_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw <= 0.1 # 0.1 m/s
    ret.brakePressed = cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_B"] == 1
    ret.parkingBrake = False # TODO: add parking brake
    ret.espActive = cp_main.vl["LCA_2"]["ESC_ACTUATING"] == 1 and cp_main.vl["LCA_2"]["ESC_ELIGIBLE"] == 1
    ret.steeringAngleDeg = cp_party.vl['PSCM']['PSCM_ANGLE_SENSOR']
    ret.steeringTorque = -cp_party.vl['DRIVER_INPUT']['STEERING_DRIVER_INPUT']  # Car right turn is negative, openpilot right turn is positive
    ret.steeringPressed = abs(ret.steeringTorque) > STEERING_PRESSED_THRESHOLD
    self.msg_pscm_related = cp_party.vl['PSCM_RELATED']
    rack_refusing = self.rack_monitor.update(self.lat_commanding, int(self.msg_pscm_related['LCA_ENABLED_ECHO']))
    ret.steerFaultTemporary = rack_refusing or not pscm_status_supported(self.msg_pscm_related, self.pscm_related_raw)
    self.eps_active = True  # Assume EPS is active for now

    if self.flexray_box:
      cp_adas = can_parsers[Bus.adas]
      fresh = self._update_flexray_frame_ages(cp_adas)
      present = self.flexray_box_monitor.present
      ret.gasPressed = present and fresh["VCU_STATUS_1C"] and cp_adas.vl["VCU_STATUS_1C"]["ACCEL_PEDAL"] > 1.0  # percent
      ret.cruiseState.enabled = present and fresh["VCU_STATUS_0E"] and cp_adas.vl["VCU_STATUS_0E"]["CRUISE_ENABLED"] == 1
      # todo tgf 12/10/26: copy-forward source for dev injection
      self.msg_asdm = dict(cp_adas.vl["ASDM"]) if fresh["ASDM"] else {}
      self.asdm_received = self.flexray_frame_age["ASDM"] == 0
      self.msg_radar_info = dict(cp_adas.vl["RADAR_INFO"]) if fresh["RADAR_INFO"] else {}
      self.radar_info_received = self.flexray_frame_age["RADAR_INFO"] == 0
      self.msg_radar_info_2 = dict(cp_adas.vl["RADAR_INFO_2"]) if fresh["RADAR_INFO_2"] else {}
      self.radar_info_2_received = self.flexray_frame_age["RADAR_INFO_2"] == 0
      blinkers_valid = present and fresh["SWM"]
      ret.leftBlinker = blinkers_valid and cp_adas.vl["SWM"]["LEFT_SIGNAL_ACTIVE"] == 1
      ret.rightBlinker = blinkers_valid and cp_adas.vl["SWM"]["RIGHT_SIGNAL_ACTIVE"] == 1
      lights = cp_adas.vl["LIGHTS"]
      self.signal_lamps = ((bool(lights["LEFT_SIGNAL_LAMP"] == 1), bool(lights["RIGHT_SIGNAL_LAMP"] == 1))
                           if present and fresh["LIGHTS"] else None)
    else:
      ret.gasPressed = can_parsers[Bus.pt].vl["ECM_1"]["ACCELERATOR_PEDAL_POS"] > 1.0  # percent
      ret.cruiseState.enabled = can_parsers[Bus.pt].vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_SPA_ENABLED"] == 1 # inverted (0 = cruise on, 1 = cruise off)

    self.gas_pressed_prev = ret.gasPressed
    ret.cruiseState.available = True  # TODO: Determine actual availability
    # todo tgf 12/19/26: the spa set speed isn't decoded, latch the speed cruise engaged at
    if ret.cruiseState.enabled and not self.cruise_enabled_prev:
      self.flexray_set_speed = max(ret.vEgo, FLEXRAY_LONG_MIN_SET_SPEED)
    self.cruise_enabled_prev = ret.cruiseState.enabled
    ret.cruiseState.speed = self.flexray_set_speed if self.flexray_long else 0
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.standstill = ret.standstill # TODO: Find cruise control standstill signal

    gearPosition = cp_main.vl['GEAR_POSITION']['GEAR_POSITION']
    if gearPosition == 0:
      ret.gearShifter = GearShifter.park
    elif gearPosition == 1:
      ret.gearShifter = GearShifter.reverse
    elif gearPosition == 2:
      ret.gearShifter = GearShifter.neutral
    elif gearPosition == 3:
      ret.gearShifter = GearShifter.drive
    elif gearPosition == 4: # B mode
      ret.gearShifter = GearShifter.drive

    ret.doorOpen = False # TODO: add door open
    ret.seatbeltUnlatched = False # TODO: add seatbelt unlatched

    # Store entire message dictionaries
    self.msg_pscm = cp_party.vl['PSCM']
    self.msg_lca = cp_main.vl['LCA']
    self.msg_lca_2 = cp_main.vl['LCA_2']
    self.msg_lca_3 = cp_main.vl['LCA_3']
    self.msg_lca_4 = cp_main.vl['LCA_4']
    self.msg_lca_5 = cp_main.vl['LCA_5']
    self.stock_frames = {name: frames_since_last_update(cp_main, name) for name in RELAYED_MAIN}
    self.stock_frames.update({name: frames_since_last_update(cp_party, name) for name in RELAYED_PARTY})

    self.pilot_assist_engaged = cp_main.vl['LCA_2']['PILOT_ASSIST_ENGAGED'] == 1

    return ret

  def _update_c1(self, can_parsers):
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    ret.vEgoRaw = cp.vl["VehicleSpeed1"]["VehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw < 0.1

    ret.steeringAngleDeg = cp.vl["PSCM1"]["SteeringAngleServo"]
    ret.steeringTorque = cp.vl["PSCM1"]["LKATorque"]
    ret.steeringPressed = False

    ret.gasPressed = cp.vl["PedalandBrake"]["AccPedal"] > 5.0
    ret.brakePressed = bool(cp.vl["PedalandBrake"]["BrakePedalActive2"] or
                            cp.vl["PedalandBrake"]["BrakePedalActive"])

    ret.gearShifter = {
      0: GearShifter.park,
      1: GearShifter.reverse,
      2: GearShifter.neutral,
      3: GearShifter.drive,
    }.get(int(cp.vl["TCM0"]["GearShifter"]), GearShifter.unknown)

    ret.cruiseState.available = bool(cp_cam.vl["FSM0"]["ACCStatusOnOff"])
    ret.cruiseState.enabled = bool(cp_cam.vl["FSM0"]["ACCStatusActive"])
    ret.cruiseState.speed = cp.vl["ACC"]["SpeedTargetACC"] * CV.KPH_TO_MS
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.standstill = ret.standstill

    turn_signal = int(cp.vl["MiscCarInfo"]["TurnSignal"])
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(
      50, turn_signal == 1, turn_signal == 3)
    ret.doorOpen = False
    ret.seatbeltUnlatched = False

    button_types = {
      "ACCOnOffBtn": ButtonType.mainCruise,
      "ACCStopBtn": ButtonType.cancel,
      "ACCSetBtn": ButtonType.setCruise,
      "ACCResumeBtn": ButtonType.resumeCruise,
      "ACCMinusBtn": ButtonType.decelCruise,
      "TimeGapIncreaseBtn": ButtonType.gapAdjustCruise,
      "TimeGapDecreaseBtn": ButtonType.gapAdjustCruise,
    }
    button_events = []
    for signal, button_type in button_types.items():
      pressed = bool(cp.vl["CCButtons"][signal])
      button_events.extend(create_button_events(pressed, self.c1_button_states[signal], {True: button_type}))
      self.c1_button_states[signal] = pressed
    ret.buttonEvents = button_events

    self.c1_msg_pscm = cp.vl["PSCM1"]
    self.c1_lka_torque = int(cp.vl["PSCM1"]["LKATorque"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    if isinstance(CAR(CP.carFingerprint).config, VolvoC1PlatformConfig):
      return {
        Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [
          ("VehicleSpeed1", 50),
          ("CCButtons", 100),
          ("PSCM1", 50),
          ("PedalandBrake", 100),
          ("TCM0", 10),
          ("ACC", 17),
          ("MiscCarInfo", 25),
        ], 0),
        Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.cam], [
          ("FSM0", 100),
          ("FSM1", 50),
        ], 2),
      }

    parsers = {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.main], [
        ("SPEED", 50), ("GEAR_POSITION", 40), ("LCA", 100), ("LCA_2", 50),
        ("LCA_3", 67), ("LCA_4", 29), ("LCA_5", 50),
      ], 0),
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [
        ("PSCM", 100), ("DRIVER_INPUT", 100), ("PSCM_RELATED", 100),
      ], 2),
    }
    if CP.flags & VolvoFlags.FLEXRAY_BOX:
      parsers[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.adas], [
        ("VCU_STATUS_0E", float('nan')), ("VCU_STATUS_1C", float('nan')), ("ASDM", float('nan')), ("SWM", float('nan')),
        ("LIGHTS", float('nan')), ("RADAR_INFO", float('nan')), ("RADAR_INFO_2", float('nan')),
      ], FLEXRAY_BOX_BUS)
    else:
      parsers[Bus.pt] = CANParser(DBC[CP.carFingerprint][Bus.pt], [
        ("ECM_1", 100), ("BUS1_CRUISE_CONTROL", 5),
      ], 1)
    return parsers
