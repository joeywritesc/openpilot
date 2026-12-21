from opendbc.car.volvo.helpers import (ASDM_COUNTER_MOD, asdm_tail_checksum_delta, checksum_2_lca_2_message,
                                       checksum_1_pscm_related_message, checksum_lca_5_message)

## C1
def create_c1_pscm_message(packer, msg_pscm: dict):
  values = {
    "LKATorque": 0,
    "SteeringAngleServo": msg_pscm["SteeringAngleServo"],
    "byte0": msg_pscm["byte0"],
    "byte3": msg_pscm["byte3"],
    "byte4": msg_pscm["byte4"],
    "byte7": msg_pscm["byte7"],
    "LKAActive": int(msg_pscm["LKAActive"]) & 0xD,
  }
  return packer.make_can_msg("PSCM1", 2, values)

def create_c1_checksum(data: bytes) -> int:
  angle_raw = ((data[4] & 0x3F) << 8) | data[5]
  direction = data[7] & 0x3
  checksum_sum = (data[3] + direction + angle_raw + (angle_raw >> 8)) & 0xFF
  return checksum_sum ^ 0xFF

def create_c1_steering_control(packer, apply_angle: float, lat_active: bool):
  values = {
    "SET_X_E3": 0xE3,
    "SET_X_B4": 0xB4,
    "SET_X_08": 0x08,
    "TrqLim": 0,
    "LKAAngleReq": apply_angle,
    "LKASteerDirection": 3 if lat_active else 0,
    "SET_X_25": 0x25,
    "SET_X_02": 0x02,
  }
  data = packer.make_can_msg("FSM1", 0, values)[1]
  values["Checksum"] = create_c1_checksum(data)
  return packer.make_can_msg("FSM1", 0, values)

def create_c1_cancel(packer):
  return packer.make_can_msg("CCButtons", 0, {"ACCStopBtn": 1})


## CMA/SPA
def create_lca_message(packer, msg_lca: dict, authority_pos: float, authority_neg: float):
  """LCA (0x58) - enable bits plus the torque-authority envelope"""
  values = msg_lca | {
    'NEW_SIGNAL_1': 3,
    'LCA_ENABLE_INV': 0,
    'LKA_INACTIVE': 7, # suppress LKA
    'LANE_KEEP_ACTIVE_INV': 3,
    'RIGHT_TORQUE_AUTHORITY': round(authority_pos),
    'LEFT_TORQUE_AUTHORITY': round(authority_neg),
    'NEW_SIGNAL_6': 15, # car usually keeps at 15 unless driver overrides pilot assist
  }
  return packer.make_can_msg('LCA', 2, values)

def create_pscm_message(packer, msg_pscm: dict):
  """PSCM (0x16) relayed party -> main with hands-on-wheel spoofed"""
  values = msg_pscm | {
    'HANDS_ON_WHEEL_ALERT_FLAGS': 3,  # follow timer
    'HANDS_ON_WHEEL_ALERT_TIMER': 0,  # seconds since last hands on wheel
  }
  return packer.make_can_msg('PSCM', 0, values)

def create_lca_3_message(packer, msg_lca_3: dict):
  """LCA_3 (0x57) - enables PSCM to accept LCA commands"""
  values = msg_lca_3 | {
    'LCA_ACCEPT_COMMANDS_RELATED': 15,
    'LCA_ACCEPT_COMMANDS_INV': 0,
    'LKA_ACTIVE': 0, # suppress LKA
    'LKA_MODE': 0, # suppress LKA
    'LKA_INACTIVE': 1, # suppress LKA
  }
  return packer.make_can_msg('LCA_3', 2, values)

def create_lca_2_message(packer, msg_lca_2: dict):
  """LCA_2 (0x69) - spoof PILOT_ASSIST_ENGAGED=1 so PSCM accepts LCA commands"""
  values = msg_lca_2 | {'PILOT_ASSIST_ENGAGED': 1}
  dat = packer.make_can_msg('LCA_2', 2, values)[1]
  values['CHECKSUM_2'] = checksum_2_lca_2_message(dat[0], dat[1], dat[3], dat[4])
  return packer.make_can_msg('LCA_2', 2, values)

def create_lca_5_message(packer, target_angle_deg: float, msg_lca_5: dict):
  """LCA_5 (0x67) - the angle command at 0.05596 deg/count"""
  values = msg_lca_5 | {'LCA_5_STEER': target_angle_deg}
  dat = packer.make_can_msg('LCA_5', 2, values)[1]
  values['CHECKSUM'] = checksum_lca_5_message(dat[0], dat[1], dat[3], dat[4], dat[5])
  return packer.make_can_msg('LCA_5', 2, values)

def create_pscm_related_message(packer, msg_pscm_related: dict, stock_lca_engaged: bool):
  """
  PSCM_RELATED (0x17) relayed party -> main. When stock Pilot Assist isn't engaged,
  LCA_ENABLED_ECHO is cleared so the rest of the car doesn't see a PA echo for
  openpilot's steering.
  """
  if stock_lca_engaged:
    return packer.make_can_msg('PSCM_RELATED', 0, msg_pscm_related)

  values = msg_pscm_related | {'LCA_ENABLED_ECHO': 0}
  dat = packer.make_can_msg('PSCM_RELATED', 0, values)[1]
  values['CHECKSUM_1'] = checksum_1_pscm_related_message(dat[1], dat[2])
  return packer.make_can_msg('PSCM_RELATED', 0, values)

def create_lca_4_message(packer, msg_lca_4: dict):
  """LCA_4 (0x90) - hold LCA_ENABLE at 3 so PSCM thinks Pilot Assist is on and accepts LCA commands"""
  values = msg_lca_4 | {
    'LCA_ENABLE': 3,
    'LKA_ACTIVE': 0, # suppress LKA
  }
  return packer.make_can_msg('LCA_4', 2, values)

ASDM_INDEX_0_SIGNALS = ('ENABLE_BIT', 'FORWARDED_BYTES_1', 'FORWARDED_BYTES_2', 'ENABLE_BIT_2', 'FORWARDED_BYTES_3',
                      'ASDM_ACCEL_DECEL_REQUEST', 'ASDM_ACCEL_DECEL_AUX_A', 'PADDING', 'ASDM_ACCEL_DECEL_AUX_B',
                      'FORWARDED_BYTES_4', 'FORWARDED_BYTES_5', 'FORWARDED_BYTES_6', 'FORWARDED_BYTES_7',
                      'TAIL_CHECKSUM', 'FORWARDED_BYTES_8', 'TAIL_COUNTER')


def create_asdm_message(packer, msg_asdm: dict, accel: float, bus: int, aux_a: int | None = None):
  """ASDM (FlexRay 0x0A) - splices accel/decel into forwarded FlexRay frame.

  aux_a overrides ASDM_ACCEL_DECEL_AUX_A; None keeps the stock value."""
  values = {name: msg_asdm[name] for name in ASDM_INDEX_0_SIGNALS} | {'ASDM_ACCEL_DECEL_REQUEST': accel}
  if aux_a is not None:
    values['ASDM_ACCEL_DECEL_AUX_A'] = aux_a
  counter = int(msg_asdm['TAIL_COUNTER'])
  if 0 <= counter < ASDM_COUNTER_MOD:
    next_counter = (counter + 1) % ASDM_COUNTER_MOD
    values['TAIL_COUNTER'] = next_counter
    values['TAIL_CHECKSUM'] = int(msg_asdm['TAIL_CHECKSUM']) ^ asdm_tail_checksum_delta(counter, next_counter)
  return packer.make_can_msg('ASDM', bus, values)


RADAR_INFO_FRAME_SIGNALS = (('HAS_LEAD_VEHICLE_INV', 'LEAD_VEHICLE_SPEED')
                            + tuple(f'NEW_SIGNAL_{i}' for i in range(1, 16))
                            + tuple(f'FORWARDED_BITS_{i}' for i in range(1, 18)))


# N4_I1_* and N8_I2_* are the two mux phases; only N8_I2 phase is read, so N4_I1 names carry whatever bits sit at those positions
RADAR_INFO_2_FRAME_SIGNALS = (
  'N4_I1_NEW_SIGNAL_3', 'N4_I1_LEAD_VEHICLE_DISTANCE', 'N4_I1_STANDSTILL', 'N4_I1_CHECKSUM_1', 'N4_I1_COUNTER',
  'N4_I1_NEW_SIGNAL_1', 'N4_I1_CHECKSUM_2', 'N4_I1_CANCEL_CRUISE', 'N4_I1_CANCEL_CRUISE_INV', 'N8_I2_HAS_LEAD',
  'N8_I2_LEAD_VEHICLE_DISTANCE', 'N8_I2_NEW_SIGNAL_7', 'N8_I2_NEW_SIGNAL_2', 'N8_I2_NEW_SIGNAL_6', 'N8_I2_DISALLOW_CRUISE',
) + tuple(f'FORWARDED_BITS_{i}' for i in range(1, 14))


def create_radar_info_2_message(packer, msg_radar_info_2: dict, bus: int, distance: int):
  """RADAR_INFO_2 (FlexRay 0x20), cycle % 8 == 2 phase - claims a lead at `distance` that cruise may follow"""
  values = {name: msg_radar_info_2[name] for name in RADAR_INFO_2_FRAME_SIGNALS}
  values |= {'N8_I2_HAS_LEAD': 1, 'N8_I2_LEAD_VEHICLE_DISTANCE': distance, 'N8_I2_DISALLOW_CRUISE': 0}
  return packer.make_can_msg('RADAR_INFO_2', bus, values)


def _radar_info_2_n4_checksum_1(byte_28: int, byte_29: int) -> int:
  """N4_I1_CHECKSUM_1: CRC-8 (poly 0x1D, init 0, xorout 0x1B, not reflected) over the raw bytes 28 and 29"""
  crc = 0
  for b in (byte_28, byte_29):
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0x1B


def create_radar_info_2_n4_message(packer, msg_radar_info_2_n4: dict, bus: int, distance: int):
  """RADAR_INFO_2 (FlexRay 0x20), cycle % 4 == 1 phase - clears N4_I1_CANCEL_CRUISE and sets N4_I1_LEAD_VEHICLE_DISTANCE,
  advancing the counter and recomputing its checksum to match
  """
  values = {name: msg_radar_info_2_n4[name] for name in RADAR_INFO_2_FRAME_SIGNALS}
  values |= {'N4_I1_CANCEL_CRUISE': 0, 'N4_I1_CANCEL_CRUISE_INV': 1, 'N4_I1_LEAD_VEHICLE_DISTANCE': distance}
  counter = int(msg_radar_info_2_n4['N4_I1_COUNTER'])
  if 0 <= counter < ASDM_COUNTER_MOD:
    # Only recompute the checksum when we actually advance the counter
    values['N4_I1_COUNTER'] = (counter + 1) % ASDM_COUNTER_MOD
    _, draft, _ = packer.make_can_msg('RADAR_INFO_2', bus, values | {'N4_I1_CHECKSUM_1': 0})
    values['N4_I1_CHECKSUM_1'] = _radar_info_2_n4_checksum_1(draft[28], draft[29])
  return packer.make_can_msg('RADAR_INFO_2', bus, values)


def create_radar_info_message(packer, msg_radar_info: dict, bus: int, lead_stopped: bool):
  """RADAR_INFO (FlexRay 0x1F) - claims a lead vehicle"""
  values = {name: msg_radar_info[name] for name in RADAR_INFO_FRAME_SIGNALS} | {'HAS_LEAD_VEHICLE_INV': 0}
  if lead_stopped:
    values['LEAD_VEHICLE_SPEED'] = 0
  return packer.make_can_msg('RADAR_INFO', bus, values)
