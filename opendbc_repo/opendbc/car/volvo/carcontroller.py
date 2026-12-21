from collections import deque

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.flexray_box import FlexRayBoxSession
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.volvo.helpers import LcaAuthorityEnvelope
from opendbc.car.volvo.values import (CAR, FLEXRAY_ASDM, FLEXRAY_BOX_BUS, FLEXRAY_BOX_CONFIG, FLEXRAY_RADAR_INFO, FLEXRAY_RADAR_INFO_2,
                                      FLEXRAY_RADAR_INFO_2_N4_PAYLOAD_ID, CarControllerParams,
                                      VolvoC1PlatformConfig, VolvoFlags)
from opendbc.car.volvo.volvocan import (create_asdm_message, create_c1_cancel, create_c1_pscm_message, create_c1_steering_control,
                                        create_lca_message, create_radar_info_2_message, create_radar_info_2_n4_message,
                                        create_radar_info_message,
                                        create_pscm_message, create_lca_3_message, create_lca_2_message, create_lca_4_message,
                                        create_lca_5_message, create_pscm_related_message)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.is_c1 = isinstance(CAR(CP.carFingerprint).config, VolvoC1PlatformConfig)
    self.packer = CANPacker(dbc_names[Bus.pt] if self.is_c1 else dbc_names[Bus.party])
    self.apply_angle_last = 0.0
    self.c1_torque_samples = deque(maxlen=CarControllerParams.C1_N_ZERO_TORQUE)
    self.c1_recovery_until = -1
    self.lca_5_angle_last = 0.0
    self.lca_auth = LcaAuthorityEnvelope()
    self.angle_error = CarControllerParams.ANGLE_ERROR_OVERRIDE
    self.flexray_box = bool(CP.flags & VolvoFlags.FLEXRAY_BOX)
    self.flexray_inject_dev = bool(CP.flags & VolvoFlags.FLEXRAY_INJECT_DEV)
    self.spoof_lead = False
    if self.flexray_box:
      self.flexray_box_session = FlexRayBoxSession(FLEXRAY_BOX_CONFIG)
      self.flexray_packer = CANPacker(dbc_names[Bus.adas])

  def _finish_update(self, actuators, can_sends):
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    self.frame += 1
    return new_actuators, can_sends

  def update(self, CC, CS, now_nanos):
    if self.is_c1:
      return self._update_c1(CC, CS)
    return self._update_spa(CC, CS)

  def _spoofing_lead(self, CC) -> bool:
    if not CC.longActive:
      self.spoof_lead = False
    elif CC.actuators.accel > CarControllerParams.RADAR_SPOOF_RELEASE_ACCEL:
      self.spoof_lead = False
    elif CC.actuators.accel < CarControllerParams.RADAR_SPOOF_ENGAGE_ACCEL:
      self.spoof_lead = True
    return self.spoof_lead

  def _flexray_box_sends(self, CC, CS):
    if not self.flexray_box:
      return []
    sends = self.flexray_box_session.update(self.frame, CS.flexray_box_monitor, self.flexray_inject_dev)
    if (self.flexray_inject_dev and CC.enabled and CS.flexray_box_monitor.present and CS.msg_asdm and
        CS.asdm_received):
      stock_accel = CS.msg_asdm['ASDM_ACCEL_DECEL_REQUEST']
      accel = min(CC.actuators.accel, stock_accel) if CC.longActive else stock_accel # OP may only brake harder than stock ACC
      accel = float(np.clip(accel, CarControllerParams.ASDM_ACCEL_MIN, CarControllerParams.ASDM_ACCEL_MAX))
      #  todo tgf 12/19/26: AUX_A looks like the stock ACC's target-present flag. Force the
      #  braking-behind-a-lead value while openpilot owns the request, to test whether that keeps the car
      #  tracking it below 5 mph instead of cancelling with "no lead vehicle"
      aux_a = CarControllerParams.ASDM_AUX_A_ACTIVE if CC.longActive else None
      msg = create_asdm_message(self.flexray_packer, CS.msg_asdm, accel, FLEXRAY_BOX_BUS, aux_a)
      self.flexray_box_session.note_payload(self.frame, CS.flexray_box_monitor, FLEXRAY_ASDM, msg[1])
      sends.append(msg)
    spoof_lead = self._spoofing_lead(CC)  # latched on every frame, not only the ones that can send
    if (self.flexray_inject_dev and CC.enabled and CS.flexray_box_monitor.present and CS.msg_radar_info and
        CS.radar_info_received and spoof_lead):
      lead_stopped = CS.out.vEgo <= CarControllerParams.RADAR_SPOOF_STOPPED_SPEED
      msg = create_radar_info_message(self.flexray_packer, CS.msg_radar_info, FLEXRAY_BOX_BUS, lead_stopped)
      self.flexray_box_session.note_payload(self.frame, CS.flexray_box_monitor, FLEXRAY_RADAR_INFO, msg[1])
      sends.append(msg)
    if (self.flexray_inject_dev and CC.enabled and CS.flexray_box_monitor.present and CS.msg_radar_info_2 and
        CS.radar_info_2_received and spoof_lead):
      msg = create_radar_info_2_message(self.flexray_packer, CS.msg_radar_info_2, FLEXRAY_BOX_BUS,
                                        CarControllerParams.RADAR_SPOOF_LEAD_DISTANCE)
      self.flexray_box_session.note_payload(self.frame, CS.flexray_box_monitor, FLEXRAY_RADAR_INFO_2, msg[1])
      sends.append(msg)
    if (self.flexray_inject_dev and CC.enabled and CS.flexray_box_monitor.present and CS.msg_radar_info_2_n4 and
        CS.radar_info_2_n4_received and spoof_lead):
      msg = create_radar_info_2_n4_message(self.flexray_packer, CS.msg_radar_info_2_n4, FLEXRAY_BOX_BUS,
                                           CarControllerParams.RADAR_SPOOF_LEAD_DISTANCE_N4)
      msg = (FLEXRAY_RADAR_INFO_2_N4_PAYLOAD_ID, msg[1], msg[2])
      self.flexray_box_session.note_payload(self.frame, CS.flexray_box_monitor, FLEXRAY_RADAR_INFO_2, msg[1],
                                            payload_id=FLEXRAY_RADAR_INFO_2_N4_PAYLOAD_ID)
      sends.append(msg)
    return sends

  def _update_spa(self, CC, CS):
    actuators = CC.actuators
    CS.lat_commanding = bool(CC.latActive)  # rack acceptance check on the next CarState update
    flexray_box_sends = self._flexray_box_sends(CC, CS)

    if not CC.latActive:
      self.apply_angle_last = apply_std_steer_angle_limits(
        actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
        False, CarControllerParams.ANGLE_LIMITS,
      )
      self.lca_5_angle_last = CS.out.steeringAngleDeg
      self.lca_auth.reset()
      self.angle_error = CarControllerParams.ANGLE_ERROR_OVERRIDE
      return self._finish_update(actuators, flexray_box_sends)

    # Torque-authority envelope for driver override
    authority_pos, authority_neg = self.lca_auth.update(CS.out.steeringTorque)

    # Clamp commanded angle near the wheel
    self.angle_error = self._update_angle_error(CS.out.vEgoRaw)
    apply_angle = float(np.clip(
      actuators.steeringAngleDeg,
      CS.out.steeringAngleDeg - self.angle_error,
      CS.out.steeringAngleDeg + self.angle_error,
    ))

    # Rate limit
    apply_angle = apply_std_steer_angle_limits(
      apply_angle, self.apply_angle_last,
      CS.out.vEgoRaw,
      CS.out.steeringAngleDeg,
      True,
      CarControllerParams.ANGLE_LIMITS,
    )
    self.apply_angle_last = apply_angle

    frames = CS.stock_frames
    can_sends = flexray_box_sends
    # LCA (0x58, 100 Hz), PSCM (0x16) and PSCM_RELATED (0x17) relayed party -> main (100 Hz)
    can_sends += [create_lca_message(self.packer, msg, authority_pos, authority_neg) for msg in frames['LCA']]
    can_sends += [create_pscm_message(self.packer, msg) for msg in frames['PSCM']]
    can_sends += [create_pscm_related_message(self.packer, msg, CS.pilot_assist_engaged) for msg in frames['PSCM_RELATED']]
    # LCA_3 (0x57, ~67 Hz), LCA_2 (0x69, 50 Hz), LCA_4 (0x90, ~29 Hz)
    can_sends += [create_lca_3_message(self.packer, msg) for msg in frames['LCA_3']]
    can_sends += [create_lca_2_message(self.packer, msg) for msg in frames['LCA_2']]
    can_sends += [create_lca_4_message(self.packer, msg) for msg in frames['LCA_4']]
    # LCA_5 (0x67, 50 Hz) carries the angle command; limited per send against the last one
    for msg in frames['LCA_5']:
      self.lca_5_angle_last = apply_std_steer_angle_limits(
        apply_angle, self.lca_5_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
        True, CarControllerParams.LCA_5_ANGLE_LIMITS,
      )
      can_sends.append(create_lca_5_message(self.packer, self.lca_5_angle_last, msg))

    return self._finish_update(actuators, can_sends)

  def _update_angle_error(self, v_ego):
    """Max commanded-vs-actual angle error"""
    P = CarControllerParams
    if self.lca_auth.overriding:
      return P.ANGLE_ERROR_OVERRIDE
    limit = float(np.interp(v_ego, P.ANGLE_ERROR_BP, P.ANGLE_ERROR_V))
    return min(limit, self.angle_error + P.ANGLE_ERROR_RAMP * DT_CTRL)

  def _update_c1(self, CC, CS):
    can_sends = []
    actuators = CC.actuators

    if self.frame % 2 == 0:  # stock FSM1 and PSCM1 messages are 50 Hz
      requested_active = CC.latActive and CS.out.vEgo > self.CP.minSteerSpeed
      recovering = requested_active and self.frame < self.c1_recovery_until

      if not requested_active:
        self.c1_torque_samples.clear()
        self.c1_recovery_until = -1
      elif recovering:
        self.c1_torque_samples.clear()
      else:
        if self.c1_recovery_until >= 0:
          self.c1_recovery_until = -1
          self.c1_torque_samples.clear()
        self.c1_torque_samples.append(CS.c1_lka_torque)
        if (len(self.c1_torque_samples) == CarControllerParams.C1_N_ZERO_TORQUE and
            all(torque == 0 for torque in self.c1_torque_samples)):
          self.c1_recovery_until = self.frame + 100
          self.c1_torque_samples.clear()
          recovering = True

      lat_active = requested_active and not recovering
      desired_angle = float(np.clip(
        actuators.steeringAngleDeg,
        CS.out.steeringAngleDeg - CarControllerParams.C1_ANGLE_ERROR,
        CS.out.steeringAngleDeg + CarControllerParams.C1_ANGLE_ERROR,
      ))
      apply_angle = apply_std_steer_angle_limits(desired_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                 lat_active, CarControllerParams.C1_ANGLE_LIMITS)

      can_sends.append(create_c1_pscm_message(self.packer, CS.c1_msg_pscm))
      can_sends.append(create_c1_steering_control(self.packer, apply_angle, lat_active))
      self.apply_angle_last = apply_angle

    if CC.cruiseControl.cancel and self.frame % 10 == 0:
      can_sends.append(create_c1_cancel(self.packer))

    return self._finish_update(actuators, can_sends)
