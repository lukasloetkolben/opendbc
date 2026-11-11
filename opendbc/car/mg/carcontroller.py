import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, apply_hysteresis, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mg import mgcanfd
from opendbc.car.mg.mgcan import create_lka_steering
from opendbc.car.mg.values import CarControllerParams, MgFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState

# ACC_CMD when stopped
HOLD_ACCEL = -2.0  # m/s^2
GO_TORQUE = 1702


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])

    self.apply_torque_last = 0
    self.apply_angle_last = 0
    self.apply_accel_last = 0.
    self.accel_steady = 0.
    self.decel_req_last = False

  def update(self, CC, CS, now_nanos):
    if self.CP.flags & MgFlags.CANFD:
      return self.update_canfd(CC, CS)

    actuators = CC.actuators
    can_sends = []

    # steering command
    if self.frame % CarControllerParams.STEER_STEP == 0:
      if CC.latActive:
        new_torque = int(round(actuators.torque * CarControllerParams.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, CarControllerParams)
      else:
        apply_torque = 0

      self.apply_torque_last = apply_torque
      can_sends.append(create_lka_steering(self.packer, (self.frame // CarControllerParams.STEER_STEP) % 16, apply_torque, CC.latActive))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends

  def update_canfd(self, CC, CS):
    actuators = CC.actuators
    can_sends = []

    # SET engages or cancels depending on this
    CS.enabled = CC.enabled

    # steering command
    self.apply_angle_last = apply_std_steer_angle_limits(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                         CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)
    can_sends.append(mgcanfd.create_lka_cmd(self.packer, self.frame, self.apply_angle_last, CC.latActive))

    if self.CP.openpilotLongitudinalControl:
      # hide the cruise buttons from the stock ACC so that it never engages
      for counter in CS.cruise_buttons_counters:
        can_sends.append(mgcanfd.create_cruise_buttons(self.packer, counter))

      if self.frame % 2 == 0:
        can_sends.append(self.create_acc_cmd(CC, CS))
    else:
      for lka_state in CS.lka_state:
        can_sends.append(mgcanfd.create_lka_state(self.packer, lka_state))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = self.apply_accel_last

    self.frame += 1
    return new_actuators, can_sends

  def create_acc_cmd(self, CC, CS):
    P = CarControllerParams
    actuators = CC.actuators
    hud_control = CC.hudControl

    # the drive torque follows every AccTorqueReq count, avoid toggling between two of them
    accel = float(np.clip(actuators.accel, P.ACCEL_MIN, P.ACCEL_MAX))
    self.accel_steady = apply_hysteresis(accel, self.accel_steady, P.TORQUE_ACCEL_STEP)

    stopping = actuators.longControlState == LongCtrlState.stopping
    # the brake hold is released with AccGoReq. BrkHoldActive is also set while braking at speed
    starting = actuators.longControlState == LongCtrlState.pid and CS.brake_hold and CS.out.vEgo < 0.8

    acc_sts = mgcanfd.ACC_ACTIVE
    go_req = False
    accel = 0.
    decel_req = False
    torque_act = False
    torque_req = P.TORQUE_IDLE

    if not CC.longActive or CS.out.gasPressed:
      acc_sts = mgcanfd.ACC_STANDBY
    elif stopping and CS.out.standstill:
      acc_sts = mgcanfd.ACC_STANDSTILL_ACTIVE
      accel = HOLD_ACCEL
      decel_req = True
    elif starting:
      go_req = True
      torque_act = True
      torque_req = GO_TORQUE
    else:
      # brake below BRAKE_ACCEL_ENTER until the request is back above BRAKE_ACCEL_EXIT
      decel_req = self.accel_steady < (P.BRAKE_ACCEL_EXIT if self.decel_req_last else P.BRAKE_ACCEL_ENTER)
      if decel_req:
        accel = self.accel_steady
      else:
        accel = max(self.accel_steady, P.TORQUE_ACCEL_MIN)
        torque_act = True
        torque_req = mgcanfd.get_torque_req(accel, CS.out.vEgo)

    self.decel_req_last = decel_req
    self.apply_accel_last = accel

    # the cruise speed is 255 km/h until it is set
    set_speed = round(hud_control.setSpeed * CV.MS_TO_KPH)
    if set_speed >= 255:
      set_speed = 0

    return mgcanfd.create_acc_cmd(self.packer, self.frame, acc_sts, go_req, accel, decel_req, torque_act, torque_req,
                                  set_speed, hud_control.leadVisible, hud_control.leadDistanceBars)
