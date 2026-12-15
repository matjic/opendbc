"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum

from opendbc.car import Bus, structs, DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.subaru.values import SubaruFlags

from opendbc.sunnypilot.car.subaru import subarucan_ext
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP
from opendbc.can.parser import CANParser

_SNG_ACC_MIN_DIST = 3
_SNG_ACC_MAX_DIST = 4.5


class SnGCarController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.enabled = CP_SP.flags & (SubaruFlagsSP.STOP_AND_GO | SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE)
    self.manual_parking_brake = CP_SP.flags & SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE

    self.standstill_start_frame: int | None = None
    self.epb_resume_frames_remaining = 0
    self.prev_close_distance: float | None = None
    self.epb_resume_attempted = False

  def update_stop_and_go(self, CC: structs.CarControl, CS, frame: int) -> bool:
    state = CS.out
    if state.canValid and not state.standstill:
      self.epb_resume_attempted = False

    if (not self.enabled or not CC.enabled or not CC.hudControl.leadVisible or CC.cruiseControl.cancel or
        not state.canValid or not state.standstill or not state.cruiseState.enabled or state.cruiseState.nonAdaptive or
        state.gasPressed or state.brakePressed):
      self.standstill_start_frame = None
      self.epb_resume_frames_remaining = 0
      self.prev_close_distance = None
      return False

    if self.manual_parking_brake:
      # Count only uninterrupted eligible standstill time for each hold pulse.
      if self.standstill_start_frame is None:
        self.standstill_start_frame = frame
      start, end = (0.75, 0.8) if self.CP.flags & SubaruFlags.PREGLOBAL else (0.5, 0.55)
      elapsed = (frame - self.standstill_start_frame) * DT_CTRL
      if elapsed >= end:
        self.standstill_start_frame = frame
      return start < elapsed <= end

    close_distance = CS.es_distance_msg["Close_Distance"]
    if not _SNG_ACC_MIN_DIST < close_distance < _SNG_ACC_MAX_DIST:
      self.prev_close_distance = None
      self.epb_resume_frames_remaining = 0
      return False

    # Require two in-range samples and allow at most one bounded attempt per stop.
    if not self.epb_resume_attempted and self.prev_close_distance is not None and close_distance > self.prev_close_distance:
      self.epb_resume_frames_remaining = 15
      self.epb_resume_attempted = True
    self.prev_close_distance = close_distance

    if self.epb_resume_frames_remaining > 0:
      self.epb_resume_frames_remaining -= 1
      return True
    return False

  def create_stop_and_go(self, packer, CC: structs.CarControl, CS, frame: int) -> list[CanData]:
    can_sends = []

    if not self.enabled:
      return can_sends

    send_resume = self.update_stop_and_go(CC, CS, frame)

    can_sends.append(subarucan_ext.create_throttle(packer, self.CP, CS.throttle_msg, send_resume and not self.manual_parking_brake))

    if frame % 2 == 0:
      can_sends.append(subarucan_ext.create_brake_pedal(packer, self.CP, CS.brake_pedal_msg, send_resume and self.manual_parking_brake))

    return can_sends


class SnGCarState:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.brake_pedal_msg: dict[str, float] = {}
    self.throttle_msg: dict[str, float] = {}

  def update_sng(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    if not self.CP_SP.flags & (SubaruFlagsSP.STOP_AND_GO | SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE):
      return

    cp = can_parsers[Bus.pt]

    self.brake_pedal_msg = copy.copy(cp.vl["Brake_Pedal"])

    if not self.CP.flags & SubaruFlags.HYBRID:
      self.throttle_msg = copy.copy(cp.vl["Throttle"])
