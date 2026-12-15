"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum
from opendbc.car import Bus, structs

from opendbc.car.subaru.values import SubaruFlags
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.can.parser import CANParser

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.lkas_pressed = False

  def update_mads(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      return

    self.prev_lkas_button = self.lkas_button
    self.lkas_button = int(can_parsers[Bus.cam].vl["ES_LKAS_State"]["LKAS_Dash_State"])

    # Only Off -> Ready starts a press. Ready and Active can alternate without driver input.
    was_pressed = self.lkas_pressed
    if self.prev_lkas_button == 0 and self.lkas_button == 1:
      self.lkas_pressed = True
    elif self.lkas_button not in (1, 2):  # Off or unclassified
      self.lkas_pressed = False

    if was_pressed != self.lkas_pressed:
      # Replacing a Cap'n Proto list invalidates references to its elements.
      events = [event.to_dict() for event in ret.buttonEvents]
      ret.buttonEvents = [*events, structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=self.lkas_pressed)]
