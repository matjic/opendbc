"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum
from opendbc.car import Bus, structs

from opendbc.car.subaru.values import SubaruFlags, uses_directional_lkas
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.can.parser import CANParser

ButtonType = structs.CarState.ButtonEvent.Type
HUD_GAP_NS = 250_000_000
MAIN_GAP_NS = 150_000_000


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.lkas_pressed = False
    self._hud_ns = 0
    self._hud_on = False
    self._off_samples = 0

  def _outback_edge(self, ret: structs.CarState, cam: CANParser, alt: CANParser) -> bool | None:
    # Main can restore the camera display. Discard the enable baseline even
    # when a complete Main tap arrives between two camera reports.
    if not ret.cruiseState.available or any(alt.vl_all["Cruise_Buttons"]["Main"]) or 0 in alt.vl_all["CruiseControl"]["Cruise_On"]:
      self._off_samples = 0
    samples = cam.vl_all["ES_LKAS_State"]["LKAS_Dash_State"]
    if not samples:
      return None
    now = cam.ts_nanos["ES_LKAS_State"]["LKAS_Dash_State"]
    continuous = self._hud_ns > 0 and 0 < now - self._hud_ns <= HUD_GAP_NS
    self._hud_ns = now
    self.prev_lkas_button, self.lkas_button = self.lkas_button, int(samples[-1])
    # A falling edge takes priority, including when the batch ends back in Ready.
    falling = False
    for value in samples:
      # Reserved samples invalidate a rise but cannot erase a pending disable.
      if value in (0, 1, 2):
        falling |= self._hud_on and value == 0
        self._hud_on = value != 0

    switch_ns = alt.ts_nanos["Cruise_Buttons"]["Main"]
    cruise_ns = alt.ts_nanos["CruiseControl"]["Cruise_On"]
    stable = (ret.cruiseState.available and not alt.vl["Cruise_Buttons"]["Main"] and
              all(ts > 0 and 0 <= now - ts <= MAIN_GAP_NS for ts in (switch_ns, cruise_ns)))
    if not continuous or not stable or len(samples) != 1:
      self._off_samples = 0
    # A press and release can be drained together, leaving brakePressed false.
    transient_brake = not ret.brakePressed and any(alt.vl_all.get("Brake_Status", {}).get("Brake", []))
    rising = self._off_samples >= 2 and self.lkas_button == 1 and not transient_brake
    self._off_samples = min(2, self._off_samples + 1) if stable and len(samples) == 1 and self.lkas_button == 0 else 0
    if falling:
      return False
    return True if rising else None

  def update_mads(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      return

    if uses_directional_lkas(self.CP):
      alt = can_parsers[Bus.alt]
      edge = self._outback_edge(ret, can_parsers[Bus.cam], alt)
      # Compare with the cruise sample, including ticks with no new camera data.
      cruise_ns = alt.ts_nanos["CruiseControl"]["Cruise_On"]
      ret.outbackLkasReady = self.lkas_button in (1, 2) and min(cruise_ns, self._hud_ns) > 0 and abs(cruise_ns - self._hud_ns) <= HUD_GAP_NS
    else:
      self.prev_lkas_button = self.lkas_button
      self.lkas_button = int(can_parsers[Bus.cam].vl["ES_LKAS_State"]["LKAS_Dash_State"])
      was_pressed = self.lkas_pressed
      if self.prev_lkas_button == 0 and self.lkas_button == 1:
        self.lkas_pressed = True
      elif self.lkas_button not in (1, 2):
        self.lkas_pressed = False
      edge = self.lkas_pressed if was_pressed != self.lkas_pressed else None

    if edge is not None:
      # Replacing a Cap'n Proto list invalidates references to its elements.
      events = [event.to_dict() for event in ret.buttonEvents]
      ret.buttonEvents = [*events, structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=edge)]
