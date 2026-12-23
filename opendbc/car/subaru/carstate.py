import copy
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags
from opendbc.car import CanSignalRateCalculator

from opendbc.sunnypilot.car.subaru.icbm import SWIPE_FEEDBACK_FRESH_NS
from opendbc.sunnypilot.car.subaru.mads import MadsCarState
from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarState


ButtonType = structs.CarState.ButtonEvent.Type
CRUISE_BUTTONS = {"Main": ButtonType.mainCruise, "Set": ButtonType.setCruise, "Resume": ButtonType.resumeCruise}


def advance_distance_sequence(previous: int | None, counter: int) -> int:
  """Extend a four-bit counter. Treat jumps of half a cycle or more as ambiguous."""
  if previous is None:
    return counter
  delta = (counter - previous) % 16
  return previous + delta if delta < 8 else previous


class CarState(CarStateBase, MadsCarState, SnGCarState):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    SnGCarState.__init__(self, CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["Transmission"]["Gear"]

    self.distance_sequence: int | None = None
    self.distance_candidate: int | None = None
    self.distance_candidate_count = 0
    self.swipe_sample_times: tuple[int, ...] = ()
    self.cruise_buttons_prev = dict.fromkeys(CRUISE_BUTTONS, 0)
    self.angle_rate_calulator = CanSignalRateCalculator(50)

  def _observe_distance(self, counter: int) -> bool:
    self.distance_sequence = advance_distance_sequence(self.distance_sequence, counter)
    if self.distance_sequence % 16 == counter:
      self.distance_candidate = None
      self.distance_candidate_count = 0
      return True

    # A lone backwards sample cannot prove a wrap. Three ordered samples
    # after a gap establish a new baseline for cleanup and standalone CANCEL.
    ordered = self.distance_candidate is not None and (self.distance_candidate + 1) % 16 == counter
    self.distance_candidate_count = self.distance_candidate_count + 1 if ordered else 1
    self.distance_candidate = counter
    if self.distance_candidate_count >= 3:
      self.distance_sequence += (counter - self.distance_sequence) % 16
      self.distance_candidate = None
      self.distance_candidate_count = 0
    return False

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    ret.canTimeNs = max((getattr(parser, "last_update_nanos", 0) for parser in can_parsers.values()
                         if parser is not None), default=0)

    if self.CP.flags & SubaruFlags.HYBRID:
      throttle_msg = cp_alt.vl["Throttle_Hybrid"]
      throttle_samples = cp_alt.vl_all["Throttle_Hybrid"]["Throttle_Pedal"]
    else:
      throttle_msg = cp.vl["Throttle"]
      throttle_samples = cp.vl_all["Throttle"]["Throttle_Pedal"]
    ret.gasPressed = throttle_msg["Throttle_Pedal"] > 1e-5
    ret.gasPressedAny = any(value > 1e-5 for value in throttle_samples)
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      ret.brakePressed = cp.vl["Brake_Pedal"]["Brake_Pedal"] > 0
    else:
      cp_brakes = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
      ret.brakePressed = cp_brakes.vl["Brake_Status"]["Brake"] == 1

    cp_es_distance = cp_alt if self.CP.flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID) else cp_cam
    ret.outbackFactoryCancel = False
    if not (self.CP.flags & SubaruFlags.HYBRID):
      eyesight_fault = bool(cp_es_distance.vl["ES_Distance"]["Cruise_Fault"])
      distance_samples = cp_es_distance.vl_all["ES_Distance"]
      ret.outbackFactoryCancel = any(distance_samples["Cruise_Cancel"])
      if self.CP.carFingerprint == CAR.SUBARU_OUTBACK:
        # Count actual transitions across batches, including a complete wrap.
        for counter in distance_samples["COUNTER"]:
          if not self._observe_distance(int(counter)):
            ret.outbackSwipeInterrupted = True
        # An ambiguous jump blocks new gestures until the observed counter
        # agrees with the tracked sequence. CANCEL and cleanup remain available.
        distance = cp_es_distance.vl["ES_Distance"]
        if self.distance_sequence is not None and self.distance_sequence % 16 != distance["COUNTER"]:
          ret.outbackSwipeInterrupted = True
        ret.outbackFactoryCancel |= bool(distance["Cruise_Cancel"])
        if any(distance[name] or any(distance_samples[name]) for name in ("Cruise_Set", "Cruise_Resume", "Cruise_Fault")):
          ret.outbackSwipeInterrupted = True

      # if openpilot is controlling long, an eyesight fault is a non-critical fault. otherwise it's an ACC fault
      if self.CP.openpilotLongitudinalControl:
        ret.carFaultedNonCritical = eyesight_fault
      else:
        ret.accFaulted = eyesight_fault

    cp_wheels = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
    self.parse_wheel_speeds(ret,
      cp_wheels.vl["Wheel_Speeds"]["FL"],
      cp_wheels.vl["Wheel_Speeds"]["FR"],
      cp_wheels.vl["Wheel_Speeds"]["RL"],
      cp_wheels.vl["Wheel_Speeds"]["RR"],
    )
    ret.standstill = ret.vEgoRaw == 0

    # continuous blinker signals for assisted lane change
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["Dashlights"]["LEFT_BLINKER"],
                                                                      cp.vl["Dashlights"]["RIGHT_BLINKER"])

    if self.CP.flags & SubaruFlags.HAS_BSM:
      ret.leftBlindspot = (cp.vl["BSD_RCTA"]["L_ADJACENT"] == 1) or (cp.vl["BSD_RCTA"]["L_APPROACHING"] == 1)
      ret.rightBlindspot = (cp.vl["BSD_RCTA"]["R_ADJACENT"] == 1) or (cp.vl["BSD_RCTA"]["R_APPROACHING"] == 1)

    cp_transmission = cp_alt if self.CP.flags & SubaruFlags.HYBRID else cp
    can_gear = int(cp_transmission.vl["Transmission"]["Gear"])
    gear = self.shifter_values.get(can_gear)
    # Report numbered manual gears without expanding DRIVABLE_GEARS.
    ret.gearShifter = structs.CarState.GearShifter.manumatic if gear in ("1", "2", "3", "4", "5", "6") else self.parse_gear_shifter(gear)

    if not (self.CP.flags & SubaruFlags.LKAS_ANGLE):
      ret.steeringAngleDeg = cp.vl["Steering_Torque"]["Steering_Angle"]
      steering_updated = len(cp.vl_all["Steering_Torque"]["Steering_Angle"]) > 0
    else:
      # Steering_Torque->Steering_Angle exists on SUBARU_FORESTER_2022, SUBARU_OUTBACK_2023, SUBARU_ASCENT_2023 where
      # it is identical to Steering_2's signal. However, it is always zero on newer LKAS_ANGLE cars
      # such as 2024+ Crosstrek, 2023+ Ascent, etc. Use a universal signal for LKAS_ANGLE cars.
      ret.steeringAngleDeg = cp.vl["Steering_2"]["Steering_Angle"]
      steering_updated = len(cp.vl_all["Steering_2"]["Steering_Angle"]) > 0

    if not (self.CP.flags & SubaruFlags.PREGLOBAL):
      # ideally we get this from the car, but unclear if it exists. diagnostic software doesn't even have it
      ret.steeringRateDeg = self.angle_rate_calulator.update(ret.steeringAngleDeg, steering_updated)

    ret.steeringTorque = cp.vl["Steering_Torque"]["Steer_Torque_Sensor"]
    ret.steeringTorqueEps = cp.vl["Steering_Torque"]["Steer_Torque_Output"]

    steer_threshold = 75 if self.CP.flags & SubaruFlags.PREGLOBAL else 80
    ret.steeringPressed = abs(ret.steeringTorque) > steer_threshold

    cp_cruise = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp
    cp_es_brake = cp_alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else cp_cam

    if self.CP.flags & (SubaruFlags.HYBRID | SubaruFlags.LKAS_ANGLE):
      # ES_DashStatus->Cruise_Activated_Dash is likely intended for the dash display only, as it falls
      # during user gas override and at standstill. ES_Status is missing on hybrid, so we use ES_Brake instead

      # TODO: ES_Brake->Cruise_Activated has been seen staying high when Crosstrek 2025 angle LKAS user pressed
      #  brake while engaged at a stop. ES_Status and ES_DashStatus->Signal7 correctly fell, but is either missing or
      #  always zero on hybrids. Probably need to split angle & hybrid. 0x27 and 0x225 on hybrids may work for them.
      ret.cruiseState.enabled = cp_es_brake.vl["ES_Brake"]['Cruise_Activated'] != 0
      ret.cruiseState.available = cp_cam.vl["ES_DashStatus"]['Cruise_On'] != 0
    else:
      ret.cruiseState.enabled = cp_cruise.vl["CruiseControl"]["Cruise_Activated"] != 0
      ret.cruiseState.available = cp_cruise.vl["CruiseControl"]["Cruise_On"] != 0
      if self.CP.carFingerprint == CAR.SUBARU_OUTBACK:
        samples = cp_cruise.vl_all["CruiseControl"]
        wheels = cp_wheels.vl_all["Wheel_Speeds"]
        stopped = any(not any(row) for row in zip(wheels["FL"], wheels["FR"], wheels["RL"], wheels["RR"], strict=True))
        ret.outbackSwipeInterrupted |= (stopped or any(cp_brakes.vl_all["Brake_Status"]["Brake"]) or
                                        not all(samples["Cruise_Activated"]) or not all(samples["Cruise_On"]))
    ret.cruiseState.speed = cp_cam.vl["ES_DashStatus"]["Cruise_Set_Speed"] * CV.KPH_TO_MS

    cluster_imperial = ((self.CP.flags & SubaruFlags.PREGLOBAL and cp.vl["Dash_State2"]["UNITS"] == 1) or
                        (not (self.CP.flags & SubaruFlags.PREGLOBAL) and cp.vl["Dashlights"]["UNITS"] == 1))
    ret.cruiseState.speedClusterMetric = not cluster_imperial
    if cluster_imperial:
      ret.cruiseState.speed *= CV.MPH_TO_KPH

    if self.CP.carFingerprint == CAR.SUBARU_OUTBACK:
      dash = cp_cam.vl_all["ES_DashStatus"]
      ret.esDashStatusTsNanos = cp_cam.ts_nanos["ES_DashStatus"]["Cruise_Set_Speed"]
      scale = CV.MPH_TO_KPH if cluster_imperial else 1.
      ret.outbackSwipeInterrupted |= (cp_cam.vl["ES_DashStatus"]["Cruise_State"] in (1, 3) or
                                      any(v in (1, 3) for v in dash["Cruise_State"]) or
                                      any(dash["Conventional_Cruise"]) or
                                      any(not 0 < v * scale < 255 for v in dash["Cruise_Set_Speed"]))

    ret.seatbeltUnlatched = cp.vl["Dashlights"]["SEATBELT_FL"] == 1
    ret.doorOpen = any([cp.vl["BodyInfo"]["DOOR_OPEN_RR"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_RL"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_FR"],
                        cp.vl["BodyInfo"]["DOOR_OPEN_FL"]])
    if self.CP.carFingerprint == CAR.SUBARU_OUTBACK:
      ret.doorOpen |= bool(cp.vl["BodyInfo"]["DOOR_OPEN_TRUNK"])
    ret.steerFaultPermanent = cp.vl["Steering_Torque"]["Steer_Error_1"] == 1

    if self.CP.flags & SubaruFlags.PREGLOBAL:
      self.cruise_button = cp_cam.vl["ES_Distance"]["Cruise_Button"]
      self.ready = not cp_cam.vl["ES_DashStatus"]["Not_Ready_Startup"]
    else:
      ret.steerFaultTemporary = cp.vl["Steering_Torque"]["Steer_Warning"] == 1
      ret.cruiseState.nonAdaptive = cp_cam.vl["ES_DashStatus"]["Conventional_Cruise"] == 1
      ret.cruiseState.standstill = cp_cam.vl["ES_DashStatus"]["Cruise_State"] == 3
      ret.stockFcw = (cp_cam.vl["ES_LKAS_State"]["LKAS_Alert"] == 1) or \
                     (cp_cam.vl["ES_LKAS_State"]["LKAS_Alert"] == 2)

      self.es_lkas_state_msg = copy.copy(cp_cam.vl["ES_LKAS_State"])
      self.es_brake_msg = copy.copy(cp_es_brake.vl["ES_Brake"])

      # TODO: Hybrid cars don't have ES_Distance, need a replacement
      if not (self.CP.flags & SubaruFlags.HYBRID):
        # 8 is known AEB, there are a few other values related to AEB we ignore
        ret.stockAeb = (cp_es_distance.vl["ES_Brake"]["AEB_Status"] == 8) and \
                       (cp_es_distance.vl["ES_Brake"]["Brake_Pressure"] != 0)

        self.es_status_msg = copy.copy(cp_es_brake.vl["ES_Status"])
        self.cruise_control_msg = copy.copy(cp_cruise.vl["CruiseControl"])
        ret.cruiseControlTsNanos = cp_cruise.ts_nanos["CruiseControl"]["Cruise_On"]

    if not (self.CP.flags & SubaruFlags.HYBRID):
      self.es_distance_msg = copy.copy(cp_es_distance.vl["ES_Distance"])
      ret.esDistanceTsNanos = cp_es_distance.ts_nanos["ES_Distance"]["COUNTER"]

    self.es_dashstatus_msg = copy.copy(cp_cam.vl["ES_DashStatus"])
    if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
      self.es_infotainment_msg = copy.copy(cp_cam.vl["ES_Infotainment"])

    if self.CP.flags & SubaruFlags.HAS_CRUISE_BUTTONS:
      # Process every received sample so a tap within one control tick isn't lost.
      buttons = cp_alt.vl_all["Cruise_Buttons"]
      events = []
      for sample in zip(*(buttons[name] for name in CRUISE_BUTTONS), strict=True):
        for (name, button_type), value in zip(CRUISE_BUTTONS.items(), sample, strict=True):
          events.extend(create_button_events(int(value), self.cruise_buttons_prev[name], {1: button_type}))
          self.cruise_buttons_prev[name] = int(value)
      ret.buttonEvents = events
      if self.CP.carFingerprint == CAR.SUBARU_OUTBACK:
        # Use the oldest of the four remaining Panda inputs. A future sample
        # invalidates the group even if the minimum looks current.
        driver_ts = (cp_alt.ts_nanos["Cruise_Buttons"]["Main"], cp_alt.ts_nanos["Brake_Status"]["Brake"],
                     cp_alt.ts_nanos["Wheel_Speeds"]["FL"], cp.ts_nanos["Throttle"]["Throttle_Pedal"])
        if max(driver_ts) <= ret.canTimeNs:
          ret.outbackDriverInputsTsNanos = min(driver_ts)

        # A delayed drain can contain both an outage and its recovery. Compare
        # each accepted stream with the last observation before reducing ages.
        times = (*driver_ts, ret.esDistanceTsNanos, ret.esDashStatusTsNanos, ret.cruiseControlTsNanos)
        if self.swipe_sample_times:
          ret.outbackSwipeInterrupted |= any(old > 0 and not 0 <= new - old <= SWIPE_FEEDBACK_FRESH_NS
                                            for old, new in zip(self.swipe_sample_times, times, strict=True))
        self.swipe_sample_times = times

    MadsCarState.update_mads(self, ret, can_parsers)
    SnGCarState.update_sng(self, ret, can_parsers)

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    alt_messages = [("Cruise_Buttons", float("nan"))] if CP.flags & SubaruFlags.HAS_CRUISE_BUTTONS else []
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.main),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.camera),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], alt_messages, CanBus.alt)
    }
