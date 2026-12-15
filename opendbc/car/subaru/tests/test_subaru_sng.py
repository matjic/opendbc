import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.subaru.values import SubaruFlags
from opendbc.sunnypilot.car.subaru import subarucan_ext
from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP


class TestSubaruStopAndGo(unittest.TestCase):
  def setUp(self):
    self.cc = structs.CarControl(enabled=True)
    self.cc.hudControl.leadVisible = True
    self.cs = SimpleNamespace(out=structs.CarState(canValid=True, standstill=True), es_distance_msg={"Close_Distance": 3.5},
                              throttle_msg={}, brake_pedal_msg={})
    self.cs.out.cruiseState.enabled = True

  @staticmethod
  def controller(manual=False, preglobal=False):
    mode = SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE if manual else SubaruFlagsSP.STOP_AND_GO
    return SnGCarController(structs.CarParams(flags=SubaruFlags.PREGLOBAL.value if preglobal else 0), structs.CarParamsSP(flags=mode.value))

  def test_epb_baseline_and_bounded_attempt(self):
    controller = self.controller()
    for frame, distance in enumerate([0, 3, 3.5, 3.5, 4.5, 3.5]):
      self.cs.es_distance_msg["Close_Distance"] = distance
      self.assertFalse(controller.update_stop_and_go(self.cc, self.cs, frame))
    for frame in range(6, 35):
      self.cs.es_distance_msg["Close_Distance"] += 0.02
      self.assertEqual(controller.update_stop_and_go(self.cc, self.cs, frame), frame < 21)

  def test_interruptions(self):
    state = self.cs.out
    for obj, attr in ((self.cc, "enabled"), (self.cc.hudControl, "leadVisible"), (self.cc.cruiseControl, "cancel"),
                      (state, "standstill"), (state, "brakePressed"), (state, "gasPressed"), (state, "canValid"),
                      (state.cruiseState, "enabled"), (state.cruiseState, "nonAdaptive")):
      with self.subTest(attr=attr):
        epb, manual = self.controller(), self.controller(manual=True)
        self.cs.es_distance_msg["Close_Distance"] = 3.5
        self.assertFalse(epb.update_stop_and_go(self.cc, self.cs, 0))
        self.assertFalse(manual.update_stop_and_go(self.cc, self.cs, 0))
        self.cs.es_distance_msg["Close_Distance"] = 3.6
        self.assertTrue(epb.update_stop_and_go(self.cc, self.cs, 50))
        original = getattr(obj, attr)
        setattr(obj, attr, not original)
        for controller in (epb, manual):
          self.assertFalse(controller.update_stop_and_go(self.cc, self.cs, 51))
        setattr(obj, attr, original)
        for controller in (epb, manual):
          self.assertFalse(controller.update_stop_and_go(self.cc, self.cs, 1000))

  def test_epb_rearm_after_motion(self):
    controller = self.controller()
    for frame, (stopped, distance, expected) in enumerate([(True, 3.5, False), (True, 3.6, True), (True, 5, False),
                                                           (True, 3.6, False), (True, 3.7, False), (False, 3.7, False),
                                                           (True, 3.8, False), (True, 3.9, True)]):
      self.cs.out.standstill = stopped
      self.cs.es_distance_msg["Close_Distance"] = distance
      self.assertEqual(controller.update_stop_and_go(self.cc, self.cs, frame), expected)

  def test_manual_timer(self):
    for preglobal, period in ((False, 55), (True, 80)):
      controller = self.controller(manual=True, preglobal=preglobal)
      pulses = [i for i in range(2 * period + 1) if controller.update_stop_and_go(self.cc, self.cs, 1000 + i)]
      self.assertEqual(pulses, [i for end in (period, 2 * period) for i in range(end - 4, end + 1)])

  def test_unmodified_replacement_cadence(self):
    self.cs.out.gasPressed = True
    with patch.object(subarucan_ext, "create_throttle") as throttle, patch.object(subarucan_ext, "create_brake_pedal") as brake:
      controller = self.controller()
      for frame in range(6):
        sends = controller.create_stop_and_go(None, self.cc, self.cs, frame)
        self.assertEqual(len(sends), 1 if frame % 2 else 2)
      self.assertEqual(throttle.call_count, 6)
      self.assertEqual(brake.call_count, 3)
      self.assertFalse(any(call.args[-1] for call in throttle.call_args_list + brake.call_args_list))
