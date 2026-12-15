import unittest
from collections import defaultdict
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.subarucan import VisualAlert
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags


class TestSubaruHud(unittest.TestCase):
  def setUp(self):
    self.dbc = DBC[CAR.SUBARU_IMPREZA]
    self.cp = structs.CarParams(carFingerprint=CAR.SUBARU_IMPREZA.value, flags=SubaruFlags.SEND_INFOTAINMENT.value)
    self.cc = structs.CarControl()
    self.cs = SimpleNamespace(out=structs.CarState(), es_dashstatus_msg=defaultdict(int), es_lkas_state_msg=defaultdict(int),
                              es_infotainment_msg=defaultdict(int), es_distance_msg=defaultdict(int))

  def get_messages(self):
    controller = CarController(self.dbc, self.cp, structs.CarParamsSP())
    _, sends = controller.update(self.cc.as_reader(), structs.CarControlSP(), self.cs, 0)
    parser = CANParser(self.dbc[Bus.pt], [("ES_LKAS_State", 10), ("ES_Infotainment", 10), ("ES_Distance", 20)], CanBus.main)
    parser.update([1, sends])
    return parser.vl

  def test_lateral_indicator(self):
    for enabled in (False, True):
      for active in (False, True):
        with self.subTest(enabled=enabled, active=active):
          self.cc.enabled = enabled
          self.cc.latActive = active
          self.cs.es_lkas_state_msg.update(LKAS_ACTIVE=int(not active), LKAS_Dash_State=0 if active else 2)
          msg = self.get_messages()["ES_LKAS_State"]
          self.assertEqual(msg["LKAS_ACTIVE"], int(active))
          self.assertEqual(msg["LKAS_Dash_State"], 2 if active else 0)

  def test_collision_alert_priority(self):
    self.cc.hudControl.visualAlert = VisualAlert.steerRequired
    self.cs.es_lkas_state_msg.update(LKAS_Alert_Msg=6, LKAS_Alert=5)
    self.cs.es_infotainment_msg["LKAS_State_Infotainment"] = 2
    messages = self.get_messages()
    self.assertEqual(messages["ES_LKAS_State"]["LKAS_Alert_Msg"], 6)
    self.assertEqual(messages["ES_LKAS_State"]["LKAS_Alert"], 5)
    self.assertEqual(messages["ES_Infotainment"]["LKAS_State_Infotainment"], 2)

  def test_steer_prompt(self):
    self.cc.hudControl.visualAlert = VisualAlert.steerRequired
    messages = self.get_messages()
    self.assertEqual(messages["ES_LKAS_State"]["LKAS_Alert_Msg"], 1)
    self.assertEqual(messages["ES_Infotainment"]["LKAS_State_Infotainment"], 3)

  def test_cancel_clears_set_resume(self):
    self.cc.cruiseControl.cancel = True
    self.cs.es_distance_msg.update(Cruise_Set=1, Cruise_Resume=1, COUNTER=15)
    msg = self.get_messages()["ES_Distance"]
    self.assertEqual(msg["Cruise_Cancel"], 1)
    self.assertEqual(msg["Cruise_Set"], 0)
    self.assertEqual(msg["Cruise_Resume"], 0)
    self.assertEqual(msg["Cruise_Throttle"], 1818)
    self.assertEqual(msg["COUNTER"], 0)
