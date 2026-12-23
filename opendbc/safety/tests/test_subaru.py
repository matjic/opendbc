#!/usr/bin/env python3
import enum
import unittest

from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from functools import partial
class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Brake_Pedal       = 0x139
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_Distance       = 0x221
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_LKAS,           SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr():
  return {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _acc_state_msg(self, main_on):
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, {"Cruise_On": main_on})

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 1 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for mads_button_press in range(4):
          with self.subTest("mads_button_press", button_state=mads_button_press):
            self.safety.set_mads_params(enable_mads, False, False)

            self._rx(self._lkas_button_msg(False))
            self._rx(self._lkas_button_msg(False, mads_button_press))
            self.assertEqual(enable_mads and mads_button_press == 1,
                             self.safety.get_controls_allowed_lateral())

  def test_lkas_reengage_after_brake(self):
    self.safety.set_mads_params(True, True, False)
    for _ in range(2):
      self.assertTrue(self._rx(self._lkas_button_msg(lkas_hud=0)))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self._rx(self._lkas_button_msg(lkas_hud=1)))
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self._rx(self._user_brake_msg(True)))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self._rx(self._user_brake_msg(False)))
      # Changes between active and ready do not constitute another press.
      for hud in (1, 2, 1, 0, 2, 1, 0, 3, 1):
        self.assertTrue(self._rx(self._lkas_button_msg(lkas_hud=hud)))
        self.assertFalse(self.safety.get_controls_allowed_lateral())


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0, cruise_set=False, cruise_resume=False):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle, "Cruise_Set": cruise_set, "Cruise_Resume": cruise_resume}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)

  def test_cancel_excludes_set_and_resume(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for cruise_set in (False, True):
        for cruise_resume in (False, True):
          with self.subTest(allowed=allowed, cruise_set=cruise_set, cruise_resume=cruise_resume):
            msg = self._cancel_msg(True, self.INACTIVE_GAS, cruise_set, cruise_resume)
            self.assertEqual(self._tx(msg), not (cruise_set or cruise_resume))


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)
class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)
class TestSubaruGen1TorqueStopAndGoSafety(TestSubaruGen1TorqueStockLongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + [[SubaruMsg.Throttle, SUBARU_CAM_BUS], [SubaruMsg.Brake_Pedal, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS, SUBARU_CAM_BUS: (SubaruMsg.Throttle, SubaruMsg.Brake_Pedal)}
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: [SubaruMsg.Throttle, SubaruMsg.Brake_Pedal]}


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 35
  MAX_RATE_DOWN = 50
  MAX_TORQUE_LOOKUP = [0], [1500]
class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)

  def _outback_init(self, *, mads=True, disengage=False, pause=False, unified=False, swipe=True):
    flags = self.SAFETY_PARAM | SubaruSafetyFlags.OUTBACK_LKAS
    if swipe:
      flags |= SubaruSafetyFlags.OUTBACK_SWIPE
    if unified:
      flags |= SubaruSafetyFlags.OUTBACK_UNIFIED
    self.safety.set_safety_hooks(self.SAFETY_MODEL, flags)
    self.safety.set_mads_params(mads, disengage, pause)
    self.now_us = 0

  def _outback_sample(self, hud=None, *, acc=False, main=True, held=False, dt=100_000):
    self.now_us += dt
    self.safety.set_timer(self.now_us)
    if held is not None:
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {"Main": held})))
    if main is not None:
      values = {"Cruise_On": main, "Cruise_Activated": acc}
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("CruiseControl", SUBARU_ALT_BUS, values)))
    if hud is not None:
      self.assertTrue(self._rx(self._lkas_button_msg(lkas_hud=hud)))

  def _outback_enable(self, acc=False):
    for hud in (0, 0, 1):
      self._outback_sample(hud, acc=acc)
      self.assertEqual(self.safety.get_controls_allowed_lateral(), hud == 1)

  def _outback_adjust(self, *, cruise_set=False, cruise_resume=False, cancel=False, throttle=None, brake_active=False, epb=False):
    throttle = self.INACTIVE_GAS if throttle is None else throttle
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": throttle, "Cruise_Set": cruise_set,
              "Cruise_Resume": cruise_resume, "Cruise_Brake_Active": brake_active, "Cruise_EPB": epb}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  OUTBACK_INPUT_STREAMS = ("switch", "cruise", "wheel", "brake", "throttle", "dash")

  def _outback_input_msg(self, source, *, acc=True, main=True, held=False, moving=True, brake=False, gas=False):
    if source == "dash":
      return self.packer.make_can_msg_safety("ES_DashStatus", SUBARU_CAM_BUS, {"Cruise_Set_Speed": 60})
    if source == "switch":
      return self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {"Main": held})
    if source == "cruise":
      return self.packer.make_can_msg_safety("CruiseControl", SUBARU_ALT_BUS, {"Cruise_On": main, "Cruise_Activated": acc})
    if source == "wheel":
      return self._speed_msg(10 if moving else 0)
    if source == "brake":
      return self._user_brake_msg(brake)
    if source == "throttle":
      return self._user_gas_msg(gas)
    raise ValueError(source)

  def _outback_refresh_inputs(self, *, streams=None, acc=True, main=True, held=False, moving=True, brake=False, gas=False, dt=0):
    self.now_us += dt
    self.safety.set_timer(self.now_us)
    for source in (self.OUTBACK_INPUT_STREAMS if streams is None else streams):
      msg = self._outback_input_msg(source, acc=acc, main=main, held=held, moving=moving, brake=brake, gas=gas)
      self.assertTrue(self._rx(msg))

  def _outback_swipe_ready(self, *, acc=True, moving=True, brake=False, gas=False):
    self._outback_init()
    self._outback_refresh_inputs(acc=acc, moving=moving, brake=brake, gas=gas, dt=100_000)

  def _outback_swipe_tick(self, dt=10_000):
    self.now_us += dt
    self.safety.set_timer(self.now_us)

  def test_outback_swipe_requires_separate_flag(self):
    self._outback_init(swipe=False)
    self._outback_refresh_inputs(dt=100_000)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
    self.assertTrue(self._tx(self._outback_adjust(cancel=True)))

  def test_outback_swipe_dash_mode(self):
    for signal, value in (("Cruise_State", 1), ("Cruise_State", 3), ("Conventional_Cruise", 1),
                          ("Cruise_Set_Speed", 0), ("Cruise_Set_Speed", 255)):
      with self.subTest(signal=signal, value=value):
        self._outback_swipe_ready()
        values = {"Cruise_Set_Speed": 60, signal: value}
        self.assertTrue(self._rx(self.packer.make_can_msg_safety("ES_DashStatus", SUBARU_CAM_BUS, values)))
        self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
        self.assertTrue(self._tx(self._outback_adjust(cancel=True)))

  def test_outback_swipe_adjust_gating(self):
    self._outback_swipe_ready()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True, cruise_resume=True)))
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True, cancel=True)))
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True, throttle=self.INACTIVE_GAS - 1)))
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

    for kwargs in ({"moving": False}, {"brake": True}, {"gas": True}, {"acc": False}):
      with self.subTest(**kwargs):
        self._outback_swipe_ready(**kwargs)
        self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))

  def test_outback_swipe_repeated_requests_and_cooldown(self):
    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_resume=True)))
    for _ in range(199):
      self._outback_refresh_inputs(dt=10_000)
      self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self._outback_refresh_inputs(dt=10_000)
    self.assertTrue(self._tx(self._outback_adjust()))
    self._outback_refresh_inputs(dt=789_999)
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self._outback_refresh_inputs(dt=1)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

  def test_outback_swipe_cooldown_independent_of_zero_timestamp(self):
    self._outback_init()
    self.safety.set_timer(self.now_us)
    self._outback_refresh_inputs(dt=0)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))
    self._outback_refresh_inputs(dt=799_999)
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self._outback_refresh_inputs(dt=1)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

  def test_outback_swipe_rejects_unsolicited_releases(self):
    for brake_active in (False, True):
      for epb in (False, True):
        with self.subTest(brake_active=brake_active, epb=epb):
          self._outback_init()
          self.assertFalse(self._tx(self._outback_adjust(brake_active=brake_active, epb=epb)))
          self.assertTrue(self._tx(self._outback_adjust(cancel=True, brake_active=brake_active, epb=epb)))
          self.assertFalse(self._tx(self._outback_adjust(brake_active=brake_active, epb=epb)))

  def test_outback_swipe_release_survives_condition_changes(self):
    for condition in ("brake", "gas", "buttons", "stale"):
      with self.subTest(condition=condition):
        self._outback_swipe_ready()
        self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
        if condition == "brake":
          self.assertTrue(self._rx(self._user_brake_msg(True)))
        elif condition == "gas":
          self.assertTrue(self._rx(self._user_gas_msg(True)))
        elif condition == "buttons":
          self.assertTrue(self._rx(self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {"Main": 1})))
          self.assertFalse(self._tx(self._outback_adjust()))
          self._outback_refresh_inputs(streams=("switch",))
        else:
          self._outback_swipe_tick(150_001)
        self.assertTrue(self._tx(self._outback_adjust()))
        self.assertFalse(self._tx(self._outback_adjust()))

  def test_outback_swipe_standalone_cancel_clears_latch(self):
    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_resume=True)))
    self.assertTrue(self._tx(self._outback_adjust(cancel=True)))
    self.assertFalse(self._tx(self._outback_adjust()))

    self._outback_refresh_inputs(dt=800_000)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertFalse(self._tx(self._outback_adjust(cancel=True, throttle=self.INACTIVE_GAS - 1)))
    self.assertTrue(self._tx(self._outback_adjust()))

    self._outback_refresh_inputs(dt=800_000)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self._outback_sample(acc=False)
    self.assertFalse(self._tx(self._outback_adjust()))

  def test_outback_swipe_cleanup_and_cancel_ignore_stale_inputs(self):
    self._outback_init()
    self.safety.set_timer(self.now_us)
    self.assertTrue(self._tx(self._outback_adjust(cancel=True)))
    self.assertFalse(self._tx(self._outback_adjust()))

    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self._outback_swipe_tick(150_001)
    self.assertTrue(self._tx(self._outback_adjust()))
    self.assertFalse(self._tx(self._outback_adjust()))

    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_resume=True)))
    self._outback_swipe_tick(150_001)
    self.assertTrue(self._tx(self._outback_adjust(cancel=True)))
    self.assertFalse(self._tx(self._outback_adjust()))

  def test_outback_swipe_requires_fresh_inputs(self):
    for missing in self.OUTBACK_INPUT_STREAMS:
      with self.subTest(missing=missing):
        others = [s for s in self.OUTBACK_INPUT_STREAMS if s != missing]
        self._outback_init()
        self._outback_refresh_inputs(streams=others, dt=100_000)
        self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
        self._outback_refresh_inputs(streams=(missing,), dt=0)
        self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertTrue(self._tx(self._outback_adjust()))

        self._outback_swipe_ready()
        self._outback_refresh_inputs(streams=others, dt=150_000)
        self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertTrue(self._tx(self._outback_adjust()))

        self._outback_swipe_ready()
        self._outback_refresh_inputs(streams=others, dt=150_001)
        self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
        self._outback_refresh_inputs(streams=(missing,), dt=0)
        self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
        self.assertTrue(self._tx(self._outback_adjust()))

  def test_outback_swipe_invalid_samples_do_not_refresh_inputs(self):
    for source in self.OUTBACK_INPUT_STREAMS:
      for kind in ("invalid", "checksum_bad", "counter_invalid"):
        for boundary_dt, allowed in ((150_000, True), (150_001, False)):
          with self.subTest(source=source, kind=kind, boundary_dt=boundary_dt):
            others = [s for s in self.OUTBACK_INPUT_STREAMS if s != source]
            # Disable MADS so a rejected RX frame only clears controls_allowed;
            # main_released and the swipe inputs otherwise remain eligible.
            self._outback_init(mads=False)
            self._outback_refresh_inputs(acc=True, moving=True, brake=False, gas=False, dt=100_000)

            msg = self._outback_input_msg(source, acc=True, moving=True, brake=False, gas=False)
            self.assertTrue(self._rx(msg))
            dat = bytes(libsafety_py.ffi.buffer(msg.data, 8))
            if kind == "counter_invalid":
              for _ in range(common.MAX_WRONG_COUNTERS - 1):
                self.assertTrue(self._rx(msg))
              invalid_msg = msg
            elif kind == "checksum_bad":
              invalid_msg = libsafety_py.make_CANPacket(msg.addr, msg.bus, dat)
              invalid_msg.data[0] ^= 1
            else:
              invalid_msg = libsafety_py.make_CANPacket(msg.addr, msg.bus, dat[:7])

            self._outback_refresh_inputs(streams=others, dt=150_001)
            if kind == "invalid":
              # A frame with a non-matching DLC is ignored by the RX check.
              self.assertTrue(self._rx(invalid_msg))
            else:
              self.assertFalse(self._rx(invalid_msg))

            # An invalid RX frame clears controls_allowed; restore only that
            # eligibility so rejection depends on the stale source stream.
            self.safety.set_controls_allowed(True)
            self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
            self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))

            self.assertTrue(self._rx(self._outback_input_msg(source, acc=True, moving=True, brake=False, gas=False)))
            self._outback_refresh_inputs(streams=others, dt=boundary_dt)
            self.assertEqual(self._tx(self._outback_adjust(cruise_set=True)), allowed)
            if allowed:
              self.assertTrue(self._tx(self._outback_adjust()))
            else:
              self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))

  def test_outback_swipe_requires_acc_main_on(self):
    self._outback_swipe_ready()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_acc_main_on())
    self._outback_refresh_inputs(main=False, acc=True, dt=0)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))
    self._outback_refresh_inputs(main=True, acc=True, dt=0)
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

  def test_outback_swipe_interrupted_release_recovers_without_repeated_assertion(self):
    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    for _ in range(2):
      self._outback_swipe_tick(400_000)
      self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    # The interrupted release remains valid even after its inputs go stale.
    self.assertTrue(self._tx(self._outback_adjust()))
    self.assertFalse(self._tx(self._outback_adjust()))

    self._outback_refresh_inputs(acc=True, dt=100_000)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._tx(self._outback_adjust()))

  def test_outback_swipe_driver_priority(self):
    for button in ("Main", "Set", "Resume"):
      with self.subTest(button=button):
        self._outback_swipe_ready()
        self._outback_swipe_tick()
        self.assertTrue(self._rx(self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {button: 1})))
        for _ in range(100):
          self._outback_swipe_tick()
          self.assertFalse(self._tx(self._outback_adjust(cruise_resume=True)))

    self._outback_swipe_ready()
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {"Resume": 1})))
    self.assertFalse(self._tx(self._outback_adjust(cruise_set=True)))
    self.assertFalse(self._tx(self._outback_adjust()))
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("Cruise_Buttons", SUBARU_ALT_BUS, {"Resume": 0})))
    self.assertTrue(self._tx(self._outback_adjust()))
    self._outback_refresh_inputs(acc=True, dt=800_000)
    self.assertTrue(self._tx(self._outback_adjust(cruise_set=True)))

  def _outback_bad_checksum(self, msg):
    msg.data[0] ^= 1
    self.assertFalse(self._rx(msg))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_invalid_rx_disengages_immediately(self):
    self._outback_init()
    for _, m, build in self._rx_check_builders():
      for unified in (False, True):
        with self.subTest(addr=hex(m.addr), unified=unified):
          self._outback_init(unified=unified)
          self._outback_enable(acc=True)
          self.assertTrue(self.safety.get_controls_allowed())
          self._outback_bad_checksum(build())
          self.assertFalse(self._tx(self._torque_cmd_msg(1, True)))
          self.assertFalse(self._tx(self._torque_cmd_msg(0, True)))
          self.assertTrue(self._tx(self._torque_cmd_msg(0, False)))
          self.assertTrue(self._rx(build()))
          self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_invalid_counter(self):
    self._outback_init()
    self._outback_enable()
    # A first counter need not start at zero. Establish a good sequence first.
    self.assertTrue(self._rx(self._speed_msg(10)))
    msg = self._speed_msg(10)
    for _ in range(common.MAX_WRONG_COUNTERS):
      self.assertTrue(self._rx(msg))
      self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._rx(msg))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_rx_fault_recovery(self):
    self._outback_init(unified=True)
    self._outback_enable()
    self.safety.set_unseen_rx_checks_valid()
    self._outback_bad_checksum(self._speed_msg(10))
    self.safety.safety_tick()
    for hud in (0, 0, 1):
      self._outback_sample(hud)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._rx(self._speed_msg(10)))
    self._outback_sample(1, acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self._outback_sample(1, acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_enable(acc=True)

  def test_outback_rx_fault_discards_engagement_history(self):
    for unified in (False, True):
      with self.subTest(unified=unified):
        self._outback_init(unified=unified)
        self._outback_sample(1 if unified else 0)
        self._outback_sample(1 if unified else 0)
        self.safety.set_unseen_rx_checks_valid()
        self._outback_bad_checksum(self._speed_msg(10))
        self.assertTrue(self._rx(self._speed_msg(10)))
        self.safety.safety_tick()
        self.assertTrue(self.safety.safety_config_valid())
        # Neither a cached Ready nor a pre-fault pair of Off samples qualifies.
        self._outback_sample(1, acc=unified)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        if unified:
          self._outback_sample(1, acc=False)
          self._outback_sample(1, acc=True)
          self.assertTrue(self.safety.get_controls_allowed_lateral())
        else:
          self._outback_enable()

  def test_outback_lag_blocks_reentry_until_healthy_tick(self):
    self._outback_init()
    self._outback_enable()
    self.safety.set_rx_checks_received(0, 1_100_000)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for hud in (0, 0, 1):
      self._outback_sample(hud)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.safety.set_rx_checks_received(-1, 0)
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_enable()

  def test_outback_rx_fault_cancels_brake_pause(self):
    self._outback_init(pause=True)
    self._outback_enable()
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_bad_checksum(self._speed_msg(10))
    self.assertTrue(self._rx(self._speed_msg(10)))
    self.safety.set_unseen_rx_checks_valid()
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid())
    self.assertTrue(self._rx(self._user_brake_msg(False)))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_main_alone_never_engages_and_off_disengages(self):
    for unified in (False, True):
      with self.subTest(unified=unified):
        self._outback_init(unified=unified)
        self.assertTrue(self._rx(self._acc_state_msg(True)))
        self.assertTrue(self.safety.get_acc_main_on())
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._outback_enable()
        self.assertTrue(self._rx(self._acc_state_msg(False)))
        self.assertFalse(self.safety.get_acc_main_on())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self._tx(self._torque_cmd_msg(35)))
        self.assertTrue(self._rx(self._acc_state_msg(True)))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_acc_does_not_enable_lateral(self):
    for hud in (None, 0, 1, 2, 3):
      with self.subTest(hud=hud):
        self._outback_init()
        self._outback_sample(hud)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._outback_sample(hud, acc=True)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self._tx(self._torque_cmd_msg(1, True)))

  def test_outback_unified_requires_current_display(self):
    for hud, gap, allowed in ((None, 100_000, False), (0, 100_000, False), (1, 250_000, True),
                              (2, 100_000, True), (1, 250_001, False)):
      with self.subTest(hud=hud, gap=gap):
        self._outback_init(unified=True)
        self._outback_sample(hud)
        self._outback_sample(acc=True, dt=gap)
        self.assertEqual(self.safety.get_controls_allowed_lateral(), allowed)
        self.assertEqual(self._tx(self._torque_cmd_msg(35)), allowed)

  def test_outback_unified(self):
    self._outback_init(unified=True)
    self._outback_sample(1)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_sample(1, acc=True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self._tx(self._torque_cmd_msg(35)))
    self._outback_sample(0, acc=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(35)))
    self._outback_sample(0, acc=True, dt=300_000)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_sample(2)
    self._outback_sample(2, acc=True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._outback_sample(2)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_outback_unified_off_then_manual_ready(self):
    self._outback_init(unified=True)
    self._outback_sample(0)
    self._outback_sample(0, acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_sample(1, acc=True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._outback_sample(0, acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_unified_off_priority(self):
    for delay in (0, 250_000, 250_001):
      self._outback_init(unified=True)
      self._outback_sample(1)
      self._outback_sample(0)
      self._outback_sample(1, dt=delay)
      self._outback_sample(acc=True, dt=0)
      self.assertEqual(self.safety.get_controls_allowed_lateral(), delay > 250_000)
    self._outback_init(unified=True)
    self._outback_sample(1)
    self._outback_sample(0, acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_unified_blockers(self):
    for change in ({"held": True}, {"held": None, "dt": 150_001}, {"main": False}):
      self._outback_init(unified=True)
      self._outback_sample(1)
      self._outback_sample(acc=True, **change)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_init(unified=True)
    self._outback_sample(1, main=False)
    self._outback_sample(acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_init(unified=True)
    self._outback_sample(1)
    self._outback_sample(3)
    self._outback_sample(acc=True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    for pause in (True, False):
      self._outback_init(unified=True, pause=pause)
      self._outback_sample(1)
      self.assertTrue(self._rx(self._user_brake_msg(True)))
      self._outback_sample(acc=True)
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self._rx(self._user_brake_msg(False)))
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_off_blocks_torque_with_acc(self):
    for acc_before_off in (False, True):
      with self.subTest(acc_before_off=acc_before_off):
        self._outback_init()
        self._outback_enable()
        self._outback_sample(2, acc=acc_before_off)
        self.assertTrue(self.safety.get_controls_allowed_lateral())
        self._outback_sample(3, acc=acc_before_off)
        self._outback_sample(0, acc=acc_before_off)
        self._outback_sample(acc=True)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self._tx(self._torque_cmd_msg(1, True)))
        self.assertFalse(self._tx(self._torque_cmd_msg(0, True)))
        self.assertTrue(self._tx(self._torque_cmd_msg(0, False)))

  def test_outback_torque_history_after_off(self):
    for rejected in (False, True):
      with self.subTest(rejected=rejected):
        self._outback_init()
        self._outback_enable(acc=True)
        if not rejected:
          for torque in (35, 70, 105):
            self.assertTrue(self._tx(self._torque_cmd_msg(torque)))
        self._outback_sample(0, acc=True)
        if rejected:
          for torque in (35, 70, 105):
            self.assertFalse(self._tx(self._torque_cmd_msg(torque)))
        # No neutral TX between Off and Ready. Rate limits must restart at zero.
        self._outback_enable(acc=True)
        self.assertFalse(self._tx(self._torque_cmd_msg(70)))
        self.assertTrue(self._tx(self._torque_cmd_msg(35)))

  def test_outback_stock_acc(self):
    self._outback_init(mads=False)
    self._outback_sample(0, acc=True)
    self.assertTrue(self._tx(self._torque_cmd_msg(35)))
    self._outback_sample(0, acc=False)
    self.assertFalse(self._tx(self._torque_cmd_msg(35)))

  def test_outback_ready_requires_stable_off(self):
    for hud in (1, 2, 3):
      with self.subTest(hud=hud):
        self._outback_init()
        for state in (0, hud, 1):
          self._outback_sample(state)
          self.assertFalse(self.safety.get_controls_allowed_lateral())
    for change in ({"held": True}, {"main": False}):
      with self.subTest(change=change):
        self._outback_init()
        self._outback_sample(0)
        self._outback_sample(0)
        self._outback_sample(**change)
        self._outback_sample(1)
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._outback_sample(0, **change)
        self._outback_sample(0)
        self._outback_sample(1)
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_outback_freshness(self):
    for source, limit in (({}, 250_000), ({"held": None}, 150_000), ({"main": None}, 150_000)):
      for dt in (0, limit, limit + 1):
        with self.subTest(source=source, dt=dt):
          self._outback_init()
          self._outback_sample(0)
          self._outback_sample(0)
          self._outback_sample(1, dt=dt, **source)
          self.assertEqual(self.safety.get_controls_allowed_lateral(), dt == limit)

  def test_outback_brake(self):
    for disengage, pause in ((True, False), (False, True), (False, False)):
      with self.subTest(disengage=disengage, pause=pause):
        self._outback_init(disengage=disengage, pause=pause)
        self.assertTrue(self._rx(self._user_brake_msg(True)))
        self._outback_sample(acc=True)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        for hud in (0, 0, 1):
          self._outback_sample(hud, acc=True)
        self.assertEqual(self.safety.get_controls_allowed_lateral(), not (disengage or pause))
        self.assertTrue(self._rx(self._user_brake_msg(False)))
        self.assertEqual(self.safety.get_controls_allowed_lateral(), not (disengage or pause))

  def test_outback_off_cancels_brake_pause(self):
    self._outback_init(pause=True)
    self._outback_enable()
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._outback_sample(0)
    self.assertTrue(self._rx(self._user_brake_msg(False)))
    self.assertFalse(self.safety.get_controls_allowed_lateral())


if __name__ == "__main__":
  unittest.main()
