import unittest
from types import SimpleNamespace
from typing import cast

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags, SubaruSafetyFlags
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.subaru.icbm import SWIPE_FEEDBACK_FRESH_NS

Button = structs.CarState.ButtonEvent.Type
CAN_TIME_BASE_NS = 1_000_000_000


class TestOutback(unittest.TestCase):
  CS: CarState
  CC: CarController

  def setUp(self):
    fp = gen_empty_fingerprint()
    fp[CanBus.alt][0x146] = 8
    model = CAR.SUBARU_OUTBACK
    cp = CarInterface.get_params(model, fp, [], False, False, False)
    sp = CarInterface.get_params_sp(cp, model, fp, [], False, False, False)
    self.assertFalse(sp.intelligentCruiseButtonManagementAvailable)
    self.assertTrue(sp.pcmCruiseSpeed)
    self.assertEqual(cp.safetyConfigs[0].safetyParam, SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.OUTBACK_LKAS)
    self.ci = CarInterface(cp, sp)
    self.CS = cast(CarState, self.ci.CS)
    self.CC = cast(CarController, self.ci.CC)
    self.packer = CANPacker(DBC[model][Bus.pt])
    self.CS.update(self.ci.can_parsers)
    self.now = 0

  def update(self, *frames):
    self.now += 10_000_000
    for parser in self.ci.can_parsers.values():
      parser.update([(self.now, frames)])
    return self.CS.update(self.ci.can_parsers)[0]

  def test_no_stop_and_go_subscription(self):
    self.assertNotIn("Brake_Pedal", self.ci.can_parsers[Bus.pt].vl)

  def test_optional_buttons(self):
    cp = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK)
    self.assertFalse(cp.flags & SubaruFlags.HAS_CRUISE_BUTTONS)
    self.assertFalse(cp.safetyConfigs[0].safetyParam & SubaruSafetyFlags.OUTBACK_LKAS)
    for name, button in (("Main", Button.mainCruise), ("Set", Button.setCruise), ("Resume", Button.resumeCruise)):
      for pressed, count in ((True, 1), (True, 0), (False, 1), (False, 0)):
        cs = self.update(self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {name: int(pressed)}))
        self.assertEqual([(e.type, e.pressed) for e in cs.buttonEvents], [(button, pressed)] * count)
        self.assertFalse(self.CS.update_button_enable(cs.buttonEvents))

  def hud(self, state):
    return self.packer.make_can_msg("ES_LKAS_State", CanBus.camera, {"LKAS_Dash_State": state})

  def main(self, held=0, available=1):
    return (self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {"Main": held}),
            self.packer.make_can_msg("CruiseControl", CanBus.alt, {"Cruise_On": available}))

  def test_unified_display_freshness(self):
    self.assertFalse(self.update(*self.main()).outbackLkasReady)
    for hud in (0, 1, 2, 3, 1):
      self.assertEqual(self.update(*self.main(), self.hud(hud)).outbackLkasReady, hud in (1, 2))
    self.now += 240_000_000
    self.assertTrue(self.update(*self.main()).outbackLkasReady)
    self.assertFalse(self.update(*self.main()).outbackLkasReady)

  def test_tap_and_lkas_in_one_tick(self):
    self.update(*self.main(), self.hud(0))
    self.update(*self.main(), self.hud(0))
    cs = self.update(self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {"Set": 1}),
                     self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {"Set": 0}),
                     self.packer.make_can_msg("ES_LKAS_State", CanBus.camera, {"LKAS_Dash_State": 1}))
    self.assertEqual([(e.type, e.pressed) for e in cs.buttonEvents],
                     [(Button.setCruise, True), (Button.setCruise, False), (Button.lkas, True)])
    self.assertEqual(len(self.update().buttonEvents), 0)

  def test_main_restore_and_direction(self):
    def edges(*frames):
      return [b.pressed for b in self.update(*frames).buttonEvents if b.type == Button.lkas]
    self.assertEqual(edges(*self.main(), self.hud(1)), [])
    self.assertEqual(edges(self.hud(2)), [])
    self.assertEqual(edges(self.hud(0)), [False])
    self.assertEqual(edges(self.hud(1)), [])  # Bounce without a stable Off interval
    self.assertEqual(edges(self.hud(0)), [False])
    self.assertEqual(edges(self.hud(0)), [])
    self.assertEqual(edges(*self.main(1), *self.main(0)), [])
    self.now += 180_000_000
    self.assertEqual(edges(*self.main(), self.hud(1)), [])
    self.assertEqual(edges(self.hud(0), self.hud(1)), [False])
    self.assertEqual(edges(self.hud(2), self.hud(1)), [])

  def test_reserved_does_not_mask_off(self):
    for batched in (False, True):
      self.update(*self.main(), self.hud(1))
      if batched:
        cs = self.update(self.hud(3), self.hud(0))
      else:
        self.update(self.hud(3))
        cs = self.update(self.hud(0))
      self.assertEqual([e.pressed for e in cs.buttonEvents if e.type == Button.lkas], [False])

  def test_panda_and_decoder(self):
    from opendbc.safety.tests.libsafety.libsafety_py import libsafety, make_CANPacket

    config = self.ci.CP.safetyConfigs[0]
    libsafety.set_current_safety_param_sp(0)
    libsafety.set_safety_hooks(config.safetyModel.raw, config.safetyParam)
    libsafety.init_tests()
    libsafety.set_mads_params(True, False, True)

    def tick(hud, expected, allowed, main=True, held=False, brake=False, gap=100):
      self.now += (gap - 10) * 1_000_000
      frames = [*self.main(held)] if main else []
      frames.extend((self.packer.make_can_msg("Brake_Status", CanBus.alt, {"Brake": int(brake)}), self.hud(hud)))
      cs = self.update(*frames)
      libsafety.set_timer(self.now // 1000)
      for address, data, bus in frames:
        self.assertTrue(libsafety.safety_rx_hook(make_CANPacket(address, bus, data)))
      self.assertEqual([e.pressed for e in cs.buttonEvents if e.type == Button.lkas], expected)
      self.assertEqual(libsafety.get_controls_allowed_lateral(), allowed)

    tick(1, [], False)  # Main and initial Ready
    tick(0, [False], False)
    tick(1, [], False)  # bounce
    for invalid in ({"held": True}, {"main": False, "gap": 160}, {"gap": 300}):
      tick(0, [False], False)
      tick(0, [], False)
      tick(1, [], False, **invalid)
    tick(0, [False], False)
    tick(0, [], False)
    tick(1, [True], True)
    tick(3, [], True)
    tick(0, [False], False, brake=True)
    tick(0, [], False)
    tick(1, [True], True)
    tick(0, [False], False)
    tick(0, [], False)
    tick(1, [True], False, brake=True)  # raw edge only, no queued rearm
    tick(1, [], False)
    self.assertFalse(libsafety.safety_redundancy_fault)

  def test_future_main_cannot_refresh_earlier_ready(self):
    self.update(*self.main(), self.hud(0))
    self.update(*self.main(), self.hud(0))
    batch = [(self.now + 200_000_000, [self.hud(1)]), (self.now + 205_000_000, self.main())]
    for parser in self.ci.can_parsers.values():
      parser.update(batch)
    self.assertFalse(self.CS.update(self.ci.can_parsers)[0].buttonEvents)

  def test_transient_brake(self):
    self.update(*self.main(), self.hud(0))
    self.update(*self.main(), self.hud(0))
    frames = [self.packer.make_can_msg("Brake_Status", CanBus.alt, {"Brake": v}) for v in (1, 0)]
    cs = self.update(frames[0], self.hud(1), frames[1])
    self.assertFalse(cs.brakePressed)
    self.assertFalse(cs.buttonEvents)

  def test_no_rise_after_lost_baseline(self):
    for gap in (160_000_000, 300_000_000):
      self.update(*self.main(), self.hud(0))
      self.update(*self.main(), self.hud(0))
      self.now += gap
      frames = self.main() if gap > 250_000_000 else ()
      self.assertEqual(len(self.update(*frames, self.hud(1)).buttonEvents), 0)

  def test_liftgate(self):
    for signal in ("DOOR_OPEN_TRUNK", "DOOR_OPEN_FL"):
      for opened in (True, False):
        cs = self.update(self.packer.make_can_msg("BodyInfo", CanBus.main, {signal: int(opened)}))
        self.assertEqual(cs.doorOpen, opened)

  def test_factory_cluster_target_units(self):
    for units, metric, target, expected in ((0, True, 30, 30 * CV.KPH_TO_MS), (1, False, 60, 60 * CV.MPH_TO_MS)):
      with self.subTest(units=units):
        cs = self.update(self.packer.make_can_msg("Dashlights", CanBus.main, {"UNITS": units}),
                         self.packer.make_can_msg("ES_DashStatus", CanBus.camera, {"Cruise_Set_Speed": target}))
        self.assertEqual(cs.cruiseState.speedClusterMetric, metric)
        self.assertAlmostEqual(cs.cruiseState.speed, expected, delta=1e-6)

  def test_accepted_feedback_sample_timestamps(self):
    self.now = 1_000_000_000
    es_distance = self.packer.make_can_msg("ES_Distance", CanBus.alt, {"COUNTER": 1})
    cruise = self.packer.make_can_msg("CruiseControl", CanBus.alt, {"Cruise_On": 1, "Cruise_Activated": 1})
    cs = self.update(es_distance, cruise)
    accepted_ns = self.now
    self.assertEqual((cs.esDistanceTsNanos, cs.cruiseControlTsNanos), (accepted_ns, accepted_ns))

    # Cached feedback keeps the accepted sample timestamp when no new frame arrives.
    cs = self.update()
    self.assertEqual((cs.esDistanceTsNanos, cs.cruiseControlTsNanos), (accepted_ns, accepted_ns))

    # Only a newly accepted ES_Distance sample advances its timestamp.
    cs = self.update(self.packer.make_can_msg("ES_Distance", CanBus.alt, {"COUNTER": 2}))
    self.assertEqual((cs.esDistanceTsNanos, cs.cruiseControlTsNanos), (self.now, accepted_ns))

  def _swipe_cs(self, **state_overrides):
    self.CS.update(self.ci.can_parsers)
    state = structs.CarState(canValid=True, canTimeout=False, vEgo=15., canTimeNs=CAN_TIME_BASE_NS,
                             esDistanceTsNanos=CAN_TIME_BASE_NS, cruiseControlTsNanos=CAN_TIME_BASE_NS)
    state.cruiseState.enabled = True
    state.cruiseState.available = True
    state.cruiseState.speedCluster = 15.
    for key, value in state_overrides.items():
      if key == "cruise":
        for attr, attr_value in value.items():
          setattr(state.cruiseState, attr, attr_value)
      else:
        setattr(state, key, value)
    cs = SimpleNamespace(**{key: getattr(self.CS, key) for key in self.CS.__dict__ if key.endswith("_msg")})
    cs.out = state
    cs.es_distance_msg = {**self.CS.es_distance_msg, "COUNTER": 5}
    cs.ready = False
    return cs

  def _swipe_frames(self, direction, cs=None, frames=12, on_frame=None, times=None, refresh_feedback=True):
    cs = cs or self._swipe_cs()
    cc = structs.CarControl.new_message()
    cc_sp = structs.CarControlSP()
    parser = CANParser(DBC[CAR.SUBARU_OUTBACK][Bus.pt], [("ES_Distance", float("nan"))], CanBus.alt)
    result = []
    if times is None:
      times = [i * 10_000_000 for i in range(frames)]
    for i, now_nanos in enumerate(times):
      if refresh_feedback:
        can_time_ns = CAN_TIME_BASE_NS + now_nanos
        cs.out.canTimeNs = can_time_ns
        cs.out.esDistanceTsNanos = can_time_ns
        cs.out.cruiseControlTsNanos = can_time_ns
      if on_frame is not None:
        on_frame(i, cs)
      _, sends = self.CC.update(cc.as_reader(), cc_sp, cs, now_nanos)
      for address, data, bus in sends:
        if address == 0x221 and bus == CanBus.alt:
          parser.update([(now_nanos, [(address, data, bus)])])
          result.append(parser.vl["ES_Distance"].copy())
    return result

  def _outback_panda(self):
    from opendbc.safety.tests.libsafety.libsafety_py import libsafety, make_CANPacket

    config = self.ci.CP.safetyConfigs[0]
    libsafety.set_current_safety_param_sp(0)
    libsafety.set_safety_hooks(config.safetyModel.raw, config.safetyParam)
    libsafety.init_tests()
    libsafety.set_mads_params(True, False, False)
    return libsafety, make_CANPacket

  def _outback_panda_rx(self, libsafety, make_CANPacket, now_nanos, *, acc=True):
    libsafety.set_timer(now_nanos // 1000)
    frames = [
      self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {"Main": 0, "Set": 0, "Resume": 0}),
      self.packer.make_can_msg("CruiseControl", CanBus.alt, {"Cruise_On": 1, "Cruise_Activated": int(acc)}),
      self.packer.make_can_msg("Wheel_Speeds", CanBus.alt, {wheel: 10 for wheel in ("FR", "FL", "RR", "RL")}),
      self.packer.make_can_msg("Brake_Status", CanBus.alt, {"Brake": 0}),
      self.packer.make_can_msg("Throttle", CanBus.main, {"Throttle_Pedal": 0}),
    ]
    for address, data, bus in frames:
      self.assertTrue(libsafety.safety_rx_hook(make_CANPacket(address, bus, data)))

  def _outback_panda_send(self, libsafety, make_CANPacket, cs, now_nanos, parser=None, refresh_feedback=True):
    if refresh_feedback:
      cs.out.canTimeNs = now_nanos
      cs.out.esDistanceTsNanos = now_nanos
      cs.out.cruiseControlTsNanos = now_nanos
    cc = structs.CarControl.new_message()
    _, sends = self.CC.update(cc.as_reader(), structs.CarControlSP(), cs, now_nanos)
    result = []
    for address, data, bus in sends:
      if address == 0x221 and bus == CanBus.alt:
        libsafety.set_timer(now_nanos // 1000)
        accepted = libsafety.safety_tx_hook(make_CANPacket(address, bus, data))
        parsed = None
        if parser is not None:
          parser.update([(now_nanos, [(address, data, bus)])])
          parsed = parser.vl["ES_Distance"].copy()
        result.append((address, data, bus, accepted, parsed))
    return result

  def test_outback_swipe_pulse(self):
    self.assertTrue(self.CC.request_outback_swipe(1))
    self.assertFalse(self.CC.request_outback_swipe(1))
    # Cached factory feedback retains its sample timestamp through the release.
    frames = self._swipe_frames(1, refresh_feedback=False)
    self.assertEqual(len(frames), 2)
    self.assertEqual([f["COUNTER"] for f in frames], [6, 7])
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertTrue(all(f["Cruise_Cancel"] == 0 and f["Cruise_Throttle"] == 1818 for f in frames))

    self.CC.reset_outback_swipe()
    self.assertTrue(self.CC.request_outback_swipe(-1, now_nanos=800_000_000))
    frames = self._swipe_frames(-1, times=[800_000_000, 850_000_000])
    self.assertEqual(len(frames), 2)
    self.assertEqual([(f["Cruise_Set"], f["Cruise_Resume"]) for f in frames], [(1, 0), (0, 0)])

  def test_outback_swipe_interleaved_factory_frame(self):
    cs = self._swipe_cs()

    def interleave(i, state):
      if i == 1:
        state.es_distance_msg["COUNTER"] = 6

    self.assertTrue(self.CC.request_outback_swipe(1))
    frames = self._swipe_frames(1, cs=cs, on_frame=interleave)
    self.assertEqual([f["COUNTER"] for f in frames], [6, 7])
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])

  def test_outback_swipe_outage_discards_unapplied_press(self):
    for index, intervention in enumerate(("acc", "gas")):
      with self.subTest(intervention=intervention):
        base_ns = index * 1_000_000_000
        self.CC.reset_outback_swipe()
        cs = self._swipe_cs()
        self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))
        if intervention == "acc":
          cs.out.cruiseState.enabled = False
        else:
          cs.out.gasPressed = True
        self.CC.discard_unapplied_outback_swipe()

        # Recovery inside the old expiry window cannot restore the discarded press.
        cs.out.cruiseState.enabled = True
        cs.out.gasPressed = False
        self.assertEqual(self._swipe_frames(1, cs=cs, times=[base_ns + 100_000_000]), [])
        self.assertEqual(self.CC.frames_left, 0)

        self.assertTrue(self.CC.request_outback_swipe(-1, now_nanos=base_ns + 100_000_000))
        frames = self._swipe_frames(-1, cs=cs, times=[base_ns + 100_000_000, base_ns + 150_000_000])
        self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(0, 1), (0, 0)])

  def test_outback_swipe_outage_preserves_pending_release(self):
    cs = self._swipe_cs()
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=0))

    def discard_after_press(i, state):
      if i == 1:
        self.CC.discard_unapplied_outback_swipe()
        self.assertEqual(self.CC.frames_left, 1)
        self.assertFalse(self.CC.request_outback_swipe(-1))

    frames = self._swipe_frames(1, cs=cs, on_frame=discard_after_press)
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_expires_before_press(self):
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=0))
    self.assertEqual(self._swipe_frames(1, times=[150_000_001]), [])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_pending_release_does_not_expire(self):
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=0))
    frames = self._swipe_frames(1, times=[0, 200_000_000])
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_factory_cancel(self):
    cs = self._swipe_cs()
    cs.es_distance_msg["Cruise_Cancel"] = 1
    self.assertTrue(self.CC.request_outback_swipe(1))
    self.assertEqual(self._swipe_frames(1, cs=cs), [])

    cs = self._swipe_cs()
    self.assertTrue(self.CC.request_outback_swipe(1))

    def cancel_after_press(i, state):
      if i == 1:
        state.es_distance_msg["Cruise_Cancel"] = 1

    frames = self._swipe_frames(1, cs=cs, on_frame=cancel_after_press)
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"], f["Cruise_Cancel"]) for f in frames],
                     [(1, 0, 0), (0, 0, 1)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_invalid_target_during_pulse(self):
    cs = self._swipe_cs()
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=0))

    def invalidate_target(i, state):
      if i == 1:
        state.out.cruiseState.speedCluster = 0.

    frames = self._swipe_frames(1, cs=cs, on_frame=invalidate_target, times=[0, 10_000_000, 200_000_000])
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

    cs.out.cruiseState.speedCluster = 15.
    self.assertTrue(self.CC.request_outback_swipe(-1, now_nanos=800_000_000))
    frames = self._swipe_frames(-1, cs=cs, times=[800_000_000, 850_000_000])
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(0, 1), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_driver_intervention_after_press(self):
    for index, attribute in enumerate(("brakePressed", "gasPressed")):
      with self.subTest(attribute=attribute):
        base_ns = index * 1_000_000_000
        self.CC.reset_outback_swipe()
        cs = self._swipe_cs()
        self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

        def intervene(i, state, attribute=attribute):
          if i == 1:
            setattr(state.out, attribute, True)

        times = [base_ns + i * 10_000_000 for i in range(8)]
        frames = self._swipe_frames(1, cs=cs, on_frame=intervene, times=times)
        self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
        self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_controller_and_panda_release_recovery(self):
    from opendbc.safety.tests.libsafety.libsafety_py import libsafety, make_CANPacket

    config = self.ci.CP.safetyConfigs[0]
    libsafety.set_current_safety_param_sp(0)
    libsafety.set_safety_hooks(config.safetyModel.raw, config.safetyParam)
    libsafety.init_tests()
    libsafety.set_mads_params(True, False, False)

    def packet(frame):
      address, data, bus = frame
      return make_CANPacket(address, bus, data)

    def rx(now_nanos):
      libsafety.set_timer(now_nanos // 1000)
      frames = [
        self.packer.make_can_msg("Cruise_Buttons", CanBus.alt, {"Main": 0, "Set": 0, "Resume": 0}),
        self.packer.make_can_msg("CruiseControl", CanBus.alt, {"Cruise_On": 1, "Cruise_Activated": 1}),
        self.packer.make_can_msg("Wheel_Speeds", CanBus.alt, {wheel: 10 for wheel in ("FR", "FL", "RR", "RL")}),
        self.packer.make_can_msg("Brake_Status", CanBus.alt, {"Brake": 0}),
        self.packer.make_can_msg("Throttle", CanBus.main, {"Throttle_Pedal": 0}),
      ]
      for frame in frames:
        self.assertTrue(libsafety.safety_rx_hook(packet(frame)))

    cs = self._swipe_cs()
    cc = structs.CarControl.new_message()
    cc_sp = structs.CarControlSP()

    def send(now_nanos):
      cs.out.canTimeNs = now_nanos
      cs.out.esDistanceTsNanos = now_nanos
      cs.out.cruiseControlTsNanos = now_nanos
      _, sends = self.CC.update(cc.as_reader(), cc_sp, cs, now_nanos)
      result = []
      for frame in sends:
        address, _, bus = frame
        if address == 0x221 and bus == CanBus.alt:
          libsafety.set_timer(now_nanos // 1000)
          result.append((frame, libsafety.safety_tx_hook(packet(frame))))
      return result

    start_ns = 1_000_000_000
    rx(start_ns)
    self.assertTrue(libsafety.get_controls_allowed())
    self.assertTrue(self.CC.request_outback_swipe(1, start_ns))
    pressed = send(start_ns)
    self.assertEqual(len(pressed), 1)
    self.assertTrue(pressed[0][1])

    # A control outage and invalid feedback cannot strand Panda's accepted press.
    self.CC.discard_unapplied_outback_swipe()
    self.assertEqual(self.CC.frames_left, 1)
    cs.out.cruiseState.speedCluster = 0.
    rx(start_ns + 60_000_000)
    released = send(start_ns + 60_000_000)
    self.assertEqual(len(released), 1)
    self.assertTrue(released[0][1])
    self.assertFalse(libsafety.safety_tx_hook(packet(released[0][0])))

    # Fresh inputs and the elapsed cooldown permit one new assertion, never a repeat.
    next_ns = start_ns + 800_000_000
    cs.out.cruiseState.speedCluster = 15.
    rx(next_ns)
    self.assertTrue(self.CC.request_outback_swipe(-1, next_ns))
    next_pressed = send(next_ns)
    self.assertEqual(len(next_pressed), 1)
    self.assertTrue(next_pressed[0][1])
    self.assertFalse(libsafety.safety_tx_hook(packet(next_pressed[0][0])))
    next_released = send(next_ns + 50_000_000)
    self.assertEqual(len(next_released), 1)
    self.assertTrue(next_released[0][1])
    self.assertFalse(libsafety.safety_tx_hook(packet(next_released[0][0])))

  def test_outback_swipe_factory_cancel_cleanup_through_panda(self):
    libsafety, make_CANPacket = self._outback_panda()
    parser = CANParser(DBC[CAR.SUBARU_OUTBACK][Bus.pt], [("ES_Distance", float("nan"))], CanBus.alt)
    cs = self._swipe_cs()
    cs.es_distance_msg["Car_Follow"] = 0
    start_ns = 1_000_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, start_ns)
    self.assertTrue(libsafety.get_controls_allowed())
    self.assertTrue(self.CC.request_outback_swipe(1, start_ns))
    pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, start_ns, parser)
    self.assertEqual(len(pressed), 1)
    self.assertTrue(pressed[0][3])
    self.assertEqual((pressed[0][4]["COUNTER"], int(pressed[0][4]["Car_Follow"]), int(pressed[0][4]["Cruise_Cancel"])),
                     (6, 0, 0))

    # Factory CANCEL stays active past the 50 ms release deadline.
    cs.es_distance_msg["Cruise_Cancel"] = 1
    cs.es_distance_msg["Car_Follow"] = 1
    cs.es_distance_msg["COUNTER"] = 6
    active_frames = []
    for offset_ns in (10_000_000, 30_000_000, 60_000_000):
      now_nanos = start_ns + offset_ns
      self._outback_panda_rx(libsafety, make_CANPacket, now_nanos)
      sent = self._outback_panda_send(libsafety, make_CANPacket, cs, now_nanos, parser)
      active_frames.extend(sent)
      if offset_ns == 10_000_000:
        self.assertEqual(len(sent), 1)
        self.assertTrue(sent[0][3])
        parsed = sent[0][4]
        self.assertEqual((parsed["COUNTER"], parsed["Cruise_Cancel"], parsed["Cruise_Set"], parsed["Cruise_Resume"],
                          parsed["Cruise_Throttle"], int(parsed["Car_Follow"])),
                         (7, 1, 0, 0, 1818, 1))
        neutral = self.packer.make_can_msg("ES_Distance", CanBus.alt, {
          "COUNTER": 8, "Cruise_Throttle": 1818, "Cruise_Cancel": 0, "Cruise_Set": 0, "Cruise_Resume": 0})
        self.assertFalse(libsafety.safety_tx_hook(make_CANPacket(neutral[0], neutral[2], neutral[1])))
      else:
        self.assertEqual(sent, [])
    self.assertTrue(all(f[4]["Cruise_Cancel"] == 1 for f in active_frames))
    self.assertEqual(self.CC.frames_left, 0)

    # A fresh gesture after the cooldown succeeds, with no neutral following the CANCEL cleanup.
    cs.es_distance_msg["Cruise_Cancel"] = 0
    cs.es_distance_msg["Car_Follow"] = 0
    cs.es_distance_msg["COUNTER"] = 7
    next_ns = start_ns + 800_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, next_ns)
    self.assertTrue(self.CC.request_outback_swipe(-1, next_ns))
    next_pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, next_ns, parser)
    self.assertEqual(len(next_pressed), 1)
    self.assertTrue(next_pressed[0][3])
    next_released = self._outback_panda_send(libsafety, make_CANPacket, cs, next_ns + 50_000_000, parser)
    self.assertEqual(len(next_released), 1)
    self.assertTrue(next_released[0][3])

  def test_outback_swipe_acc_off_retires_release_through_panda(self):
    libsafety, make_CANPacket = self._outback_panda()
    cs = self._swipe_cs()
    start_ns = 1_000_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, start_ns)
    self.assertTrue(libsafety.get_controls_allowed())
    self.assertTrue(self.CC.request_outback_swipe(1, start_ns))
    pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, start_ns)
    self.assertEqual(len(pressed), 1)
    self.assertTrue(pressed[0][3])

    # Confirmed ACC-off before the 50 ms release deadline retires cleanup with no neutral.
    cs.out.cruiseState.enabled = False
    off_ns = start_ns + 20_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, off_ns, acc=False)
    self.assertFalse(libsafety.get_controls_allowed())
    self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, off_ns), [])
    self.assertEqual(self.CC.frames_left, 0)

    # Reengagement past the release deadline produces neither an orphan neutral nor a stale press.
    cs.out.cruiseState.enabled = True
    for offset_ns in (30_000_000, 50_000_000, 60_000_000):
      now_nanos = start_ns + offset_ns
      self._outback_panda_rx(libsafety, make_CANPacket, now_nanos)
      self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, now_nanos), [])

    next_ns = start_ns + 800_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, next_ns)
    self.assertTrue(self.CC.request_outback_swipe(-1, next_ns))
    next_pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, next_ns)
    self.assertEqual(len(next_pressed), 1)
    self.assertTrue(next_pressed[0][3])
    next_released = self._outback_panda_send(libsafety, make_CANPacket, cs, next_ns + 50_000_000)
    self.assertEqual(len(next_released), 1)
    self.assertTrue(next_released[0][3])

  def test_outback_swipe_invalid_target_preserves_release_through_panda(self):
    libsafety, make_CANPacket = self._outback_panda()
    cs = self._swipe_cs()
    start_ns = 1_000_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, start_ns)
    self.assertTrue(self.CC.request_outback_swipe(1, start_ns))
    pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, start_ns)
    self.assertEqual(len(pressed), 1)
    self.assertTrue(pressed[0][3])

    cs.out.cruiseState.speedCluster = 0.
    release_ns = start_ns + 60_000_000
    self._outback_panda_rx(libsafety, make_CANPacket, release_ns)
    released = self._outback_panda_send(libsafety, make_CANPacket, cs, release_ns)
    self.assertEqual(len(released), 1)
    self.assertTrue(released[0][3])
    self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, release_ns + 10_000_000), [])

  def test_outback_swipe_release_counter_progression(self):
    cases = (
      ("zero_intervening", 5, (), (6, 7), 0),
      ("one_intervening", 5, ((1, 6),), (6, 7), 1),
      ("several_intervening", 5, ((1, 6), (2, 7), (3, 8), (4, 9)), (6, 10), 1),
      ("wrap_15_to_0", 14, ((1, 15), (2, 0)), (15, 1), 1),
      ("duplicates_ignored", 5, ((1, 7), (2, 7), (3, 7)), (6, 8), 1),
    )
    for index, (name, baseline, steps, expected, release_follow) in enumerate(cases):
      with self.subTest(case=name):
        libsafety, make_CANPacket = self._outback_panda()
        parser = CANParser(DBC[CAR.SUBARU_OUTBACK][Bus.pt], [("ES_Distance", float("nan"))], CanBus.alt)
        base_ns = (index + 1) * 1_000_000_000
        cs = self._swipe_cs()
        cs.es_distance_msg["COUNTER"] = baseline
        cs.es_distance_msg["Car_Follow"] = 0
        cs.out.canTimeNs = base_ns
        cs.out.esDistanceTsNanos = base_ns
        cs.out.cruiseControlTsNanos = base_ns
        self._outback_panda_rx(libsafety, make_CANPacket, base_ns)
        self.assertTrue(libsafety.get_controls_allowed())
        self.assertTrue(self.CC.request_outback_swipe(-1, now_nanos=base_ns))

        pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, base_ns, parser, refresh_feedback=False)
        self.assertEqual(len(pressed), 1)
        self.assertTrue(pressed[0][3])
        self.assertEqual((pressed[0][4]["COUNTER"], int(pressed[0][4]["Cruise_Set"]),
                          int(pressed[0][4]["Cruise_Resume"]), int(pressed[0][4]["Car_Follow"])),
                         (expected[0], 1, 0, 0))

        sent_frames = []
        last_counter = baseline
        for i in range(1, 8):
          now_nanos = base_ns + i * 10_000_000
          for step_index, counter in steps:
            if i == step_index:
              cs.es_distance_msg["COUNTER"] = counter
              cs.es_distance_msg["Car_Follow"] = 1
              if counter != last_counter:
                cs.out.canTimeNs = now_nanos
                cs.out.esDistanceTsNanos = now_nanos
                last_counter = counter
          self._outback_panda_rx(libsafety, make_CANPacket, now_nanos)
          sent_frames.extend(self._outback_panda_send(libsafety, make_CANPacket, cs, now_nanos, parser,
                                                      refresh_feedback=False))
        self.assertEqual(len(sent_frames), 1)
        self.assertTrue(sent_frames[0][3])
        parsed = sent_frames[0][4]
        self.assertEqual((parsed["COUNTER"], int(parsed["Car_Follow"]), int(parsed["Cruise_Set"]),
                          int(parsed["Cruise_Resume"]), int(parsed["Cruise_Cancel"]), int(parsed["Cruise_Throttle"])),
                         (expected[1], release_follow, 0, 0, 0, 1818))
        self.assertEqual(self.CC.frames_left, 0)

        # Exactly one cleanup: replaying it is unsolicited, and later ticks emit nothing.
        self.assertFalse(libsafety.safety_tx_hook(make_CANPacket(sent_frames[0][0], sent_frames[0][2],
                                                                  sent_frames[0][1])))
        final_ns = base_ns + 80_000_000
        self._outback_panda_rx(libsafety, make_CANPacket, final_ns)
        self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, final_ns, parser,
                                                  refresh_feedback=False), [])

  def test_outback_swipe_stale_feedback_preserves_release_through_panda(self):
    for index, stale_stream in enumerate(("es_distance", "cruise_control")):
      with self.subTest(stale=stale_stream):
        libsafety, make_CANPacket = self._outback_panda()
        parser = CANParser(DBC[CAR.SUBARU_OUTBACK][Bus.pt], [("ES_Distance", float("nan"))], CanBus.alt)
        start_ns = (index + 1) * 1_000_000_000
        cs = self._swipe_cs()
        cs.es_distance_msg["COUNTER"] = 5
        cs.es_distance_msg["Car_Follow"] = 0
        cs.out.canTimeNs = start_ns
        cs.out.esDistanceTsNanos = start_ns
        cs.out.cruiseControlTsNanos = start_ns
        self._outback_panda_rx(libsafety, make_CANPacket, start_ns)
        self.assertTrue(libsafety.get_controls_allowed())
        self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=start_ns))
        pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, start_ns, parser, refresh_feedback=False)
        self.assertEqual(len(pressed), 1)
        self.assertTrue(pressed[0][3])
        self.assertEqual(pressed[0][4]["COUNTER"], 6)
        self.assertEqual(self.CC.frames_left, 1)

        release_ns = start_ns + 60_000_000
        for now_nanos in (release_ns, release_ns + 10_000_000):
          stale_ts = now_nanos - 150_000_001
          cs.out.canTimeNs = now_nanos
          if stale_stream == "es_distance":
            cs.out.esDistanceTsNanos = stale_ts
            cs.out.cruiseControlTsNanos = now_nanos
          else:
            cs.out.esDistanceTsNanos = now_nanos
            cs.out.cruiseControlTsNanos = stale_ts
          self._outback_panda_rx(libsafety, make_CANPacket, now_nanos)
          self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, now_nanos, parser,
                                                    refresh_feedback=False), [])
          self.assertEqual(self.CC.frames_left, 1)

        restore_ns = release_ns + 20_000_000
        cs.es_distance_msg["COUNTER"] = 6
        cs.out.canTimeNs = restore_ns
        cs.out.esDistanceTsNanos = restore_ns
        cs.out.cruiseControlTsNanos = restore_ns
        self._outback_panda_rx(libsafety, make_CANPacket, restore_ns)
        released = self._outback_panda_send(libsafety, make_CANPacket, cs, restore_ns, parser, refresh_feedback=False)
        self.assertEqual(len(released), 1)
        self.assertTrue(released[0][3])
        parsed = released[0][4]
        self.assertEqual((parsed["COUNTER"], int(parsed["Car_Follow"]), int(parsed["Cruise_Cancel"]),
                          int(parsed["Cruise_Set"]), int(parsed["Cruise_Resume"]), int(parsed["Cruise_Throttle"])),
                         (7, 0, 0, 0, 0, 1818))
        self.assertEqual(self.CC.frames_left, 0)
        self.assertFalse(libsafety.safety_tx_hook(make_CANPacket(released[0][0], released[0][2], released[0][1])))
        self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, restore_ns + 10_000_000, parser,
                                                  refresh_feedback=False), [])

  def test_outback_swipe_stale_factory_cancel_preserves_release_through_panda(self):
    libsafety, make_CANPacket = self._outback_panda()
    parser = CANParser(DBC[CAR.SUBARU_OUTBACK][Bus.pt], [("ES_Distance", float("nan"))], CanBus.alt)
    start_ns = 1_000_000_000
    cs = self._swipe_cs()
    cs.es_distance_msg["COUNTER"] = 5
    cs.es_distance_msg["Car_Follow"] = 0
    cs.out.canTimeNs = start_ns
    cs.out.esDistanceTsNanos = start_ns
    cs.out.cruiseControlTsNanos = start_ns
    self._outback_panda_rx(libsafety, make_CANPacket, start_ns)
    self.assertTrue(libsafety.get_controls_allowed())
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=start_ns))
    pressed = self._outback_panda_send(libsafety, make_CANPacket, cs, start_ns, parser, refresh_feedback=False)
    self.assertEqual(len(pressed), 1)
    self.assertTrue(pressed[0][3])
    self.assertEqual(self.CC.frames_left, 1)

    cs.es_distance_msg["Cruise_Cancel"] = 1
    cs.es_distance_msg["Car_Follow"] = 1
    stale_ns = start_ns + 60_000_000
    for now_nanos in (stale_ns, stale_ns + 10_000_000):
      stale_ts = now_nanos - 150_000_001
      cs.out.canTimeNs = now_nanos
      cs.out.esDistanceTsNanos = stale_ts
      cs.out.cruiseControlTsNanos = stale_ts
      self._outback_panda_rx(libsafety, make_CANPacket, now_nanos)
      self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, now_nanos, parser,
                                                refresh_feedback=False), [])
      self.assertEqual(self.CC.frames_left, 1)

    restore_ns = stale_ns + 20_000_000
    cs.es_distance_msg["COUNTER"] = 6
    cs.out.canTimeNs = restore_ns
    cs.out.esDistanceTsNanos = restore_ns
    cs.out.cruiseControlTsNanos = restore_ns
    self._outback_panda_rx(libsafety, make_CANPacket, restore_ns)
    cancelled = self._outback_panda_send(libsafety, make_CANPacket, cs, restore_ns, parser, refresh_feedback=False)
    self.assertEqual(len(cancelled), 1)
    self.assertTrue(cancelled[0][3])
    parsed = cancelled[0][4]
    self.assertEqual((parsed["COUNTER"], int(parsed["Car_Follow"]), int(parsed["Cruise_Cancel"]),
                      int(parsed["Cruise_Set"]), int(parsed["Cruise_Resume"]), int(parsed["Cruise_Throttle"])),
                     (7, 1, 1, 0, 0, 1818))
    self.assertEqual(self.CC.frames_left, 0)
    self.assertEqual(self._outback_panda_send(libsafety, make_CANPacket, cs, restore_ns + 10_000_000, parser,
                                              refresh_feedback=False), [])

  def test_outback_swipe_stale_acc_off_preserves_pending_cleanup(self):
    cs = self._swipe_cs()
    base_ns = 1_000_000_000
    cs.es_distance_msg["COUNTER"] = 5
    cs.es_distance_msg["Car_Follow"] = 0
    cs.out.canTimeNs = base_ns
    cs.out.esDistanceTsNanos = base_ns
    cs.out.cruiseControlTsNanos = base_ns
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

    def stale_acc_off(i, state):
      if i == 1:
        state.out.cruiseState.enabled = False
        state.out.canTimeNs = base_ns + 60_000_000
        state.out.esDistanceTsNanos = base_ns + 60_000_000 - 150_000_001
        state.out.cruiseControlTsNanos = base_ns + 60_000_000
      elif i == 2:
        state.out.canTimeNs = base_ns + 70_000_000
        state.out.esDistanceTsNanos = base_ns + 70_000_000

    times = [base_ns, base_ns + 60_000_000, base_ns + 70_000_000]
    frames = self._swipe_frames(1, cs=cs, on_frame=stale_acc_off, times=times, refresh_feedback=False)
    self.assertEqual([(f["COUNTER"], int(f["Car_Follow"])) for f in frames], [(6, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_missing_or_invalid_feedback_preserves_pending_cleanup(self):
    for index, mode in enumerate(("missing_es", "missing_cruise", "invalid", "timeout")):
      with self.subTest(mode=mode):
        self.CC.reset_outback_swipe()
        cs = self._swipe_cs()
        base_ns = (index + 1) * 1_000_000_000
        cs.es_distance_msg["COUNTER"] = 5
        cs.es_distance_msg["Car_Follow"] = 0
        cs.out.canTimeNs = base_ns
        cs.out.esDistanceTsNanos = base_ns
        cs.out.cruiseControlTsNanos = base_ns
        self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

        def break_feedback(i, state, mode=mode, base_ns=base_ns):
          if i == 1:
            if mode == "missing_es":
              state.out.esDistanceTsNanos = 0
            elif mode == "missing_cruise":
              state.out.cruiseControlTsNanos = 0
            elif mode == "invalid":
              state.out.canValid = False
            else:
              state.out.canTimeout = True
          elif i == 2:
            state.out.canValid = True
            state.out.canTimeout = False
            state.out.canTimeNs = base_ns + 50_000_000
            state.out.esDistanceTsNanos = base_ns + 50_000_000
            state.out.cruiseControlTsNanos = base_ns + 50_000_000

        times = [base_ns, base_ns + 10_000_000, base_ns + 50_000_000]
        frames = self._swipe_frames(1, cs=cs, on_frame=break_feedback, times=times, refresh_feedback=False)
        self.assertEqual([(f["COUNTER"], int(f["Car_Follow"])) for f in frames], [(6, 0), (6, 0)])
        self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_release_counter_full_wrap_alias(self):
    cs = self._swipe_cs()
    base_ns = 1_000_000_000
    cs.es_distance_msg["COUNTER"] = 5
    cs.es_distance_msg["Car_Follow"] = 0
    cs.out.canTimeNs = base_ns
    cs.out.esDistanceTsNanos = base_ns
    cs.out.cruiseControlTsNanos = base_ns
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

    def wrap(i, state):
      if i == 1:
        # A full 16-frame factory wrap between control ticks returns to the baseline counter.
        state.es_distance_msg["COUNTER"] = 5
        state.es_distance_msg["Car_Follow"] = 1
        state.out.canTimeNs = base_ns + 10_000_000
        state.out.esDistanceTsNanos = base_ns + 10_000_000

    times = [base_ns, base_ns + 10_000_000, base_ns + 50_000_000]
    frames = self._swipe_frames(1, cs=cs, on_frame=wrap, times=times, refresh_feedback=False)
    self.assertEqual([(f["COUNTER"], int(f["Car_Follow"])) for f in frames], [(6, 0), (6, 1)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_release_counter_duplicate_sample(self):
    cs = self._swipe_cs()
    base_ns = 1_000_000_000
    cs.es_distance_msg["COUNTER"] = 5
    cs.es_distance_msg["Car_Follow"] = 0
    cs.out.canTimeNs = base_ns
    cs.out.esDistanceTsNanos = base_ns
    cs.out.cruiseControlTsNanos = base_ns
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

    times = [base_ns, base_ns + 10_000_000, base_ns + 50_000_000]
    frames = self._swipe_frames(1, cs=cs, times=times, refresh_feedback=False)
    self.assertEqual([(f["COUNTER"], int(f["Car_Follow"])) for f in frames], [(6, 0), (7, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_cooldown_spacing_and_logging(self):
    cs = self._swipe_cs()
    base_ns = 1_000_000_000
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))
    frames = self._swipe_frames(1, cs=cs, times=[base_ns, base_ns + 50_000_000])
    self.assertEqual(len(frames), 2)

    # Below 800 ms actual press spacing: reject, log cooldown, emit neither frame, and do not defer.
    self.CC.reset_outback_swipe()
    below_ns = base_ns + 799_999_999
    with self.assertLogs("carlog", level="INFO") as logs:
      self.assertFalse(self.CC.request_outback_swipe(-1, now_nanos=below_ns))
    self.assertTrue(any("cooldown" in line for line in logs.output))
    self.assertEqual(self.CC.frames_left, 0)
    self.assertEqual(self.CC.direction, 0)
    self.assertEqual(self._swipe_frames(-1, cs=cs, times=[below_ns, base_ns + 800_000_000]), [])

    # Above 800 ms actual spacing is accepted and emits one assert/release pair.
    above_ns = base_ns + 800_000_001
    self.assertTrue(self.CC.request_outback_swipe(-1, now_nanos=above_ns))
    frames = self._swipe_frames(-1, cs=cs, times=[above_ns, above_ns + 50_000_000])
    self.assertEqual(len(frames), 2)

    # Completion or reset does not erase the cooldown; exactly 800 ms is accepted.
    self.CC.reset_outback_swipe()
    early_ns = above_ns + 100_000_000
    with self.assertLogs("carlog", level="INFO") as logs:
      self.assertFalse(self.CC.request_outback_swipe(1, now_nanos=early_ns))
    self.assertTrue(any("cooldown" in line for line in logs.output))
    self.assertEqual(self.CC.frames_left, 0)
    exact_ns = above_ns + 800_000_000
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=exact_ns))
    frames = self._swipe_frames(1, cs=cs, times=[exact_ns, exact_ns + 50_000_000])
    self.assertEqual(len(frames), 2)

  def test_outback_swipe_stale_assertion_rejected(self):
    base_ns = 1_000_000_000
    for stream in ("es_distance", "cruise_control", "future"):
      with self.subTest(stream=stream):
        self.CC.reset_outback_swipe()
        cs = self._swipe_cs()
        self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))

        def stale(i, state, stream=stream):
          if i == 0:
            state.out.canTimeNs = base_ns
            if stream == "es_distance":
              state.out.esDistanceTsNanos = base_ns - SWIPE_FEEDBACK_FRESH_NS - 1
              state.out.cruiseControlTsNanos = base_ns
            elif stream == "cruise_control":
              state.out.esDistanceTsNanos = base_ns
              state.out.cruiseControlTsNanos = base_ns - SWIPE_FEEDBACK_FRESH_NS - 1
            else:
              state.out.esDistanceTsNanos = base_ns + 1
              state.out.cruiseControlTsNanos = base_ns

        frames = self._swipe_frames(1, cs=cs, frames=2, on_frame=stale, times=[base_ns, base_ns + 10_000_000],
                                    refresh_feedback=False)
        self.assertEqual(frames, [])
        self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_fresh_assertion_boundary(self):
    cs = self._swipe_cs()
    base_ns = CAN_TIME_BASE_NS
    cs.out.canTimeNs = base_ns
    cs.out.esDistanceTsNanos = base_ns - SWIPE_FEEDBACK_FRESH_NS
    cs.out.cruiseControlTsNanos = base_ns - SWIPE_FEEDBACK_FRESH_NS
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=base_ns))
    frames = self._swipe_frames(1, cs=cs, times=[base_ns, base_ns + 50_000_000], refresh_feedback=False)
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_outback_swipe_freshness_uses_can_clock_not_host_clock(self):
    cs = self._swipe_cs()
    can_ns = CAN_TIME_BASE_NS
    cs.out.canTimeNs = can_ns
    cs.out.esDistanceTsNanos = can_ns - 100_000_000
    cs.out.cruiseControlTsNanos = can_ns - 100_000_000
    # Host monotonic time is far beyond the CAN samples, as after a suspend or clock jump.
    host_ns = can_ns + 10_000_000_000
    self.assertTrue(self.CC.request_outback_swipe(1, now_nanos=host_ns))
    frames = self._swipe_frames(1, cs=cs, times=[host_ns, host_ns + 50_000_000], refresh_feedback=False)
    self.assertEqual([(f["Cruise_Resume"], f["Cruise_Set"]) for f in frames], [(1, 0), (0, 0)])
    self.assertEqual(self.CC.frames_left, 0)

  def test_hybrid_cancel_without_es_distance(self):
    fp = gen_empty_fingerprint()
    model = CAR.SUBARU_CROSSTREK_HYBRID
    cp = CarInterface.get_params(model, fp, [], False, False, False)
    sp = CarInterface.get_params_sp(cp, model, fp, [], False, False, False)
    self.assertTrue(cp.flags & SubaruFlags.HYBRID)
    cc = CarController({}, cp, sp)
    cs = self._swipe_cs()
    del cs.es_distance_msg
    self.assertEqual(cc.outback_cancel_counter(cs), 0)

    control = structs.CarControl.new_message()
    control.cruiseControl.cancel = True
    _, sends = cc.update(control.as_reader(), structs.CarControlSP(), cs, 0)
    self.assertFalse(any(address == 0x221 for address, _, _ in sends))

  def test_outback_swipe_state_guards(self):
    for overrides in ({"brakePressed": True}, {"gasPressed": True}, {"standstill": True},
                      {"canValid": False}, {"cruise": {"enabled": False, "available": True}},
                      {"cruise": {"enabled": True, "standstill": True}}, {"cruise": {"speedCluster": 0.}},
                      {"cruise": {"speedCluster": float("nan")}}, {"cruise": {"speedCluster": float("inf")}}):
      self.CC.reset_outback_swipe()
      self.assertTrue(self.CC.request_outback_swipe(1))
      self.assertEqual(self._swipe_frames(1, cs=self._swipe_cs(**overrides)), [])

  def test_outback_swipe_cancel_and_invalid(self):
    self.assertFalse(self.CC.request_outback_swipe(0))
    self.assertTrue(self.CC.request_outback_swipe(1))
    cc = structs.CarControl.new_message()
    cc.cruiseControl.cancel = True
    _, sends = self.CC.update(cc.as_reader(), structs.CarControlSP(), self._swipe_cs(), 0)
    self.assertTrue(any(address == 0x221 and data.hex().endswith("00000001") for address, data, _ in sends))
    self.assertEqual(self.CC.frames_left, 0)

  def test_numbered_gears(self):
    gear = structs.CarState.GearShifter
    for value in (137, 145, 153, 161, 169, 177, 121, 255):
      cs = self.update(self.packer.make_can_msg("Transmission", CanBus.main, {"Gear": value}))
      self.assertEqual(cs.gearShifter, {121: gear.drive, 255: gear.unknown}.get(value, gear.manumatic))
    self.assertNotIn(gear.manumatic, self.ci.DRIVABLE_GEARS)
