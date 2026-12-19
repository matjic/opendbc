import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags, SubaruSafetyFlags

Button = structs.CarState.ButtonEvent.Type


class TestOutback(unittest.TestCase):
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
    self.packer = CANPacker(DBC[model][Bus.pt])
    self.ci.CS.update(self.ci.can_parsers)
    self.now = 0

  def update(self, *frames):
    self.now += 10_000_000
    for parser in self.ci.can_parsers.values():
      parser.update([(self.now, frames)])
    return self.ci.CS.update(self.ci.can_parsers)[0]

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
        self.assertFalse(self.ci.CS.update_button_enable(cs.buttonEvents))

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
    self.assertFalse(self.ci.CS.update(self.ci.can_parsers)[0].buttonEvents)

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

  def test_numbered_gears(self):
    gear = structs.CarState.GearShifter
    for value in (137, 145, 153, 161, 169, 177, 121, 255):
      cs = self.update(self.packer.make_can_msg("Transmission", CanBus.main, {"Gear": value}))
      self.assertEqual(cs.gearShifter, {121: gear.drive, 255: gear.unknown}.get(value, gear.manumatic))
    self.assertNotIn(gear.manumatic, self.ci.DRIVABLE_GEARS)
