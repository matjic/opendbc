import unittest
from unittest.mock import patch

from opendbc.car import uds
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, GLOBAL_ES_ADDR, SubaruFlags, supports_subaru_stop_and_go
from opendbc.sunnypilot.car.interfaces import _initialize_stop_and_go
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruInterface(unittest.TestCase):
  def test_stop_and_go_eligibility(self):
    for platform in CAR:
      with self.subTest(platform=platform):
        cp = CarInterface.get_non_essential_params(platform)
        CarInterface.get_non_essential_params_sp(cp, platform)
        expected = not cp.dashcamOnly and not (cp.flags & SubaruFlags.GLOBAL_GEN2)
        assert supports_subaru_stop_and_go(platform=str(platform)) == expected
        assert cp.autoResumeSng == expected
        for enabled in (False, True):
          for manual in (False, True):
            cp_sp = CarInterface.get_non_essential_params_sp(cp, platform)
            _initialize_stop_and_go(cp, cp_sp, {"SubaruStopAndGo": str(int(enabled)), "SubaruStopAndGoManualParkingBrake": str(int(manual))})
            assert bool(cp_sp.flags & SubaruFlagsSP.STOP_AND_GO) == (expected and enabled and not manual)
            assert bool(cp_sp.flags & SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE) == (expected and enabled and manual)
            assert bool(cp_sp.safetyParam & SubaruSafetyFlagsSP.STOP_AND_GO) == (expected and enabled)

  def test_invalid_platform(self):
    assert not supports_subaru_stop_and_go(platform="SUBARU_UNKNOWN")
    assert not supports_subaru_stop_and_go(platform=None)

  def test_deinit_eyesight(self):
    cp = CarInterface.get_non_essential_params(CAR.SUBARU_OUTBACK)
    cp.flags |= SubaruFlags.DISABLE_EYESIGHT.value
    recv, send = object(), object()
    with patch("opendbc.car.subaru.interface.disable_ecu") as disable:
      CarInterface.deinit(cp, recv, send)
      expected = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX, uds.MESSAGE_TYPE.NORMAL])
      disable.assert_called_once_with(recv, send, bus=2, addr=GLOBAL_ES_ADDR, com_cont_req=expected)
