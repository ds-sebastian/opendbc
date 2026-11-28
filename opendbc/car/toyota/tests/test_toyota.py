import itertools
import unittest

from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.carcontroller import get_safety_CP
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, CarControllerParams, DBC, ToyotaFlags, FW_QUERY_CONFIG, PLATFORM_CODE_ECUS, \
                                                  FUZZY_EXCLUDED_PLATFORMS, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu


def check_fw_version(fw_version: bytes) -> bool:
  # TODO: just use the FW patterns, need to support all chunks
  return b'?' not in fw_version and b'!' not in fw_version


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


class TestToyotaInterfaces(unittest.TestCase):
  def test_car_flags(self):
    # Angle and radar-ACC cars are always TSS2 cars
    assert not (cars_with(ToyotaFlags.ANGLE_CONTROL | ToyotaFlags.RADAR_ACC) - cars_with(ToyotaFlags.TSS2))

  def test_lta_platforms(self):
    # At this time, only RAV4 2023 is expected to use LTA/angle control
    assert cars_with(ToyotaFlags.ANGLE_CONTROL) == {CAR.TOYOTA_RAV4_TSS2_2023}

  def test_tss2_dbc(self):
    # We make some assumptions about TSS2 platforms,
    # like looking up certain signals only in this DBC
    for car_model in CAR:
      if car_model.config.flags & ToyotaFlags.TSS2 and not (car_model.config.flags & ToyotaFlags.SECOC):
        assert DBC[car_model][Bus.pt] == "toyota_nodsu_pt_generated"

  def test_essential_ecus(self):
    # Asserts standard ECUs exist for each platform
    common_ecus = {Ecu.fwdRadar, Ecu.fwdCamera}
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        present_ecus = {ecu[0] for ecu in ecus}
        missing_ecus = common_ecus - present_ecus
        assert len(missing_ecus) == 0

        # Some exceptions for other common ECUs
        if car_model not in (CAR.TOYOTA_ALPHARD_TSS2,):
          assert Ecu.abs in present_ecus

        if car_model not in (CAR.TOYOTA_MIRAI,):
          assert Ecu.engine in present_ecus

        if car_model not in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH):
          assert Ecu.eps in present_ecus


class TestToyotaFingerprint(unittest.TestCase):
  def test_non_essential_ecus(self):
    # Ensures only the cars that have multiple engine ECUs are in the engine non-essential ECU list
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        engine_ecus = {ecu for ecu in ecus if ecu[0] == Ecu.engine}
        assert (len(engine_ecus) > 1) == (car_model in FW_QUERY_CONFIG.non_essential_ecus[Ecu.engine]), \
          f"Car model unexpectedly {'not ' if len(engine_ecus) > 1 else ''}in non-essential list"

  def test_valid_fw_versions(self):
    # Asserts all FW versions are valid
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for fws in ecus.values():
          for fw in fws:
            assert check_fw_version(fw), fw

  # Tests for part numbers, platform codes, and sub-versions which Toyota will use to fuzzy
  # fingerprint in the absence of full FW matches:
  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_code_ecus_available(self):
    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu == Ecu.eps and car_model in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH,):
            continue
          if platform_code_ecu == Ecu.abs and car_model in (CAR.TOYOTA_ALPHARD_TSS2,):
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU sub-versions

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = dict()
          for fw in fws:
            result = get_platform_codes([fw])
            # Check only one platform code and sub-version
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            assert 1 == len(list(result.values())[0]), f"Unable to parse FW: {fw}"
            codes |= result

          # Toyota places the ECU part number in their FW versions, assert all parsable
          # Note that there is only one unique part number per ECU across the fleet, so this
          # is not important for identification, just a sanity check.
          assert all(code.count(b"-") > 1 for code in codes), f"FW does not have part number: {fw} {codes}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"F152607171\x00\x00\x00\x00\x00\x00",
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607180\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40", b"71", b"80"}}

    results = get_platform_codes([
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G3304000\x00\x00\x00\x00",
    ])
    assert results == {b"8646F-41-04": {b"100"}}

    # Short version has no part number
    results = get_platform_codes([
      b"\x0235870000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
      b"\x0235883000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"58-70": {b"000"}, b"58-83": {b"000"}}

    results = get_platform_codes([
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x0235879000\x00\x00\x00\x00\x00\x00\x00\x00A4701000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40"}, b"8646F-41-04": {b"100"}, b"58-79": {b"000"}}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        # If a platform has multiple matches, add it and its matches
        platforms_with_shared_codes |= {str(platform), *matches}

    assert platforms_with_shared_codes == FUZZY_EXCLUDED_PLATFORMS, (len(platforms_with_shared_codes), len(FW_VERSIONS))


class TestToyotaLtaController(unittest.TestCase):
  """Drives the LTA car controller with the panda safety in the loop."""

  def setUp(self):
    self._reset()

  def _reset(self):
    self.CP = CarInterface.get_non_essential_params(CAR.TOYOTA_RAV4_TSS2_2023)
    self.CI = CarInterface(self.CP)
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(self.CP.safetyConfigs[0].safetyModel.raw, self.CP.safetyConfigs[0].safetyParam)
    self.safety.init_tests()
    self.packer = CANPackerSafety("toyota_nodsu_pt_generated")
    self.frame = 0

  def _step(self, speed: float, angle: float, lat_active: bool, desired: float | None = None, offset: float = 0.,
            driver_torque: float = 0., rate: float = 0.) -> tuple[bool, bool]:
    """Runs the controller until it sends STEERING_LTA. angle is the torque sensor angle. Returns (request, safety allowed)"""
    while True:
      for _ in range(6):
        self.safety.safety_rx_hook(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{n}": speed * 3.6 for n in ("FR", "FL", "RR", "RL")}))
        # the safety keeps the last few samples, keep them all equal to this frame's
        self.safety.safety_rx_hook(self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": angle,
                                                                                               "STEER_TORQUE_DRIVER": driver_torque}))
      self.safety.set_controls_allowed(True)
      self.CI.CS.out = structs.CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle - offset, steeringAngleOffsetDeg=offset,
                                        steeringTorque=driver_torque, steeringRateDeg=rate)
      CC = structs.CarControl(latActive=lat_active, enabled=lat_active)
      CC.actuators.steeringAngleDeg = (angle if desired is None else desired) - offset
      _, can_sends = self.CI.CC.update(CC.as_reader(), self.CI.CS, int(self.frame * DT_CTRL * 1e9))
      self.frame += 1
      self.safety.set_timer(int(self.frame * DT_CTRL * 1e6))
      for addr, dat, bus in can_sends:
        if addr == 0x191:
          angle_can = (dat[1] << 8) | dat[2]
          self.sent_angle = (angle_can - (1 << 16) if angle_can & 0x8000 else angle_can) * 0.0573
          return bool(dat[0] & 1), self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def test_driver_override_request_cut(self):
    # Above MAX_USER_TORQUE the request is cut: the angle must follow the wheel, not the plan, or safety blocks it
    for _ in range(50):
      self.assertEqual((True, True), self._step(10., 5., True, desired=15.))
    for _ in range(50):
      self.assertEqual((False, True), self._step(10., 5., True, desired=15., driver_torque=600.))

  def test_driver_override_follows_wheel(self):
    # While the driver overrides, torque is wound down and the command follows the wheel (through the same limits), so
    # torque returns without a pull toward a stale angle
    for _ in range(50):
      self._step(10., 5., True, desired=15.)
    self.assertAlmostEqual(self.sent_angle, 15., delta=0.06)
    for _ in range(15):
      self.assertEqual((True, True), self._step(10., 5., True, desired=15., driver_torque=200.))
    for wheel in (5. - 0.3 * i for i in range(50)):
      self.assertEqual((True, True), self._step(10., wheel, True, desired=15., driver_torque=200.))
      self.assertAlmostEqual(self.sent_angle, wheel, delta=0.06)

  def test_driver_torque_blend(self):
    # The command yields to the wheel gradually: plan below LTA_DRIVER_BLEND_START, wheel at MAX_LTA_DRIVER_TORQUE_ALLOWANCE
    params = CarControllerParams(self.CP)
    start, end = params.LTA_DRIVER_BLEND_START, params.MAX_LTA_DRIVER_TORQUE_ALLOWANCE
    for driver_torque, expected in ((0., 10.), (start, 10.), ((start + end) / 2, 5.), (end - 1, 10. / (end - start))):
      with self.subTest(driver_torque=driver_torque):
        self._reset()
        for _ in range(100):
          self.assertEqual((True, True), self._step(10., 0., True, desired=10., driver_torque=driver_torque))
        self.assertAlmostEqual(self.sent_angle, expected, delta=0.06)

  def test_release_in_fast_driver_turn(self):
    # The driver spins the wheel through a turn: LTA is released (never blocked), then requested again 0.5 s after
    params = CarControllerParams(self.CP)
    for sign in (-1, 1):
      with self.subTest(sign=sign):
        self._reset()
        for _ in range(50):
          self.assertEqual((True, True), self._step(5., sign * 10., True, desired=sign * 10.))
        wheel = 10.
        while wheel < 300.:
          wheel += 150. * DT_CTRL * 2  # STEERING_LTA period
          self.assertEqual((False, True), self._step(5., sign * wheel, True, desired=sign * 10., driver_torque=sign * 150., rate=sign * 150.))
        released = 0
        while self._step(5., sign * 10., True, desired=sign * 10.) == (False, True):
          released += 1
        self.assertEqual(released, params.LTA_RELEASE_FRAMES - 1)
        self.assertEqual((True, True), self._step(5., sign * 10., True, desired=sign * 10.))

  def test_no_release_hands_off(self):
    # openpilot holding a tight turn by itself, and the wheel returning on its own, never release LTA
    for sign in (-1, 1):
      with self.subTest(sign=sign):
        self._reset()
        for _ in range(100):
          self.assertEqual((True, True), self._step(2., sign * 92., True, desired=sign * 92.))
        for _ in range(50):
          self.assertEqual((True, True), self._step(5., sign * 20., True, desired=sign * 20., rate=sign * 150.))

  def test_engage_beyond_lateral_accel_limit(self):
    # Engaging with the wheel past the lateral accel limit: wait until the driver brings it back, never send a blocked command
    VM = VehicleModel(get_safety_CP())
    for speed, rate, offset in itertools.product((15., 25., 35.), (5., 50., 100.), (0., 3., -3.)):
      for sign in (-1, 1):
        with self.subTest(speed=speed, rate=rate, offset=offset, sign=sign):
          self._reset()
          max_angle = get_max_angle_vm(speed, VM, CarControllerParams(self.CP))
          for _ in range(10):
            self._step(speed, sign * (max_angle + 5), False, offset=offset)

          steering = []
          angle = max_angle + 5
          while angle > max_angle - 3:
            angle -= rate * DT_CTRL * 2  # STEERING_LTA period
            request, tx = self._step(speed, sign * angle, True, offset=offset)
            self.assertTrue(tx)
            steering.append((angle, request))
          self.assertFalse(any(request for angle, request in steering if angle > max_angle))
          self.assertTrue(steering[-1][1])
