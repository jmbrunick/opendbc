"""NAP roundabout cap: opendbc 0x488 limiter (preap/ring_cap.py) and the 0x561 bit (lat_yield.encode_yield_flag)."""
import random
import unittest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.preap import lat_yield as ly
from opendbc.car.tesla.preap import ring_cap as rc
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel

VM = VehicleModel(CarInterface.get_non_essential_params("TESLA_MODEL_S_HW3"))
V20 = 20.0 * CV.MPH_TO_MS


class TestRingCapFlag(unittest.TestCase):
  def test_bit_2_is_the_cap(self):
    self.assertEqual(ly.FLAG_RINGCAP, 0x04)
    self.assertEqual(ly.encode_yield_flag(False, False, ring_cap=True), bytes((0xA4,)))
    self.assertEqual(ly.encode_yield_flag(True, True, ring_cap=True), bytes((0xA7,)))
    self.assertEqual(ly.encode_yield_flag(True, False), bytes((0xA1,)))   # default: no cap

  def test_allowed_needs_flag_and_21_mph(self):
    self.assertTrue(rc.ring_cap_allowed(True, V20))
    self.assertTrue(rc.ring_cap_allowed(True, rc.RING_CAP_MAX_SPEED))
    self.assertFalse(rc.ring_cap_allowed(True, rc.RING_CAP_MAX_SPEED + 0.01))
    self.assertFalse(rc.ring_cap_allowed(False, V20))
    self.assertFalse(rc.ring_cap_allowed(True, float("nan")))
    self.assertFalse(rc.ring_cap_allowed(True, None))

  def test_cap_params_change_only_the_accel(self):
    s, c = CarControllerParams.ANGLE_LIMITS, rc.RingCapControllerParams.ANGLE_LIMITS
    self.assertEqual(c.MAX_LATERAL_ACCEL, 4.0)
    self.assertAlmostEqual(s.MAX_LATERAL_ACCEL, 3.5886, places=3)
    self.assertEqual((c.MAX_LATERAL_JERK, c.MAX_ANGLE_RATE, c.STEER_ANGLE_MAX),
                     (s.MAX_LATERAL_JERK, s.MAX_ANGLE_RATE, s.STEER_ANGLE_MAX))
    self.assertAlmostEqual(V20 ** 2 / 20.0, 4.0, delta=0.01)   # 20 mph on a 20 m ring


class TestRingCapLimiter(unittest.TestCase):
  def _run(self, lim, target, v, flag, n=200, last=0.0, lat=True):
    out = []
    for _ in range(n):
      last = lim.apply(target, last, v, 0.0, lat, VM, flag, apply_steer_angle_limits_vm)
      out.append(last)
    return out

  def test_identity_without_the_flag(self):
    rnd = random.Random(7)
    lim = rc.RingCapLimiter()
    last = 0.0
    for _ in range(2000):
      a, v, m = rnd.uniform(-400, 400), rnd.uniform(0, 40), rnd.uniform(-50, 50)
      lat = rnd.random() > 0.1
      exp = apply_steer_angle_limits_vm(a, last, v, m, lat, CarControllerParams, VM)
      got = lim.apply(a, last, v, m, lat, VM, False, apply_steer_angle_limits_vm)
      self.assertEqual(got, exp)
      last = got

  def test_flag_above_21_mph_is_stock(self):
    v = 22.0 * CV.MPH_TO_MS
    a = self._run(rc.RingCapLimiter(), 300.0, v, True)
    b = self._run(rc.RingCapLimiter(), 300.0, v, False)
    self.assertEqual(a, b)

  def test_cap_reaches_the_4_0_limit_at_the_stock_jerk_rate(self):
    out = self._run(rc.RingCapLimiter(), 300.0, V20, True)
    cap_max = get_max_angle_vm(V20, VM, rc.RingCapControllerParams)
    stock_max = get_max_angle_vm(V20, VM, CarControllerParams)
    self.assertAlmostEqual(max(out), cap_max, places=6)
    self.assertGreater(cap_max, stock_max * 1.1)
    d = get_max_angle_delta_vm(V20, VM, CarControllerParams)
    self.assertLessEqual(max(abs(b - a) for a, b in zip([0.0] + out[:-1], out, strict=True)), d + 1e-9)

  def test_cap_end_never_steps_the_wheel(self):
    lim = rc.RingCapLimiter()
    out = self._run(lim, 300.0, V20, True)
    last = out[-1]
    d = get_max_angle_delta_vm(V20, VM, CarControllerParams)
    stock_max = get_max_angle_vm(V20, VM, CarControllerParams)
    seq = self._run(lim, 300.0, V20, False, n=100, last=last)
    steps = [abs(b - a) for a, b in zip([last] + seq[:-1], seq, strict=True)]
    self.assertLessEqual(max(steps), d + 1e-9)
    self.assertAlmostEqual(seq[-1], stock_max, places=6)
    self.assertFalse(lim.releasing)

  def test_lat_inactive_follows_the_wheel(self):
    lim = rc.RingCapLimiter()
    self.assertEqual(lim.apply(100.0, 50.0, V20, 12.5, False, VM, True, apply_steer_angle_limits_vm), 12.5)
    self.assertFalse(lim.cap)


if __name__ == "__main__":
  unittest.main()
