#!/usr/bin/env python3
"""Panda tesla_preap roundabout cap (tesla_preap_ringcap.h).

The 0x488 lateral accel limit is 4.0 m/s^2 instead of the stock ~3.588 ONLY with controls allowed, a fresh host 0x561
with bit 0x04, and panda's own measured speed (every recent ESP_B sample) <= 21 mph. Everywhere else it is stock, and
the jerk / rate checks are stock even inside the gate.
"""
import math
import unittest

from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.tesla.values import AVERAGE_ROAD_ROLL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.safety.tests import test_tesla_preap as preap_tests

STOCK_ACCEL = ISO_LATERAL_ACCEL + ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL   # ~3.588
CAP_ACCEL = 4.0
CAP_MAX_SPEED = 21.0 * CV.MPH_TO_MS
FLAG_TIMEOUT_US = 250000
T0 = 1000000


class _RingCapMixin:
  __test__ = False
  TX_MSGS = preap_tests.TestTeslaPreAPSteeringOnly.TX_MSGS
  BASE = preap_tests.TestTeslaPreAPSteeringOnly

  def setUp(self):
    self.base = self.BASE()
    self.base.setUp()
    self.safety = self.base.safety
    self.t = T0
    self.safety.set_timer(self.t)
    self.safety.set_controls_allowed(True)

  def _tx(self, msg):
    return self.base._tx(msg)

  def _flag(self, byte):
    from opendbc.safety.tests.libsafety import libsafety_py
    self.safety.set_timer(self.t)
    return self._tx(libsafety_py.make_CANPacket(0x561, 0, bytes([byte])))

  def _speeds(self, *speeds):
    for s in speeds:
      self.base._rx(self.base._speed_msg(s))

  def _cmd(self, angle_deg, last_deg=None):
    """One type-1 frame 20 ms later; desired_angle_last pinned so only the accel check can fail."""
    self.t += 20000
    self.safety.set_timer(self.t)
    self.safety.set_desired_angle_last(round((angle_deg if last_deg is None else last_deg) * 10))
    return self._tx(self.base._angle_cmd_msg(angle_deg, 1, increment_timer=False))

  def _limit_deg(self, flag_byte=None, flag_age_us=0):
    """Largest angle (0.1 deg) panda accepts at the current speed."""
    lo, hi = 10.0, 359.0
    for _ in range(14):
      mid = round((lo + hi) / 2.0, 1)
      if flag_byte is not None:
        self.t += 20000
        self._flag(flag_byte)
        self.t += flag_age_us
      ok = self._cmd(mid)
      lo, hi = (mid, hi) if ok else (lo, mid)
      if hi - lo <= 0.1:
        break
    return lo

  @staticmethod
  def _expected_deg(accel, v_min):
    """tesla_preap_tx.h PREAP_STEERING_PARAMS at panda's fudged speed (v_min - 1)."""
    fs = max(v_min - 1.0, 1.0)
    cf = 1.0 / (1.0 - (-0.0005666) * fs * fs) / 2.96
    return accel / (fs * fs) * 15.0 / cf * 57.29577951308232

  def _assert_limit(self, got, accel, v_min):
    exp = self._expected_deg(accel, v_min)
    self.assertAlmostEqual(got, exp, delta=0.35, msg=f"limit {got:.1f} deg, expected {exp:.1f} ({accel} m/s^2)")

  # -- inside the gate ---------------------------------------------------------------------------------------------
  def test_cap_raises_only_the_accel_limit_at_20_mph(self):
    v = 20.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    stock = self._limit_deg()
    self._assert_limit(stock, STOCK_ACCEL, v)
    cap = self._limit_deg(0xA4)
    self._assert_limit(cap, CAP_ACCEL, v)
    self.assertGreater(cap, stock * 1.1)

  def test_cap_with_roundabout_bit_also_set(self):
    v = 15.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    self._assert_limit(self._limit_deg(0xA5), CAP_ACCEL, v)

  def test_jerk_and_rate_checks_stay_stock_inside_the_gate(self):
    v = 20.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    fs = v - 1.0
    cf = 1.0 / (1.0 + 0.0005666 * fs * fs) / 2.96
    max_delta = STOCK_ACCEL / (fs * fs) * 15.0 / cf * 57.29577951308232 / 50.0
    self.t += 20000
    self._flag(0xA4)
    self.assertTrue(self._cmd(60.0 + max_delta - 0.2, last_deg=60.0))
    self.t += 20000
    self._flag(0xA4)
    self.assertFalse(self._cmd(60.0 + max_delta + 0.3, last_deg=60.0))

  # -- outside the gate: stock everywhere --------------------------------------------------------------------------
  def test_no_flag_is_stock(self):
    for mph in (16.0, 20.0, 21.0):    # below ~15 mph the limit is past the 360 deg cap
      self.setUp()
      v = mph * CV.MPH_TO_MS
      self._speeds(*[v] * 8)
      self._assert_limit(self._limit_deg(), STOCK_ACCEL, v)

  def test_roundabout_or_undertrack_bits_alone_are_stock(self):
    v = 20.0 * CV.MPH_TO_MS
    for byte in (0xA0, 0xA1, 0xA2, 0xA3):
      self.setUp()
      self._speeds(*[v] * 8)
      self._assert_limit(self._limit_deg(byte), STOCK_ACCEL, v)

  def test_above_21_mph_is_stock(self):
    for mph in (21.5, 25.0, 40.0):
      self.setUp()
      v = mph * CV.MPH_TO_MS
      self._speeds(*[v] * 8)
      self._assert_limit(self._limit_deg(0xA4), STOCK_ACCEL, v)

  def test_one_recent_sample_above_21_mph_is_stock(self):
    v = 19.0 * CV.MPH_TO_MS
    self._speeds(*([v] * 7 + [CAP_MAX_SPEED + 0.2]))
    self._assert_limit(self._limit_deg(0xA4), STOCK_ACCEL, v)

  def test_stale_flag_is_stock(self):
    v = 20.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    self._assert_limit(self._limit_deg(0xA4, flag_age_us=FLAG_TIMEOUT_US), STOCK_ACCEL, v)
    # flag sent once, then aged out
    self.t += 20000
    self._flag(0xA4)
    self.t += FLAG_TIMEOUT_US
    self._assert_limit(self._limit_deg(), STOCK_ACCEL, v)

  def test_flag_never_sent_after_a_cap_frame_reverts_to_stock(self):
    v = 20.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    self.t += 20000
    self._flag(0xA4)
    big = (self._expected_deg(STOCK_ACCEL, v) + self._expected_deg(CAP_ACCEL, v)) / 2.0
    self.assertTrue(self._cmd(big))
    self.t += 20000
    self._flag(0xA1)                    # roundabout only: cap bit cleared
    self.assertFalse(self._cmd(big))

  def test_invalid_flag_bytes_are_ignored(self):
    v = 20.0 * CV.MPH_TO_MS
    for byte in (0xAC, 0xA8, 0xB4, 0x04, 0xE4):
      self.setUp()
      self._speeds(*[v] * 8)
      self.assertFalse(self._flag(byte))          # never forwarded
      self._assert_limit(self._limit_deg(byte), STOCK_ACCEL, v)

  def test_no_steering_without_controls_allowed_even_with_the_flag(self):
    v = 20.0 * CV.MPH_TO_MS
    self._speeds(*[v] * 8)
    self.safety.set_controls_allowed(False)
    self.t += 20000
    self._flag(0xA4)
    self.assertFalse(self._cmd(5.0))

  def test_flag_frame_is_never_forwarded(self):
    self.assertFalse(self._flag(0xA4))
    self.assertFalse(self._flag(0xA7))


class TestTeslaPreAPRingCapSteeringOnly(_RingCapMixin, unittest.TestCase):
  __test__ = True
  BASE = preap_tests.TestTeslaPreAPSteeringOnly


class TestTeslaPreAPRingCapWithPedal(_RingCapMixin, unittest.TestCase):
  __test__ = True
  BASE = preap_tests.TestTeslaPreAPWithPedal


assert math
