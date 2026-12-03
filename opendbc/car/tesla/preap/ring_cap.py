"""NAP roundabout cap: the 0x488 angle limiter while openpilot's roundabout template asks for it.

openpilot (NAPRoundaboutTemplate + NAPRoundaboutCap20) sets CarControl.ringCapNAP while its roundabout template steers a
mapped single-lane ring at <= 21 mph. Then the opendbc limiter uses 4.0 m/s^2 instead of the stock ~3.588; jerk, the
5 deg/frame rate cap and the 360 deg cap are unchanged. Panda applies the same 4.0 only under the same gate
(tesla_preap_ringcap.h: fresh 0x561 bit 0x04 + its own speed <= 21 mph).

4.0 m/s^2 = 20 mph on a 20 m ring centerline (8.94^2 / 20), the smallest raise that lets 20 mph circulate there.

When the cap ends the stock accel limit is applied BEFORE the jerk rate limit, so a wheel held past the stock
limit comes back at the jerk rate instead of stepping (a step would be a panda rate violation).
"""
import math

import numpy as np

from opendbc.car import rate_limit
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import AngleSteeringLimits, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.values import CarControllerParams

RING_CAP_LAT_ACCEL = 4.0                    # m/s^2 (stock 3.588)
RING_CAP_MAX_SPEED = 21.0 * CV.MPH_TO_MS    # m/s, same bound as panda


class RingCapControllerParams(CarControllerParams):
  _s = CarControllerParams.ANGLE_LIMITS
  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    _s.STEER_ANGLE_MAX, _s.ANGLE_RATE_LIMIT_UP, _s.ANGLE_RATE_LIMIT_DOWN,
    MAX_LATERAL_ACCEL=RING_CAP_LAT_ACCEL,
    MAX_LATERAL_JERK=_s.MAX_LATERAL_JERK,
    MAX_ANGLE_RATE=_s.MAX_ANGLE_RATE,
  )
  del _s


def ring_cap_allowed(flag, v_ego_raw: float) -> bool:
  try:
    v = float(v_ego_raw)
  except (TypeError, ValueError):
    return False
  return bool(flag) and math.isfinite(v) and v <= RING_CAP_MAX_SPEED


def apply_angle_limits_accel_first(apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
                                   lat_active: bool, limits, VM) -> float:
  """apply_steer_angle_limits_vm with the accel clamp before the jerk rate limit (never steps the wheel)."""
  v_ego_raw = max(v_ego_raw, 1)
  max_angle = get_max_angle_vm(v_ego_raw, VM, limits)
  target = float(np.clip(apply_angle, -max_angle, max_angle))
  max_angle_delta = min(get_max_angle_delta_vm(v_ego_raw, VM, limits), limits.ANGLE_LIMITS.MAX_ANGLE_RATE)
  new_apply_angle = rate_limit(target, apply_angle_last, -max_angle_delta, max_angle_delta)
  if not lat_active:
    new_apply_angle = steering_angle
  return float(np.clip(new_apply_angle, -limits.ANGLE_LIMITS.STEER_ANGLE_MAX, limits.ANGLE_LIMITS.STEER_ANGLE_MAX))


class RingCapLimiter:
  """Stock limiter unless the cap is on, or the wheel is still past the stock limit after it ended."""

  def __init__(self) -> None:
    self.releasing = False
    self.cap = False

  def apply(self, apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
            lat_active: bool, VM, ring_cap_flag, stock_fn) -> float:
    self.cap = ring_cap_allowed(ring_cap_flag, v_ego_raw) and bool(lat_active)
    if not (self.cap or self.releasing):
      return stock_fn(apply_angle, apply_angle_last, v_ego_raw, steering_angle, lat_active, CarControllerParams, VM)
    limits = RingCapControllerParams if self.cap else CarControllerParams
    out = apply_angle_limits_accel_first(apply_angle, apply_angle_last, v_ego_raw, steering_angle, lat_active, limits, VM)
    stock_max = get_max_angle_vm(max(v_ego_raw, 1), VM, CarControllerParams)
    self.releasing = bool(lat_active) and abs(out) > stock_max + 1e-6
    return out
