#pragma once

// NAP roundabout cap (openpilot NAPRoundaboutTemplate + NAPRoundaboutCap20).
//
// The only place the Pre-AP 0x488 lateral accel check can differ from stock.
// openpilot asserts host-only 0x561 bit 0x04 while its roundabout template is
// steering a mapped single-lane ring at <= 21 mph. Panda cannot know it is in
// a roundabout, so the raised limit needs ALL of:
//   - safety.controls_allowed (the check only runs with controls allowed anyway)
//   - a fresh 0x561 (<= PREAP_LAT_FLAG_TIMEOUT_US) with bit 0x04 set
//   - panda's own measured speed (ESP_B, safety.vehicle_speed.max) <= 21 mph
// Otherwise the stock ~3.588 m/s^2 applies. The jerk / rate checks, the
// 360 deg angle cap, and the yield / B-edge rules are never changed.
// 4.0 m/s^2 = 20 mph on a 20 m ring centerline (8.94^2 / 20).
// The EPAS / EAC threshold for a large angle at speed is unknown; see the
// openpilot PR. Reflash the panda after changing anything here.

#define PREAP_RING_CAP_LAT_ACCEL 4.0f
#define PREAP_RING_CAP_MAX_SPEED_MS 9.3878f  // 21 mph

static bool preap_ring_cap_active(void) {
  bool active = false;
  if (safety.controls_allowed && preap_lat_flag_fresh() && safety.preap_lat_flag_ringcap) {
    active = (safety.vehicle_speed.max / VEHICLE_SPEED_FACTOR) <= PREAP_RING_CAP_MAX_SPEED_MS;
  }
  return active;
}

static bool preap_steer_angle_cmd_checks(int desired_angle, bool steer_control_enabled, const AngleSteeringLimits limits,
                                         const AngleSteeringParams params) {
  bool violation;
  if (preap_ring_cap_active()) {
    violation = steer_angle_cmd_checks_vm_accel(desired_angle, steer_control_enabled, limits, params,
                                                PREAP_RING_CAP_LAT_ACCEL);
  } else {
    violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, limits, params);
  }
  return violation;
}
