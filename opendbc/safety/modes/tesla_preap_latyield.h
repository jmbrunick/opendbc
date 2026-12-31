#pragma once

// Lateral-yield tracking for tesla_preap — included from tesla_preap.h.
//
// A steering yank / hands-on cancels openpilot only while openpilot is in
// FULL control of lateral (A). While lateral is released to the driver
// (blinker turn, lane-change handoff, driver handoff, roundabout takeover,
// low-speed inhibit, ...) a wheel input must not cancel (B): longitudinal
// stays engaged.
//
// Panda cannot see openpilot's internal state. It derives "lateral yielded"
// from what it actually let through: DAS_steeringControl (0x488) with
// DAS_steeringControlType == 1 (active). If no active frame has been
// allowed for PREAP_LAT_RECENT_US, openpilot is not steering and a
// hands-on edge is a driver maneuver (B). openpilot dying also reads as
// yielded, so this fails safe.
//
// Re-arm grace: when the active stream resumes after a lapse (a yield; not
// the first active frame of the session) the next PREAP_LAT_GRACE_US also
// read as yielded so a hand-grab during the 1 s take-back blend is B.
//
// INFERENCE CONTRACT: openpilot does not send panda any "lateral yielded"
// state; the A/B decision is inferred from the 0x488 type-1 history alone,
// assuming (1) openpilot sends type 1 only while it steers (every release,
// yield, pause and inhibit ends in type 0), (2) a yield lasts at least the
// 0.15 s hands-off confirm before the take-back blend, and (3) the blend is
// PREAP_LAT_ASSUMED_BLEND_US long and sends type 1 throughout. ANY change to
// lateral transitions or handoff timing in openpilot (driver_lateral_handoff,
// blinker / lane-change / roundabout lateral pauses, a new release path,
// authority shaping) MUST update this inference: the constants below,
// opendbc/car/tesla/preap/lat_yield.py, and the tests (including
// selfdrive/controls/lib/tests/test_lat_yield_inference_guard.py in openpilot).
// Reflash the panda after changing anything here.
// Ring hold (openpilot roundabout template): after a takeover on a ring,
// openpilot holds the yield (type 0) until 20 m past the exit unless the
// driver pulls the stalk. A longer yield only: no window here changes.
// RING_HOLD_PAST_EXIT_M = 20 (pinned by test_lat_yield_inference_guard.py).
//
// Host-only 0x561 is not a "lateral yielded" announcement and is not part
// of the inference above. It only widens a hands-on edge from "cancel" to
// "block lateral, keep safety.controls_allowed" (roundabout, or under-tracking
// when torque matches the wheel). It cannot enable actuation or keep
// latActive. Stale after PREAP_LAT_FLAG_TIMEOUT_US.
// Bit 0x04 (NAP roundabout cap, tesla_preap_ringcap.h) is the one limit
// it can move: while fresh, with controls allowed and the measured speed
// <= 21 mph, the 0x488 lateral accel check uses 4.0 m/s^2 instead of the
// stock ~3.588. Jerk / rate checks and everything else stay stock.
//
// The Python card mirrors this (opendbc/car/tesla/preap/lat_yield.py).
// Python MUST be the more eager side to cancel (longer recent window,
// shorter grace) so panda alone never drops safety.controls_allowed while
// openpilot still believes it is engaged (controlsMismatch).

// 0x488 is sent every 20 ms. 5 frames of silence == yielded.
#define PREAP_LAT_RECENT_US       100000U
// A lapse this long in the active stream is a yield; the stream restarting
// afterwards starts the re-arm grace.
#define PREAP_LAT_GAP_US          100000U
// Take-back blend length assumed by the inference (DriverLateralHandoff.
// BLEND_TIME_S); guard-tested against the real constant.
#define PREAP_LAT_ASSUMED_BLEND_US 1000000U
// Grace = blend + margin.
#define PREAP_LAT_GRACE_US       1200000U
// Active steering stays blocked this long after hands-on drops below the
// disengage level, so a stale request cannot re-grab a releasing wheel.
#define PREAP_LAT_BLOCK_CLEAR_US  150000U

// Angle-error / torque deadbands. 10 = 1.0 deg (0.1 deg units), 30 = 0.30 Nm
// (0.01 Nm units). Inside the deadband the sign is ambiguous: not "help".
#define PREAP_ANGLE_HELP_DEADBAND 10
#define PREAP_TORQUE_DIR_DEADBAND 30
#define PREAP_LAT_FLAG_ADDR       0x561U
#define PREAP_LAT_FLAG_TIMEOUT_US 250000U
#define PREAP_LAT_FLAG_MAGIC      0xA0U
#define PREAP_LAT_FLAG_ROUNDABOUT 0x01U
#define PREAP_LAT_FLAG_UNDERTRACK 0x02U
#define PREAP_LAT_FLAG_RINGCAP    0x04U

// Last allowed type-1 command and the latest EPAS angle / torsion, CAN frame
// (0.1 deg, 0.01 Nm, 0 = 0). Signs match the carState frame, so help does
// not depend on which side negates them.

static void preap_lat_yield_reset(void) {
  safety.preap_lat_seen = false;
  safety.preap_lat_last_us = 0U;
  safety.preap_lat_gap = false;
  safety.preap_lat_grace = false;
  safety.preap_lat_grace_start_us = 0U;
  safety.preap_lat_block = false;
  safety.preap_lat_block_clearing = false;
  safety.preap_lat_block_clear_since_us = 0U;
  safety.preap_lat_cmd_valid = false;
  safety.preap_lat_cmd_angle = 0;
  safety.preap_lat_meas_angle = 0;
  safety.preap_lat_torque = 0;
  safety.preap_lat_flag_seen = false;
  safety.preap_lat_flag_us = 0U;
  safety.preap_lat_flag_roundabout = false;
  safety.preap_lat_flag_undertrack = false;
  safety.preap_lat_flag_ringcap = false;
}

// Called from the RX path (EPAS 25 Hz) so the 32-bit microsecond timer
// can never wrap around a stale stamp.
static void preap_lat_yield_tick(void) {
  const uint32_t now = microsecond_timer_get();
  if (safety.preap_lat_seen && !safety.preap_lat_gap && ((now - safety.preap_lat_last_us) > PREAP_LAT_GAP_US)) {
    safety.preap_lat_gap = true;
  }
  if (safety.preap_lat_grace && ((now - safety.preap_lat_grace_start_us) >= PREAP_LAT_GRACE_US)) {
    safety.preap_lat_grace = false;
  }
}

// An allowed DAS_steeringControl frame with DAS_steeringControlType == 1.
static void preap_lat_note_active_tx(void) {
  const uint32_t now = microsecond_timer_get();
  if (!safety.preap_lat_seen) {
    // First lateral of the session: full control, no grace.
    safety.preap_lat_seen = true;
    safety.preap_lat_gap = false;
    safety.preap_lat_grace = false;
  } else if (safety.preap_lat_gap || ((now - safety.preap_lat_last_us) > PREAP_LAT_GAP_US)) {
    // Resumed after a yield.
    safety.preap_lat_gap = false;
    safety.preap_lat_grace = true;
    safety.preap_lat_grace_start_us = now;
  }
  safety.preap_lat_last_us = now;
}

// True when openpilot is in full control of lateral: a hands-on edge now is
// a yank (A) and cancels.
static bool preap_lat_in_full_control(void) {
  preap_lat_yield_tick();
  if (!safety.preap_lat_seen || safety.preap_lat_gap || safety.preap_lat_grace) {
    return false;
  }
  return (microsecond_timer_get() - safety.preap_lat_last_us) <= PREAP_LAT_RECENT_US;
}

// Release the B-edge steering block once hands-on has stayed below the
// disengage level for PREAP_LAT_BLOCK_CLEAR_US.
static void preap_lat_block_update(bool steering_disengage_now) {
  if (!safety.preap_lat_block) {
    return;
  }
  if (steering_disengage_now) {
    safety.preap_lat_block_clearing = false;
    return;
  }
  const uint32_t now = microsecond_timer_get();
  if (!safety.preap_lat_block_clearing) {
    safety.preap_lat_block_clearing = true;
    safety.preap_lat_block_clear_since_us = now;
  } else if ((now - safety.preap_lat_block_clear_since_us) >= PREAP_LAT_BLOCK_CLEAR_US) {
    safety.preap_lat_block = false;
    safety.preap_lat_block_clearing = false;
  }
}

static void preap_lat_note_cmd_angle(int desired_angle_can) {
  safety.preap_lat_cmd_valid = true;
  safety.preap_lat_cmd_angle = desired_angle_can;
}

static void preap_lat_note_meas(int angle_can, int torque_can) {
  safety.preap_lat_meas_angle = angle_can;
  safety.preap_lat_torque = torque_can;
}

static int preap_lat_sign(int value, int deadband) {
  if (value > deadband) return 1;
  if (value < -deadband) return -1;
  return 0;
}

static bool preap_lat_flag_fresh(void) {
  if (!safety.preap_lat_flag_seen) {
    return false;
  }
  return (microsecond_timer_get() - safety.preap_lat_flag_us) <= PREAP_LAT_FLAG_TIMEOUT_US;
}

// Torque helps the last allowed command, or (flag only) matches the wheel
// while the planner says OP is under-tracking. Deadband is not help.
static bool preap_lat_torque_helps(void) {
  const int tsign = preap_lat_sign(safety.preap_lat_torque, PREAP_TORQUE_DIR_DEADBAND);
  if (tsign == 0) {
    return false;
  }
  if (safety.preap_lat_cmd_valid) {
    const int esign = preap_lat_sign(safety.preap_lat_cmd_angle - safety.preap_lat_meas_angle, PREAP_ANGLE_HELP_DEADBAND);
    if ((esign != 0) && (esign == tsign)) {
      return true;
    }
  }
  if (preap_lat_flag_fresh() && safety.preap_lat_flag_undertrack) {
    const int wsign = preap_lat_sign(safety.preap_lat_meas_angle, PREAP_ANGLE_HELP_DEADBAND);
    if ((wsign != 0) && (wsign == tsign)) {
      return true;
    }
  }
  return false;
}

// Hands-on (not an EPAS reject with hands off) should yield instead of cancel.
static bool preap_lat_yield_instead(int hands_on_level) {
  if (hands_on_level < 2) {
    return false;
  }
  if (preap_lat_flag_fresh() && safety.preap_lat_flag_roundabout) {
    return true;
  }
  return preap_lat_torque_helps();
}

// 0x561 byte. Magic high nibble, reserved bits clear, else ignored.
// Always called only for a message that will not be forwarded.
static void preap_lat_note_flag(uint8_t byte) {
  if (((byte & 0xF0U) != PREAP_LAT_FLAG_MAGIC) || ((byte & 0x08U) != 0U)) {
    return;
  }
  safety.preap_lat_flag_seen = true;
  safety.preap_lat_flag_us = microsecond_timer_get();
  safety.preap_lat_flag_roundabout = (byte & PREAP_LAT_FLAG_ROUNDABOUT) != 0U;
  safety.preap_lat_flag_undertrack = (byte & PREAP_LAT_FLAG_UNDERTRACK) != 0U;
  safety.preap_lat_flag_ringcap = (byte & PREAP_LAT_FLAG_RINGCAP) != 0U;
}
