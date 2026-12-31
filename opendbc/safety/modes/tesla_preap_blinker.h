#pragma once

// Blinker-turn latch for tesla_preap — included from tesla_preap.h.
// Matches BlinkerLateralHold / blinker_turn_blocks_steering_disengage.

// Blinker-turn latch — matches BlinkerLateralHold / blinker_turn_blocks_
// safety.steering_disengage on nap-dev. GTW lamp bits flash (~0.3s dark); latch
// through those gaps until both lamps have been dark for ~1s. A held
// LEFT/RIGHT stalk is a driver turn (0.40s from idle; 1.0s same-direction
// after a tip / ALC keep-alive). A tip (LEFT/RIGHT then IDLE within 0.40s)
// is ALC: do not latch leftover keep-alive flashes as a turn. Hazards
// (both lamps) are not a turn. Stalk cancel / doors / gear still drop.
#define PREAP_LAMP_OFF_DEBOUNCE_US     1000000U
#define PREAP_STALK_TIP_HOLD_US         400000U
#define PREAP_STALK_ALC_TURN_HOLD_US   1000000U


static void preap_reset_blinker_hold(void) {
  safety.preap_left_lamp = false;
  safety.preap_right_lamp = false;
  safety.preap_steering_disengage = false;
  safety.preap_hands_on_level = 0;
  safety.preap_turn_active = false;
  safety.preap_turn_holding = false;
  safety.preap_lamp_dark_counting = false;
  safety.preap_lamp_dark_since_us = 0;
  safety.preap_alc_keep = false;
  safety.preap_alc_dark_counting = false;
  safety.preap_alc_dark_since_us = 0;
  safety.preap_alc_direction = 0;
  safety.preap_stalk_dir = 0;
  safety.preap_stalk_held_since_us = 0;
  safety.preap_stalk_tip_event = false;
  safety.preap_stalk_tip_dir = 0;
}

static int preap_normalize_stalk(int raw) {
  return ((raw == 1) || (raw == 2)) ? raw : 0;
}

static void preap_update_stalk(int raw) {
  const int stalk = preap_normalize_stalk(raw);
  const uint32_t now = microsecond_timer_get();
  safety.preap_stalk_tip_event = false;
  safety.preap_stalk_tip_dir = 0;
  if ((stalk == 1) || (stalk == 2)) {
    if (safety.preap_stalk_dir != stalk) {
      safety.preap_stalk_dir = stalk;
      safety.preap_stalk_held_since_us = now;
    }
  } else {
    if ((safety.preap_stalk_dir == 1) || (safety.preap_stalk_dir == 2)) {
      const uint32_t held = now - safety.preap_stalk_held_since_us;
      if (held < PREAP_STALK_TIP_HOLD_US) {
        safety.preap_stalk_tip_event = true;
        safety.preap_stalk_tip_dir = safety.preap_stalk_dir;
      }
    }
    safety.preap_stalk_dir = 0;
    safety.preap_stalk_held_since_us = 0;
  }
}

static bool preap_stalk_pending(void) {
  if ((safety.preap_stalk_dir != 1) && (safety.preap_stalk_dir != 2)) {
    return false;
  }
  return (microsecond_timer_get() - safety.preap_stalk_held_since_us) < PREAP_STALK_TIP_HOLD_US;
}

static bool preap_stalk_is_driver_turn(void) {
  if ((safety.preap_stalk_dir != 1) && (safety.preap_stalk_dir != 2)) {
    return false;
  }
  const uint32_t held = microsecond_timer_get() - safety.preap_stalk_held_since_us;
  if (!safety.preap_alc_keep) {
    return held >= PREAP_STALK_TIP_HOLD_US;
  }
  if (((safety.preap_alc_direction == 1) || (safety.preap_alc_direction == 2)) &&
      (safety.preap_stalk_dir != safety.preap_alc_direction)) {
    return held >= PREAP_STALK_TIP_HOLD_US;
  }
  return held >= PREAP_STALK_ALC_TURN_HOLD_US;
}

static void preap_enter_alc_keep(int direction) {
  safety.preap_turn_active = false;
  safety.preap_turn_holding = false;
  safety.preap_lamp_dark_counting = false;
  safety.preap_lamp_dark_since_us = 0;
  safety.preap_alc_keep = true;
  safety.preap_alc_dark_counting = false;
  safety.preap_alc_dark_since_us = 0;
  if (((direction == 1) || (direction == 2)) &&
      (safety.preap_alc_direction != 1) && (safety.preap_alc_direction != 2)) {
    safety.preap_alc_direction = direction;
  }
}

static void preap_update_blinker_hold(void) {
  // Disengaged: drop latch. Same as BlinkerLateralHold.update(engaged=False).
  if (!safety.controls_allowed) {
    preap_reset_blinker_hold();
    return;
  }

  const uint32_t now = microsecond_timer_get();
  const bool one_lamp = safety.preap_left_lamp != safety.preap_right_lamp;
  const bool both_dark = (!safety.preap_left_lamp) && (!safety.preap_right_lamp);
  const int lamp_dir = (safety.preap_left_lamp && !safety.preap_right_lamp) ? 1 :
                       (safety.preap_right_lamp && !safety.preap_left_lamp) ? 2 : 0;

  if (safety.preap_alc_keep && ((lamp_dir == 1) || (lamp_dir == 2)) &&
      (safety.preap_alc_direction != 1) && (safety.preap_alc_direction != 2)) {
    safety.preap_alc_direction = lamp_dir;
  }

  if (preap_stalk_is_driver_turn()) {
    safety.preap_alc_keep = false;
    safety.preap_alc_dark_counting = false;
    safety.preap_alc_dark_since_us = 0;
    safety.preap_alc_direction = 0;
    safety.preap_turn_active = true;
    safety.preap_lamp_dark_counting = false;
    safety.preap_lamp_dark_since_us = 0;
  } else if ((!safety.preap_turn_active) && (!safety.preap_turn_holding) && safety.preap_stalk_tip_event) {
    const int direction = (safety.preap_stalk_tip_dir != 0) ? safety.preap_stalk_tip_dir : lamp_dir;
    preap_enter_alc_keep(direction);
    safety.preap_stalk_tip_event = false;
    return;
  } else if (preap_stalk_pending()) {
    // Not yet tip vs turn. Do not latch a turn from the driver's lamps.
    if (!(safety.preap_turn_active || safety.preap_turn_holding)) {
      return;
    }
  }

  if (safety.preap_alc_keep) {
    if (both_dark) {
      if (!safety.preap_alc_dark_counting) {
        safety.preap_alc_dark_counting = true;
        safety.preap_alc_dark_since_us = now;
      }
      if ((now - safety.preap_alc_dark_since_us) >= PREAP_LAMP_OFF_DEBOUNCE_US) {
        safety.preap_alc_keep = false;
        safety.preap_alc_dark_counting = false;
        safety.preap_alc_dark_since_us = 0;
        safety.preap_alc_direction = 0;
      }
    } else {
      safety.preap_alc_dark_counting = false;
      safety.preap_alc_dark_since_us = 0;
      if (((lamp_dir == 1) || (lamp_dir == 2)) &&
          (safety.preap_alc_direction != 1) && (safety.preap_alc_direction != 2)) {
        safety.preap_alc_direction = lamp_dir;
      }
    }
    if (safety.preap_alc_keep) {
      safety.preap_turn_active = false;
      safety.preap_turn_holding = false;
      return;
    }
  }

  if (one_lamp) {
    safety.preap_turn_active = true;
    safety.preap_lamp_dark_counting = false;
    safety.preap_lamp_dark_since_us = 0;
  } else if (safety.preap_turn_active) {
    if (both_dark) {
      // High EPS torque means the driver is still in the corner.
      if (safety.preap_steering_disengage) {
        safety.preap_lamp_dark_counting = false;
        safety.preap_lamp_dark_since_us = 0;
      } else {
        if (!safety.preap_lamp_dark_counting) {
          safety.preap_lamp_dark_counting = true;
          safety.preap_lamp_dark_since_us = now;
        }
        if ((now - safety.preap_lamp_dark_since_us) >= PREAP_LAMP_OFF_DEBOUNCE_US) {
          safety.preap_turn_active = false;
          safety.preap_lamp_dark_counting = false;
          safety.preap_lamp_dark_since_us = 0;
        }
      }
    } else {
      // Hazards (both lamps) are not a turn.
      safety.preap_turn_active = false;
      safety.preap_lamp_dark_counting = false;
      safety.preap_lamp_dark_since_us = 0;
    }
  }

  // Python holding uses torsion-bar steeringPressed or hands-on >= 2.
  // Panda has EPAS_handsOnLevel; >= 1 is "wheel still held" after the turn.
  const bool wheel_held = safety.preap_steering_disengage || (safety.preap_hands_on_level >= 1);
  if (safety.preap_turn_active) {
    safety.preap_turn_holding = true;
  } else if (safety.preap_turn_holding && wheel_held) {
    // post-turn hand-on window
  } else {
    safety.preap_turn_holding = false;
  }
}

// EPAS hands-on top value. Level 2 is PREAP_HANDS_ON_DISENGAGE_LEVEL and
// stays a lane-change confirm during tipped ALC. Level 3 is an emergency
// yank and must still disengage. Reflash the panda after this change.
#define PREAP_HANDS_ON_MAX_LEVEL 3

static bool preap_blinker_turn_blocks_disengage(void) {
  // Hard gate matches blinker_turn_blocks_steering_disengage: one lamp
  // XOR, physical LEFT/RIGHT, or the flash-latch / post-turn hold.
  // A latched driver turn still blocks, including hands-on level 3.
  if (safety.preap_left_lamp != safety.preap_right_lamp) {
    return true;
  }
  if ((safety.preap_stalk_dir == 1) || (safety.preap_stalk_dir == 2)) {
    return true;
  }
  if (safety.preap_turn_active || safety.preap_turn_holding) {
    return true;
  }
  // Tipped ALC / keep-alive, including the ~1s lamp flash-dark gap.
  // Hands-on level 2 must not drop controls here. Level 3 must.
  // No signal (alc_keep clear, lamps dark, stalk idle) does not block.
  if (safety.preap_alc_keep && (safety.preap_hands_on_level < PREAP_HANDS_ON_MAX_LEVEL)) {
    return true;
  }
  return false;
}
