#pragma once

// RX hook for tesla_preap — included from tesla_preap.h.

static void tesla_preap_rx_hook(const CANPacket_t *msg) {
  // Pedal interceptor (0x552) — may arrive on bus 0 OR bus 2 depending on wiring.
  // Must be handled BEFORE the bus-0-only bailout below.
  // Whitelisted on both bus 0 and bus 2 in preap_rx_checks; the framework has
  // already verified the message matches one of them, so accept either here.
  //
  // Gas-press threshold: 650 raw, chosen from real Pre-AP drive data:
  //   - At-rest noise (driver not pressing): raw range 424-633, mean 470 (p99.9=602)
  //   - Actual gas press: raw range 441-1246, mean 799 (p10=607, p50=802)
  // The original threshold of 450 was inside the resting noise distribution and
  // caused false safety.gas_pressed readings that blocked pedal TX → pedal wouldn't engage.
  // 650 gives zero false positives on rest noise while still catching the vast
  // majority of real driver presses. Python-layer DI_pedalPos is the primary
  // gas-override detection; the panda threshold here is a safety backstop.
  if (safety_setup.preap_enable_pedal && (msg->addr == 0x552U)) {
    int pedal_val = ((msg->data[0] << 8) | msg->data[1]);
    safety.gas_pressed = (pedal_val > 650);
    if (safety.preap_pedal_can == -1) {
      safety.preap_pedal_can = msg->bus;
    }
    return;
  }

  // All other RX handlers are bus 0 only.
  if (msg->bus != 0U) return;

  // EPAS (0x370): steering angle, hands-on level, disengage detection
  if (msg->addr == 0x370U) {
    const int angle_meas_new = (((msg->data[4] & 0x3FU) << 8) | msg->data[5]) - 8192U;
    update_sample(&safety.angle_meas, angle_meas_new);
    // Torsion raw 0 is -20.5 Nm. Store raw-2050 so 0 Nm is 0 (0.01 Nm units).
    const int torsion_raw = ((msg->data[2] & 0x0FU) << 8) | msg->data[3];
    preap_lat_note_meas(angle_meas_new, torsion_raw - 2050);

    const int hands_on_level = msg->data[4] >> 6;
    const int eac_status = msg->data[6] >> 5;
    const int eac_error_code = msg->data[2] >> 4;

    // Disengage on hands-on override OR EPAS actively rejecting steering commands.
    // Error codes 6/7/8 = EPAS request validators rejected angle/rate, 9 = safety layer.
    // All indicate the EPAS stopped steering — driver must be notified immediately.
    // During a blinker-latched driver turn, lat is already released; dropping
    // safety.controls_allowed here is what produces controlsMismatch after the Python
    // hold ends. Stalk cancel / doors / gear still drop independently.
    bool epas_rejecting = (eac_status == 0) && (eac_error_code >= 6) && (eac_error_code <= 9);
    safety.steering_disengage = (hands_on_level >= PREAP_HANDS_ON_DISENGAGE_LEVEL) || epas_rejecting;
    safety.preap_steering_disengage = safety.steering_disengage;
    safety.preap_hands_on_level = hands_on_level;
    preap_update_blinker_hold();
    preap_lat_yield_tick();
    preap_lat_block_update(safety.steering_disengage);

    // Re-arm fix: force safety.cruise_engaged_prev reset on steering disengage
    // so next stalk pull creates a clean rising edge.
    // A: openpilot was in full control of lateral -> a yank cancels.
    // B: lateral was yielded to the driver (no active steering request
    //    recently sent, or inside the re-arm grace) -> the wheel input is
    //    a driver maneuver. Keep safety.controls_allowed (long stays engaged)
    //    and refuse active steering until the hands release.
    // Same-direction help, or a roundabout flag, turns a hands-on edge into
    // a lateral yield. An opposite yank while OP has full lateral still
    // cancels. EPAS reject with hands off never takes the yield path.
    const bool yield_instead = preap_lat_yield_instead(hands_on_level);
    if (safety.steering_disengage && !safety.steering_disengage_prev) {
      if (!preap_blinker_turn_blocks_disengage()) {
        if (!safety.controls_allowed || (preap_lat_in_full_control() && !yield_instead)) {
          pcm_cruise_check(false);
        } else {
          safety.preap_lat_block = true;
          safety.preap_lat_block_clearing = false;
        }
      }
    }
  }

  // Vehicle speed (ESP_B: 0x155) — derive safety.vehicle_moving from actual speed
  if (msg->addr == 0x155U) {
    float speed = (((msg->data[5] << 8) | msg->data[6]) * 0.01f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
    safety.vehicle_moving = speed > (0.5f * KPH_TO_MS);
    safety.preap_esp_seen = true;
    safety.preap_esp_ts = microsecond_timer_get();
    safety.preap_esp_standstill = ((((uint32_t)msg->data[5] << 8) | (uint32_t)msg->data[6]) <= PREAP_CALIBRATION_STANDSTILL_CENTI_KPH);
  }

  // Gas pressed from DI_torque1 (0x108) — only when pedal interceptor is not active.
  // (The pedal interceptor path is handled above the bus-0-only bailout since it may
  // arrive on bus 0 or bus 2.)
  if (msg->addr == 0x108U) {
    if (!safety_setup.preap_enable_pedal) {
      safety.gas_pressed = msg->data[6] != 0U;
    }
  }

  // Brake (0x20a) — latch pedal authority separately, but keep the framework
  // brake false so generic_rx_checks doesn't drop lateral safety.controls_allowed.
  if (msg->addr == 0x20aU) {
    safety.preap_brake_message_pressed = ((msg->data[0] >> 2) & 0x03U) == 2U;
    safety.brake_pressed = false;
    safety.preap_brake_message_seen = true;
    safety.preap_brake_message_ts = microsecond_timer_get();
  }

  // Cruise state (DI_state: 0x368) — safety.vehicle_moving only, engagement via stalk
  if (msg->addr == 0x368U) {
    int cruise_state = (msg->data[1] >> 4) & 0x07U;
    // Backup safety.vehicle_moving from cruise state (standstill detection)
    if (cruise_state == 3) {
      safety.vehicle_moving = false;
    }
  }

  // DI brake closes the interval before the slower BrakeMessage arrives.
  // Out of Drive: re-arm via pcm_cruise_check(false) so the latch is
  // gone before Drive return. Drive entry is not the primary re-arm.
  if (msg->addr == 0x118U) {
    safety.preap_di_brake_pressed = ((msg->data[1] >> 7) & 0x01U) != 0U;
    safety.preap_gear = (msg->data[1] >> 4) & 0x07;
    safety.preap_di_brake_seen = true;
    safety.preap_di_brake_ts = microsecond_timer_get();
    safety.preap_gear_seen = true;
    safety.preap_gear_ts = safety.preap_di_brake_ts;
    // R/P/N: same clean PCM state as a real stalk disable, *while not in
    // Drive*. exit_controls() AND safety.cruise_engaged_prev=false so the
    // latch is already gone before Drive return. Do not use Drive entry as
    // the primary re-arm. exit_controls() alone left the
    // latch set, so a later Drive SET was not a rising edge (mismatch).
    // Python CANCEL spoof is TX-only and cannot clear this RX latch.
    if (safety.preap_gear != 4) {
      pcm_cruise_check(false);
      safety.preap_last_stalk_engage_us = 0U;
    }
    safety.preap_gear_prev = safety.preap_gear;
  }

  // Door check + blinker lamps (GTW_carState: 0x318)
  if (msg->addr == 0x318U) {
    int d_fl = (msg->data[1] >> 4) & 0x03;
    int d_fr = (msg->data[1] >> 6) & 0x03;
    int d_rl = (msg->data[2] >> 6) & 0x03;
    int d_rr = (msg->data[3] >> 5) & 0x03;
    int d_ft = (msg->data[6] >> 2) & 0x03;
    int d_tr = (msg->data[5] >> 6) & 0x03;
    safety.preap_doors_open = (d_fl == 1) || (d_fr == 1) || (d_rl == 1) || (d_rr == 1) || (d_ft == 1) || (d_tr == 1);
    if (safety.preap_doors_open) {
      pcm_cruise_check(false);
    }
    // BC_indicatorLStatus 59|2@0, BC_indicatorRStatus 61|2@0. Lamp on == 1.
    safety.preap_left_lamp = ((msg->data[7] >> 2) & 0x03U) == 1U;
    safety.preap_right_lamp = ((msg->data[7] >> 4) & 0x03U) == 1U;
    preap_update_blinker_hold();
  }

  // Stalk engagement (STW_ACTN_RQ: 0x45) with echo-filtered cancel
  if (msg->addr == 0x45U) {
    int lever = msg->data[0] & 0x3FU;
    // TurnIndLvr_Stat 16|2@1: IDLE=0 LEFT=1 RIGHT=2 SNA=3
    preap_update_stalk((int)(msg->data[2] & 0x03U));
    if (lever == 2) {  // RWD = pull toward driver = enable
      if ((safety.preap_gear == 4) && !safety.preap_doors_open) {
        // Last-resort only: leftover safety.cruise_engaged_prev after a TX-only
        // CANCEL spoof. Primary re-arm is pcm_cruise_check(false) while
        // not in Drive. In-Drive SET is otherwise a normal rising edge.
        if (!safety.controls_allowed) {
          pcm_cruise_check(false);
        }
        pcm_cruise_check(true);
        safety.preap_last_stalk_engage_us = microsecond_timer_get();
      }
    } else if (lever == 1) {  // FWD = push away = cancel
      uint32_t elapsed = microsecond_timer_get() - safety.preap_last_stalk_engage_us;
      if (elapsed > PREAP_CANCEL_ECHO_WINDOW_US) {
        pcm_cruise_check(false);
      }
    }
    preap_update_blinker_hold();
  }

  if (safety_setup.preap_pedal_calibration) {
    exit_controls();
  }

  // Disengaged: forget the lateral history (next session starts without grace).
  if (!safety.controls_allowed) {
    preap_lat_yield_reset();
  }

  // generic_rx_checks runs after this hook and drops on a safety.steering_disengage
  // rising edge. Publish the blinker-turn hold and the lateral-yielded (B)
  // state so that path matches pcm_cruise_check and the Python card.
  safety.steering_disengage_keep_controls = safety.controls_allowed &&
    (preap_blinker_turn_blocks_disengage() || !preap_lat_in_full_control() ||
     preap_lat_yield_instead(safety.preap_hands_on_level));
}
