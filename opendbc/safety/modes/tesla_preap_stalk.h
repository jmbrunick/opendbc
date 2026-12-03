#pragma once

// Stalk-ACC TX gate for tesla_preap. Included only from tesla_preap.h.
//
// PREAP_FLAG_STALK_ACC (bit 7) is off unless the host asked for no-pedal
// stalk cruise. With the flag clear, tesla_preap_tx_hook does not call
// tesla_preap_stalk_tx_ok, so stock 0x45 behavior is unchanged.
//
// With the flag set, 0x45 may only carry IDLE / CANCEL / UP1 / UP2 / DN1 / DN2.
// MAIN (engage pull) is not a speed step and is rejected. Speed steps need
// controls_allowed, at least 300 ms since the previous step, a valid
// counter and CRC-8, VSL_Enbl_Rq=1, and a DI_cruiseSet that is inside the
// floor/ceiling. UP is also rejected while the driver is on the accelerator.
// A rejected frame is not transmitted. controls_allowed is left alone so a
// single bad step does not drop lateral.

#define PREAP_FLAG_STALK_ACC (1U << 7)

#define PREAP_STALK_IDLE 0
#define PREAP_STALK_CANCEL 1
#define PREAP_STALK_MAIN 2
#define PREAP_STALK_UP2 4
#define PREAP_STALK_DN2 8
#define PREAP_STALK_UP1 16
#define PREAP_STALK_DN1 32

#define PREAP_STALK_STEP_MIN_US 300000U
#define PREAP_STALK_FLOOR_MPH 18.0f
#define PREAP_STALK_FLOOR_KPH 29.0f
#define PREAP_STALK_CEILING_MPH 90.0f
#define PREAP_STALK_CEILING_KPH 150.0f
// Refuse UP once the set speed is already this far above vehicle speed.
#define PREAP_STALK_HEADROOM_MS 8.0f
#define PREAP_STALK_MPH_TO_MS 0.44704f

static bool preap_stalk_acc = false;
static bool preap_cruise_set_seen = false;
static bool preap_cruise_units_kph = false;
static float preap_cruise_set_units = 0.0f;
static bool preap_stw_counter_seen = false;
static uint8_t preap_stw_counter = 0U;
static bool preap_stalk_step_seen = false;
static uint32_t preap_stalk_last_step_us = 0U;

static void preap_stalk_reset(void) {
  preap_stalk_acc = false;
  preap_cruise_set_seen = false;
  preap_cruise_units_kph = false;
  preap_cruise_set_units = 0.0f;
  preap_stw_counter_seen = false;
  preap_stw_counter = 0U;
  preap_stalk_step_seen = false;
  preap_stalk_last_step_us = 0U;
}

static bool preap_stalk_is_step(int lever) {
  return (lever == PREAP_STALK_UP1) || (lever == PREAP_STALK_UP2) ||
         (lever == PREAP_STALK_DN1) || (lever == PREAP_STALK_DN2);
}

static bool preap_stalk_is_up(int lever) {
  return (lever == PREAP_STALK_UP1) || (lever == PREAP_STALK_UP2);
}

static bool preap_stalk_is_dn(int lever) {
  return (lever == PREAP_STALK_DN1) || (lever == PREAP_STALK_DN2);
}

static bool preap_stalk_lever_allowed(int lever) {
  return (lever == PREAP_STALK_IDLE) || (lever == PREAP_STALK_CANCEL) ||
         preap_stalk_is_step(lever);
}

static uint8_t preap_stw_crc8(const uint8_t *data) {
  // Matches TeslaCANPreAP.stw_crc (crcmod poly 0x1D, xorOut 0xFF). The
  // crcmod init of 0 lines up with this table started at 0xFF. First 7
  // bytes only. This is the stalk CRC-8, not SecOC and not a security key.
  uint8_t crc = 0xFFU;
  for (int i = 0; i < 7; i++) {
    crc = (uint8_t)preap_crc_lookup[crc ^ data[i]];
  }
  return (uint8_t)(crc ^ 0xFFU);
}

static void preap_stalk_rx_di(const CANPacket_t *msg) {
  // DI_cruiseSet : 32|9@1+ (0.5,0). DI_speedUnits : 31|1 (0=MPH, 1=KPH).
  const int raw = (int)msg->data[4] | ((int)(msg->data[5] & 0x01U) << 8);
  preap_cruise_set_units = (float)raw * 0.5f;
  preap_cruise_units_kph = ((msg->data[3] >> 7) & 0x01U) != 0U;
  preap_cruise_set_seen = true;
}

static void preap_stalk_rx_stw(const CANPacket_t *msg) {
  // MC_STW_ACTN_RQ : 52|4. Byte 6 bits 4-7.
  preap_stw_counter = (uint8_t)((msg->data[6] >> 4) & 0x0FU);
  preap_stw_counter_seen = true;
}

static bool tesla_preap_stalk_tx_ok(const CANPacket_t *msg, int lever) {
  if (!preap_stalk_lever_allowed(lever)) {
    return false;
  }
  if (lever == PREAP_STALK_IDLE) {
    return true;
  }

  if (GET_LEN(msg) != 8U) {
    return false;
  }
  if (preap_stw_crc8(msg->data) != msg->data[7]) {
    return false;
  }
  // VSL_Enbl_Rq (bit 6). The DI misreads a press when this bit is clear.
  if ((msg->data[0] & 0x40U) == 0U) {
    return false;
  }
  if (!preap_stw_counter_seen) {
    return false;
  }
  const uint8_t counter = (uint8_t)((msg->data[6] >> 4) & 0x0FU);
  const uint8_t expected = (uint8_t)((preap_stw_counter + 1U) & 0x0FU);
  if (counter != expected) {
    return false;
  }

  if (lever == PREAP_STALK_CANCEL) {
    return true;
  }

  // Speed steps.
  if (!controls_allowed) {
    return false;
  }
  if (preap_stalk_is_up(lever) && gas_pressed) {
    return false;
  }
  if (!preap_cruise_set_seen) {
    return false;
  }

  const uint32_t now = microsecond_timer_get();
  if (preap_stalk_step_seen) {
    const uint32_t elapsed = now - preap_stalk_last_step_us;
    if (elapsed < PREAP_STALK_STEP_MIN_US) {
      return false;
    }
  }

  const float floor_u = preap_cruise_units_kph ? PREAP_STALK_FLOOR_KPH : PREAP_STALK_FLOOR_MPH;
  const float ceiling_u = preap_cruise_units_kph ? PREAP_STALK_CEILING_KPH : PREAP_STALK_CEILING_MPH;
  const float set_ms = preap_cruise_units_kph ? (preap_cruise_set_units * KPH_TO_MS)
                                              : (preap_cruise_set_units * PREAP_STALK_MPH_TO_MS);
  const float v_ms = (float)vehicle_speed.values[0] / VEHICLE_SPEED_FACTOR;

  if (preap_stalk_is_dn(lever) && (preap_cruise_set_units <= floor_u)) {
    return false;
  }
  if (preap_stalk_is_up(lever)) {
    if (preap_cruise_set_units >= ceiling_u) {
      return false;
    }
    if (set_ms >= (v_ms + PREAP_STALK_HEADROOM_MS)) {
      return false;
    }
  }

  preap_stalk_step_seen = true;
  preap_stalk_last_step_us = now;
  return true;
}
