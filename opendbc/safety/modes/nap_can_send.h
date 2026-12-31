#pragma once

#include "opendbc/safety/declarations.h"

// NAP: safety modes that put their own frames on the bus (Pre-AP GTW/radar emulation, legacy 2->0 forwarding).
// The hooks run once per safety copy (A and B) so both copies keep equal state; a frame must go out once,
// so only copy A sends. can_send/can_set_checksum are panda firmware (board/drivers/can_common.h); the host
// test build has no bus, so nothing is sent there.
#if defined(STM32H7) || defined(STM32F4)
void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook);
void can_set_checksum(CANPacket_t *packet);
#endif

static void nap_safety_can_send(CANPacket_t *pkt, uint8_t bus) {
#if defined(STM32H7) || defined(STM32F4)
  if (current_copy == &safety_a) {
    can_set_checksum(pkt);
    can_send(pkt, bus, true);
  }
#else
  SAFETY_UNUSED(pkt);
  SAFETY_UNUSED(bus);
#endif
}
