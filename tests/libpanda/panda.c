#include "config.h"
#include "can.h"

bool can_init(uint8_t can_number) { return true; }

typedef struct harness_configuration harness_configuration;
void can_tx_comms_resume_usb(void) { };
void can_tx_comms_resume_spi(void) { };
void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }

#include "health.h"
#include "sys/faults.h"
#include "libc.h"
#include "boards/board_declarations.h"
// tests can let any frame past the TX hook, the safety modes are tested in opendbc
#define safety_tx_hook opendbc_safety_tx_hook
#include "opendbc/safety/safety.h"
#undef safety_tx_hook
bool fake_tx_hook_bypass = false;
bool safety_tx_hook(CANPacket_t *msg) {
  return fake_tx_hook_bypass || opendbc_safety_tx_hook(msg);
}
#include "main_definitions.h"
#include "drivers/can_common.h"

// Emulated CAN controllers with a single TX mailbox each, like the H7. Off by default so tests can
// read the TX queues directly; when on, every frame that reaches the bus is pushed to wire_q.
can_buffer(wire_q, CAN_TX_BUFFER_SIZE)
bool fake_can_enabled = false;
bool fake_tx_mailbox_busy[PANDA_CAN_CNT] = {false, false, false};

void process_can(uint8_t can_number) {
  if (fake_can_enabled && (can_number < PANDA_CAN_CNT)) {
    CANPacket_t to_send;
    while (!fake_tx_mailbox_busy[can_number] &&
           (honda_pt_race_tx_pop(can_number, &to_send) || can_pop(can_queues[can_number], &to_send))) {
      to_send.bus = can_number;
      can_set_checksum(&to_send);
      (void)can_push(&can_wire_q, &to_send);
    }
  }
}

void fake_can_rx(CANPacket_t *to_push) {
  honda_pt_steer_bypass_rx(to_push);
}

void fake_set_controls_allowed(bool longitudinal, bool lateral) {
  safety.controls_allowed = longitudinal;
  safety.controls_allowed_lateral = lateral;
}

void fake_set_time(uint32_t us) {
  MICROSECOND_TIMER->CNT = us;
}

can_ring *wire_q = &can_wire_q;
can_ring *rx_q = &can_rx_q;
can_ring *tx1_q = &can_tx1_q;
can_ring *tx2_q = &can_tx2_q;
can_ring *tx3_q = &can_tx3_q;

#include "comms_definitions.h"
#include "can_comms.h"
