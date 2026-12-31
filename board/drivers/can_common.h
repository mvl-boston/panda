#ifndef BOARD_DRIVERS_CAN_COMMON_H
#define BOARD_DRIVERS_CAN_COMMON_H

#include "board/drivers/drivers.h"
#include "opendbc/safety/ignition.h"

uint32_t safety_tx_blocked = 0;
uint32_t safety_rx_invalid = 0;
uint32_t tx_buffer_overflow = 0;
uint32_t rx_buffer_overflow = 0;

can_health_t can_health[PANDA_CAN_CNT] = {{0}, {0}, {0}};

bool can_silent = true;
bool can_loopback = false;

// ********************* instantiate queues *********************
#define can_buffer(x, size) \
  static CANPacket_t elems_##x[size]; \
  extern can_ring can_##x; \
  can_ring can_##x = { .w_ptr = 0, .r_ptr = 0, .fifo_size = (size), .elems = (CANPacket_t *)&(elems_##x) };

#define CAN_RX_BUFFER_SIZE 4096U
#define CAN_TX_BUFFER_SIZE 416U

#ifdef STM32H7
// ITCM RAM and DTCM RAM are the fastest for Cortex-M7 core access
__attribute__((section(".axisram"))) can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
__attribute__((section(".itcmram"))) can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#else  // kept for PC
can_buffer(rx_q, CAN_RX_BUFFER_SIZE)
can_buffer(tx1_q, CAN_TX_BUFFER_SIZE)
can_buffer(tx2_q, CAN_TX_BUFFER_SIZE)
#endif
can_buffer(tx3_q, CAN_TX_BUFFER_SIZE)

// FIXME:
// cppcheck-suppress misra-c2012-9.3
can_ring *can_queues[PANDA_CAN_CNT] = {&can_tx1_q, &can_tx2_q, &can_tx3_q};

// ********************* interrupt safe queue *********************
bool can_pop(can_ring *q, CANPacket_t *elem) {
  bool ret = false;

  ENTER_CRITICAL();
  if (q->w_ptr != q->r_ptr) {
    *elem = q->elems[q->r_ptr];
    if ((q->r_ptr + 1U) == q->fifo_size) {
      q->r_ptr = 0;
    } else {
      q->r_ptr += 1U;
    }
    ret = true;
  }
  EXIT_CRITICAL();

  return ret;
}

bool can_push(can_ring *q, const CANPacket_t *elem) {
  bool ret = false;
  uint32_t next_w_ptr;

  ENTER_CRITICAL();
  if ((q->w_ptr + 1U) == q->fifo_size) {
    next_w_ptr = 0;
  } else {
    next_w_ptr = q->w_ptr + 1U;
  }
  if (next_w_ptr != q->r_ptr) {
    q->elems[q->w_ptr] = *elem;
    q->w_ptr = next_w_ptr;
    ret = true;
  }
  EXIT_CRITICAL();
  if (!ret) {
    print("can_push failed!\n");
  }
  return ret;
}

uint32_t can_slots_empty(const can_ring *q) {
  uint32_t ret = 0;

  ENTER_CRITICAL();
  if (q->w_ptr >= q->r_ptr) {
    ret = q->fifo_size - 1U - q->w_ptr + q->r_ptr;
  } else {
    ret = q->r_ptr - q->w_ptr - 1U;
  }
  EXIT_CRITICAL();

  return ret;
}

void can_clear(can_ring *q) {
  ENTER_CRITICAL();
  q->w_ptr = 0;
  q->r_ptr = 0;
  EXIT_CRITICAL();
  // handle TX buffer full with zero ECUs awake on the bus
  refresh_can_tx_slots_available();
}

// assign CAN numbering
// bus num: CAN Bus numbers in panda, sent to/from USB
//    Min: 0; Max: 127; Bit 7 marks message as receipt (bus 129 is receipt for but 1)
// cans: Look up MCU can interface from bus number
// can number: numeric lookup for MCU CAN interfaces (0 = CAN1, 1 = CAN2, etc);
// bus_lookup: Translates from 'can number' to 'bus number'.
// can_num_lookup: Translates from 'bus number' to 'can number'.
// forwarding bus: If >= 0, forward all messages from this bus to the specified bus.

// Helpers
// Panda:       Bus 0=CAN1   Bus 1=CAN2   Bus 2=CAN3
bus_config_t bus_config[PANDA_CAN_CNT] = {
  { .bus_lookup = 0U, .can_num_lookup = 0U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 1U, .can_num_lookup = 1U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
  { .bus_lookup = 2U, .can_num_lookup = 2U, .can_speed = 5000U, .can_data_speed = 20000U, .canfd_auto = false, .canfd_enabled = false, .brs_enabled = false, .canfd_non_iso = false },
};

void can_init_all(void) {
  for (uint8_t i=0U; i < PANDA_CAN_CNT; i++) {
    bus_config[i].canfd_enabled = false;
    can_clear(can_queues[i]);
    (void)can_init(i);
  }
}

void can_set_orientation(bool flipped) {
  bus_config[0].bus_lookup = flipped ? 2U : 0U;
  bus_config[0].can_num_lookup = flipped ? 2U : 0U;
  bus_config[2].bus_lookup = flipped ? 0U : 2U;
  bus_config[2].can_num_lookup = flipped ? 0U : 2U;
}

bool can_tx_check_min_slots_free(uint32_t min) {
  return
    (can_slots_empty(&can_tx1_q) >= min) &&
    (can_slots_empty(&can_tx2_q) >= min) &&
    (can_slots_empty(&can_tx3_q) >= min);
}

static uint8_t calculate_checksum(const uint8_t *dat, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= dat[i];
  }
  return checksum;
}

void can_set_checksum(CANPacket_t *packet) {
  packet->checksum = 0U;
  packet->checksum = calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet));
}

bool can_check_checksum(CANPacket_t *packet) {
  return (calculate_checksum((uint8_t *) packet, CANPACKET_HEAD_SIZE + GET_LEN(packet)) == 0U);
}

#define HONDA_PT_STEER_BYPASS_PARAM 512U
// Immediate PT TX on radar RX (TLX legacy / HondaSafetyFlags BOSCH_RADAR_LONG_RACE 1024)
#define HONDA_PT_STEER_BYPASS_IMMEDIATE_TX_PARAM 1024U
#define HONDA_BOSCH_RADAR_LONG_RACE_PARAM HONDA_PT_STEER_BYPASS_IMMEDIATE_TX_PARAM
#define HONDA_PT_SAFETY_FLAG_RADARLESS 8U
#define HONDA_PT_SAFETY_FLAG_BOSCH_CANFD 16U
#define HONDA_ADDR_ACC_CONTROL 0x1DFU
#define HONDA_ADDR_ACC_CONTROL_ON 0x1EFU
#define HONDA_ADDR_ACC_HUD 0x30CU
#define HONDA_ADDR_LKAS_HUD 0x33DU
#define HONDA_ADDR_RADAR_LEAD 0xF31AA5CU
#define HONDA_PT_RACE_MAX_SLOTS 5U
// ACURA_TLX_2G: Odyssey-style delayed bus-1 TX, 8 ms after each radar 0xE4 RX (HondaSafetyFlags 2048)
#define HONDA_PT_STEER_BYPASS_DELAY_8MS_PARAM 4096U
// RadarVision stock ACC: buffer/TX on bus 0, 500 µs after RVU 0xE4 RX
#define HONDA_PT_STEER_BYPASS_BUS0_PARAM 2048U
#define HONDA_PT_STEER_BYPASS_TIMEOUT_US 25000U
#define HONDA_PT_STEER_BYPASS_DELAY_US 5000U
#define HONDA_PT_STEER_BYPASS_DELAY_8MS_US 8000U
#define HONDA_PT_STEER_BYPASS_BUS0_DELAY_US 500U

static uint32_t honda_pt_steer_bypass_delay_us(uint16_t param) {
  uint32_t delay_us;
  if ((param & HONDA_PT_STEER_BYPASS_DELAY_8MS_PARAM) != 0U) {
    delay_us = HONDA_PT_STEER_BYPASS_DELAY_8MS_US;
  } else if ((param & HONDA_PT_STEER_BYPASS_IMMEDIATE_TX_PARAM) != 0U) {
    // BOSCH_RADAR_LONG_RACE reuses the 1024 bit for ACC; on bus 1, steering is still released 5 ms
    // after each radar 0xE4 RX so openpilot leads the radar's next frame instead of echoing on RX.
    if ((safety_setup.current_safety_mode == SAFETY_HONDA_BOSCH) &&
        ((param & HONDA_BOSCH_RADAR_LONG_RACE_PARAM) != 0U)) {
      delay_us = HONDA_PT_STEER_BYPASS_DELAY_US;
    } else {
      delay_us = 0U;
    }
  } else {
    delay_us = HONDA_PT_STEER_BYPASS_DELAY_US;
  }
  return delay_us;
}

static CANPacket_t honda_pt_steer_buf;
static uint32_t honda_pt_steer_ts = 0U;
static bool honda_pt_steer_pending = false;
static bool honda_pt_steer_armed = false;
static uint8_t honda_pt_steer_obs_cnt = 0xFFU;

static bool honda_pt_steer_bypass_enabled(void) {
  return (safety_setup.current_safety_mode == SAFETY_HONDA_BOSCH) &&
         ((safety_setup.current_safety_param & HONDA_PT_STEER_BYPASS_PARAM) != 0U);
}

static bool honda_pt_steer_bypass_bus0(void) {
  return honda_pt_steer_bypass_enabled() &&
         ((safety_setup.current_safety_param & HONDA_PT_STEER_BYPASS_BUS0_PARAM) != 0U);
}

static bool honda_pt_radar_long_race_enabled(void) {
  return (safety_setup.current_safety_mode == SAFETY_HONDA_BOSCH) &&
         ((safety_setup.current_safety_param & HONDA_BOSCH_RADAR_LONG_RACE_PARAM) != 0U);
}

static uint8_t honda_bosch_pt_bus(void) {
  uint8_t bus = 1U;
  const uint16_t param = safety_setup.current_safety_param;
  if (((param & HONDA_PT_SAFETY_FLAG_RADARLESS) != 0U) ||
      ((param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U)) {
    bus = 0U;
  } else {
    bus = 1U;
  }
  return bus;
}

static uint8_t honda_pt_steer_bypass_bus(void) {
  uint8_t bus = 1U;
  if (honda_pt_steer_bypass_bus0()) {
    bus = 0U;
  } else if (honda_pt_radar_long_race_enabled() || honda_pt_steer_bypass_enabled()) {
    bus = honda_bosch_pt_bus();
  } else {
    bus = 1U;
  }
  return bus;
}

// Radar-long race (BOSCH_RADAR_LONG_RACE): the stock radar keeps transmitting ACC_CONTROL, ACC_CONTROL_ON,
// ACC_HUD, LKAS_HUD (classic Bosch) and RADAR_LEAD (CAN FD) on the powertrain bus. openpilot's copy of each
// frame is buffered here and released HONDA_PT_RACE_DELAY_US after the stock frame it follows, carrying the
// counter the radar will use next, so the receiver acts on ours and drops the radar's next frame as a repeat.
//
// Two frames with the same ID must never start on the bus together: both win arbitration, the payloads
// differ, and both nodes retransmit into each other until one goes bus off. A raced frame is therefore only
// handed to the CAN controller while the next stock frame is still at least HONDA_PT_RACE_GUARD_US away
// (see honda_pt_race_tx_pop), and is skipped for that cycle otherwise.
#define HONDA_PT_RACE_DELAY_US 5000U
#define HONDA_PT_RACE_GUARD_US 5000U

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool active;
  CANPacket_t buf;
  uint32_t ts;
  bool pending;
  uint8_t obs_cnt;
  uint8_t race_radar_cnt;
  bool armed;
  uint32_t fire_ts;
  uint32_t deadline_ts;
} honda_pt_race_slot_t;

static honda_pt_race_slot_t honda_pt_race_slots[HONDA_PT_RACE_MAX_SLOTS];
// a raced frame was queued for the camera bus and that bus needs a process_can
static bool honda_pt_race_mirror_kick = false;

static bool honda_pt_race_canfd(void) {
  return (safety_setup.current_safety_param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U;
}

// one slot per raced message
static uint32_t honda_pt_race_slot_idx(uint32_t addr) {
  uint32_t idx;
  if (addr == HONDA_ADDR_ACC_CONTROL) {
    idx = 0U;
  } else if (addr == HONDA_ADDR_ACC_CONTROL_ON) {
    idx = 1U;
  } else if (addr == HONDA_ADDR_ACC_HUD) {
    idx = 2U;
  } else if (addr == HONDA_ADDR_LKAS_HUD) {
    idx = 3U;
  } else if (addr == HONDA_ADDR_RADAR_LEAD) {
    idx = 4U;
  } else {
    idx = HONDA_PT_RACE_MAX_SLOTS;
  }
  return idx;
}

static honda_pt_race_slot_t *honda_pt_race_find(uint32_t addr, uint8_t bus, uint8_t len) {
  honda_pt_race_slot_t *found = NULL;
  const uint32_t idx = honda_pt_race_slot_idx(addr);
  if (idx < HONDA_PT_RACE_MAX_SLOTS) {
    honda_pt_race_slot_t *slot = &honda_pt_race_slots[idx];
    if (slot->active && (slot->addr == addr) && (slot->bus == bus) && (slot->len == len)) {
      found = slot;
    }
  }
  return found;
}

static honda_pt_race_slot_t *honda_pt_race_alloc(uint32_t addr, uint8_t bus, uint8_t len) {
  honda_pt_race_slot_t *slot = honda_pt_race_find(addr, bus, len);
  const uint32_t idx = honda_pt_race_slot_idx(addr);
  if ((slot == NULL) && (idx < HONDA_PT_RACE_MAX_SLOTS)) {
    slot = &honda_pt_race_slots[idx];
    slot->addr = addr;
    slot->bus = bus;
    slot->len = len;
    slot->obs_cnt = 0xFFU;
    slot->pending = false;
    slot->armed = false;
    slot->active = true;
  }
  return slot;
}

static uint8_t honda_pt_honda_checksum(const CANPacket_t *msg) {
  const uint32_t len = GET_LEN(msg);
  unsigned int addr = msg->addr;
  uint8_t checksum = 0U;
  while (addr > 0U) {
    checksum += (uint8_t)(addr & 0xFU);
    addr >>= 4;
  }
  for (uint32_t j = 0U; j < len; j++) {
    const uint8_t byte = msg->data[j];
    checksum += (uint8_t)(byte & 0xFU) + (uint8_t)(byte >> 4U);
    if (j == (len - 1U)) {
      checksum -= (uint8_t)(byte & 0xFU);
    }
  }
  return (uint8_t)((8U - checksum) & 0xFU);
}

// Every raced frame ends the same way: COUNTER in bits 5:4 of the last byte, CHECKSUM in bits 3:0
static uint8_t honda_pt_radar_counter(const CANPacket_t *msg) {
  const uint32_t len = GET_LEN(msg);
  return (uint8_t)((msg->data[len - 1U] >> 4U) & 0x3U);
}

static void honda_pt_race_stamp_counter(CANPacket_t *out, uint8_t next_cnt) {
  const uint32_t idx = GET_LEN(out) - 1U;
  out->data[idx] = (uint8_t)((out->data[idx] & 0xC0U) | (uint8_t)(next_cnt << 4U));
  out->data[idx] |= honda_pt_honda_checksum(out);
}

static uint32_t honda_pt_race_period_us(uint32_t addr) {
  uint32_t period_us;
  if ((addr == HONDA_ADDR_ACC_HUD) || (addr == HONDA_ADDR_LKAS_HUD)) {
    period_us = 100000U;  // 10 Hz
  } else if (addr == HONDA_ADDR_RADAR_LEAD) {
    period_us = 200000U;  // 5 Hz
  } else {
    period_us = 20000U;  // 50 Hz ACC_CONTROL / ACC_CONTROL_ON
  }
  return period_us;
}

// openpilot refreshes each buffer once per period; allow for scheduling jitter before calling it stale
static uint32_t honda_pt_race_stale_us(uint32_t addr) {
  const uint32_t period_us = honda_pt_race_period_us(addr);
  return (2U * period_us) + (period_us / 2U);
}

static bool honda_pt_race_ts_reached(uint32_t now, uint32_t ts) {
  return get_ts_elapsed(now, ts) < 0x80000000U;
}

static bool honda_pt_race_controls_ok(uint32_t addr) {
  bool ok = safety.controls_allowed;
  if (addr == HONDA_ADDR_LKAS_HUD) {
    ok = safety.controls_allowed || safety.controls_allowed_lateral;
  }
  return ok;
}

// Frames on the powertrain bus that both openpilot and the stock radar transmit
static bool honda_pt_race_addr(uint32_t addr, uint8_t len) {
  bool raced;
  if ((addr == HONDA_ADDR_ACC_CONTROL) || (addr == HONDA_ADDR_ACC_CONTROL_ON) || (addr == HONDA_ADDR_ACC_HUD)) {
    raced = (len == 8U);
  } else if (addr == HONDA_ADDR_LKAS_HUD) {
    // on CAN FD the camera owns LKAS_HUD and its copy is blocked from the powertrain bus,
    // so openpilot's is the only one there and is sent as usual
    raced = !honda_pt_race_canfd() && ((len == 5U) || (len == 8U));
  } else if (addr == HONDA_ADDR_RADAR_LEAD) {
    raced = honda_pt_race_canfd() && (len == 8U);
  } else {
    raced = false;
  }
  return raced;
}

bool honda_pt_raced_tx(uint32_t addr, uint8_t bus_number) {
  bool raced = false;
  if (honda_pt_radar_long_race_enabled() && (bus_number == honda_bosch_pt_bus())) {
    raced = (addr == HONDA_ADDR_ACC_CONTROL) || (addr == HONDA_ADDR_ACC_CONTROL_ON) || (addr == HONDA_ADDR_ACC_HUD) ||
            (addr == HONDA_ADDR_RADAR_LEAD) || ((addr == HONDA_ADDR_LKAS_HUD) && !honda_pt_race_canfd());
  }
  if (honda_pt_steer_bypass_enabled() && (bus_number == honda_pt_steer_bypass_bus()) && (addr == 0xE4U)) {
    raced = true;
  }
  return raced;
}

static void honda_pt_race_buffer_slot(honda_pt_race_slot_t *slot, const CANPacket_t *to_push) {
  slot->buf = *to_push;
  slot->ts = microsecond_timer_get();
  slot->pending = true;
}

// Called by the CAN driver with a free TX mailbox on bus_number, ahead of the regular TX queue.
// Returns true with the frame to transmit in *out when a raced frame is due.
bool honda_pt_race_tx_pop(uint8_t bus_number, CANPacket_t *out) {
  bool ret = false;
  if (honda_pt_radar_long_race_enabled()) {
    const uint32_t now = microsecond_timer_get();
    for (uint32_t i = 0U; (i < HONDA_PT_RACE_MAX_SLOTS) && !ret; i++) {
      honda_pt_race_slot_t *slot = &honda_pt_race_slots[i];
      if (slot->active && slot->armed && (slot->bus == bus_number) && honda_pt_race_ts_reached(now, slot->fire_ts)) {
        slot->armed = false;
        if (!slot->pending || (get_ts_elapsed(now, slot->ts) >= honda_pt_race_stale_us(slot->addr))) {
          slot->pending = false;
        } else if (honda_pt_race_ts_reached(now, slot->deadline_ts)) {
          // too close to the next stock frame, skip this cycle
        } else if (honda_pt_race_controls_ok(slot->addr)) {
          *out = slot->buf;
          honda_pt_race_stamp_counter(out, (uint8_t)((slot->race_radar_cnt + 1U) & 0x3U));
          can_set_checksum(out);
          ret = true;
        } else {
          // controls not allowed, the stock frame stands
        }
      }
    }
    if (ret && honda_pt_race_canfd() && (out->addr != HONDA_ADDR_RADAR_LEAD)) {
      // the camera listens to the radar through the panda, give it the same frame
      tx_buffer_overflow += can_push(can_queues[2U], out) ? 0U : 1U;
      honda_pt_race_mirror_kick = true;
    }
  }
  return ret;
}

static void honda_pt_race_service(uint32_t now) {
  if (honda_pt_radar_long_race_enabled()) {
    bool due = false;
    for (uint32_t i = 0U; i < HONDA_PT_RACE_MAX_SLOTS; i++) {
      const honda_pt_race_slot_t *slot = &honda_pt_race_slots[i];
      if (slot->active && slot->armed && honda_pt_race_ts_reached(now, slot->fire_ts)) {
        due = true;
      }
    }
    if (due) {
      process_can(CAN_NUM_FROM_BUS_NUM(honda_bosch_pt_bus()));
    }
    if (honda_pt_race_mirror_kick) {
      honda_pt_race_mirror_kick = false;
      process_can(CAN_NUM_FROM_BUS_NUM(2U));
    }
  }
}

static void honda_pt_radar_long_race_rx(const CANPacket_t *to_push) {
  const uint8_t len = (uint8_t)GET_LEN(to_push);
  if (honda_pt_radar_long_race_enabled() && (to_push->bus == honda_bosch_pt_bus()) &&
      honda_pt_race_addr(to_push->addr, len)) {
    honda_pt_race_slot_t *slot = honda_pt_race_find(to_push->addr, to_push->bus, len);
    if (slot != NULL) {
      const uint32_t now = microsecond_timer_get();
      const uint8_t radar_cnt = honda_pt_radar_counter(to_push);
      if (radar_cnt != slot->obs_cnt) {
        slot->obs_cnt = radar_cnt;
        slot->race_radar_cnt = radar_cnt;
        slot->fire_ts = now + HONDA_PT_RACE_DELAY_US;
        slot->deadline_ts = now + honda_pt_race_period_us(to_push->addr) - HONDA_PT_RACE_GUARD_US;
        slot->armed = slot->pending;
      }
    }
  }
}

static bool honda_pt_race_tx_intercept(const CANPacket_t *to_push, uint8_t bus_number) {
  bool intercept = false;
  if (honda_pt_radar_long_race_enabled()) {
    const bool on_pt = (bus_number == honda_bosch_pt_bus());
    const bool on_cam_mirror = honda_pt_race_canfd() && (bus_number == 2U) && (to_push->addr != HONDA_ADDR_RADAR_LEAD);
    intercept = (on_pt || on_cam_mirror) && honda_pt_race_addr(to_push->addr, (uint8_t)GET_LEN(to_push));
  }
  return intercept;
}

static void honda_pt_steer_bypass_send_pt(uint8_t radar_cnt, uint8_t bus_num) {
  CANPacket_t out = honda_pt_steer_buf;
  uint8_t next_cnt = (uint8_t)((radar_cnt + 1U) & 0x3U);
  out.data[4] = (uint8_t)((out.data[4] & 0xC0U) | (next_cnt << 4U));
  // Recompute 4-bit Honda checksum for 0xE4 (len 5)
  uint8_t sum = 0xEU + 0x4U;
  for (uint32_t j = 0U; j < 5U; j++) {
    uint8_t b = out.data[j];
    sum += (uint8_t)(b & 0xFU) + (uint8_t)(b >> 4U);
  }
  out.data[4] |= (uint8_t)((8U - sum) & 0xFU);
  can_set_checksum(&out);
  tx_buffer_overflow += can_push(can_queues[bus_num], &out) ? 0U : 1U;
  process_can(CAN_NUM_FROM_BUS_NUM(bus_num));
}

static void honda_pt_steer_bypass_rx(const CANPacket_t *to_push) {
  honda_pt_radar_long_race_rx(to_push);
  if (honda_pt_steer_bypass_enabled()) {
    static uint32_t honda_pt_steer_fire_ts = 0U;
    static uint8_t honda_pt_steer_radar_cnt = 0U;
    const bool bus0 = honda_pt_steer_bypass_bus0();
    const uint8_t steer_bus = honda_pt_steer_bypass_bus();
    const uint32_t delay_us = bus0 ? HONDA_PT_STEER_BYPASS_BUS0_DELAY_US :
                                    honda_pt_steer_bypass_delay_us(safety_setup.current_safety_param);
    const bool immediate_param = (safety_setup.current_safety_param & HONDA_PT_STEER_BYPASS_IMMEDIATE_TX_PARAM) != 0U;
    bool immediate = false;
    if (immediate_param) {
      if (honda_pt_radar_long_race_enabled()) {
        // RadarVision on bus 0 still sends on radar RX; classic Bosch keeps the 5 ms delayed echo.
        immediate = bus0;
      } else {
        immediate = !bus0;
      }
    }
    uint32_t now = microsecond_timer_get();
    if ((to_push->bus == steer_bus) && (to_push->addr == 0xE4U) && (GET_LEN(to_push) == 5U)) {
      uint8_t radar_cnt = (to_push->data[4] >> 4U) & 0x3U;
      if (immediate) {
        honda_pt_steer_armed = false;
        if (honda_pt_steer_pending) {
          uint32_t age_us = get_ts_elapsed(now, honda_pt_steer_ts);
          if ((safety.controls_allowed || safety.controls_allowed_lateral) &&
              (age_us < HONDA_PT_STEER_BYPASS_TIMEOUT_US) && (radar_cnt != honda_pt_steer_obs_cnt)) {
            honda_pt_steer_obs_cnt = radar_cnt;
            honda_pt_steer_bypass_send_pt(radar_cnt, steer_bus);
          } else if (age_us >= HONDA_PT_STEER_BYPASS_TIMEOUT_US) {
            honda_pt_steer_pending = false;
          } else {
            // wait for next radar RX (dedupe, controls off, or frame still fresh)
          }
        }
      } else if (honda_pt_steer_pending) {
        honda_pt_steer_radar_cnt = radar_cnt;
        honda_pt_steer_fire_ts = now + delay_us;
        honda_pt_steer_armed = true;
      } else {
        honda_pt_steer_armed = false;
      }
    }
    if (!immediate && honda_pt_steer_armed && (get_ts_elapsed(now, honda_pt_steer_fire_ts) < 0x80000000U)) {
      honda_pt_steer_armed = false;
      uint32_t age_us = get_ts_elapsed(now, honda_pt_steer_ts);
      if (honda_pt_steer_pending && (safety.controls_allowed || safety.controls_allowed_lateral) &&
          (age_us < HONDA_PT_STEER_BYPASS_TIMEOUT_US)) {
        honda_pt_steer_obs_cnt = honda_pt_steer_radar_cnt;
        honda_pt_steer_bypass_send_pt(honda_pt_steer_radar_cnt, steer_bus);
        // Delayed path (Odyssey 5 ms / TLX 8 ms): keep pending so each RAD1 re-arms timed echo.
      } else {
        honda_pt_steer_pending = false;
      }
    }
  }
  honda_pt_race_service(microsecond_timer_get());
}

void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook) {
  bool tx_allowed = skip_tx_hook;
  if (!tx_allowed) {
    mpu_safety_open();
    tx_allowed = safety_tx_hook(to_push) != 0;
    mpu_safety_close();
  }
  if (tx_allowed) {
    bool enqueue_tx = true;
    const uint8_t steer_bypass_bus = honda_pt_steer_bypass_bus();
    if (!skip_tx_hook && honda_pt_steer_bypass_enabled() &&
        (bus_number == steer_bypass_bus) && (to_push->addr == 0xE4U) && (GET_LEN(to_push) == 5U)) {
      ENTER_CRITICAL();
      if ((to_push->data[2] & 0x80U) != 0U) {
        honda_pt_steer_buf = *to_push;
        honda_pt_steer_ts = microsecond_timer_get();
        honda_pt_steer_pending = true;
      } else {
        honda_pt_steer_pending = false;
        honda_pt_steer_armed = false;
        honda_pt_steer_obs_cnt = 0xFFU;
      }
      EXIT_CRITICAL();
      enqueue_tx = false;
    }
    if (!skip_tx_hook && enqueue_tx && honda_pt_race_tx_intercept(to_push, bus_number)) {
      ENTER_CRITICAL();
      honda_pt_race_slot_t *slot = honda_pt_race_alloc(to_push->addr, honda_bosch_pt_bus(), (uint8_t)GET_LEN(to_push));
      if (slot != NULL) {
        honda_pt_race_buffer_slot(slot, to_push);
      }
      EXIT_CRITICAL();
      enqueue_tx = false;
    }
    if (honda_pt_radar_long_race_enabled()) {
      honda_pt_race_service(microsecond_timer_get());
    }
    if (enqueue_tx && (bus_number < PANDA_CAN_CNT)) {
      // add CAN packet to send queue
      tx_buffer_overflow += can_push(can_queues[bus_number], to_push) ? 0U : 1U;
      process_can(CAN_NUM_FROM_BUS_NUM(bus_number));
    }
  } else {
    safety_tx_blocked += 1U;
    to_push->returned = 0U;
    to_push->rejected = 1U;

    // data changed
    can_set_checksum(to_push);
    rx_buffer_overflow += can_push(&can_rx_q, to_push) ? 0U : 1U;
  }
}

bool is_speed_valid(uint32_t speed, const uint32_t *all_speeds, uint8_t len) {
  bool ret = false;
  for (uint8_t i = 0U; i < len; i++) {
    if (all_speeds[i] == speed) {
      ret = true;
    }
  }
  return ret;
}

#endif  // BOARD_DRIVERS_CAN_COMMON_H
