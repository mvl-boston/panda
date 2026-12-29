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
    delay_us = 0U;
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
  uint8_t last_wire_cnt;
  uint32_t last_fire_us;
  uint32_t last_arm_us;
} honda_pt_race_slot_t;

#define HONDA_PT_RACE_SELF_ECHO_SUPPRESS_US 3000U

static honda_pt_race_slot_t honda_pt_race_slots[HONDA_PT_RACE_MAX_SLOTS];

static honda_pt_race_slot_t *honda_pt_race_find(uint32_t addr, uint8_t bus, uint8_t len) {
  honda_pt_race_slot_t *found = NULL;
  for (uint32_t i = 0U; i < HONDA_PT_RACE_MAX_SLOTS; i++) {
    honda_pt_race_slot_t *slot = &honda_pt_race_slots[i];
    if (slot->active && (slot->addr == addr) && (slot->bus == bus) && (slot->len == len)) {
      found = slot;
    }
  }
  return found;
}

static honda_pt_race_slot_t *honda_pt_race_alloc(uint32_t addr, uint8_t bus, uint8_t len) {
  honda_pt_race_slot_t *slot = honda_pt_race_find(addr, bus, len);
  if (slot == NULL) {
    for (uint32_t i = 0U; i < HONDA_PT_RACE_MAX_SLOTS; i++) {
      if (!honda_pt_race_slots[i].active) {
        slot = &honda_pt_race_slots[i];
        slot->addr = addr;
        slot->bus = bus;
        slot->len = len;
        slot->obs_cnt = 0xFFU;
        slot->last_wire_cnt = 0xFFU;
        slot->last_fire_us = 0U;
        slot->last_arm_us = 0U;
        slot->active = true;
        break;
      }
    }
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

static uint8_t honda_pt_radar_counter(const CANPacket_t *msg) {
  const uint32_t len = GET_LEN(msg);
  const uint32_t addr = msg->addr;
  uint8_t cnt = 0U;
  if ((addr == 0xE4U) && (len == 5U)) {
    cnt = (uint8_t)((msg->data[4] >> 4U) & 0x3U);
  } else if (len == 5U) {
    cnt = (uint8_t)((msg->data[4] >> 5U) & 0x3U);
  } else {
    cnt = (uint8_t)((msg->data[len - 1U] >> 5U) & 0x3U);
  }
  return cnt;
}

static void honda_pt_race_stamp_counter(CANPacket_t *out, uint8_t len, uint32_t addr, uint8_t next_cnt) {
  if ((addr == 0xE4U) && (len == 5U)) {
    out->data[4] = (uint8_t)((out->data[4] & 0xC0U) | (next_cnt << 4U));
  } else {
    const uint8_t idx = (len == 5U) ? 4U : (uint8_t)(len - 1U);
    out->data[idx] = (uint8_t)((out->data[idx] & 0x9FU) | (next_cnt << 5U));
    out->data[idx] = (uint8_t)((out->data[idx] & 0xF0U) | honda_pt_honda_checksum(out));
  }
}

static uint32_t honda_pt_race_lead_delay_us(uint32_t addr) {
  uint32_t delay_us = HONDA_PT_STEER_BYPASS_DELAY_US;
  if (addr == HONDA_ADDR_ACC_CONTROL) {
    delay_us = 15000U;  // 50 Hz ACC -> ~5 ms before stock's next frame
  } else if ((addr == HONDA_ADDR_ACC_HUD) || (addr == HONDA_ADDR_LKAS_HUD)) {
    delay_us = 95000U;  // 10 Hz HUD -> ~5 ms before stock's next frame
  } else if (addr == HONDA_ADDR_RADAR_LEAD) {
    delay_us = 195000U;  // 5 Hz CAN FD RADAR_LEAD
  } else {
    delay_us = HONDA_PT_STEER_BYPASS_DELAY_US;
  }
  return delay_us;
}

static bool honda_pt_race_controls_ok(uint32_t addr) {
  bool ok = safety.controls_allowed;
  if (addr == HONDA_ADDR_LKAS_HUD) {
    ok = safety.controls_allowed || safety.controls_allowed_lateral;
  }
  return ok;
}

static void honda_pt_race_buffer_slot(honda_pt_race_slot_t *slot, const CANPacket_t *to_push) {
  const bool keep_armed = slot->armed;
  const uint32_t fire_ts_keep = slot->fire_ts;
  const uint8_t race_cnt_keep = slot->race_radar_cnt;
  slot->buf = *to_push;
  slot->ts = microsecond_timer_get();
  slot->pending = true;
  if (keep_armed) {
    slot->armed = true;
    slot->fire_ts = fire_ts_keep;
    slot->race_radar_cnt = race_cnt_keep;
  }
}

static void honda_pt_race_send_slot(honda_pt_race_slot_t *slot, uint8_t radar_cnt) {
  CANPacket_t out = slot->buf;
  const uint8_t next_cnt = (uint8_t)((radar_cnt + 1U) & 0x3U);
  honda_pt_race_stamp_counter(&out, slot->len, slot->addr, next_cnt);
  can_set_checksum(&out);
  tx_buffer_overflow += can_push(can_queues[slot->bus], &out) ? 0U : 1U;
  process_can(CAN_NUM_FROM_BUS_NUM(slot->bus));
  if (((safety_setup.current_safety_param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U) &&
      ((slot->addr == HONDA_ADDR_ACC_CONTROL) || (slot->addr == HONDA_ADDR_ACC_HUD) ||
       (slot->addr == HONDA_ADDR_LKAS_HUD))) {
    tx_buffer_overflow += can_push(can_queues[2U], &out) ? 0U : 1U;
    process_can(CAN_NUM_FROM_BUS_NUM(2U));
  }
  slot->last_wire_cnt = next_cnt;
  slot->last_fire_us = microsecond_timer_get();
}

static void honda_pt_race_service(uint32_t now) {
  if (honda_pt_radar_long_race_enabled()) {
    for (uint32_t i = 0U; i < HONDA_PT_RACE_MAX_SLOTS; i++) {
      honda_pt_race_slot_t *slot = &honda_pt_race_slots[i];
      if (slot->active && slot->pending && slot->armed) {
        if (get_ts_elapsed(now, slot->fire_ts) < 0x80000000U) {
          const uint32_t age_us = get_ts_elapsed(now, slot->ts);
          if ((age_us < HONDA_PT_STEER_BYPASS_TIMEOUT_US) && honda_pt_race_controls_ok(slot->addr)) {
            honda_pt_race_send_slot(slot, slot->race_radar_cnt);
          } else if (age_us >= HONDA_PT_STEER_BYPASS_TIMEOUT_US) {
            slot->pending = false;
          } else {
            // controls not allowed yet
          }
          slot->armed = false;
        }
      }
    }
  }
}

static uint32_t honda_pt_race_min_arm_us(uint32_t addr) {
  uint32_t min_us = 18000U;
  if (addr == HONDA_ADDR_ACC_CONTROL) {
    min_us = 18000U;  // 50 Hz ACC on classic PT (dual stock copies share the counter)
  } else if (addr == HONDA_ADDR_ACC_HUD) {
    min_us = 90000U;  // 10 Hz HUD
  } else {
    min_us = 18000U;
  }
  return min_us;
}

static bool honda_pt_race_should_arm(const honda_pt_race_slot_t *slot, uint32_t addr, uint8_t radar_cnt, uint32_t now) {
  bool arm = false;
  const bool canfd = ((safety_setup.current_safety_param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U);
  if (!canfd && ((addr == HONDA_ADDR_ACC_CONTROL) || (addr == HONDA_ADDR_ACC_HUD))) {
  // Classic Bosch: ACC_CONTROL exists only on PT; multiple RX copies share a counter and
  // obs_cnt dedupe halves the race (~40 ms TX). Rate-limit arms to one per stock period.
    if (slot->last_arm_us == 0U) {
      arm = true;
    } else {
      arm = (get_ts_elapsed(now, slot->last_arm_us) >= honda_pt_race_min_arm_us(addr));
    }
  } else if (radar_cnt != slot->obs_cnt) {
    arm = true;
  } else {
    arm = false;
  }
  return arm;
}

static bool honda_pt_race_rx_match(const CANPacket_t *to_push) {
  bool match = false;
  if (!honda_pt_radar_long_race_enabled()) {
    match = false;
  } else {
    const uint8_t pt_bus = honda_bosch_pt_bus();
    const uint8_t len = (uint8_t)GET_LEN(to_push);
    if ((to_push->bus == pt_bus) && (len == 8U) &&
        ((to_push->addr == HONDA_ADDR_ACC_CONTROL) || (to_push->addr == HONDA_ADDR_ACC_HUD))) {
      match = true;
    } else if ((to_push->bus == pt_bus) && (to_push->addr == HONDA_ADDR_LKAS_HUD) &&
               ((len == 5U) || (len == 8U))) {
      match = true;
    } else if ((to_push->bus == 0U) && (to_push->addr == HONDA_ADDR_RADAR_LEAD) && (len == 8U) &&
               ((safety_setup.current_safety_param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U)) {
      match = true;
    } else {
      match = false;
    }
  }
  return match;
}

static void honda_pt_radar_long_race_rx(const CANPacket_t *to_push) {
  const uint32_t now = microsecond_timer_get();
  if (honda_pt_race_rx_match(to_push)) {
    honda_pt_race_slot_t *slot = honda_pt_race_find(to_push->addr, to_push->bus, (uint8_t)GET_LEN(to_push));
    if (slot != NULL) {
      const uint8_t radar_cnt = honda_pt_radar_counter(to_push);
      const bool self_echo = (slot->last_fire_us != 0U) &&
                             (get_ts_elapsed(now, slot->last_fire_us) < HONDA_PT_RACE_SELF_ECHO_SUPPRESS_US) &&
                             (radar_cnt == slot->last_wire_cnt);
      if ((!self_echo) && slot->pending) {
        const uint32_t age_us = get_ts_elapsed(now, slot->ts);
        if (honda_pt_race_controls_ok(to_push->addr) && (age_us < HONDA_PT_STEER_BYPASS_TIMEOUT_US) &&
            honda_pt_race_should_arm(slot, to_push->addr, radar_cnt, now)) {
          slot->obs_cnt = radar_cnt;
          slot->race_radar_cnt = radar_cnt;
          slot->last_arm_us = now;
          slot->fire_ts = now + honda_pt_race_lead_delay_us(to_push->addr);
          slot->armed = true;
        } else if (age_us >= HONDA_PT_STEER_BYPASS_TIMEOUT_US) {
          slot->pending = false;
          slot->armed = false;
        } else {
          // wait for next radar RX (dedupe or controls off)
        }
      }
    }
  }
}

static bool honda_pt_race_tx_intercept(const CANPacket_t *to_push, uint8_t bus_number) {
  bool intercept = false;
  if (honda_pt_radar_long_race_enabled()) {
    const uint8_t pt_bus = honda_bosch_pt_bus();
    const bool canfd = ((safety_setup.current_safety_param & HONDA_PT_SAFETY_FLAG_BOSCH_CANFD) != 0U);
    const uint8_t len = (uint8_t)GET_LEN(to_push);
    const bool on_pt = (bus_number == pt_bus);
    const bool on_cam_mirror = canfd && (bus_number == 2U);
    if ((on_pt || on_cam_mirror) && (len == 8U) &&
        ((to_push->addr == HONDA_ADDR_ACC_CONTROL) || (to_push->addr == HONDA_ADDR_ACC_HUD))) {
      intercept = true;
    } else if ((on_pt || on_cam_mirror) && (to_push->addr == HONDA_ADDR_LKAS_HUD) &&
               ((len == 5U) || (len == 8U))) {
      intercept = true;
    } else if ((bus_number == 0U) && (to_push->addr == HONDA_ADDR_RADAR_LEAD) && (len == 8U) && canfd) {
      intercept = true;
    } else {
      intercept = false;
    }
  }
  return intercept;
}

static uint8_t honda_pt_race_slot_bus(uint8_t bus_number) {
  uint8_t bus = bus_number;
  const uint8_t pt_bus = honda_bosch_pt_bus();
  if ((bus_number == pt_bus) || (bus_number == 2U)) {
    bus = pt_bus;
  }
  return bus;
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
    bool immediate = immediate_param && (!bus0 || honda_pt_radar_long_race_enabled());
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
        CANPacket_t out = honda_pt_steer_buf;
        uint8_t next_cnt = (uint8_t)((honda_pt_steer_radar_cnt + 1U) & 0x3U);
        out.data[4] = (uint8_t)(next_cnt << 4U);
        // Recompute 4-bit Honda checksum for 0xE4 (len 5)
        uint8_t sum = 0xEU + 0x4U;
        for (uint32_t j = 0U; j < 5U; j++) {
          uint8_t b = out.data[j];
          sum += (uint8_t)(b & 0xFU) + (uint8_t)(b >> 4U);
        }
        out.data[4] |= (uint8_t)((8U - sum) & 0xFU);
        can_set_checksum(&out);
        tx_buffer_overflow += can_push(can_queues[steer_bus], &out) ? 0U : 1U;
        process_can(CAN_NUM_FROM_BUS_NUM(steer_bus));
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
      const uint8_t slot_bus = honda_pt_race_slot_bus(bus_number);
      honda_pt_race_slot_t *slot = honda_pt_race_alloc(to_push->addr, slot_bus, (uint8_t)GET_LEN(to_push));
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
