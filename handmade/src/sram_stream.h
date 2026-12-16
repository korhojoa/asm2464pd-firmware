/* Bounded geometry for NVDriver. Only slots [5,25) belong to this stream.
 * Called from INT0 or with interrupts masked. No wait loops in the ISR. */
#define PIPE_IDLE 0
#define PIPE_WAIT 1
#define PIPE_ARMED 2
#define PIPE_BUSY 3
#define PIPE_DONE 4
#define PIPE_ERROR 5
#define PIPE_INVALID 6

static volatile uint8_t pipe_state;
static uint8_t pipe_base, pipe_next, pipe_count;
/* F5. Each group consists of a two-half preload, one 3392-byte
 * submission and 30 refills. Keep all GPU words host-generated. */
#define PIPE_PACKET 7
#define PIPE_RELEASE 8
#define PIPE_LIST 9
#define PIPE_REPLY 10
static __xdata uint8_t list_live;
#define PACKET ((__xdata uint8_t *)0x7000)
static __xdata uint8_t dispatch_tag, dispatch_sent;
static uint8_t dispatch_total, dispatch_done;
static uint16_t release_reads;
static __xdata uint8_t release_word[12];
static __xdata uint8_t sample_base[4];
/* Last v5 publication status, retained through cancellation for F6. */
static __xdata uint8_t scrub_status, app_status;
static __xdata uint8_t postlude[240];

static uint8_t pipe_divider;
static __xdata uint8_t pipe_slots, pipe_upper;
static __xdata uint16_t pipe_sectors;
static __xdata uint8_t fault[8], sampled, stalled_release;
static __xdata uint8_t last_state, last_next, last_done;
static __xdata uint32_t samples[5];

static void pipe_init(void) {
  uint8_t i;
  for (i = 0; i < 8; ++i) fault[i] = 0;
  for (i = 0; i < 5; ++i) samples[i] = 0;
  list_live = dispatch_sent = dispatch_tag = dispatch_bulk = 0;
  sampled = stalled_release = 0;
  scrub_status = app_status = 0;
  pipe_slots = 10;
}

/* Index 5352 preserves the original 10-slot protocol. The new form
 * carries both settings atomically on each start. */
static uint8_t pipe_layout(uint8_t n) {
  uint8_t idx = REG_USB_SETUP_WIDX_H;
  uint8_t slots = idx & 15;
  if (idx == 0x53) slots = 10;
  else if ((idx & 0xe0) != 0x60 || slots < 6 || slots > 10) return 0;
  if (pipe_state != PIPE_IDLE) return slots == pipe_slots;
  if (n && n != 255) {
    pipe_slots = slots;
    pipe_upper = slots + 5;
    pipe_sectors = (uint16_t)slots << 5;
    sampled = idx != 0x53 && (idx & 16);
  }
  return 1;
}

/* F6 byte 2 reports F4, F5, sampling, watchdog, slot layout and F7.
 * Byte 18 reports the later request forms: F5 groups (1), F5 version 3
 * short uploads (2), version 4 bulk replies (4), the F7 sample at index
 * 5353 (8) and the version 5 list after the release (16). */
#define PIPE_FEATURES 0x1f
static void pipe_snapshot(void) {
  uint8_t i;
  DESC_BUF[0] = 0x53; DESC_BUF[1] = 3; DESC_BUF[2] = 63;
  DESC_BUF[3] = 6; DESC_BUF[4] = 10; DESC_BUF[5] = pipe_slots;
  DESC_BUF[6] = pipe_state; DESC_BUF[7] = sampled;
  for (i = 0; i < 8; ++i) DESC_BUF[8+i] = fault[i];
  DESC_BUF[16] = scrub_status; DESC_BUF[17] = app_status;
  DESC_BUF[18] = PIPE_FEATURES; DESC_BUF[19] = 0;
  for (i = 0; i < 20; ++i) DESC_BUF[20+i] = ((__xdata uint8_t *)samples)[i];
}

static void pipe_fail(uint8_t reason) {
  if (!fault[0]) {
    fault[0] = reason; fault[1] = pipe_state;
    fault[2] = dispatch_total ? dispatch_done : 0; fault[3] = pipe_next;
    fault[4] = PIPE_DMA; fault[5] = PIPE_FENCE;
    fault[6] = REG_PCIE_STATUS; fault[7] = pipe_base;
  }
  if (pipe_state == PIPE_RELEASE) stalled_release = 1;
  if (pipe_state == PIPE_REPLY) REG_USB_EP_CFG2 = USB_EP_CFG2_CLEAR_IN;
  pipe_state = PIPE_ERROR;
}

static uint8_t pipe_pending(void) {
  if ((pipe_state == PIPE_RELEASE || stalled_release) && !(REG_PCIE_STATUS & 3)) return 1;
  stalled_release = 0;
  return 0;
}

static void pipe_reset(void) {
  pipe_fail(8);
  if (pipe_pending()) return;
  pipe_cancel();
  if (!PIPE_DMA) {
    list_live = dispatch_total = 0;
    pipe_state = PIPE_IDLE;
  }
}

static void pipe_start(void) {
  last_state = pipe_state;
  last_next = pipe_next;
  last_done = dispatch_done;
  timer_start(250);
}

/* Timer0 is shared with slot power sequencing, excluded while active.
 * Never rearm a stalled stream or acknowledge unretired PCIe reads. */
#define PIPE_ACTIVE() ((pipe_state >= PIPE_WAIT && pipe_state <= PIPE_BUSY) || pipe_state >= PIPE_PACKET)
static void pipe_monitor(void) {
  if (sampled) {
    uint8_t i = pipe_state;
    if (i >= PIPE_WAIT && i <= PIPE_BUSY) ++samples[i-1];
    else if (i == PIPE_PACKET || i == PIPE_RELEASE) ++samples[i-4];
  }
  if (REG_TIMER0_CSR & TIMER_CSR_EXPIRED) {
    if (last_state == pipe_state && last_next == pipe_next && last_done == dispatch_done)
      pipe_fail(7);
    else pipe_start();
  }
}

#include "sram_dispatch.h"
#include "sram_list.h"

static void pipe_tick(void) {
  uint8_t delta;
  uint8_t dma;
  if (!--pipe_divider && PIPE_ACTIVE()) pipe_monitor();
  dma = PIPE_DMA;
  if (pipe_state == PIPE_BUSY) {
    if (dma == 2) return;
    if (dma != 0) { pipe_fail(1); return; }
    if (dispatch_total && !pipe_next) {
      pipe_state = PIPE_PACKET;
      REG_USB_EP_CFG2 = USB_EP_CFG2_ARM_OUT;
      return;
    }
    if (++pipe_next == pipe_count) {
      if (dispatch_total) dispatch_read();
      else pipe_state = PIPE_DONE;
      return;
    }
    pipe_state = PIPE_WAIT;
  } else if (pipe_state != PIPE_WAIT) {
    if (pipe_state == PIPE_ARMED) {
      if (dma == 2) pipe_state = PIPE_BUSY;
      else if (dma != 0) pipe_fail(1);
    } else if (pipe_state == PIPE_RELEASE) dispatch_release();
    return;
  } else if (dma != 0) { pipe_fail(1); return; }
  delta = (uint8_t)(PIPE_FENCE - pipe_base);
  /* Do not act on a changing counter. The watchdog still bounds the wait. */
  if (delta != (uint8_t)(PIPE_FENCE - pipe_base)) return;
  if (delta > pipe_next) { pipe_fail(2); return; }
  if (delta < pipe_next - 1) return;
  pipe_state = PIPE_ARMED;
  sram_arm(0, pipe_sectors, (pipe_next & 1) ? pipe_upper : 5, pipe_slots);
}

/* IN F4, index 5352, length 4. Low byte is total count, high byte
 * is initial fence. Zero polls, FF cancels after host URB retirement. */
static uint8_t pipe_command(uint8_t count, uint8_t base) {
  if (dispatch_total) return PIPE_INVALID;
  if (count == 255) {
    if (pipe_state != PIPE_IDLE) {
      pipe_state = PIPE_ERROR;
      pipe_cancel();
      if (PIPE_DMA != 0) { pipe_fail(6); return PIPE_ERROR; }
      pipe_state = PIPE_IDLE;
    }
    return PIPE_IDLE;
  }
  if (count == 0) {
    if (pipe_state == PIPE_IDLE) return PIPE_IDLE;
    if (pipe_state == PIPE_DONE && base == pipe_base) {
      pipe_state = PIPE_IDLE;
      return PIPE_DONE;
    }
    return base == pipe_base ? pipe_state : PIPE_INVALID;
  }
  if (count < 3 || count > 32 || pipe_state != PIPE_IDLE || PIPE_DMA != 0)
    return PIPE_INVALID;
  pipe_base = base;
  pipe_next = 2;
  pipe_count = count;
  pipe_state = PIPE_WAIT;
  pipe_start();
  return PIPE_WAIT;
}
