static void dispatch_preload(void) {
  pipe_next = 0;
  pipe_state = PIPE_ARMED;
  sram_arm(0, (uint16_t)pipe_slots << 6, 5, pipe_slots * 2);
}

static uint8_t dispatch_command(uint8_t count, uint8_t base) {
  if (count == 255) {
    if (pipe_state == PIPE_IDLE) return PIPE_INVALID;
    if (!dispatch_total || base != dispatch_tag) return PIPE_INVALID;
    if (pipe_pending()) { pipe_fail(9); return PIPE_ERROR; }
    pipe_state = PIPE_ERROR;
    pipe_cancel();
    if (PIPE_DMA != 0) { pipe_fail(6); return PIPE_ERROR; }
    dispatch_total = 0;
    pipe_state = PIPE_IDLE;
    return PIPE_IDLE;
  }
  if (!count) {
    if (pipe_state == PIPE_IDLE) { dispatch_sent = dispatch_done = 0; return PIPE_IDLE; }
    if (!dispatch_total || base != dispatch_tag) return PIPE_INVALID;
    if (pipe_state != PIPE_DONE) return pipe_state;
    dispatch_total = 0;
    pipe_state = PIPE_IDLE;
    return PIPE_DONE;
  }
  if (pipe_state != PIPE_IDLE || PIPE_DMA != 0 || PIPE_FENCE != base) return PIPE_INVALID;
  scrub_status = app_status = 0;
  dispatch_total = count;
  dispatch_tag = base;
  dispatch_sent = dispatch_done = 0;
  pipe_base = base;
  pipe_count = 32;
  dispatch_preload();
  pipe_start();
  return PIPE_ARMED;
}

/* Bus addresses in the header use the native register byte order.
 * Data words and push contents stay little-endian for pcie_write_chunk. */
static void dispatch_write(uint8_t off, uint16_t data, uint16_t words) {
  uint8_t i;
  REG_PCIE_FMT_TYPE = off == 36 ? 0x40 : 0x60;
  REG_PCIE_BYTE_EN = 15;
  for (i = 0; i < 8; ++i) XDATA_REG8V(0xb218 + i) = PACKET[off+i];
  pcie_write_chunk(PACKET + data, words);
}

/* The OUT mailbox is overwritten on every completion. Save GP_PUT
 * and the doorbell until all packet lengths have been verified.
 * F0 already advances the PCIe address in pcie_write_chunk. */
static __xdata uint8_t publish_words[24];
static uint8_t list_valid(uint16_t size);
static void list_execute(void);
static __xdata uint8_t * __xdata list_data;
static __xdata uint8_t list_trailer[12];

/* The final CE packet carries the whole F7 v2 request. Preserve it in
 * private RAM across refills. Never count those bytes as CE words. */
static uint8_t save_list(uint16_t bytes, uint16_t got) {
  uint8_t i;
  if (got > 1024 || got < bytes + 32 || got - bytes > sizeof(postlude)) return 0;
  got -= bytes;
  for (i = 0; i < got; ++i) postlude[i] = PACKET[bytes+i];
  list_data = postlude;
  return postlude[1] == 2 && list_valid(got);
}

static void dispatch_packet(void) {
  uint8_t i;
  uint16_t left, bytes;
  uint16_t got = ((uint16_t)REG_USB_BULK_OUT_BC_H << 8) | REG_USB_BULK_OUT_BC_L;
  if (pipe_next > 3 || dispatch_sent != dispatch_done ||
      dispatch_sent >= dispatch_total || PIPE_DMA != 0 || PIPE_FENCE != pipe_base)
    { pipe_fail(3); return; }
  if (!pipe_next) {
    if (got < 64 || PACKET[60] != 0x53 || PACKET[62] != pipe_base)
      { pipe_fail(3); return; }
    /* Versions 3 through 5 carry one upload. Only complete 26-word copy
     * commands are accepted. Version 2 retains its group ordinal. */
    if ((PACKET[61] >= 3 && PACKET[61] <= 5) && dispatch_total == 1 &&
        PACKET[63] >= 4 && PACKET[63] <= 32) {
      dispatch_bulk = PACKET[61] - 3;
      pipe_count = PACKET[63];
    } else if (PACKET[61] != 2 || PACKET[63] != dispatch_done)
      { pipe_fail(3); return; }
  }
  left = 64 + (uint16_t)pipe_count * 104 - ((uint16_t)pipe_next << 10);
  bytes = left > 1024 ? 1024 : left;
  if (dispatch_bulk == 2 && left <= 1024) {
    if (!save_list(bytes, got)) { pipe_fail(10); return; }
  } else if (got != bytes) { pipe_fail(3); return; }
  if (!pipe_next) {
    for (i = 0; i < 12; ++i) release_word[i] = PACKET[48+i];
    for (i = 0; i < 24; ++i) publish_words[i] = PACKET[24+i];
    dispatch_write(0, 8, 2);
    dispatch_write(16, 64, (bytes - 64) >> 2);
  } else {
    pcie_write_chunk(PACKET, bytes >> 2);
  }
  if (left > 1024) {
    ++pipe_next;
    REG_USB_EP_CFG2 = USB_EP_CFG2_ARM_OUT;
    return;
  }
  for (i = 0; i < 24; ++i) PACKET[24+i] = publish_words[i];
  if (dispatch_bulk == 2) scrub_status = 1;
  dispatch_write(24, 32, 1);
  dispatch_write(36, 44, 1);
  ++dispatch_sent;
  release_reads = 0;
  pipe_next = 2;
  pipe_state = PIPE_WAIT;
}

static void dispatch_read(void) {
  uint8_t i;
  REG_PCIE_FMT_TYPE = 0x20;
  REG_PCIE_BYTE_EN = 15;
  for (i = 0; i < 8; ++i) XDATA_REG8V(0xb218 + i) = release_word[i];
  REG_PCIE_STATUS = PCIE_STATUS_ERROR | PCIE_STATUS_COMPLETE | PCIE_STATUS_KICK;
  REG_PCIE_TRIGGER = PCIE_TRIGGER_EXEC;
  pipe_state = PIPE_RELEASE;
}

#define REPLY ((volatile __xdata uint8_t *)USB_SCSI_BUF_BASE)
static void arm_reply(uint8_t bytes) {
  REG_USB_BULK_IN_LEN_H = 0;
  REG_USB_BULK_IN_LEN_L = bytes;
  pipe_state = PIPE_REPLY;
  REG_USB_EP_CFG2 = USB_EP_CFG2_ARM_IN;
}

/* Use the F0 IN mailbox only after SRAM DMA and the release read.
 * The host may have posted its IN while the last OUT was in flight. */
static void dispatch_reply(uint8_t fence) {
  uint8_t i;
  volatile __xdata uint8_t *reply = REPLY;
  reply[0] = 0x53;
  reply[1] = dispatch_bulk + 3;
  reply[2] = pipe_base;
  reply[3] = pipe_count;
  reply[4] = PIPE_DONE;
  reply[5] = dispatch_sent;
  reply[6] = dispatch_done;
  reply[7] = fence;
  for (i = 8; i < 12; ++i) reply[i] = release_word[i];
  for (; i < 16; ++i) reply[i] = 0;
  if (dispatch_bulk == 2) {
    /* The complete CE release and fence have been observed. From this
     * point the application list must never be replayed, even if EP1 fails. */
    scrub_status = PIPE_DONE;
    app_status = 1;
    list_execute();
  } else arm_reply(16);
}

static void dispatch_retire(void) {
  dispatch_bulk = dispatch_total = list_live = 0;
  pipe_state = PIPE_IDLE;
}

static void list_sample(void);

/* One poll per tick. No spin on an absent GPU. */
static void dispatch_release(void) {
  uint8_t status = REG_PCIE_STATUS;
  uint8_t fence;
  if (!(status & 3)) return;
  if ((status & PCIE_STATUS_ERROR) || (REG_PCIE_CPL_HDR_HI & PCIE_CPL_STATUS_MASK)) {
    pipe_fail(4);
    return;
  }
  if (list_live == 2 || (dispatch_total && app_status)) { list_sample(); return; }
  if (REG_PCIE_DATA_3 != release_word[8] || REG_PCIE_DATA_2 != release_word[9] ||
      REG_PCIE_DATA_1 != release_word[10] || REG_PCIE_DATA_0 != release_word[11]) {
    /* Bound repeated reads if the host vanishes after the final OUT. */
    if (++release_reads == 0) { pipe_fail(5); return; }
    dispatch_read();
    return;
  }
  fence = PIPE_FENCE;
  if (dispatch_bulk == 2 && fence != PIPE_FENCE) { pipe_fail(2); return; }
  if ((uint8_t)(fence - pipe_base) != pipe_count - 1) { pipe_fail(2); return; }
  if (dispatch_bulk && (PIPE_DMA || dma_dwords)) { pipe_fail(1); return; }
  ++dispatch_done;
  if (dispatch_bulk) dispatch_reply(fence);
  else if (dispatch_done == dispatch_total) pipe_state = PIPE_DONE;
  else {
    pipe_base += pipe_count - 1;
    dispatch_preload();
  }
}
