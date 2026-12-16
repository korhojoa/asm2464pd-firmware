/* F7 posts an ordered list of memory writes. The GPU command format
 * is opaque. F2 IN may already be armed for the GPU completion queue.
 * Only the optional sampled list (index 5353) owns both endpoints. */
static uint8_t list_command(uint8_t count, uint8_t tag) {
  uint8_t version = REG_USB_SETUP_WIDX_L == 0x53 ? 2 : 1;
  if (count && count != 255) {
    if (count > 16 || pipe_state != PIPE_IDLE || (version == 2 && PIPE_DMA))
      return PIPE_INVALID;
    pipe_count = count;
    pipe_base = tag;
    pipe_next = 0;
    list_live = version;
    pipe_state = PIPE_LIST;
    pipe_start();
    REG_USB_EP_CFG2 = USB_EP_CFG2_ARM_OUT;
    return PIPE_LIST;
  }
  if (list_live != version || tag != pipe_base) return PIPE_INVALID;
  if (count == 255) {
    if (version == 2) {
      if (pipe_pending()) { pipe_fail(9); return PIPE_ERROR; }
      if (PIPE_DMA) { pipe_fail(6); return PIPE_ERROR; }
      REG_USB_EP_CFG2 = USB_EP_CFG2_CLEAR_IN;
      dispatch_bulk = 0;
    }
    REG_USB_EP_CFG2 = USB_EP_CFG2_CLEAR_OUT;
    list_live = 0;
    pipe_state = PIPE_IDLE;
    return PIPE_IDLE;
  }
  if (pipe_state != PIPE_DONE) return pipe_state;
  list_live = 0;
  pipe_state = PIPE_IDLE;
  return PIPE_DONE;
}

static uint16_t list_words(uint8_t off) {
  return list_data[off+8] | ((uint16_t)list_data[off+9] << 8);
}

/* Check the entire descriptor table before issuing the first write.
 * Each span must fit a single low address dword without wrapping. */
static uint8_t list_valid(uint16_t size) {
  __xdata uint8_t count = list_data[3];
  __xdata uint8_t end = 4 + 12 * count;
  __xdata uint8_t off;
  if (!count || count > 16 || size > 1024 || size < end || list_data[0] != 0x53 || list_data[2] != pipe_base) return 0;
  if (list_data[1] == 2) {
    /* A mapped BAR1 read address and opaque four-byte cookie. The host
     * verifies the aperture. No wrap into another high address dword. */
    if (PIPE_DMA || size < (uint16_t)end + 12) return 0;
    size -= 12;
    for (off = 0; off < 12; ++off) list_trailer[off] = list_data[size + off];
    if (!(list_trailer[4] | list_trailer[5] | list_trailer[6] | list_trailer[7]) ||
        (list_trailer[3] & 3) ||
        (list_trailer[0] == 255 && list_trailer[1] == 255 &&
         list_trailer[2] == 255 && list_trailer[3] > 0xf0)) return 0;
  }
  size -= end;
  for (off = 4; off < end; off += 12) {
    __xdata uint16_t words = list_words(off);
    uint8_t high = list_data[off+4] | list_data[off+5] | list_data[off+6] | list_data[off+7];
    if (!words || words > (size >> 2) || (list_data[off+3] & 3) || list_data[off+11] ||
        list_data[off+10] != (high ? 0x60 : 0x40)) return 0;
    if (list_data[off] == 255 && list_data[off+1] == 255) {
      __xdata uint16_t low = ((uint16_t)list_data[off+2] << 8) | list_data[off+3];
      if ((uint16_t)(low + 4*(words-1)) < low) return 0;
    }
    size -= words * 4;
  }
  return size == 0;
}

/* The existing nonblocking PCIe reader retires one word per tick.
 * A mismatch means the host must sample afresh without posting again.
 * Neither an equal pair nor a changed pair proves any GPU operation done. */
static void list_sample(void) {
  uint8_t i;
  __xdata uint8_t start = dispatch_total ? 16 : 0;
  uint8_t at = start + 8 + ((pipe_next & 3) << 2);
  if (PIPE_DMA || dma_dwords) { pipe_fail(1); return; }
  for (i = 0; i < 4; ++i) {
    uint8_t b = XDATA_REG8V(0xb223 - i);
    if (pipe_next < 4) REPLY[at+i] = b;
    else if (REPLY[at+i] != b) REPLY[start+1] = 0x82;
  }
  if (++pipe_next == 8) {
    if (dispatch_total) {
      if (PIPE_FENCE != REPLY[7]) { pipe_fail(2); return; }
      app_status = PIPE_DONE;
      REPLY[12] = PIPE_DONE;
    } else dispatch_bulk = 1;
    arm_reply(start + 24);
    return;
  }
  if (pipe_next == 4) {
    for (i = 0; i < 4; ++i) release_word[i] = sample_base[i];
  } else {
    release_word[3] += 4;
    if (!release_word[3] && !++release_word[2] && !++release_word[1])
      ++release_word[0];
  }
  dispatch_read();
}

/* Keep F5 count, tag and sent/done independent of the embedded list.
 * As with F7, publication means ordered PCIe writes followed by the
 * completed observation, never proof that the GPU ran the application. */
static void list_execute(void) {
  uint8_t i, off;
  __xdata uint8_t count = list_data[3];
  __xdata uint16_t at = 4 + 12 * count;
  __xdata uint8_t start = dispatch_total ? 16 : 0;
  pipe_next = 0;
  for (off = 4; pipe_next < count; off += 12) {
    __xdata uint16_t words = list_words(off);
    REG_PCIE_FMT_TYPE = list_data[off+10];
    REG_PCIE_BYTE_EN = 15;
    for (i = 0; i < 8; ++i) XDATA_REG8V(0xb218 + i) = list_data[off+i];
    pcie_write_chunk(list_data + at, words);
    at += words * 4;
    ++pipe_next;
  }
  if (list_data[1] == 2) {
    REPLY[start] = 0x53;
    REPLY[start+1] = 2;
    REPLY[start+2] = pipe_base;
    REPLY[start+3] = count;
    for (off = 0; off < 8; ++off) release_word[off] = list_trailer[off];
    for (off = 0; off < 4; ++off) {
      REPLY[start+4+off] = list_trailer[8+off];
      sample_base[off] = release_word[off];
    }
    pipe_next = 0;
    dispatch_read();
  } else pipe_state = PIPE_DONE;
}

static void list_packet(void) {
  uint16_t size = ((uint16_t)REG_USB_BULK_OUT_BC_H << 8) | REG_USB_BULK_OUT_BC_L;
  list_data = PACKET;
  if (PACKET[1] != list_live || PACKET[3] != pipe_count || !list_valid(size)) {
    pipe_fail(10);
    return;
  }
  list_execute();
}
