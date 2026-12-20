// Manual RX gate and gain. Release the latch before retuning the Wi-Fi channel.
static void gain(unsigned idx, unsigned gate) {
  static const uint8_t rf[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
  if (idx == 255) {
    wr32(PBUS_CMD, rd32(PBUS_CMD) & ~1u);
    wr32(RX_CTRL, rd32(RX_CTRL) & ~RX_CTRL_STOP);
    Serial.println("G auto");
    return;
  }
  if (idx >= 56 || (gate != 0x184 && gate != 0x1c6 && gate != 0x1fe)) {
    Serial.println("G invalid");
    return;
  }
  wr32(RX_CTRL, rd32(RX_CTRL) | RX_CTRL_STOP);
  wr32(PBUS_CMD, rd32(PBUS_CMD) | 1u);
  bool ok = pbusWrite(2, 1, gate) && pbusWrite(3, 1, rf[idx / 8]) &&
            pbusWrite(3, 2, 6 | ((idx & 7) << 3));
  Serial.printf("G idx=%u gate=%x ok=%u\r\n", idx, gate, ok);
}
