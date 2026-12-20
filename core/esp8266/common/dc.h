static uint16_t *samples;
static unsigned pending;
// libphy set_txdc_pbus supplies signed I/Q bytes via PBUS selectors 0 and 1, bank 2.
static inline __attribute__((always_inline)) bool dcWrite(unsigned sel, int value) {
  unsigned cmd = (2u << 14) | ((value & 511) << 5) | (sel << 2) | 1;
  wr32(PBUS_CMD, cmd | 2);
  unsigned i = 0;
  while ((rd32(PBUS_STAT) >> 31) && i < 40)
    ++i;
  wr32(PBUS_CMD, cmd);
  return i < 40;
}
static unsigned IRAM_ATTR __attribute__((noinline)) dcStream(unsigned n, unsigned cycles,
                                                             unsigned period, bool packed) {
  unsigned late = 0, t = tick() + 3200;
  for (unsigned j = 0; j < cycles; j++) {
    for (unsigned i = 0; i < n; i++) {
      unsigned v = packed ? samples[i] : capBuffer[i];
      while ((int32_t)(tick() - t) < 0) {
      }
      if (!dcWrite(0, packed ? (v & 255) : v) || !dcWrite(1, v >> (packed ? 8 : 10)))
        return 0xffffffffu;
      t += period;
      late += (int32_t)(tick() - t) > 0;
    }
  }
  dcWrite(0, 0);
  dcWrite(1, 0);
  return late;
}
