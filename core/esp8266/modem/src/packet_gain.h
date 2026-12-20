#pragma once
#include "gain_control.h"

#include "../../../lora/rx_power.hpp"

// PBUS 00/40/60, measured at 2447 MHz with kiss/test/measure_gain.py.
// Normalize 160 ADC units at the middle step to the nominal -33.5 dBFS
// reference. The two other quiet medians are 36 and 2174 units.
struct EspProfile { int16_t gain[3], quiet[3][3]; };
static constexpr EspProfile espProfile = {{-60, 0, 60}, {{-400, -335, -222}, {-400, -335, -222}, {-400, -335, -222}}};
using EspPower = radio_power::Model<EspProfile, 0, 2, 1>;
static EspPower::Floor noiseFloor;
static float relativePower(unsigned raw) { return raw * (0.0004466836f / 160.f); }
static int rxLevel(unsigned raw, unsigned step) {
  return EspPower::nominal(relativePower(raw), step, espProfile);
}
static GainControl receiverGain;
static unsigned gainErrors, gainResets;
static uint32_t lastBusy;
static bool gainApplied;

// Run floating point estimation only outside the ADC pump.
static void updateFloor(bool busy) {
  if (!gainApplied || busy || !receiverGain.current) return;
  noiseFloor.select(receiverGain.measuredStep);
  noiseFloor.sample(relativePower(receiverGain.current), 0, packetBandwidth, espProfile);
}

static void beginGain() {
  receiverGain.start();
  static const uint8_t rf[] = {0, 0x40, 0x60};
  wr32(PBUS_CMD, rd32(PBUS_CMD) | 1u);
  gainApplied = pbusWrite(2, 1, 0x1c6) && pbusWrite(3, 1, rf[receiverGain.step]) &&
                pbusWrite(3, 2, 6);
  if (!gainApplied) {
    ++gainErrors;
    wr32(PBUS_CMD, rd32(PBUS_CMD) & ~3u);
  }
}

static void HOT endGain() {
  wr32(PBUS_CMD, rd32(PBUS_CMD) & ~1u);
}

static void HOT observeGain() {
  unsigned sum = 0, saturated = 0;
  unsigned start = pump.written - 128;
  for (unsigned index = 0; index < 128; index += 2) {
    if (!(index & 7)) service();
    unsigned pair = pump.ring[(start + index) & (RX_RING_SIZE - 1)];
    int real = tables->val[pair & 15], imag = tables->val[pair >> 4];
    sum += real * real + imag * imag;
    saturated += (pair & 7) == 7 || (pair & 0x70) == 0x70;
  }
  service();
  if (gainApplied) receiverGain.observe(sum / 64, saturated);
}

static void resetGain() {
  noiseFloor = {};
  receiverGain = GainControl{};
  ++gainResets;
}

static bool channelBusy() {
  if (lastBusy && millis() - lastBusy < 12) return true;
  if (!buf || !wifiUp || !tables || !pump.magnitude) return false;
  unsigned rx = rd32(RX_CTRL), mac = rd32(MAC_RX_CTRL);
  unsigned cfg = (rd32(IQ_CTRL) & 0x7ff80000u) | 0x1fffc;
  wr32(MAC_RX_CTRL, mac & ~MAC_RX_EN);
  wr32(RX_CTRL, rx | RX_CTRL_STOP);
  beginGain();
  noInterrupts();
  wr32(IQ_CTRL, cfg);
  wr32(IQ_CTRL, cfg | 1);
  wr32(IQ_CTRL, cfg | 3);
  pump.written = 0;
  pump.total = 160;
  pump.low = 0;
  pump.start = tick();
  pump.next = pump.start + pump.step;
  while (pump.written < pump.total) pump.sample();
  observeGain();
  wr32(IQ_CTRL, cfg);
  endGain();
  wr32(RX_CTRL, rx);
  wr32(MAC_RX_CTRL, mac);
  interrupts();
  updateFloor(receiverGain.active);
  if (!gainApplied || receiverGain.active) {
    lastBusy = millis();
    return true;
  }
  return false;
}
