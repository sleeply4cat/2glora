#pragma once

struct GainControl {
  // Count quiet 1024-pair blocks across short host-interrupted captures.
  static constexpr unsigned recoveryBlocks = 8;
  unsigned quiet = 0;
  unsigned step = 1, noise[3] = {36, 160, 2500};
  unsigned current = 0, peak = 0, clipped = 0, changes = 0;
  unsigned measuredStep = 1, packetPower = 0, packetStep = 1;
  bool active = false;

  void start() {
    peak = clipped = 0;
    active = false;
  }

  inline __attribute__((always_inline)) void observe(unsigned power, unsigned saturated) {
    measuredStep = step;
    current = power;
    if (power > peak) peak = power;
    if (saturated > clipped) clipped = saturated;
    unsigned &floor = noise[step];
    active = power > 3 * floor + 24 || saturated >= 4;
    if (active || power >= 6000) quiet = 0;
    if (!active) floor = (31 * floor + power + 16) >> 5;
  }

  inline __attribute__((always_inline)) bool idleBlock(bool candidate) {
    if (candidate || active || current >= 6000)
      quiet = 0;
    else if (quiet < recoveryBlocks)
      ++quiet;
    return !step && quiet == recoveryBlocks;
  }

  void finish(bool packet) {
    if (packet) {
      packetPower = peak;
      packetStep = step;
    }
    unsigned previous = step;
    // A host command can end a long window seconds after an unrelated
    // overload. Expire that peak only after a verified quiet tail.
    if (step && (clipped >= 4 || peak > 90000) && (packet || quiet < recoveryBlocks)) --step;
    else if (packet && step < 2 && peak < 6000) ++step;
    else if (!packet && !step && quiet == recoveryBlocks) ++step;
    if (previous != step) {
      quiet = 0;
      ++changes;
    }
  }
};
