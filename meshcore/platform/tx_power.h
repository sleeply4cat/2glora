#pragma once
#include <stdint.h>

// Nominal, not a measurement in dBm. See AUDIT.md for source sweeps,
// the +11 dBm reference at PBUS 104, and the limits of this model.
namespace tx_power {
constexpr int minimum = -5;
constexpr int maximum = 20;
constexpr unsigned default_code = 59;

// One PBUS selector for each integer request, weakest first. The two
// unavailable settings -4 and -2 round down to the next weaker step.
constexpr uint8_t codes[] = {
    32, 32, 48, 48, 64,                // -5..-1
    36, 80, 52, 112, 65, 68, 84, 81, 100, 53, // 0..9
    76, 104, 120, 42, 108, 115, 71, 105, 59, 63, 119 // 10..20
};

// Raw PBUS is still available for all 96 codes, including noncanonical ones.
constexpr int8_t nominal[] = {
     -5,   1,   4,   7,   0,   7,  11,  13,   3,   9,  13,  18,   6,  10,  15,  17,  // 0x20..0x2f
     -3,   2,   6,   8,   2,   9,  13,  15,   5,  12,  16,  18,   8,  14,  17,  19,  // 0x30..0x3f
     -1,   4,   8,  11,   5,  10,  15,  16,   7,  14,  17,  20,  10,  16,  19,  20,  // 0x40..0x4f
      1,   7,  11,  14,   6,  12,  14,  16,  11,  15,  18,  20,  14,  18,  20,  20,  // 0x50..0x5f
      3,   7,  11,  14,   8,  13,  16,  19,  11,  17,  19,  20,  14,  18,  20,  20,  // 0x60..0x6f
      3,   8,  12,  15,   9,  14,  18,  20,  12,  19,  20,  20,  15,  20,  20,  18,  // 0x70..0x7f
};
constexpr bool valid(int dbm) { return dbm >= minimum && dbm <= maximum; }
constexpr unsigned code(int dbm) { return valid(dbm) ? codes[dbm - minimum] : 0; }
constexpr int dbm(unsigned selector) { return nominal[selector - 32]; }
constexpr bool consistent() {
    for (int i = minimum; i <= maximum; ++i) {
        if (dbm(code(i)) != (i == -4 || i == -2 ? i - 1 : i)) return false;
    }
    for (int value : nominal) if (!valid(value)) return false;
    return true;
}
static_assert(sizeof(codes) == maximum - minimum + 1 && sizeof(nominal) == 96);
static_assert(consistent());
}  // namespace tx_power
