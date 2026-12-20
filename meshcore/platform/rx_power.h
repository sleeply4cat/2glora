#pragma once
#include "rx_calibration.h"
#include "../../core/lora/rx_power.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace rx_power {
constexpr int unknown = -128;
constexpr unsigned first = 36, last = 77, ref = 66;
constexpr unsigned index(unsigned gain) { return gain - first; }
constexpr bool valid(unsigned gain) { return gain >= first && gain <= last; }
constexpr unsigned band(unsigned bw) { return bw == 62500 ? 0 : bw == 125000 ? 1 : 2; }

using Model = radio_power::Model<Profile, first, last, ref>;
using Floor = Model::Floor;
inline float linear(int tenths) { return Model::linear(tenths); }
inline int nominal(float power, unsigned gain, const Profile &p) {
    return Model::nominal(power, gain, p);
}
inline float equivalent(float power, unsigned gain, unsigned bw, const Profile &p) {
    return Model::equivalent(power, gain, bw, p);
}
} // namespace rx_power
