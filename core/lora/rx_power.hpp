#pragma once
#include <algorithm>
#include <cmath>

namespace radio_power {
template<class Profile, unsigned first, unsigned last, unsigned ref>
struct Model {
    static constexpr int unknown = -128;
    static constexpr bool valid(unsigned gain) { return gain >= first && gain <= last; }

    // Nominal only: the absolute input corresponding to -33.5 dBFS at G66
    // is assumed to be -117 dBm. The sweeps measure relative power.
    static int nominal(float power, unsigned gain, const Profile &p)
    {
        if (!(power > 0) || !valid(gain)) return unknown;
        const float db = 10.0f * log10f(power) - 83.5f - p.gain[gain - first] * 0.1f;
        return std::clamp<int>(lroundf(db), -127, 0);
    }

    static float linear(int tenths) { return powf(10.f, tenths * .01f); }

    // At fixed gain, P = quiet + gain_ratio * external excess power.
    // Where the receiver's own floor dominates, subtracting nearly equal
    // powers would amplify small baseline errors by up to 25 dB. Use the
    // measured quiet ratio there and join the two models between +3 and +6 dB.
    static float equivalent(float power, unsigned gain, unsigned bw, const Profile &p)
    {
        if (!(power > 0) || !valid(gain)) return 0;
        const auto &q = p.quiet[bw == 62500 ? 0 : bw == 125000 ? 1 : 2];
        const float base = linear(q[gain - first]);
        const float reference = linear(q[ref - first]);
        const float response = linear(p.gain[gain - first]);
        const float excess = reference + (power - base) / response;
        if (base <= response * reference) return excess;
        const float ratio = power / base;
        const float w = std::clamp((ratio - 2.f) * .5f, 0.f, 1.f);
        return reference * ratio * (1.f - w) + excess * w;
    }

    struct Floor {
        unsigned gain = 0, count = 0, next = 0;
        float recent[5]{}, power = 0;
        unsigned measured_gain = 0;
        float measured = 0;
        int value = unknown, effective = unknown;

        // Keep the last complete measurement with its own gain during settling.
        void select(unsigned step) {
            if (gain == step) return;
            gain = step;
            count = next = 0;
            power = 0;
        }

        bool sample(float current, unsigned threshold, unsigned bw, const Profile &p) {
            if (!(current > 0) || !valid(gain)) return false;
            recent[next] = current;
            next = (next + 1) % 5;
            if (count < 5) ++count;
            if (count < 3) return false;
            float sorted[5];
            std::copy_n(recent, count, sorted);
            for (unsigned i = 1; i < count; ++i)
                for (unsigned j = i; j && sorted[j] < sorted[j-1]; --j)
                    std::swap(sorted[j], sorted[j-1]);
            measured = sorted[(count - 1) / 2];
            measured_gain = gain;
            effective = nominal(measured, gain, p);
            value = nominal(equivalent(measured, gain, bw, p), ref, p);

            // CAD stays in raw power units. Sustained interference must not teach
            // it a new threshold, but should still be visible in radio statistics.
            if (!power) power = measured;
            const bool busy = threshold && current > power * powf(10.0f, threshold / 10.0f);
            if (!busy && current < 4 * power)
                power += (current - power) * (current < power ? 0.125f : 0.03125f);
            return busy;
        }
    };
};
} // namespace radio_power
