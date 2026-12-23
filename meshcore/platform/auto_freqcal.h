#pragma once
#include "../../core/lora/freqcal.h"
#include <stdio.h>
#include <string.h>

// One per running role. Only the opt-in marker is persistent. No per-board trim
// is written to flash. All calls except due() run outside RX and synchronous TX.
class AutoFreqcal {
    static constexpr uint32_t day = 86400000u;
    static constexpr const char *path = "/freqcal.auto";
    bool enabled = false;
    uint32_t started = 0;
    char last[128]{};

public:
    bool due(uint32_t now) const { return enabled && uint32_t(now - started) >= day; }

    void run(const glora_config &profile, uint32_t now) {
        started = now; // Schedule failures too, so a missing reference cannot stall RX.
        fc_command(&profile, true, last);
    }

    template<class Storage>
    void begin(Storage &fs, const glora_config &profile, uint32_t now) {
        enabled = fs.exists(path);
        if (enabled) run(profile, now);
    }

    template<class Storage>
    bool command(const char *cmd, char *reply, Storage &fs, const glora_config &profile, uint32_t now) {
        if (!strncmp(cmd, "set freqcal.auto ", 17)) {
            const char *value = cmd + 17;
            bool on = !strcmp(value, "on");
            if (!on && strcmp(value, "off")) {
                strcpy(reply, "Error: use set freqcal.auto on|off");
                return true;
            }
            if (on != enabled) {
                if (on) {
                    auto file = fs.open("/freqcal.tmp", "w");
                    bool ok = file && file.write(uint8_t(1)) == 1;
                    file.close();
                    if (!ok || !fs.rename("/freqcal.tmp", path)) {
                        strcpy(reply, "Error: cannot save freqcal.auto");
                        return true;
                    }
                } else if (!fs.remove(path)) {
                    strcpy(reply, "Error: cannot remove freqcal.auto");
                    return true;
                }
                enabled = on;
                if (on) run(profile, now);
            }
        } else if (strcmp(cmd, "get freqcal.auto")) {
            return false;
        }
        snprintf(reply, 128, "> freqcal.auto %s %.104s", enabled ? "on" : "off",
                 last[0] ? last + 2 : "last=none");
        return true;
    }
};
