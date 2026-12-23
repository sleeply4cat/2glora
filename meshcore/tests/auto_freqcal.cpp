// Build with c++ -std=c++17 auto_freqcal.cpp and run on the host.
#include "../platform/auto_freqcal.h"
#include <cassert>

static int attempts;
static bool fail;
void fc_command(const glora_config *, bool apply, char *reply) {
    assert(apply);
    ++attempts;
    strcpy(reply, fail ? "> freqcal FAIL reason=weak-reference applied=no" : "> freqcal OK applied=yes");
}
struct Storage {
    bool marker = false, writable = true;
    struct File {
        operator bool() const { return true; }
        int write(uint8_t) { return 1; }
        void close() {}
    };
    File open(const char *, const char *) { return {}; }
    bool exists(const char *) { return marker; }
    bool rename(const char *, const char *) { return writable && (marker = true); }
    bool remove(const char *) {
        if (!writable) return false;
        marker = false;
        return true;
    }
};

int main() {
    Storage fs;
    AutoFreqcal first, reboot, disabled;
    glora_config cfg{};
    char out[128];
    first.begin(fs, cfg, 0);
    assert(!attempts && !first.due(86400000));
    fs.writable = false;
    assert(first.command("set freqcal.auto on", out, fs, cfg, 1));
    assert(strstr(out, "Error") && !attempts && !fs.marker);
    fs.writable = true;
    first.command("set freqcal.auto on", out, fs, cfg, 2);
    first.command("set freqcal.auto on", out, fs, cfg, 3);
    assert(attempts == 1 && fs.marker);
    uint32_t now = 0xfffffff0u;
    reboot.begin(fs, cfg, now);
    assert(attempts == 2);
    for (unsigned i = 0; i < 100; ++i) {
        fail = i % 2 == 0;
        assert(!reboot.due(now + 86399999u));
        now += 86400000u;
        assert(reboot.due(now));
        reboot.run(cfg, now);
        assert(!reboot.due(now + 1));
        assert(reboot.command("get freqcal.auto", out, fs, cfg, now));
        assert(strstr(out, fail ? "FAIL" : "OK"));
    }
    assert(attempts == 102);
    reboot.command("set freqcal.auto off", out, fs, cfg, now);
    disabled.begin(fs, cfg, 0);
    assert(!fs.marker && !disabled.due(86400000) && attempts == 102);
    assert(!disabled.command("freqcal", out, fs, cfg, 0));
}
