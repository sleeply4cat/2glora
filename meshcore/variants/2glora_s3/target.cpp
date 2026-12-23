#include "target.h"
#ifdef GLORA_FREQCAL
#include "freqcal.h"
#endif
#include "packet_radio.h"
static_assert(TX_MIN_HZ == GLORA_MIN_HZ && TX_MAX_HZ == GLORA_MAX_HZ);
#include <SPIFFS.h>
#include <cmath>
#include <sys/time.h>
#include "esp_system.h"
#include "driver/temperature_sensor.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef CONFIG_IDF_TARGET_ESP32C3
static_assert(LORA_TX_POWER == tx_power::dbm(tx_power::default_code));
#endif
static_assert(MAX_LORA_TX_POWER == tx_power::maximum);
GloraRadio radio_driver;
GloraBoard board;
SensorManager sensors;

class GloraClock final : public mesh::RTCClock {
public:
    uint32_t getCurrentTime() override { return static_cast<uint32_t>(time(nullptr)); }
    void setCurrentTime(uint32_t stamp) override {
        timeval value{static_cast<time_t>(stamp), 0};
        settimeofday(&value, nullptr);
    }
};
static GloraClock clock_impl;
mesh::RTCClock &rtc_clock = clock_impl;

class HardwareRandom final : public mesh::RNG {
public:
    void random(uint8_t *data, size_t length) override { mesh_random_bytes(data, length); }
};
static HardwareRandom identity_random;

mesh::LocalIdentity radio_new_identity() { return mesh::LocalIdentity(&identity_random); }

bool GloraRadio::setParams(float mhz, float khz, uint8_t sf, uint8_t cr)
{
    if (!validParams(mhz, khz, sf, cr)) return false;
    // MeshCore reports centres on its 1 kHz grid. Recover the integer before tuning.
    const unsigned hz = static_cast<unsigned>(lround(static_cast<double>(mhz) * 1000.0)) * 1000u;
    const glora_config requested{hz, unsigned(khz * 1000), sf, cr, profile.power};
    if (!glora_valid_frequency(hz)) return false;
    if (!glora_configure(&requested, 0)) {
        glora_configure(&profile, 0);
        return false;
    }
    profile = requested;
#ifdef CONFIG_IDF_TARGET_ESP32C3
    last_rssi = -128;
#else
    noise = {};
    current_power = 0;
    last_rssi = rx_power::unknown;
#endif
    detected = interference = busy = false;
    have_rx = false;
    last = {};
    dropped += queued;
    queued = 0;
    return true;
}

void GloraRadio::accept(const uint8_t *data, unsigned length, const glora_signal &signal)
{
    if (queued == std::size(queue)) {
        dropped++;
        return;
    }
    auto &packet = queue[(head + queued++) % std::size(queue)];
    memcpy(packet.payload, data, length);
    packet.length = length;
    packet.signal = signal;
}

#ifndef CONFIG_IDF_TARGET_ESP32C3
// Mean I²+Q² in the filtered history, before optional history compression.
// Full scale is a complex sinusoid with radius 127. No conversion to RF dBm.
static float relativePower(unsigned sum, unsigned scale)
{
    const float radius = 127.0f * scale / 100.0f;
    return sum && scale ? sum / (128.0f * radius * radius) : 0;
}

#endif
int GloraRadio::recvRaw(uint8_t *bytes, int size)
{
    if (!queued) return 0;
    auto &packet = queue[head];
    head = (head + 1) % std::size(queue);
    queued--;
    if (size < static_cast<int>(packet.length)) {
        dropped++;
        return 0;
    }
    last = packet.signal;
#ifdef CONFIG_IDF_TARGET_ESP32C3
    last_rssi = last.rssi;
#else
    last_rssi = rx_power::nominal(relativePower(last.power, last.scale), last.gain, rx_power::mean);
#endif
    have_rx = true;
    last_length = packet.length;
    last_frequency = profile.hz;
    memcpy(bytes, packet.payload, packet.length);
    received++;
    return packet.length;
}

uint32_t GloraRadio::getEstAirtimeFor(int length)
{
#ifdef CONFIG_IDF_TARGET_ESP32C3
    return glora_airtime_ms(profile.sf, profile.cr, profile.bandwidth, length);
#else
    const iq_profile phy{profile.sf, profile.bandwidth, profile.cr};
    return iq_airtime_ms(&phy, length);
#endif
}

bool GloraRadio::startSendRaw(const uint8_t *bytes, int length)
{
    uint32_t stats = 0;
    tx_status = glora_send(&profile, bytes, length, &stats);
    have_tx = true;
    tx_stats = stats;
    if (tx_status != 0) {
        tx_failures++;
        return false;
    }
    sent++;
    delivered = true;
    return true;
}

void GloraRadio::resetStats()
{
    received = sent = dropped = 0;
    tx_failures = deferrals = interrupts = cad_deferrals = energy_deferrals = 0;
    glora_reset_stats();
}

#ifdef CONFIG_IDF_TARGET_ESP32C3
bool GloraRadio::setTxPower(int dbm)
{
    if (!tx_power::valid(dbm)) return false;
    if (profile.power == dbm) return true;
    File file = SPIFFS.open("/radio.c3", FILE_WRITE);
    if (!file || file.write(uint8_t(dbm + 5)) != 1 || !file.sync()) return false;
    profile.power = dbm;
    return true;
}
#else
bool GloraRadio::setPbus(unsigned setting)
{
    if (setting < 32 || setting > 127) return false;
    profile.power = setting;
    return true;
}

bool GloraRadio::savePbus(unsigned setting)
{
    if (setting < 32 || setting > 127) return false;
    if (setting == getPbus()) return true;
    File file = SPIFFS.open("/radio.pbus", FILE_WRITE);
    const uint8_t byte = setting;
    if (!file || file.write(byte) != 1 || !file.sync()) return false;
    return setPbus(setting);
}

#endif
void GloraBoard::reboot()
{
#ifndef CONFIG_IDF_TARGET_ESP32C3
    // ESP-IDF runs unicore. The SDK owns core 1 and IDF won't stop it here.
    esp_cpu_reset(1);
    esp_cpu_stall(1);
#endif
    esp_restart();
}

bool GloraBoard::handleCommand(const char *command, uint32_t, char *reply)
{
    extern bool autoFreqcalCommand(const char *, char *);
    if (autoFreqcalCommand(command, reply)) return true;
    if (radio_driver.diagnostics(command, reply)) return true;
    if (strcmp(command, "get board.temp") == 0) {
        float value = getMCUTemperature();
        if (std::isfinite(value)) sprintf(reply, "> %.1f C", value);
        else strcpy(reply, "> n/a");
        return true;
    }
    if (!strncmp(command, "poweroff", 8) || !strncmp(command, "shutdown", 8) ||
        !strncmp(command, "powersaving on", 14) || !strncmp(command, "set pin ", 8) ||
        !strncmp(command, "set ble.name", 12) || !strcmp(command, "get ble.name")) {
        strcpy(reply, "Error: unsupported");
        return true;
    }
    if (strcmp(command, "get radio.memory") == 0) {
        constexpr unsigned caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        sprintf(reply, "> heap=%zu largest=%zu minimum=%zu stack=%u integrity=%s",
                heap_caps_get_free_size(caps), heap_caps_get_largest_free_block(caps),
                heap_caps_get_minimum_free_size(caps), unsigned(uxTaskGetStackHighWaterMark(nullptr)),
                heap_caps_check_integrity(caps, false) ? "ok" : "error");
        return true;
    }
    if (strcmp(command, "get radio.tx_status") == 0) {
        sprintf(reply, "> %u", radio_driver.getTxStatus());
        return true;
    }
#ifdef CONFIG_IDF_TARGET_ESP32C3
    return false;
#else
    if (strcmp(command, "get radio.pbus") == 0) {
        sprintf(reply, "> %u", radio_driver.getPbus());
        return true;
    }
    constexpr char prefix[] = "set radio.pbus ";
    if (strncmp(command, prefix, sizeof(prefix) - 1) != 0) return false;
    const char *value = command + sizeof(prefix) - 1;
    char *end;
    unsigned long setting = strtoul(value, &end, 10);
    if (end == value || *end || setting < 32 || setting > 127) {
        strcpy(reply, "Error: use a PBUS selector from 32 through 127");
    } else {
        strcpy(reply, radio_driver.savePbus(setting) ? "OK" : "Error: PBUS selector could not be saved");
    }
    return true;
#endif
}

float GloraBoard::getMCUTemperature()
{
    // IDF switches the sensor range automatically after the first reading.
    static temperature_sensor_handle_t sensor;
    if (!sensor) {
        const temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
        if (temperature_sensor_install(&cfg, &sensor) != ESP_OK) return NAN;
    }
    if (temperature_sensor_enable(sensor) != ESP_OK) return NAN;
    float value = NAN;
    const auto result = temperature_sensor_get_celsius(sensor, &value);
    temperature_sensor_disable(sensor);
    return result == ESP_OK ? value : NAN;
}

#ifndef CONFIG_IDF_TARGET_ESP32C3
static const char *decibels(float power, char (&buf)[16])
{
    if (power <= 0) return "n/a";
    snprintf(buf, sizeof(buf), "%.2f", 10.0f * log10f(power));
    return buf;
}

#endif
void GloraRadio::endCapture(bool ok, bool interrupted, bool activity)
{
    busy = interrupted || !ok;
    interrupts += interrupted;
    detected = activity;
    interference = false;
    if (!ok) return;
#ifdef CONFIG_IDF_TARGET_ESP32C3
    if (!busy && !detected && !queued && threshold && c3_level(true) != -128)
        interference = c3_level(false) - c3_level(true) > int(threshold);
#else
    if (!busy && !detected) sampleChannel();
#endif
}

#ifndef CONFIG_IDF_TARGET_ESP32C3
void GloraRadio::sampleChannel()
{
    const auto agc = s3_radio_agc();
    current_power = relativePower(agc.power, agc.scale);
    if (agc.gain != noise.gain) {
        noise.select(agc.gain);
        return;  // The last window may straddle the AGC step.
    }
    if (queued) return;
    interference = noise.sample(current_power, threshold, profile.bandwidth, rx_power::mean);
}
#endif

bool GloraRadio::isReceiving()
{
    bool defer = busy || queued || (cad && detected) || interference;
    deferrals += defer;
    cad_deferrals += cad && detected;
    energy_deferrals += interference;
    return defer;
}

bool GloraRadio::diagnostics(const char *command, char *reply) const
{
#ifdef GLORA_FREQCAL
    if (!strcmp(command, "freqcal")) {
        fc_command(&profile, true, reply);
        return true;
    }
#endif
#ifndef CONFIG_IDF_TARGET_ESP32C3
    if (!strcmp(command, "get radio.backend")) {
        strcpy(reply, "> AIR14");
        return true;
    }
    char a[16], b[16];
#endif
    if (!strcmp(command, "get board.reset")) {
        sprintf(reply, "> reset=%u uptime_ms=%lu", unsigned(esp_reset_reason()), millis());
    } else if (!strcmp(command, "get radio.active")) {
        sprintf(reply, "> %u.%03u,%u.%03u,%u,%u", unsigned(profile.hz / 1000000), unsigned(profile.hz / 1000 % 1000),
                unsigned(profile.bandwidth / 1000), unsigned(profile.bandwidth % 1000), profile.sf, profile.cr);
    } else if (!strcmp(command, "get radio.cfo")) {
        if (have_rx) sprintf(reply, "> %ld Hz", long(last.cfo_hz));
        else strcpy(reply, "> n/a");
    } else if (!strcmp(command, "get radio.rx")) {
        if (!have_rx) strcpy(reply, "> n/a");
#ifdef CONFIG_IDF_TARGET_ESP32C3
        else sprintf(reply, "> hz=%u len=%u cfo_hz=%ld snr_db=%.2f gain=%u rssi_est=%d",
                     last_frequency, last_length, long(last.cfo_hz), last.snr_q2 * 0.25, last.gain, last_rssi);
#else
        else snprintf(reply, 150, "> hz=%u len=%u cfo_hz=%ld snr_db=%.2f quality=%.2f signal_dbfs=%s gain=%u rssi_est=%d",
                      last_frequency, last_length, long(last.cfo_hz), last.snr_q2 * 0.25,
                      last.quality_q4 / 16.0, decibels(relativePower(last.power, last.scale), a), last.gain, last_rssi);
#endif
    } else if (!strcmp(command, "get radio.agc")) {
#ifdef CONFIG_IDF_TARGET_ESP32C3
        sprintf(reply, "> enabled=1 gain=%u peak_cycles=%u", c3_gain(), c3_peak_cycles());
    } else if (!strcmp(command, "get radio.noise")) {
        sprintf(reply, "> noise_est=%d", c3_level(true));
    } else if (!strcmp(command, "get radio.timing")) {
        strcpy(reply, "> ");
        c3_timing(reply + 2, 148);
        reply[strcspn(reply, "\r\n")] = 0;
    } else if (!strcmp(command, "get radio.capture")) {
        strcpy(reply, "> ");
        c3_capture_stats(reply + 2, 148);
        reply[strcspn(reply, "\r\n")] = 0;
    } else if (!strcmp(command, "get radio.clock")) {
        sprintf(reply, "> rxirq=%u txirq=%u max=%u",
                c3_irq_count(true), c3_irq_count(false), c3_irq_max());
#else
        const auto agc = s3_radio_agc();
        snprintf(reply, 150, "> enabled=%u gain=%u noise_q6=%u peak_q3=%u clip=%u up=%u down=%u busy_steps=%u",
                 agc.enabled, agc.gain, agc.noise, agc.peak, agc.clipped, agc.up, agc.down, agc.busy_steps);
    } else if (!strcmp(command, "get radio.noise")) {
        snprintf(reply, 150, "> gain=%u bw=%u measured_dbfs=%s noise_est=%d effective=%d profile=mean",
                 noise.measured_gain, unsigned(profile.bandwidth), decibels(noise.measured, a), noise.value,
                 noise.effective);
#endif
    } else if (!strcmp(command, "get radio.cad")) {
        snprintf(reply, 150, "> sync=%u energy=%u total=%u", cad_deferrals, energy_deferrals, deferrals);
    } else if (!strcmp(command, "get radio.channel")) {
#ifdef CONFIG_IDF_TARGET_ESP32C3
        sprintf(reply, "> cad=%u threshold_db=%u gain=%u level=%d floor=%d", cad, threshold, c3_gain(), c3_level(false), c3_level(true));
#else
        snprintf(reply, 150, "> cad=%u threshold_db=%u gain=%u level_dbfs=%s floor_dbfs=%s noise_est=%d noise_gain=%u deferrals=%u interrupted=%u",
                 cad, threshold, noise.gain, decibels(current_power, a), decibels(noise.power, b), noise.value, noise.measured_gain,
                 deferrals, interrupts);
#endif
    } else if (!strcmp(command, "get radio.adc")) {
        const auto &s = *glora_stats();
        snprintf(reply, 150, "> checked=%llu rails=%llu history_clip=%llu cs8_over=%llu",
                 s.checked, s.rails, s.clipped, s.overrange);
    } else if (!strcmp(command, "get radio.errors")) {
        const auto &s = *glora_stats();
        snprintf(reply, 150, "> failed=%u rejected=%u lost=%u gaps=%u probes=%u capture=%u drop=%u tx=%u",
                 s.failed, s.rejected, s.lost, s.gaps, s.probes, s.captures, dropped, tx_failures);
    } else if (!strcmp(command, "get radio.packets")) {
        const auto &s = *glora_stats();
        sprintf(reply, "> detected=%u decoded=%u recv=%u sent=%u", s.detected, s.decoded, received, sent);
    } else if (!strcmp(command, "get radio.tx")) {
        if (!have_tx) strcpy(reply, "> n/a");
#ifdef CONFIG_IDF_TARGET_ESP32C3
        else sprintf(reply, "> status=%u late=%u skipped=%u", tx_status, tx_stats & 65535, tx_stats >> 16);
    } else if (!strcmp(command, "get radio.power")) {
        sprintf(reply, "> nominal_dbm=%d pbus=%u", getTxPower(), c3_power_code(getTxPower()));
#else
        else sprintf(reply, "> status=%u blocks=%u render_us=%u", tx_status, tx_stats & 65535, tx_stats >> 16);
    } else if (!strcmp(command, "get radio.power")) {
        sprintf(reply, "> pbus=%u nominal_dbm=%d dBr=n/a", getPbus(), getTxPower());
#endif
    } else return false;
    return true;
}
