#pragma once
#include <StackThunk.h>
#include "../../../lora/packet_radio.h"
extern "C" void set_rf_freq_offset(unsigned, unsigned, int);

static glora_config settings = {2447000000u, 125000, 7, 5, 0};
static glora_receiver deliver;
static bool (*stopRequested)();
static glora_rx_stats totals;

void glora_init(glora_receiver receive, bool (*stop)()) {
  deliver = receive;
  stopRequested = stop;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  wifi_station_set_auto_connect(0);
  wifi_set_sleep_type(NONE_SLEEP_T);
}

bool glora_busy() { return channelBusy(); }
bool glora_sleep() { return false; }
bool glora_wake() { return false; }

const glora_rx_stats *glora_stats() {
  totals.failed = decodeErrors;
  totals.captures = gainErrors;
  totals.lost = ringOverruns;
  return &totals;
}

void glora_reset_stats() {
  totals = {};
  decodeErrors = gainErrors = ringOverruns = 0;
}
static uint8_t scale = 32;
static unsigned acquisitionMode = 0;

static int listenOffset;
static uint32_t searchSince;

// libphy's signed offset is in 1/1024 MHz. Account for LO rounding in the
// sample clock estimate, including any temporary acquisition offset.
static void tunePll(uint32_t centre, int shift) {
  int64_t hz = int64_t(centre) + shift;
  int mhz = (hz + 500000) / 1000000;
  int offset = (hz - int64_t(mhz) * 1000000) * 1024;
  int fraction = (offset + (offset < 0 ? -500000 : 500000)) / 1000000;
  set_rf_freq_offset(1, mhz, fraction);
  int64_t programmed = int64_t(mhz) * 1000000 + fraction * 1000000 / 1024;
  pllCorrection = ((centre - programmed) * (1LL << 25)) / centre;
  delayMicroseconds(500);
}

bool glora_configure(const glora_config *config, int32_t offset) {
  if (!config || offset || !glora_valid_frequency(config->hz) ||
      !glora_valid_modulation(config->bandwidth, config->sf, config->cr)) return false;
#ifndef KISS_IQ_TX
  if (config->bandwidth != 125000) return false;
#endif
  if (config->power < -30 || config->power > 12) return false;
  if (!wifiUp || config->hz != settings.hz || config->bandwidth != kissBandwidth) {
    // Set the analogue channel near the requested centre, then tune the PLL
    // directly. libphy's signed offset is expressed in 1/1024 MHz.
    int khz = config->hz / 1000;
    int channel = std::clamp(1 + (khz - 2412000 + 2500) / 5000, 1, 11);
    if (wifi_get_channel() != channel && !wifi_set_channel(channel)) return false;
    listenOffset = 0;
    searchSince = millis();
    tunePll(config->hz, listenOffset);
    resetGain();
    lastBusy = 0;
  }
#ifdef KISS_IQ_TX
  if (config->hz != settings.hz || config->bandwidth != kissBandwidth) observedAt = 0;
#endif
  if (config->bandwidth != kissBandwidth) {
    kissBandwidth = config->bandwidth;
    resetGain();
  }
  bandwidthRatio = (uint64_t(config->bandwidth) << 25) / config->hz;
  settings = *config;
  scale = roundf(32 * powf(10, settings.power / 20.f));
  wifiUp = true;
  relayCfo = 0;
  return true;
}

unsigned glora_send(const glora_config *config, const uint8_t *data, unsigned length, uint32_t *stats) {
  if (!buf || !wifiUp) return GLORA_BUSY;
  if (!data || !length || length > 255 || !stats || !config) return GLORA_INVALID;
  if (config != &settings && !glora_configure(config, 0)) return GLORA_INVALID;
  *stats = 0;
  // The search offset belongs to RX only. Always transmit at the configured centre.
  if (listenOffset) tunePll(settings.hz, 0);
  bool sent = relaySend(settings.sf, 0, data, length, settings.cr - 4, scale);
  if (listenOffset) tunePll(settings.hz, listenOffset);
  return sent ? GLORA_OK : GLORA_FAILED;
}

unsigned glora_poll(unsigned window) {
  if (!buf || !wifiUp || !deliver) return GLORA_BUSY;
  if (stopRequested && stopRequested()) return 0;
  if (!window) window = 6000;
  if (!Serial.available()) {
#ifdef KISS_IQ_TX
    if (kissBandwidth == 62500 && (!observedAt || millis() - observedAt >= 60000)) {
      // Search both sides of the passband for independent oscillators.
      // Dwell longer than the longest SF8 packet, even with CR 4/8.
      constexpr unsigned dwell = 2600;
      if (millis() - searchSince >= dwell) {
        listenOffset = listenOffset == 0 ? -int(kissBandwidth / 2) :
                       listenOffset < 0 ? int(kissBandwidth / 2) : 0;
        tunePll(settings.hz, listenOffset);
        searchSince = millis();
      }
      window = std::min(window, dwell);
    }
#endif
    relayLimit = uint64_t(window) * 2 * kissBandwidth / 1000;
    relayPacket.len = 0;
    streamBanks(kissBandwidth == 62500 ? 1280 : kissBandwidth == 125000 ? 640 : 394, 0, 64, settings.sf, true, acquisitionMode);
    updateFloor(channelActive || relayPacket.len);
    if (channelActive) lastBusy = millis();
    if (relayPacket.len) {
#ifdef KISS_IQ_TX
      observedHz += listenOffset;
#endif
      lastBusy = millis();
      ++totals.decoded;
      glora_signal signal{};
#ifdef KISS_IQ_TX
      signal.cfo_hz = observedHz;
#endif
      signal.snr_q2 = packetSnr;
      signal.rssi = gainApplied ? rxLevel(receiverGain.packetPower, receiverGain.packetStep) : -128;
      deliver(relayPacket.data, relayPacket.len, &signal);
      relayPacket.len = 0;
    }
  }
  return 0;
}
