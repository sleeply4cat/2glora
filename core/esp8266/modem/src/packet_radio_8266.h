#pragma once
#include <StackThunk.h>
#include "../../../lora/freqcal.h"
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

static void tunePll(uint32_t centre) {
  int64_t hz = centre;
  int mhz = (hz + 500000) / 1000000;
  int offset = (hz - int64_t(mhz) * 1000000) * 1024;
  int fraction = (offset + (offset < 0 ? -500000 : 500000)) / 1000000;
  set_rf_freq_offset(1, mhz, fraction);
  delayMicroseconds(500);
}

bool glora_configure(const glora_config *config, int32_t offset) {
  if (!config || offset || !glora_valid_frequency(config->hz) ||
      !glora_valid_modulation(config->bandwidth, config->sf, config->cr)) return false;
#ifndef GLORA_IQ_TX
  if (config->bandwidth != 125000) return false;
#endif
  if (config->power < -30 || config->power > 12) return false;
  static uint32_t tuned;
  uint32_t centre = fc_corrected(config->hz);
  if (centre < GLORA_MIN_HZ || centre > GLORA_MAX_HZ) return false;
  if (!wifiUp || centre != tuned || config->bandwidth != packetBandwidth) {
    // Set the analogue channel near the requested centre, then tune the PLL
    // directly. libphy's signed offset is expressed in 1/1024 MHz.
    int khz = config->hz / 1000;
    int channel = std::clamp(1 + (khz - 2412000 + 2500) / 5000, 1, 11);
    if (wifi_get_channel() != channel && !wifi_set_channel(channel)) return false;
    tunePll(centre);
    tuned = centre;
    resetGain();
    lastBusy = 0;
  }
#ifdef GLORA_IQ_TX
  if (config->hz != settings.hz || config->bandwidth != packetBandwidth) observedAt = 0;
#endif
  if (config->bandwidth != packetBandwidth) {
    packetBandwidth = config->bandwidth;
    resetGain();
  }
  narrowBand = config->bandwidth == NBLORA_BW_NARROW;
  settings = *config;
  scale = roundf(32 * powf(10, settings.power / 20.f));
  wifiUp = true;
  relayCfo = 0;
  return true;
}

#include "freqcal_8266.h"

unsigned glora_send(const glora_config *config, const uint8_t *data, unsigned length, uint32_t *stats) {
  if (!buf || !wifiUp) return GLORA_BUSY;
  if (!data || !length || length > 255 || !stats || !config) return GLORA_INVALID;
  if (config != &settings && !glora_configure(config, 0)) return GLORA_INVALID;
  *stats = 0;
  bool sent = sendFrame(settings.sf, 0, data, length, settings.cr - 4, scale);
  return sent ? GLORA_OK : GLORA_FAILED;
}

unsigned glora_poll(unsigned window) {
  if (!buf || !wifiUp || !deliver) return GLORA_BUSY;
  if (stopRequested && stopRequested()) return 0;
  if (!window) window = 6000;
  if (!Serial.available()) {
    relayLimit = uint64_t(window) * 2 * packetBandwidth / 1000;
    relayPacket.len = 0;
    streamBanks(packetBandwidth == 62500 ? 1280 : packetBandwidth == 125000 ? 640 : 394, 0, 64, settings.sf, true, acquisitionMode);
    updateFloor(channelActive || relayPacket.len);
    if (channelActive) lastBusy = millis();
    if (relayPacket.len) {
      lastBusy = millis();
      ++totals.decoded;
      glora_signal signal{};
#ifdef GLORA_IQ_TX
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
