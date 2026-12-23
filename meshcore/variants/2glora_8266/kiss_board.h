#pragma once
#include <EEPROM.h>
#include "../../../core/lora/packet_radio.h"
#include "../../kiss/modem.h"
// While RX is stopped, the upper half of the IQ ring provides a stack
// for the original MeshCore command handlers (including signature checks).
extern "C" void thunk_kiss_input(uint8_t);
make_stack_thunk(kiss_input)
static void readHost() {
  if (!buf || (!hostCount && !Serial.available())) return;
  stack_thunk_ptr = buf + RX_RING_SIZE / 8;
  stack_thunk_top = (uint32_t *)((uintptr_t)(buf + RX_RING_SIZE / 4) & ~15u);
  stack_thunk_ptr[0] = 0xdeadbeef;
  for (unsigned index = 0; index < hostCount; ++index) thunk_kiss_input(hostBytes[index]);
  hostCount = 0;
  int available = Serial.available();
  while (available-- > 0) thunk_kiss_input(Serial.read());
  stack_thunk_ptr = stack_thunk_top = nullptr;
}

static void acceptPacket(const uint8_t *data, unsigned length, const glora_signal *signal) {
  kiss_received(data, length, signal->snr_q2, signal->rssi);
}

static int txResult;
static bool sendPacket(const uint8_t *data, uint8_t length) {
  uint32_t stats;
  unsigned result = glora_send(&settings, data, length, &stats);
  txResult = result == 0;
  return result == GLORA_OK || result == GLORA_FAILED;
}

static int completePacket() {
  return txResult;
}

static void analogSensor(uint8_t *reply, uint8_t channel, int16_t hundredths) {
  reply[0] = channel;
  reply[1] = 2;
  reply[2] = uint16_t(hundredths) >> 8;
  reply[3] = uint8_t(hundredths);
}

static int telemetry(uint8_t command, uint8_t permissions, uint8_t *reply) {
  if (command == 19 || command == 20) return -KISS_MISSING;
  if (command == 21 && !(permissions & 4)) return 0;
  if (command == 21) glora_busy();
  unsigned step = receiverGain.measuredStep;
  unsigned floor = receiverGain.noise[step];
  if (command == 21) {
    if (!receiverGain.current || !gainApplied) return 0;
    analogSensor(reply, 1, step * 100);
    analogSensor(reply + 4, 2, lroundf(1000.f * log10f(float(receiverGain.current))));
    analogSensor(reply + 8, 3, lroundf(1000.f * log10f(float(floor))));
    return 12;
  }
  return -KISS_MISSING;
}

static int readLevel(bool noise) {
  glora_busy();
  if (!gainApplied) return EspPower::unknown;
  return noise ? noiseFloor.value : rxLevel(receiverGain.current, receiverGain.measuredStep);
}

static const kiss_driver boardDriver = {
  "2glora ESP8266",
  []() -> uint32_t { return millis(); },
  [](const uint8_t *data, size_t length) -> size_t {
    return Serial.write(data, std::min(length, (size_t)Serial.availableForWrite()));
  },
  [](uint8_t *data, size_t length) { os_get_random(data, length); },
  [](const kiss_radio *config) { return glora_configure(config, 0); },
  glora_busy,
  sendPacket,
  resetGain,
  []() { Serial.flush(); delay(50); ESP.restart(); },
  telemetry, completePacket, readLevel
};

void setup() {
  Serial.setRxBufferSize(1100);
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  glora_init(acceptPacket, nullptr);
  wifiUp = glora_configure(&settings, 0);
  delay(100);
  struct IdentityRecord { uint32_t tag; uint8_t seed[32]; } record;
  EEPROM.begin(sizeof record);
  EEPROM.get(0, record);
  if (record.tag != 0x4b495353) {
    record.tag = 0x4b495353;
    os_get_random(record.seed, sizeof record.seed);
    EEPROM.put(0, record);
    if (!EEPROM.commit()) record.tag = 0;
  }
  EEPROM.end();
  if (!record.tag) {
    ESP.restart();
    return;
  }
  kiss_identity(record.seed);
  memset(&record, 0, sizeof record);
  buf = (uint32_t *)malloc(RX_RING_SIZE + sizeof(Banks));
  kiss_init(&boardDriver, settings);
}

void loop() {
  readHost();
  if (kiss_freqcal_pending()) {
    char reply[128];
    fc_command(&settings, false, reply);
    kiss_freqcal_reply(reply);
  }
  kiss_tick();
  unsigned window = kiss_idle_window(6000);
  if (window) glora_poll(window);
  static unsigned counted;
  const auto &rx = *glora_stats();
  unsigned total = rx.failed + rx.lost + rx.captures;
  while (counted != total) {
    ++counted;
    kiss_rx_error();
  }
  yield();
}
