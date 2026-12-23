#pragma once
#include <flash_hal.h>
#include "../../../core/lora/packet_radio.h"
#include "MyMesh.h"
#include "../../platform/auto_freqcal.h"

static AutoFreqcal calibration;

static bool txResult;
static struct {
  uint8_t data[255];
  unsigned len;
  int8_t snr, rssi;
} receivedPacket;

static void acceptPacket(const uint8_t *data, unsigned length, const glora_signal *signal) {
  memcpy(receivedPacket.data, data, length);
  receivedPacket.len = length;
  receivedPacket.snr = signal->snr_q2;
  receivedPacket.rssi = signal->rssi;
}

static constexpr const char *powerFile = MC_COMPANION ? "/companion.power" : "/radio.power";
static_assert(sizeof(Mini) <= sizeof capBuffer && sizeof(Sweep) <= sizeof capBuffer);
static_assert(sizeof(FrameTx) <= RX_RING_SIZE / 2);
GloraBoard board;
GloraRadio radio_driver;
SensorManager sensors;
static VolatileRTCClock clock8266;
mesh::RTCClock &rtc_clock = clock8266;
static SimpleMeshTables meshTables;
static class : public mesh::RNG {
public:
  void random(uint8_t *dest, size_t size) override { os_get_random(dest, size); }
} hardwareRandom;
mesh::LocalIdentity radio_new_identity() { return mesh::LocalIdentity(&hardwareRandom); }

void GloraBoard::reboot() { Serial.flush(); ESP.restart(); }
bool GloraBoard::handleCommand(const char *cmd, uint32_t, char *out) {
  if (calibration.command(cmd, out, LittleFS, settings, millis())) return true;
  if (!strcmp(cmd, "freqcal")) fc_command(&settings, true, out);
  else if (!strcmp(cmd, "get radio.memory"))
    sprintf(out, "> heap=%u largest=%u", ESP.getFreeHeap(), ESP.getMaxFreeBlockSize());
  else if (!strcmp(cmd, "get radio.active"))
    sprintf(out, "> %u.%03u,%u.%03u,%u,%u", settings.hz / 1000000, settings.hz / 1000 % 1000,
            settings.bandwidth / 1000, settings.bandwidth % 1000, settings.sf, settings.cr);
  else if (!strcmp(cmd, "get radio.cfo")) {
    if (observedAt) sprintf(out, "> %d Hz", observedHz);
    else strcpy(out, "> n/a");
  } else if (!strcmp(cmd, "get radio.packets"))
    sprintf(out, "> recv=%u sent=%u", radio_driver.getPacketsRecv(), radio_driver.getPacketsSent());
  else if (!strcmp(cmd, "get radio.power"))
    sprintf(out, "> nominal_dbm=%d dBr=n/a", settings.power);
  else if (!strcmp(cmd, "get radio.tx"))
    strcpy(out, !radio_driver.getPacketsSent() ? "> n/a" : txResult ? "> OK" : "> error");
  else if (!strcmp(cmd, "get radio.agc"))
    sprintf(out, "> enabled=1 step=%u changes=%u errors=%u", receiverGain.step, receiverGain.changes, gainErrors);
  else if (!strcmp(cmd, "get radio.noise"))
    sprintf(out, "> %d", noiseFloor.value);
  else if (!strcmp(cmd, "get board.temp"))
    strcpy(out, "> n/a");
  else if (!strcmp(cmd, "get radio.rx")) {
    if (!observedAt) strcpy(out, "> n/a");
    else sprintf(out, "> cfo_hz=%d snr_db=%.2f rssi_est=%d", observedHz, radio_driver.getLastSNR(), int(radio_driver.getLastRSSI()));
  } else if (!strcmp(cmd, "get radio.errors"))
    sprintf(out, "> crc=%u overrun=%u sync=%u no_sync=%u", decodeErrors, ringOverruns, syncMisses, noSync);
  else return false;
  return true;
}

bool GloraRadio::setParams(float mhz, float khz, uint8_t sf, uint8_t cr) {
  if (!validParams(mhz, khz, sf, cr)) return false;
  glora_config next{uint32_t(lround(double(mhz)*1000))*1000u, uint32_t(khz*1000), sf, cr, settings.power};
  return glora_valid_frequency(next.hz) && glora_configure(&next, 0);
}
int GloraRadio::getTxPower() const { return settings.power; }
bool GloraRadio::setTxPower(int dbm) {
  if (!tx_power::valid(dbm)) return false;
  if (dbm == settings.power) return true;
  File file = LittleFS.open(powerFile, "w");
  if (!file || file.write(uint8_t(dbm+30)) != 1) return false;
  glora_config next = settings;
  next.power = dbm;
  return glora_configure(&next, 0);
}
int GloraRadio::recvRaw(uint8_t *bytes, int size) {
  int n = receivedPacket.len;
  receivedPacket.len = 0;
  if (!n || n > size) return 0;
  memcpy(bytes, receivedPacket.data, n);
  snr = receivedPacket.snr * .25f;
  last_rssi = receivedPacket.rssi;
  ++received;
  return n;
}
int GloraRadio::getNoiseFloor() const { return noiseFloor.value; }
unsigned GloraRadio::getPacketsRecvErrors() const {
  const auto &rx = *glora_stats();
  return rx.failed + rx.captures + rx.lost;
}
void GloraRadio::resetStats() { sent = received = 0; glora_reset_stats(); }
bool GloraRadio::isReceiving() {
  if (receivedPacket.len) return true;
  if (!cad && !threshold) return false;
  bool busy = glora_busy();
  return (cad && busy) || (threshold && noiseFloor.power &&
      receiverGain.measuredStep == noiseFloor.gain &&
      relativePower(receiverGain.current) > noiseFloor.power * powf(10.f, threshold / 10.f));
}
uint32_t GloraRadio::getEstAirtimeFor(int size) {
  return glora_airtime_ms(settings.sf, settings.cr, settings.bandwidth, size);
}
bool GloraRadio::startSendRaw(const uint8_t *bytes, int n) {
  uint32_t stats;
  txResult = glora_send(&settings, bytes, n, &stats) == 0;
  if (!txResult) return false;
  delivered = true;
  ++sent;
  return true;
}

static struct Host {
  unsigned index = 0;
  bool available() { return hostCount || Serial.available(); }
  int read() {
    if (!hostCount) return Serial.read();
    int b = hostBytes[index++];
    if (index == hostCount) index = hostCount = 0;
    return b;
  }
  void println(const char *s) { Serial.println(s); }
} host;
#if MC_COMPANION
#include "signature_storage.h"
#include "../../platform/frame_reader.h"
static class : public BaseSerialInterface {
  FrameReader reader;
  bool enabled = false;
  bool wrote = false;
public:
  bool takeWrite() { bool result = wrote; wrote = false; return result; }
  void enable() override { enabled = true; }
  void disable() override { enabled = false; reader.reset(); }
  bool isEnabled() const override { return enabled; }
  bool isConnected() const override { return enabled; }
  bool isWriteBusy() const override { return false; }
  size_t writeFrame(const uint8_t *src, size_t n) override {
    if (!enabled || !n || n > MAX_FRAME_SIZE) return 0;
    wrote = true;
    uint8_t header[] = {'>', uint8_t(n), uint8_t(n >> 8)};
    if (Serial.write(header, 3) != 3) return 0;
    return Serial.write(src, n);
  }
  size_t checkRecvFrame(uint8_t *dest) override {
    if (!enabled) return 0;
    return reader.read(dest, [](uint8_t &b) {
      int v = host.read();
      b = v;
      return v >= 0;
    });
  }
} uartFrames;
#else
#include "../../platform/repeater_cli.h"
#include "../../platform/repeater_init.h"
#endif

class RoleNode : public MyMesh {
public:
  using MyMesh::MyMesh;
  unsigned captureWindow() const {
    // Leave space for the preamble and the decoder's 22-symbol lookahead.
    unsigned minimum = (64u << settings.sf) * 1000u / settings.bandwidth;
    return _mgr->getOutboundTotal() ? std::max(80u, minimum) : 600u;
  }
};
static unsigned windowMs;
static bool ready;
extern "C" void role_step() {
#if MC_COMPANION
  static DataStore store(LittleFS, rtc_clock);
  static RoleNode node(radio_driver, hardwareRandom, rtc_clock, meshTables, store);
#else
  static ArduinoMillis scheduler;
  static RoleNode node(board, radio_driver, scheduler, hardwareRandom, rtc_clock, meshTables);
#endif
  if (!ready) {
    sensors.begin();
#if MC_COMPANION
    store.begin();
    node.begin();
    node.startInterface(uartFrames);
#else
    if (!begin_repeater(node, LittleFS)) return;
#endif
    calibration.begin(LittleFS, settings, millis());
    ready = true;
  }
  rtc_clock.tick();
#if !MC_COMPANION
  check_cli(node, host);
#endif
  node.loop();
  if (radio_driver.isSendComplete()) node.loop();
  windowMs = node.captureWindow();
  if (calibration.due(millis()) && !receivedPacket.len && !radio_driver.isSendComplete())
    calibration.run(settings, millis());
}
extern "C" void thunk_role_step();
make_stack_thunk(role_step)
static void serviceNode() {
  stack_thunk_ptr = buf + RX_RING_SIZE / 8;
  stack_thunk_top = (uint32_t *)((uintptr_t)(buf + RX_RING_SIZE / 4) & ~15u);
  stack_thunk_ptr[0] = 0xdeadbeef;
  thunk_role_step();
  stack_thunk_ptr = stack_thunk_top = nullptr;
}

// Never erase a populated partition on a failed mount. Provision blank flash only.
static bool mountStorage() {
  LittleFS.setConfig(LittleFSConfig(false));
  if (LittleFS.begin()) return true;
  for (uint32_t pos = 0; pos < FS_PHYS_SIZE; pos += 1024) {
    if (!ESP.flashRead(FS_PHYS_ADDR + pos, buf, 1024)) return false;
    for (unsigned i = 0; i < 256; ++i)
      if (buf[i] != UINT32_MAX) return false;
    yield();
  }
  return LittleFS.format() && LittleFS.begin();
}

void setup() {
  Serial.setRxBufferSize(512);
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  glora_init(acceptPacket, nullptr);
  delay(100);
#if !MC_COMPANION
  Serial.printf("MC heap=%u block=%u IQ=%u node=%u\n", ESP.getFreeHeap(), ESP.getMaxFreeBlockSize(),
                RX_RING_SIZE + sizeof(Banks), sizeof(MyMesh));
#endif
  buf = (uint32_t *)malloc(RX_RING_SIZE + sizeof(Banks));
  if (!buf || !mountStorage() || ESP.getFreeHeap() < 3500) {
    Serial.println("Error: insufficient RAM or cannot mount LittleFS");
    return;
  }
#if MC_COMPANION
  if (LittleFS.exists(signingPath)) signatureClose();
#endif
  if (File file = LittleFS.open(powerFile, "r")) {
    int dbm = file.read()-30;
    if (tx_power::valid(dbm)) settings.power = dbm;
  }
  wifiUp = glora_configure(&settings, 0);
  if (wifiUp) serviceNode();
#if !MC_COMPANION
  Serial.printf("MC ready=%d heap=%u\n", ready, ESP.getFreeHeap());
#endif
}

void loop() {
  if (!ready) { delay(100); return; }
  serviceNode();
  Serial.flush();
#if MC_COMPANION
  // Let contact iteration produce the next frame before blocking in RX.
  if (uartFrames.takeWrite()) { yield(); return; }
#endif
  if (windowMs && !host.available() && !receivedPacket.len) glora_poll(windowMs);
  yield();
}
