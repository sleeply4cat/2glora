#include <SPIFFS.h>
#include <helpers/ArduinoHelpers.h>
#include "MyMesh.h"
#include "target.h"
#include "auto_freqcal.h"

// The main task owns the state for its entire service loop.
static AutoFreqcal *automatic;
bool autoFreqcalCommand(const char *cmd, char *reply)
{
    return automatic && automatic->command(cmd, reply, SPIFFS, radio_driver.activeProfile(), millis());
}
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <new>

static constexpr char tag[] = "meshcore";
static StdRNG forwarding_random;
static ArduinoMillis scheduler_clock;
static SimpleMeshTables tables;

#if MC_COMPANION
#include "usb_frames.h"
#endif

#ifndef CONFIG_IDF_TARGET_ESP32C3
#include "esp_heap_caps.h"
// Reserve internal RAM for RF history.
static void *role_storage(size_t bytes)
{
    void *storage = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_ERROR_CHECK(storage ? ESP_OK : ESP_ERR_NO_MEM);
    return storage;
}
#endif

static bool interrupted;
#ifdef CONFIG_IDF_TARGET_ESP32C3
static int64_t check_at;
static bool poll_capture()
{
    if (radio_driver.hasPacket()) return true;
    const auto now = esp_timer_get_time();
    if (now < check_at) return false;
    if (!glora_busy()) return true;
    if (now < check_at + 3000000) return false;
    interrupted = true;
    return true;
}
#else
static MyMesh *running_mesh;
static int64_t check_at, stop_by;
static bool poll_capture()
{
    // A new capture clears all FFT history. Polling the scheduler must
    // not end reception while a preamble is still accumulating.
    const auto now = esp_timer_get_time();
    if (radio_driver.hasPacket()) {
        if (radio_driver.queueFull() || !glora_busy()) return true;
        if (!stop_by) stop_by = now + 3000000;
    }
    if (!stop_by) {
        if (now < check_at) return false;
        check_at = now + 24000;
        if (!glora_busy()) radio_driver.sampleChannel();
        if (!Serial.available() && !running_mesh->hasPendingWork() && !automatic->due(millis())) return false;
        // Bound delivery latency from the first outstanding event, not
        // from capture start. A maximum SF8/62.5 frame lasts 2.32 s.
        stop_by = now + 3000000;
    }
    if (!glora_busy()) return true;
    if (now < stop_by) return false;
    interrupted = true;
    return true;
}
#endif

static void accept(const uint8_t *payload, unsigned length, const glora_signal *signal)
{
    if (signal) radio_driver.accept(payload, length, *signal);
}

#if !MC_COMPANION
#include "repeater_cli.h"
#include "repeater_init.h"
#endif

extern "C" void app_main()
{
#ifndef CONFIG_IDF_TARGET_ESP32C3
    void *mesh_storage = role_storage(sizeof(MyMesh));
#if MC_COMPANION
    void *interface_storage = role_storage(sizeof(UsbFrames));
    auto &interface = *new (interface_storage) UsbFrames;
#endif
    glora_init(accept, poll_capture);
    // UsbFrames already buffers 8 KiB of outgoing data.
    constexpr unsigned usb_buffer = 2048;
#else
    constexpr unsigned usb_buffer = 8192;
#endif
    usb_serial_jtag_driver_config_t config{.tx_buffer_size = usb_buffer, .rx_buffer_size = usb_buffer};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
    if (!SPIFFS.begin()) {
        ESP_LOGE(tag, "Cannot mount MeshCore storage");
#if !MC_COMPANION
        Serial.println("Error: cannot mount MeshCore storage");
#endif
        return;
    }
    if (rtc_clock.getCurrentTime() < 1715770351)
        rtc_clock.setCurrentTime(1715770351);
    mesh_random_init();
#ifdef CONFIG_IDF_TARGET_ESP32C3
    glora_init(accept, poll_capture);
#endif
    if (!radio_driver.setParams(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR)) {
        ESP_LOGE(tag, "Cannot configure RF");
        return;
    }
#ifdef CONFIG_IDF_TARGET_ESP32C3
    if (File settings = SPIFFS.open("/radio.c3"))
        radio_driver.loadPower(settings.read() - 5);
#else
    if (File settings = SPIFFS.open("/radio.pbus")) {
        const int value = settings.read();
        if (value >= 0) radio_driver.setPbus(value);
    }
#endif
    sensors.begin();
#if MC_COMPANION
    DataStore store(SPIFFS, rtc_clock);
#ifdef CONFIG_IDF_TARGET_ESP32C3
    // The application is idle while capture owns the two ADC banks.
    // Leave permanent SRAM to the capture task and its history.
    constexpr unsigned offset = (sizeof(MyMesh) + 15u) & ~15u;
    static_assert(offset + sizeof(UsbFrames) <= 32768);
    auto &mesh = *new ((void *)0x3fca0000) MyMesh(radio_driver, forwarding_random, rtc_clock, tables, store);
    auto &interface = *new ((void *)(0x3fca0000 + offset)) UsbFrames;
#else
    auto &mesh = *new (mesh_storage) MyMesh(radio_driver, forwarding_random, rtc_clock, tables, store);
#endif
    store.begin();
    mesh.begin();
    mesh.startInterface(interface);
#else
#ifdef CONFIG_IDF_TARGET_ESP32C3
    static_assert(sizeof(MyMesh) <= 32768);
    auto &mesh = *new ((void *)0x3fca0000) MyMesh(board, radio_driver, scheduler_clock, forwarding_random, rtc_clock, tables);
#else
    auto &mesh = *new (mesh_storage) MyMesh(board, radio_driver, scheduler_clock, forwarding_random, rtc_clock, tables);
#endif
    if (!begin_repeater(mesh, SPIFFS)) return;
#endif

#ifndef CONFIG_IDF_TARGET_ESP32C3
    running_mesh = &mesh;
#endif
    AutoFreqcal calibration;
    automatic = &calibration;
    calibration.begin(SPIFFS, radio_driver.activeProfile(), millis());
    for (;;) {
#if MC_COMPANION
        interface.loop();
#else
        check_cli(mesh, Serial);
#endif
        mesh.loop();
        // If TX just completed, acknowledge it before blocking in another capture.
        if (radio_driver.isSendComplete()) mesh.loop();
        if (calibration.due(millis()) && !radio_driver.hasPacket() && !radio_driver.isSendComplete() &&
            !glora_busy())
            calibration.run(radio_driver.activeProfile(), millis());
#ifndef CONFIG_IDF_TARGET_ESP32C3
        stop_by = 0;
#endif
        check_at = esp_timer_get_time() + 24000;
        interrupted = false;
        const auto detected = glora_stats()->detected;
        const bool ok = glora_poll(0) == 0;
        radio_driver.endCapture(ok, interrupted, glora_stats()->detected != detected);
        if (!ok) delay(5);
#ifdef CONFIG_IDF_TARGET_ESP32C3
        else delay(1);  // Let the idle task feed its watchdog.
#endif
    }
}
