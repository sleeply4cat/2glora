#include <SPIFFS.h>
#include <helpers/ArduinoHelpers.h>
#include "MyMesh.h"
#include "target.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"

static constexpr char tag[] = "meshcore";
static StdRNG forwarding_random;
static ArduinoMillis scheduler_clock;
static SimpleMeshTables tables;

#if MC_COMPANION
#include "usb_frames.h"
static UsbFrames interface;
#else
static MyMesh repeater(board, radio_driver, scheduler_clock, forwarding_random, rtc_clock, tables);
#endif

static int64_t check_at;
static bool interrupted;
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
    usb_serial_jtag_driver_config_t config{.tx_buffer_size = 8192, .rx_buffer_size = 8192};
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
    glora_init(accept, poll_capture);
    if (!radio_driver.setParams(LORA_FREQ, LORA_BW, LORA_SF, LORA_CR)) {
        ESP_LOGE(tag, "Cannot configure RF");
        return;
    }
    if (File settings = SPIFFS.open("/radio.pbus")) {
        const int value = settings.read();
        if (value >= 0) radio_driver.setPbus(value);
    }

    sensors.begin();
#if MC_COMPANION
    DataStore store(SPIFFS, rtc_clock);
    static MyMesh mesh(radio_driver, forwarding_random, rtc_clock, tables, store);
    store.begin();
    mesh.begin();
    mesh.startInterface(interface);
#else
    MyMesh &mesh = repeater;
    if (!begin_repeater(mesh, SPIFFS)) return;
#endif

    for (;;) {
#if MC_COMPANION
        interface.loop();
#else
        check_cli(mesh, Serial);
#endif
        mesh.loop();
        // If TX just completed, acknowledge it before blocking in another capture.
        if (radio_driver.isSendComplete()) mesh.loop();
        check_at = esp_timer_get_time() + 24000;
        interrupted = false;
        const auto detected = glora_stats()->detected;
        const bool ok = glora_poll(0) == 0;
        radio_driver.endCapture(ok, interrupted, glora_stats()->detected != detected);
        if (!ok) delay(5);
    }
}
