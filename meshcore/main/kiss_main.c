#include <string.h>
#include <math.h>
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "modem.h"
#ifdef CONFIG_IDF_TARGET_ESP32C3
#include "c3_radio.h"
#include "esp_cpu.h"
#include "driver/temperature_sensor.h"
#include "hal/usb_serial_jtag_ll.h"
#define BOARD_NAME "2glora ESP32-C3"
#define cpu_cycles esp_cpu_get_cycle_count
#define kiss_level c3_level
static int kiss_packet_level(const struct glora_signal *sig) { return sig->rssi; }
static int serial_try_read(void)
{
    uint8_t b;
    return usb_serial_jtag_ll_read_rxfifo(&b, 1) ? b : -1;
}
static bool serial_try_write(const uint8_t *p, size_t n)
{
    if (!usb_serial_jtag_ll_txfifo_writable()) return false;
    unsigned written = usb_serial_jtag_ll_write_txfifo(p, n);
    usb_serial_jtag_ll_txfifo_flush();
    return written == n;
}
#else
#define BOARD_NAME "2glora ESP32-S3"
#include "soc/sens_struct.h"
#include "s3_radio.h"
#include "control.h"
#include "capture.h"
#include "lora_agc.h"
#include "lora_demod.h"
#include "narrowband.h"
#include "platform.h"
#include "radio.h"
#include "stream.h"

extern unsigned kiss_tx_code(int);
extern void kiss_power_reset(void);
extern void kiss_sample(unsigned, bool);
extern int kiss_level(bool);
extern int kiss_packet_level(const struct glora_signal *);
#endif
static glora_config phy;

static kiss_radio profile = KISS_DEFAULT_RADIO;
static bool retune = true, restarting;

static const uint8_t *packet;
static uint8_t packet_length;
static int completion;
typedef struct { uint8_t len, payload[255]; int16_t snr_db_q2; int32_t cfo_hz; } Frame;
static Frame incoming[2];
static struct glora_signal signals[2];
static unsigned head, tail, errors;
static int32_t last_cfo;
static bool cfo_valid;
static uint32_t last_frame;
static int16_t temperature;
static bool cooling;
static uint32_t sampled_at;

enum { STOP_TENTHS = 850, RESUME_TENTHS = 750 };

#ifdef CONFIG_IDF_TARGET_ESP32C3
static void sample_temperature(void)
{
    static temperature_sensor_handle_t sensor;
    float value;
    temperature = INT16_MIN;
    if (!sensor) {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
        ESP_ERROR_CHECK(temperature_sensor_install(&cfg, &sensor));
        ESP_ERROR_CHECK(temperature_sensor_enable(sensor));
    }
    if (temperature_sensor_get_celsius(sensor, &value) == ESP_OK)
        temperature = lroundf(value * 10);
    sampled_at = esp_timer_get_time() / 1000;
}
#define poll_temperature sample_temperature
#else
static unsigned sample_count, sample_sum;
static void update_temperature(unsigned raw)
{
    temperature = raw && raw < 4080 ? lroundf(raw * (4.386f / 16) + 73.6f) : INT16_MIN;
    sampled_at = esp_timer_get_time() / 1000;
    sample_count = sample_sum = 0;
}

static void sample_temperature(void)
{
    update_temperature(radio_tx_temp(1) & 0xffffff);
}

static void poll_temperature(void)
{
    if (cooling) {
        sample_temperature();
        return;
    }
    SENS.sar_tctrl.tsens_dump_out = 1;
    unsigned start = cpu_cycles();
    while (!SENS.sar_tctrl.tsens_ready) {
        if (cpu_cycles() - start > 2400) {
            SENS.sar_tctrl.tsens_dump_out = 0;
            update_temperature(0);
            return;
        }
    }
    SENS.sar_tctrl.tsens_dump_out = 0;
    sample_sum += SENS.sar_tctrl.tsens_out;
    if (++sample_count == 16) update_temperature(sample_sum);
}

#endif
static uint32_t milliseconds(void) { return esp_timer_get_time() / 1000; }
static bool busy(void) { return cooling || glora_busy() != 0; }
static void reset_gain(void) { retune = true; }
static void reboot(void) { restarting = true; }
static int poll_tx(void) { return completion; }
static void random_bytes(uint8_t *data, size_t size) { esp_fill_random(data, size); }

static size_t write_usb(const uint8_t *bytes, size_t length)
{
    if (length > 63) length = 63;
    return serial_try_write(bytes, length) ? length : 0;
}

static bool configure(const kiss_radio *config)
{
#ifdef CONFIG_IDF_TARGET_ESP32C3
    if (config->power < -5 || config->power > 20) return false;
    phy = *config;
#else
    unsigned code = kiss_tx_code(config->power);
    if (!code) return false;
    phy = *config;
    phy.power = code;
#endif
    if (profile.sf != config->sf) retune = true;
    if (profile.hz != config->hz || profile.bandwidth != config->bandwidth) {
        retune = true;
        cfo_valid = false;
    }
    profile = *config;
    return true;
}

static bool stage(const uint8_t *data, uint8_t length)
{
    if (cooling) return false;
    packet = data;
    packet_length = length;
    completion = -1;
    return true;
}

static int telemetry(uint8_t command, uint8_t permissions, uint8_t *reply)
{
    if (command == 21 && !(permissions & 4)) return 0;
    if (command != 20 && command != 21) return -KISS_MISSING;
    int16_t tenths = temperature;
    if (tenths == INT16_MIN) return command == 21 ? 0 : -KISS_MISSING;
    if (command == 20) {
        memcpy(reply, &tenths, sizeof tenths);
        return sizeof tenths;
    }
    reply[0] = 1;
    reply[1] = 0x67;
    reply[2] = (uint16_t)tenths >> 8;
    reply[3] = (uint8_t)tenths;
    if (cfo_valid) {
        int16_t units = last_cfo / 10;
        reply[4] = 2;
        reply[5] = 0x02;
        reply[6] = (uint16_t)units >> 8;
        reply[7] = (uint8_t)units;
        return 8;
    }
    return 4;
}

static const kiss_driver driver = {
    BOARD_NAME, milliseconds, write_usb, random_bytes, configure, busy,
    stage, reset_gain, reboot, telemetry, poll_tx, kiss_level
};

static void IRAM_ATTR record(const uint8_t *data, unsigned length, const struct glora_signal *signal)
{
    unsigned next = __atomic_load_n(&head, __ATOMIC_RELAXED);
    if (!length ||
        next - __atomic_load_n(&tail, __ATOMIC_ACQUIRE) >= 2) {
        __atomic_fetch_add(&errors, 1, __ATOMIC_RELAXED);
        return;
    }
    Frame *out = &incoming[next % 2];
    out->len = length;
    signals[next % 2] = *signal;
    out->snr_db_q2 = signal->snr_q2;
    out->cfo_hz = signal->cfo_hz;
    memcpy(out->payload, data, length);
    __atomic_store_n(&head, next + 1, __ATOMIC_RELEASE);
}

static bool poll_modem(void)
{
    static uint32_t last, counted;
    uint32_t now = cpu_cycles();
    if (now - last < 60000) return false;
    last = now;
#ifndef CONFIG_IDF_TARGET_ESP32C3
    static uint32_t sampled;
    if (!cooling && !retune && !packet && now - sampled >= 1200000) {
        sampled = now;
        kiss_sample(profile.bandwidth, !busy() && head == tail);
    }
#endif
    unsigned seen = __atomic_load_n(&errors, __ATOMIC_RELAXED);
    while (counted != seen) {
        counted++;
        kiss_rx_error();
    }
    unsigned index = __atomic_load_n(&tail, __ATOMIC_RELAXED);
    if (index != __atomic_load_n(&head, __ATOMIC_ACQUIRE)) {
        Frame *frame = &incoming[index % 2];
        int snr = frame->snr_db_q2;
        last_cfo = frame->cfo_hz;
        last_frame = milliseconds();
        cfo_valid = true;
        kiss_received(frame->payload, frame->len, snr < -128 ? -128 : snr > 127 ? 127 : snr, kiss_packet_level(&signals[index % 2]));
        __atomic_store_n(&tail, index + 1, __ATOMIC_RELEASE);
    }
    for (unsigned byte = 0; byte < 128; ++byte) {
        int value = serial_try_read();
        if (value < 0) break;
        kiss_input(value);
    }
    kiss_tick();
    uint32_t ms = milliseconds();
    if (cfo_valid && ms - last_frame > 60000) cfo_valid = false;
    uint32_t elapsed = ms - sampled_at;
    if (elapsed >= 2000) poll_temperature();
    return packet || retune || restarting || temperature >= STOP_TENTHS || temperature == INT16_MIN;
}

static bool tune(void)
{
#ifndef CONFIG_IDF_TARGET_ESP32C3
    kiss_power_reset();
#endif
    return glora_configure(&phy, 0);
}

static void load_identity(void)
{
    nvs_handle_t storage;
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_open("kiss", NVS_READWRITE, &storage));
    uint8_t seed[32];
    size_t size = sizeof seed;
    esp_err_t result = nvs_get_blob(storage, "seed", seed, &size);
    if (result == ESP_ERR_NVS_NOT_FOUND) {
        esp_fill_random(seed, sizeof seed);
        ESP_ERROR_CHECK(nvs_set_blob(storage, "seed", seed, sizeof seed));
        ESP_ERROR_CHECK(nvs_commit(storage));
    } else {
        ESP_ERROR_CHECK(result);
        if (size != sizeof seed) abort();
    }
    nvs_close(storage);
    kiss_identity(seed);
    memset(seed, 0, sizeof seed);
}

void app_main(void)
{
    glora_init(record, poll_modem);
    configure(&profile);
    load_identity();
    sample_temperature();
    kiss_init(&driver, profile);

    for (;;) {
        if (restarting) {
            vTaskDelay(pdMS_TO_TICKS(80));
            esp_restart();
        }
        if (temperature >= STOP_TENTHS || temperature == INT16_MIN) {
            cooling = true;
            glora_sleep();
            if (packet) {
                packet = NULL;
                completion = 0;
            }
            while (!restarting && (temperature == INT16_MIN || temperature > RESUME_TENTHS)) {
                poll_modem();
                vTaskDelay(1);
            }
            glora_wake();
            sample_temperature();
            cooling = false;
            retune = true;
            continue;
        }
        if (retune) {
            if (!tune()) abort();
            retune = false;
        }
        if (packet) {
            uint32_t stats;
            completion = glora_send(&phy, packet, packet_length, &stats) == GLORA_OK;
            packet = NULL;
            kiss_tick();
        }
        if (glora_poll(0)) vTaskDelay(pdMS_TO_TICKS(100));
#ifdef CONFIG_IDF_TARGET_ESP32C3
        else vTaskDelay(1);  // Let the idle task feed its watchdog.
#endif
    }
}
