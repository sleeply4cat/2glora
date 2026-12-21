#include "c3_radio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static glora_config cfg = {2447000000u, 125000, 7, 5, 7};
static bool pending(void) { return usb_serial_jtag_ll_rxfifo_data_available(); }

static void output(const char *str)
{
    const TickType_t start = xTaskGetTickCount();
    while (*str) {
        size_t n = strlen(str);
        if (n > 63) n = 63;
        if (!usb_serial_jtag_ll_txfifo_writable()) {
            if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(25)) return;
            vTaskDelay(1);
            continue;
        }
        str += usb_serial_jtag_ll_write_txfifo((const uint8_t *)str, n);
        usb_serial_jtag_ll_txfifo_flush();
    }
}

static void packet(const uint8_t *data, unsigned length, const struct glora_signal *sig)
{
    if (!data) return;
    char line[600];
    int n = snprintf(line, sizeof line, "RX %ld %d %d ", (long)sig->cfo_hz, sig->snr_q2, sig->rssi);
    for (unsigned i = 0; i < length; ++i) n += sprintf(line + n, "%02x", data[i]);
    strcpy(line + n, "\n");
    output(line);
}

static void command(char *line)
{
    char result[220];
    if (!strcmp(line, "capture")) { c3_capture_stats(result, sizeof result); output(result); return; }
    if (!strcmp(line, "rt")) { c3_timing(result, sizeof result); output(result); return; }
    if (!strcmp(line, "info")) {
        const struct glora_rx_stats *s = glora_stats();
        snprintf(result, sizeof result, "C3 %lu %lu %u %u %d gain=%u level=%d peak=%u rx=%u hdr=%u crc=%u gaps=%u lost=%u rxirq=%u txirq=%u max=%u\n",
                 cfg.hz, cfg.bandwidth, cfg.sf, cfg.cr, cfg.power,
                 c3_gain(), c3_level(false), c3_peak_cycles(), s->decoded, s->detected, s->failed, s->gaps, s->lost, c3_irq_count(true), c3_irq_count(false), c3_irq_max());
        output(result);
        return;
    }
    if (!strncmp(line, "set ", 4)) {
        unsigned long hz, bw;
        unsigned sf, cr;
        int power;
        char extra;
        if (sscanf(line + 4, "%lu %lu %u %u %d %c", &hz, &bw, &sf, &cr, &power, &extra) == 5 &&
            sf <= 8 && cr <= 8 && power >= -5 && power <= 20) {
            glora_config next = {hz, bw, sf, cr, power};
            if (glora_configure(&next, 0)) { cfg = next; output("OK\n"); return; }
        }
    }
    if (!strncmp(line, "tx ", 3)) {
        uint8_t payload[255];
        unsigned n = strlen(line + 3);
        if (n && !(n & 1) && n <= 510 && strspn(line + 3, "0123456789abcdefABCDEF") == n) {
            for (unsigned i = 0; i < n / 2; ++i) {
                char pair[] = {line[3 + 2*i], line[4 + 2*i], 0};
                payload[i] = strtoul(pair, NULL, 16);
            }
            uint32_t late = 0;
            unsigned status = glora_send(&cfg, payload, n / 2, &late);
            snprintf(result, sizeof result, "TX %u late=%lu skipped=%lu\n", status, late & 65535, late >> 16);
            output(result);
            return;
        }
    }
    output("ERR\n");
}

void app_main(void)
{
    glora_init(packet, pending);
    if (!glora_configure(&cfg, 0)) abort();
    char line[520];
    size_t used = 0;
    for (;;) {
        uint8_t byte;
        bool read_any = false;
        while (usb_serial_jtag_ll_read_rxfifo(&byte, 1)) {
            read_any = true;
            if (byte == '\n') {
                if (used < sizeof line) { line[used] = 0; command(line); }
                else output("ERR\n");
                used = 0;
            } else if (byte != '\r' && used < sizeof line) line[used++] = byte;
        }
        // A full USB OUT block may end partway through a command. Give
        // the next block one tick before starting another capture window.
        // A stalled or disconnected host cannot hold off RX indefinitely.
        if (!read_any || !used) glora_poll(24);
        vTaskDelay(1);
    }
}
