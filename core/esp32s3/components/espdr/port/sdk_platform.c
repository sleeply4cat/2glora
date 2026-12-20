/*
 * The esp32-sdr-trx platform interface (firmware/src/platform.h) on ESP-IDF.
 *
 * The vendor's freestanding runtime (platform.c, startup.S, vectors.S, libc.c, memory.ld) is
 * replaced, without touching the vendor sources, by this file, core1_entry.S,
 * capture_run_mask.c, the espdr_libc and rf_layout components and sdkconfig.defaults. What the
 * RAM image got by running without an OS comes from the configuration: 240 MHz, the system
 * timer and the watchdogs are ESP-IDF's (the interrupt and task watchdogs are off).
 *
 * The USB-Serial/JTAG peripheral is still polled register by register: no driver owns it and
 * the IDF console is on UART0.
 */
#include "platform.h"

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/cpu_utility_ll.h"
#include "hal/systimer_ll.h"
#include "soc/usb_serial_jtag_reg.h"

#include "rfsdk_diag.h" /* core 1's stack, with a usage probe */

#define CPU_MHZ 240
#define USB_PACKET_BYTES 64
#define USB_WRITE_TIMEOUT_CYCLES (CPU_MHZ * 50000u) /* 50 ms per packet */
#define CORE1_START_TIMEOUT_US 50000u

extern void ets_set_appcpu_boot_addr(uint32_t address); /* ROM */
extern void ets_efuse_get_mac(uint8_t *mac);              /* ROM, as in the vendor's platform.c */

void rf_core1_entry(void); /* core1_entry.S */

volatile uint32_t core1_alive;

void platform_init(void)
{
    /* Nothing left for the application: see the file comment. */
}

/* Unrecoverable error: '!' to the host, then stop (the vendor's fatal_error). */
void IRAM_ATTR rf_fatal(void)
{
    REG(USB_SERIAL_JTAG_EP1_REG) = '!';
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
    for (;;) {
    }
}

/* FreeRTOS is built single-core (CONFIG_FREERTOS_UNICORE): core 1 belongs to the capture
 * loop of the vendor's core1_main(), as in the RAM image. It starts into rf_core1_entry. */
#define RF_CORE1_STACK_BYTES ((unsigned)(rf_core1_stack_top - rf_core1_stack))

void start_core1(void)
{
    /* Fill the stack with a pattern, so that rf_core1_stack_unused() can tell how far the
     * capture loop ever descended (RFSDK_CORE1_STACK_HWM). */
    for (unsigned i = 0; i < RF_CORE1_STACK_BYTES; i++)
        rf_core1_stack[i] = 0xA5;
    /* The sequence ESP-IDF itself uses to start core 1 (esp_system/port/cpu_start.c). */
    esp_cpu_unstall(1);
    cpu_utility_ll_enable_clock_and_reset_app_cpu();
    ets_set_appcpu_boot_addr((uint32_t)rf_core1_entry);
    int64_t started = esp_timer_get_time();
    while (!core1_alive) {
        if (esp_timer_get_time() - started > CORE1_START_TIMEOUT_US)
            rf_fatal(); /* the RAM image would wait forever; the host sees '!' instead of silence */
    }
}

/* Bytes of core 1's stack that no call chain has touched. Valid between runs; the deepest
 * descent of the capture loop stays visible below the idle frames. */
unsigned rf_core1_stack_unused(void)
{
    unsigned i = 0;
    while (i < RF_CORE1_STACK_BYTES && rf_core1_stack[i] == 0xA5)
        i++;
    return i;
}

IRAM_ATTR uint64_t timer_ticks(void)
{
    systimer_ll_counter_snapshot(&SYSTIMER, 0);
    while (!systimer_ll_is_counter_value_valid(&SYSTIMER, 0)) {
    }
    return ((uint64_t)systimer_ll_get_counter_value_high(&SYSTIMER, 0) << 32) |
           systimer_ll_get_counter_value_low(&SYSTIMER, 0);
}

/* Cycle-counter delay. The ROM delay routine keeps its calibration in SRAM
 * that the capture ring overwrites, so it must not be used after a capture. */
IRAM_ATTR void delay_us(uint32_t us)
{
    uint32_t start = cpu_cycles();
    while (cpu_cycles() - start < us * CPU_MHZ) {
    }
}

/* Bulk IN packets are flushed every 64 bytes and at the end of each write.
 * A write gives up after 50 ms without host progress, so a disconnected
 * host cannot wedge the firmware. */
IRAM_ATTR void serial_write(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    unsigned in_packet = 0;
    uint32_t waiting_since = cpu_cycles();
    while (size) {
        if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) {
            if (cpu_cycles() - waiting_since > USB_WRITE_TIMEOUT_CYCLES)
                return;
            continue;
        }
        REG(USB_SERIAL_JTAG_EP1_REG) = *bytes++;
        size--;
        if (++in_packet == USB_PACKET_BYTES) {
            REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
            in_packet = 0;
            waiting_since = cpu_cycles();
        }
    }
    /* A write ending exactly on a packet boundary needs a zero-length packet
     * to complete the host's transfer; shorter final packets end it anyway. */
    if (!in_packet) {
        waiting_since = cpu_cycles();
        while (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
            if (cpu_cycles() - waiting_since > USB_WRITE_TIMEOUT_CYCLES)
                return;
    }
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
}

IRAM_ATTR bool serial_try_write(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return false;
    for (size_t i = 0; i < size && (REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE); i++)
        REG(USB_SERIAL_JTAG_EP1_REG) = bytes[i];
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
    return true;
}

IRAM_ATTR bool serial_rx_pending(void)
{
    return REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL;
}

IRAM_ATTR int serial_try_read(void)
{
    if (!serial_rx_pending())
        return -1;
    return REG(USB_SERIAL_JTAG_EP1_REG) & 0xFF;
}

/* Only the command loop can yield. The TX loop must poll without waiting between records. */
int serial_read(void)
{
    int byte = serial_try_read();
    if (byte < 0)
        vTaskDelay(1);
    return byte;
}

#ifdef ESPDR_TX_CORE1
void platform_yield(void) { vTaskDelay(1); }
#endif

void read_mac(uint8_t mac[6]) { ets_efuse_get_mac(mac); }
