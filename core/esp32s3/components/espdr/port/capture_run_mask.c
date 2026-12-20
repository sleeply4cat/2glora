/*
 * capture_run() of the vendor's capture.c under ESP-IDF.
 *
 * In the RAM image nothing but our code ever runs. In the SDK image FreeRTOS keeps its tick,
 * its timers and its tasks, and none of that may run between the moment the dump engine
 * starts overwriting the ROM's working memory in capture bank 3 and the moment the ROM data is
 * restored: 1375 functions of the ROM use that memory, and a single interrupt handler that
 * reaches one of them (a log line, the UART, a timer callback) corrupts the ROM's state. So
 * the interrupts of core 0 are masked for the whole run; core 1 is bare-metal with interrupts
 * off for good (core1_entry.S). This is step 1 of docs/SDK_PORT_2026-12-09.md, section 6;
 * the FreeRTOS tick count is repaired afterwards.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "esp_timer.h"



unsigned __real_capture_run(unsigned seconds);

static void coprocessors_ready(void)
{
    /* The decimator uses the vector extension and the demodulator the FPU. ESP-IDF enables a
     * coprocessor for a task when the task first uses it, through an exception, and a task
     * that blocked comes back with the coprocessors disabled. Under the mask below that
     * exception can never be taken, so both are touched here, with interrupts on. */
    __asm__ volatile("mul.s f0, f0, f0" ::: "f0");
    __asm__ volatile("ee.zero.accx");
}

unsigned rfsdk_capture_run_masked(unsigned seconds)
{
#ifdef ESPDR_RX_UNMASK
    return __real_capture_run(seconds);
#else
    int64_t started = esp_timer_get_time();
    unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    unsigned status = __real_capture_run(seconds);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    /* The tick interrupt stayed pending for the whole run: FreeRTOS would count it once. */
    (void)xTaskCatchUpTicks((TickType_t)((esp_timer_get_time() - started) * CONFIG_FREERTOS_HZ / 1000000));
    return status;
#endif
}

unsigned __wrap_capture_run(unsigned seconds)
{
    coprocessors_ready();
    return rfsdk_capture_run_masked(seconds);
}
