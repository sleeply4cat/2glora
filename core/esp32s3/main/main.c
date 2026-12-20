/*
 * 2glora on the standard SDK: ESP-IDF start-up, then the vendor's firmware as it is.
 *
 * app_main() of the vendor (firmware/src/main.c) is the whole command loop, initialisation of
 * the link pins, of core 1 and of the radio included. It is compiled unmodified under the name
 * espdr_main (components/espdr) and runs here as the one task that owns the receiver. Core 1
 * is bare-metal: the vendor's start_core1() releases it into core1_main() as in the RAM image.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

void espdr_main(void); /* the vendor's app_main */
void rf_layout_init(void); /* the capture banks out of the heaps, and checked */

/* The RAM image gives this code 8 KiB of stack and never measured the need (GCC 13). */
#define COMMAND_TASK_STACK 16384
/* Below the system tasks (esp_timer runs at 22): between commands the loop sleeps one tick
   per empty poll, so core 0 stays available to everything that may be added later. */
#define COMMAND_TASK_PRIORITY 5

#ifndef ESPDR_STANDARD_PHY
static void command_task(void *argument)
{
    (void)argument;
    espdr_main(); /* never returns */
}
#endif

void app_main(void)
{
    rf_layout_init();
#ifdef ESPDR_STANDARD_PHY
    /* Reuse the SDK's 8 KiB main-task stack. Starting a second stack while
     * app_main is alive would squeeze PHY initialization out of the SF8 heap. */
    vTaskPrioritySet(NULL, COMMAND_TASK_PRIORITY);
    espdr_main();
#else
    if (xTaskCreatePinnedToCore(command_task, "iq_source", COMMAND_TASK_STACK, NULL, COMMAND_TASK_PRIORITY, NULL, 0) != pdPASS)
        abort();
#endif
}
