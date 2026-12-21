#include "air14.h"
#include "esp_err.h"
/* Standalone SDK entry point. The command interpreter owns the receiver. */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

void espdr_main(void);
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
    air14_init();
    ESP_ERROR_CHECK(air14_ready() ? ESP_OK : ESP_ERR_NO_MEM);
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
