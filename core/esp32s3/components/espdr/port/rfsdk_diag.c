/*
 * Diagnostics of the SDK image for the host, for the acceptance on the bench
 * (docs/SDK_PORT_2026-12-09.md, section 12): heap and stacks.
 *
 * The vendor's command loop (main.c) sends every operation it does not know to radio_set(),
 * which answers CTL_UNKNOWN_OP. That is the one place where operations can be added without
 * touching a vendor source: the linker wraps radio_set(), and this file answers the operation
 * codes 112..127 before passing everything else on. The codes are mirrored in
 * s3_sdk/tools/diag.py; 100/101 belong to the dump-engine probe (s3_probe/dumpprobe.h).
 */
#include <stdint.h>

#include "control.h"
#include "board.h"
#include "link.h"
#include "lora_demod.h"
#include "narrowband.h"
#include "radio.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lora_agc.h"
#include "rfsdk_diag.h"

unsigned __real_radio_set(unsigned op, uint32_t value, uint32_t *effective);

unsigned __wrap_radio_set(unsigned op, uint32_t value, uint32_t *effective)
{
    switch (op) {
#ifdef ESPDR_STANDARD_PHY
    case NBLORA_BW:
        if (value && lora_demod_set_bandwidth(value))
            return CTL_BAD_ARGUMENT;
        *effective = lora_demod_bandwidth();
        return CTL_OK;
#if LORA_RX_PRECISION
    case NBLORA_CLOCK:
        if (value && (!(value & 0x80000000u) || (value & 0x7fff0000u) ||
                      lora_demod_set_clock_trim((int16_t)value)))
            return CTL_BAD_ARGUMENT;
        *effective = (uint32_t)lora_demod_clock_trim();
        return CTL_OK;
#endif
#endif
#if LORA_AGC
    case RFSDK_AGC: {
        unsigned mode = value & 3u;
        if (mode == 1u) {
            if ((radio_stat(ESP_STAT_AUTOMATIC) & 3u) != 3u)
                return CTL_BAD_ARGUMENT;
            unsigned status = __real_radio_set(ESP_SET_GAIN, lora_agc_clamp(value >> 8), effective);
            if (status != CTL_OK)
                return status;
        }
        unsigned gain = lora_agc_state.enabled || lora_agc_state.hold_steps ?
                        lora_agc_state.gain : radio_stat(ESP_STAT_GAIN);
        lora_agc_set_gain(mode == 1u ? *effective : gain);
        lora_agc_enable(mode);
        *effective = (lora_agc_enabled() << 8) | lora_agc_stat(LORA_AGC_STAT_GAIN);
        return CTL_OK;
    }
    case RFSDK_AGC_STAT:
        if (value >= LORA_AGC_STAT_COUNT && value > 11u) /* 8..11: the platform's registers */
            return CTL_BAD_ARGUMENT;
        *effective = lora_agc_stat(value);
        return CTL_OK;
    case RFSDK_AGC_FORCE:
        if (value > 127u)
            return CTL_BAD_ARGUMENT;
        lora_agc_force(value);
        *effective = value;
        return CTL_OK;
#endif
#ifdef ESPDR_RX_HEAP
    case 127:
        *effective = heap_caps_check_integrity_all(false);
        return CTL_OK;
#endif
    case RFSDK_RESET:
        if (value > 1u)
            return CTL_BAD_ARGUMENT;
        *effective = value ? (uint32_t)(esp_timer_get_time() / 1000) :
                     ((uint32_t)esp_rom_get_reset_reason(0) << 8) | (uint32_t)esp_reset_reason();
        return CTL_OK;
    case RFSDK_INFO:
        *effective = RFSDK_INFO_VALUE;
        return CTL_OK;
    case RFSDK_HEAP_FREE:
        *effective = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        return CTL_OK;
    case RFSDK_HEAP_MIN:
        *effective = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        return CTL_OK;
    case RFSDK_LARGEST_FREE:
        *effective = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        return CTL_OK;
    case RFSDK_STACK_HWM:
        *effective = uxTaskGetStackHighWaterMark(NULL); /* the task that owns the command loop */
        return CTL_OK;
    case RFSDK_CORE1_STACK_HWM:
        *effective = rf_core1_stack_unused();
        return CTL_OK;
    default:
        return __real_radio_set(op, value, effective);
    }
}
