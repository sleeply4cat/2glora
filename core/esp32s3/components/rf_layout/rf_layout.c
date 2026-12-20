/* Two-bank RX only reserves the two whole hardware grants. ESP-IDF owns
 * the remaining SRAM, including the startup stack it releases in app_main.
 * The legacy layout below instead reserves the entire dump address range.
 *
 * The ADC sample dump engine of the ESP32-S3 writes its four 64 KiB banks at fixed addresses
 * (board.h: 0x3FCB0000..0x3FCF0000). Under ESP-IDF that range is heap: 250 KiB of a 363 KiB
 * heap lies inside the banks, and every allocation would land where the engine writes. The
 * range is taken out of the heaps here with SOC_RESERVE_MEMORY_REGION, the IDF heap initialiser
 * subtracts it from the heap regions (heap/port/memory_layout_utils.c).
 *
 * The range ends at the ROM layout's own value (ets_rom_layout_p->dram0_rtos_reserved_start of
 * this ROM version), not at IDF's APP_USABLE_DRAM_END: between the two lies 22 KiB of bank 3
 * that IDF would otherwise hand to the heap as the "startup stack" region in app_main.
 * Reserving past the ROM's value aborts at boot in IDF's own overlap check.
 *
 * GOTCHA: the entry lives in the section this file emits, and a member of an archive is only
 * extracted when something references a symbol in it. Without a reference the link succeeds
 * and the reservation is silently absent. Hence rf_layout_init() (app_main calls it) and the
 * ASSERT on the table size in ld/sram_guard.ld. (docs/SDK_PORT_2026-12-09.md, section 4.)
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "board.h"
#include "sdkconfig.h"
#ifdef LORA_DEM_SPLIT_HISTORY
#include "lora_demod.h"
#if !CONFIG_ESP32S3_DATA_CACHE_16KB && !CONFIG_ESP32S3_DATA_CACHE_32KB
#error "The LoRa history requires the dedicated 32 KiB DRAM region"
#endif
#endif
#include "heap_memory_layout.h"
#include "rom/rom_layout.h"

#ifdef ESPDR_RX_HEAP
#include "esp_heap_caps.h"
#include "stream.h"
#define RF_BANKS_END (CAPTURE_BANK_BASE + 2u * CAPTURE_BANK_BYTES)
#define RF_RESERVED_END RF_BANKS_END

static void *rx_alloc(unsigned bytes)
{
    void *p = heap_caps_aligned_calloc(16, 1, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!p)
        abort();
    return p;
}
#else
#define RF_BANKS_END (CAPTURE_BANK_BASE + CAPTURE_BANKS * CAPTURE_BANK_BYTES) /* 0x3FCF0000 */
#define RF_RESERVED_END 0x3FCEEE34u /* ets_rom_layout_p->dram0_rtos_reserved_start, measured 2026-12-09 */

#endif
SOC_RESERVE_MEMORY_REGION(CAPTURE_BANK_BASE, RF_RESERVED_END, rf_dump_banks);

#if defined(LORA_DEM_SPLIT_HISTORY) && !defined(ESPDR_RX_HEAP)
SOC_RESERVE_MEMORY_REGION(LORA_PHASE1_DRAM_BASE, LORA_PHASE1_DRAM_BASE + LORA_DEM_RING_BYTES, lora_phase1);
#endif

/* Run before the first capture; a failure halts with a message on the IDF console. */
void rf_layout_init(void)
{
#ifndef ESPDR_RX_HEAP
    if ((intptr_t)ets_rom_layout_p->dram0_rtos_reserved_start > RF_RESERVED_END)
        abort(); /* this ROM reserves less than expected: heap memory would lie in bank 3 */

#endif
    soc_memory_region_t regions[48];
    size_t count = soc_get_available_memory_regions(regions);
    for (size_t i = 0; i < count; i++) {
        intptr_t end = regions[i].start + (intptr_t)regions[i].size;
        if (regions[i].start < RF_BANKS_END && end > CAPTURE_BANK_BASE)
            abort();
#if defined(LORA_DEM_SPLIT_HISTORY) && !defined(ESPDR_RX_HEAP)
        if (regions[i].start < LORA_PHASE1_DRAM_BASE + LORA_DEM_RING_BYTES && end > LORA_PHASE1_DRAM_BASE)
            abort();
#endif
    }
#ifdef ESPDR_RX_HEAP
    lora_allocate_rx(rx_alloc);
    stream_allocate_rx(rx_alloc);
#endif
}
