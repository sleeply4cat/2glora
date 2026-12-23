/* The aligned projection store belongs exclusively to GDMA after initialization. */
#include "esp_private/gdma.h"
#include "hal/gdma_ll.h"
#include "hal/dma_types.h"
#include "esp_cache.h"

/* Only the AIR14 pump uses this channel pair. Both descriptors live
 * in internal RAM and are recycled only after the RX EOF. */
static dma_descriptor_t source, sink;
static int channel;

static inline void copy_start(void *dst, void *src)
{
    source = (dma_descriptor_t){.dw0 = {.size = 512, .length = 512, .suc_eof = 1, .owner = 1}, .buffer = src};
    sink = (dma_descriptor_t){.dw0 = {.size = 512, .owner = 1}, .buffer = dst};
    gdma_ll_rx_reset_channel(&GDMA, channel);
    gdma_ll_tx_reset_channel(&GDMA, channel);
    gdma_ll_rx_clear_interrupt_status(&GDMA, channel, GDMA_LL_RX_EVENT_MASK);
    gdma_ll_tx_clear_interrupt_status(&GDMA, channel, GDMA_LL_TX_EVENT_MASK);
    gdma_ll_rx_set_desc_addr(&GDMA, channel, (uintptr_t)&sink);
    gdma_ll_tx_set_desc_addr(&GDMA, channel, (uintptr_t)&source);
    __asm__ volatile("memw" ::: "memory");
    gdma_ll_rx_start(&GDMA, channel);
    gdma_ll_tx_start(&GDMA, channel);
}

static inline void copy_end(void)
{
    unsigned start = NOW();
    while (!(gdma_ll_rx_get_interrupt_status(&GDMA, channel, true) & GDMA_LL_EVENT_RX_SUC_EOF))
        ESP_ERROR_CHECK(NOW() - start < 2400000 ? ESP_OK : ESP_ERR_TIMEOUT);
    __asm__ volatile("memw" ::: "memory");
    ESP_ERROR_CHECK(sink.dw0.length == 512 ? ESP_OK : ESP_ERR_INVALID_SIZE);
}

static void init_transfer(void)
{
    gdma_channel_handle_t tx, rx;
    gdma_channel_alloc_config_t cfg = {.direction = GDMA_CHANNEL_DIRECTION_TX, .flags.reserve_sibling = 1};
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&cfg, &tx));
    cfg = (gdma_channel_alloc_config_t){.direction = GDMA_CHANNEL_DIRECTION_RX, .sibling_chan = tx};
    ESP_ERROR_CHECK(gdma_new_ahb_channel(&cfg, &rx));
    ESP_ERROR_CHECK(gdma_get_channel_id(tx, &channel));
    uint32_t mask;
    ESP_ERROR_CHECK(gdma_get_free_m2m_trig_id_mask(tx, &mask));
    ESP_ERROR_CHECK(mask ? ESP_OK : ESP_ERR_NOT_FOUND);
    gdma_trigger_t trig = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
    trig.instance_id = __builtin_ctz(mask);
    ESP_ERROR_CHECK(gdma_connect(rx, trig));
    ESP_ERROR_CHECK(gdma_connect(tx, trig));
    gdma_transfer_config_t transfer = {.max_data_burst_size = 64, .access_ext_mem = true};
    ESP_ERROR_CHECK(gdma_config_transfer(tx, &transfer));
    ESP_ERROR_CHECK(gdma_config_transfer(rx, &transfer));

    /* Transfer ownership of all cache lines once, before the first write. */
    ESP_ERROR_CHECK(esp_cache_msync(q->fft, 8 * sizeof *q->fft,
                                   ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE));
}
