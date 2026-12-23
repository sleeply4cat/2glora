#ifdef GLORA_FREQCAL
#include "freqcal.h"
#else
#define fc_corrected(hz) (hz)
#endif
#include "s3_radio.h"
#include "air14.h"
#include "esp_err.h"

#include "capture.h"
#include "esp_timer.h"
#include "control.h"
#include "lora_agc.h"
#include "lora_demod.h"
#include "narrowband.h"
#include "radio.h"
#include "stream.h"

_Static_assert(GLORA_OK == CTL_OK && GLORA_INVALID == CTL_BAD_ARGUMENT &&
               GLORA_BUSY == CTL_BUSY && GLORA_FAILED == CTL_FAILED, "RF status ABI");

void rf_layout_init(void);

static glora_receiver packet_receiver;
static struct glora_rx_stats totals, previous;

static struct glora_rx_stats decoder_stats(void)
{
    return (struct glora_rx_stats){
        .detected = lora_demod_stat(LORA_STAT_DETECTED),
        .decoded = lora_demod_stat(LORA_STAT_DECODED),
        .failed = lora_demod_stat(LORA_STAT_FAILED),
        .rejected = lora_demod_stat(LORA_STAT_REJECTED),
        .gaps = lora_demod_stat(LORA_STAT_GAPS),
        .lost = lora_demod_stat(LORA_STAT_LOST),
    };
}

static void receive_packet(const lora_result *packet, unsigned slot)
{
    (void)slot;
    if (!packet_receiver) return;
    if (!(packet->flags & LORA_RESULT_CRC_OK)) {
        packet_receiver(NULL, 0, NULL);
        return;
    }
    const struct glora_signal signal = {
        packet->cfo_hz, packet->snr_db_q2, packet->quality_q4,
        lora_demod_window_power(1), lora_demod_history_scale_percent(), lora_agc_stat(LORA_AGC_STAT_GAIN), -128
    };
    packet_receiver(packet->payload, packet->len, &signal);
}

static bool (*stop_requested)(void);
static int64_t deadline;

static bool poll_capture(void)
{
    return (stop_requested && stop_requested()) || (deadline && esp_timer_get_time() >= deadline);
}

void glora_init(glora_receiver receiver, bool (*poll)(void))
{
    rf_layout_init();
    espdr_boot();
    air14_init();
    ESP_ERROR_CHECK(air14_ready() ? ESP_OK : ESP_ERR_NO_MEM);
    packet_receiver = receiver;
    stop_requested = poll;
    lora_demod_set_record_hook(receive_packet);
}

bool glora_configure(const glora_config *profile, int32_t offset)
{
    if (!profile || !glora_valid_frequency(profile->hz) ||
        !glora_valid_modulation(profile->bandwidth, profile->sf, profile->cr)) return false;
    const int64_t nominal = (int64_t)profile->hz + offset;
    if (nominal < TX_MIN_HZ || nominal > TX_MAX_HZ) return false;
    const uint32_t hz = fc_corrected((uint32_t)nominal);
    uint32_t effective;
    const bool ok = radio_set(ESP_SET_LO, hz, &effective) == CTL_OK &&
           radio_set(ESP_SET_RATE, ESP_RATE_16M, &effective) == CTL_OK &&
           radio_set(ESP_SET_WIDTH, 20, &effective) == CTL_OK &&
           radio_set(ESP_SET_FILTER, 48u | (48u << 8), &effective) == CTL_OK &&
           radio_set(ESP_SET_GAIN, LORA_AGC_GAIN_START, &effective) == CTL_OK &&
           stream_set(NB_SET_DECIM, 4, &effective) == CTL_OK &&
           stream_set(NB_SET_FORMAT, NB_FORMAT_CS8, &effective) == CTL_OK &&
           lora_demod_set(3u | (GLORA_PREAMBLE << 8) | (0x34u << 16)) == 0 &&
           lora_demod_set_sf(profile->sf) == 0 &&
           lora_demod_set_bandwidth(profile->bandwidth) == 0;
    // radio_set() disables AGC while the SDK boot gain (24) is outside
    // the law's range. Synchronize with the final hardware gain first.
    if (ok) {
        lora_agc_set_gain(LORA_AGC_GAIN_START);
        lora_agc_enable(1);
    }
    previous = decoder_stats();
    return ok;
}

unsigned glora_poll(unsigned window_ms)
{
    deadline = window_ms ? esp_timer_get_time() + 1000LL * window_ms : 0;
    capture_set_application_poll(window_ms ? poll_capture : stop_requested);
    const unsigned status = capture_run(0);
    const struct glora_rx_stats now = decoder_stats();
    // The coherent detector records verified synchronizations separately
    // and resets its counters at the start of each capture.
    totals.detected += now.detected - previous.detected + air14_coherent_detections();
    totals.decoded += now.decoded - previous.decoded;
    totals.failed += now.failed - previous.failed;
    totals.rejected += now.rejected - previous.rejected;
    totals.gaps += now.gaps - previous.gaps;
    totals.lost += now.lost - previous.lost;
    previous = now;
    // The probe queue resets on every capture, unlike the decoder counters.
    totals.probes += lora_demod_stat(LORA_STAT_PROBE_LOST);
    totals.checked += stream_stat(NB_STAT_ADC_CHECKED);
    totals.rails += stream_stat(NB_STAT_ADC_RAILS);
    totals.clipped += lora_demod_history_clipped();
    totals.overrange += lora_demod_cs8_overrange();
    if (status != CTL_OK)
        totals.captures++;
    return status;
}

const struct glora_rx_stats *glora_stats(void) { return &totals; }

void glora_reset_stats(void) { totals = (struct glora_rx_stats){0}; }

struct s3_agc s3_radio_agc(void)
{
    return (struct s3_agc){
        .enabled = lora_agc_enabled(),
        .gain = lora_agc_stat(LORA_AGC_STAT_GAIN),
        .noise = lora_agc_stat(LORA_AGC_STAT_NOISE),
        .peak = lora_agc_stat(LORA_AGC_STAT_PEAK),
        .clipped = lora_agc_stat(LORA_AGC_STAT_CLIPPED),
        .up = lora_agc_stat(LORA_AGC_STAT_UP),
        .down = lora_agc_stat(LORA_AGC_STAT_DOWN),
        .busy_steps = lora_agc_stat(LORA_AGC_STAT_BUSY_STEPS),
        .power = lora_demod_window_power(0),
        .scale = lora_demod_history_scale_percent(),
    };
}

bool glora_busy(void)
{
    return lora_demod_receiving();
}

unsigned glora_send(const glora_config *config, const uint8_t *data, unsigned length, uint32_t *stats)
{
    if (!config || !glora_valid_frequency(config->hz)) return CTL_BAD_ARGUMENT;
    const struct iq_profile phy = {config->sf, config->bandwidth, config->cr};
    return espdr_send_iq(&phy, config->hz, config->power, data, length, stats);
}

bool glora_sleep(void) { radio_bench_sleep(); return true; }
bool glora_wake(void) { radio_bench_wake(); return true; }

#ifdef GLORA_FREQCAL
static bool keep_capture(void) { return false; }
unsigned glora_freqcal(const glora_config *profile, struct fc_result result[2])
{
    _Static_assert(LORA_DEM_RING_RAM_BYTES >= FC_BYTES, "frequency workspace");
    uint32_t effective;
    unsigned status = GLORA_FAILED;
    if (!lora_demod_set(0) && !radio_set(ESP_SET_LO, FC_LO, &effective) &&
        !radio_set(ESP_SET_FILTER, 48*257, &effective) &&
        !radio_set(120, 0, &effective) && !radio_set(ESP_SET_GAIN, 60, &effective)) {
        capture_set_application_poll(keep_capture);
        fc_begin(stream_ram);
        status = capture_run(3);
        fc_active = false;
        if (!status && fc_count == FC_PAIRS) fc_finish(result);
        else if (!status) status = GLORA_FAILED;
    }
    capture_set_application_poll(stop_requested);
    if (!glora_configure(profile, 0)) return 255;
    return status;
}
#endif
