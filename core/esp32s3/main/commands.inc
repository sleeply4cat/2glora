#ifdef GLORA_AIR14
#include "air14.h"
#endif
/* ---- control protocol ---------------------------------------------------------------- */

static uint32_t crc32(const uint8_t *data, unsigned size)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (size--) {
        crc ^= *data++;
        for (int bit = 0; bit < 8; bit++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

static uint32_t load_le(const uint8_t *p, unsigned bytes)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < bytes; i++)
        value |= (uint32_t)p[i] << (8 * i);
    return value;
}

static void store_le(uint8_t *p, uint32_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++)
        p[i] = (uint8_t)(value >> (8 * i));
}

static void make_reply(uint8_t response[CTL_RESPONSE_BYTES], uint8_t op, uint8_t status,
                       uint16_t sequence, uint32_t value)
{
    response[0] = CTL_RESPONSE_MAGIC;
    response[1] = CTL_NODE_ESP;
    response[2] = op;
    response[3] = status;
    store_le(response + 4, sequence, 2);
    store_le(response + 6, 0, 2);
    store_le(response + 8, value, 4);
    store_le(response + 12, crc32(response, 12), 4);
}

static void reply(uint8_t op, uint8_t status, uint16_t sequence, uint32_t value)
{
    uint8_t response[CTL_RESPONSE_BYTES];
    make_reply(response, op, status, sequence, value);
    serial_write(response, sizeof(response));
}

#if LORA_RUNTIME_SF
static bool valid_profile(unsigned arg)
{
    unsigned sf = arg & 15u;
    return (!sf || (sf >= 6u && sf <= 8u)) && arg >> 4 <= 3u;
}

static uint8_t receive_profile(unsigned arg, uint32_t *value)
{
    unsigned sf = arg & 15u;
    unsigned band = arg >> 4;
    static const unsigned bands[] = {0u, NBLORA_BW_NARROW, NBLORA_BW_DEFAULT, NBLORA_BW_WIDE};
    if (!valid_profile(arg))
        return CTL_BAD_ARGUMENT;
    if (sf)
        lora_demod_set_sf(sf);
    if (band)
        lora_demod_set_bandwidth(bands[band]);
    *value = lora_demod_bandwidth() << 8 | lora_demod_sf();
    return CTL_OK;
}

static struct {
    uint8_t request[CTL_REQUEST_BYTES], response[CTL_RESPONSE_BYTES];
    unsigned received, send, pending;
    uint16_t argument, sequence;
    uint32_t last_byte;
} bench_control;

static void bench_profile_reply(uint8_t status, uint32_t value)
{
    make_reply(bench_control.response, NBLORA_PROFILE, status, bench_control.sequence, value);
    bench_control.send = 1;
}

bool control_bench_poll_profile(void)
{
    if (bench_control.pending)
        return true;
    if (bench_control.send) {
        if (serial_try_write(bench_control.response, sizeof(bench_control.response)))
            bench_control.send = 0;
        return false;
    }

    uint32_t now = cpu_cycles();
    if (bench_control.received && now - bench_control.last_byte > PARTIAL_REQUEST_CYCLES)
        bench_control.received = 0;
    for (unsigned i = 0; i < CTL_REQUEST_BYTES; i++) {
        int byte = serial_try_read();
        if (byte < 0)
            break;
        if (!bench_control.received && byte != CTL_REQUEST_MAGIC)
            continue;
        bench_control.last_byte = now;
        uint8_t *request = bench_control.request;
        request[bench_control.received++] = (uint8_t)byte;
        if (bench_control.received != CTL_REQUEST_BYTES)
            continue;
        bench_control.received = 0;
        if (request[1] != NBLORA_PROFILE || load_le(request + 6, 4) != crc32(request, 6))
            continue;
        bench_control.sequence = (uint16_t)load_le(request + 4, 2);
        bench_control.argument = (uint16_t)load_le(request + 2, 2);
        if (!valid_profile(bench_control.argument)) {
            bench_profile_reply(CTL_BAD_ARGUMENT, 0);
            return false;
        }
        if (bench_control.argument) {
            bench_control.pending = 1;
            return true;
        }
        bench_profile_reply(CTL_OK, lora_demod_bandwidth() << 8 | lora_demod_sf());
        break;
    }
    return false;
}

bool control_bench_apply_profile(bool capture_ok)
{
    if (!bench_control.pending)
        return false;
    bench_control.pending = 0;
    uint32_t value = 0;
    uint8_t status = capture_ok ? receive_profile(bench_control.argument, &value) : CTL_FAILED;
    bench_profile_reply(status, value);
    return true;
}

#endif

static uint32_t info(unsigned what)
{
    switch (what) {
    case 0: return CTL_ESP_FIRMWARE_ID;
    case 1: return load_le(mac, 4);
    case 2: return load_le(mac + 4, 2);
    case 3:
        return 0
#ifdef ESPDR_NARROWBAND
               | CTL_BUILD_NARROWBAND
#endif
#ifdef ESPDR_TX
               | CTL_BUILD_TX
#endif
#if defined(ESPDR_LORA) && LORA_SF == 8
               | CTL_BUILD_LORA_SF8
#endif
#if defined(ESPDR_LORA) && LORA_RX_PRECISION
               | CTL_BUILD_LORA_PRECISION
#endif
            ;
    default: return 0;
    }
}


#ifdef ESPDR_TX
#ifdef ESPDR_RAW_TX
static unsigned raw_upload_pending;
#endif
static unsigned tx_flags;
static bool tx_pending; /* a TX_OP_BEGIN was answered: the stream runs after the reply */
#endif

static uint8_t execute(uint8_t op, uint32_t arg, uint32_t *value)
{
    switch (op) {
    case CTL_INFO:
        if (arg > 3)
            return CTL_BAD_ARGUMENT;
        *value = info(arg);
        return CTL_OK;
    case CTL_SAFE:
        set_outputs(false);
        return CTL_OK;
    case CTL_STATUS:
#ifdef ESPDR_NARROWBAND
        if (arg >= ESP_STAT_COUNT && arg < NB_STAT_COUNT) {
            *value = stream_stat(arg);
            return CTL_OK;
        }
#endif
        if (arg >= ESP_STAT_COUNT)
            return CTL_BAD_ARGUMENT;
        *value = arg == ESP_STAT_RADIO || arg >= ESP_STAT_LO_HZ ? radio_stat(arg) : capture_stat(arg);
        return CTL_OK;
    case ESP_OUTPUTS:
        if (arg > 1)
            return CTL_BAD_ARGUMENT;
        set_outputs(arg);
        return CTL_OK;
    case ESP_RUN:
        if (arg > 65535)
            return CTL_BAD_ARGUMENT;
#ifdef ESPDR_NARROWBAND
        /* No link lines: the stream goes over USB. It needs the 16 Msps dump. */
        if (radio_stat(ESP_STAT_RADIO) != ESP_RADIO_OK || !(radio_dump_control() & DUMP_CTRL_16MSPS))
            return CTL_NOT_READY;
#else
        if (radio_stat(ESP_STAT_RADIO) != ESP_RADIO_OK || !outputs_enabled)
            return CTL_NOT_READY;
#endif
        *value = capture_run(arg);
        return *value ? CTL_RUN_FAILED : CTL_OK;
#ifdef ESPDR_NARROWBAND
    case NB_SET_DECIM:
    case NB_SET_FORMAT:
    case NB_SET_OUTSHIFT:
        return stream_set(op, arg, value);
    case NB_BENCH:
        if ((arg >> 16) > 3)
            return CTL_BAD_ARGUMENT;
        *value = stream_bench(arg & 0xFFFF, arg >> 16);
        return CTL_OK;
    case NB_DSPBENCH:
        if ((arg & 15) < 2 || (arg & 15) > 4)
            return CTL_BAD_ARGUMENT;
        *value = stream_dsp_bench(arg);
        return CTL_OK;
#endif
#ifdef ESPDR_LORA
#if LORA_RUNTIME_SF
    case NBLORA_PROFILE:
        return receive_profile(arg, value);
#endif
    case NBLORA_ENABLE:
        if (arg & 1u) {
#ifndef ESPDR_STANDARD_PHY
            if (stream_cfg.r2 != 4)
                return CTL_BAD_ARGUMENT;
            stream_cfg.format = NB_FORMAT_CS8;
#endif
        }
        *value = lora_demod_set(arg);
        return CTL_OK;
    case NBLORA_SELFTEST:
        if ((arg & ~(LORA_SELFTEST_LONG | LORA_SELFTEST_BURST)) > 64u ||
            (arg & (LORA_SELFTEST_LONG | LORA_SELFTEST_BURST)) == (LORA_SELFTEST_LONG | LORA_SELFTEST_BURST))
            return CTL_BAD_ARGUMENT;
#ifdef ESPDR_STANDARD_PHY
        {
            unsigned bw = lora_demod_bandwidth();
            lora_demod_set_bandwidth(NBLORA_BW_DEFAULT);
#if LORA_RX_PRECISION
            int trim = lora_demod_clock_trim();
            lora_demod_set_clock_trim(0);
#endif
            *value = lora_demod_verify_resampler() ? lora_demod_selftest(arg) : 0;
#if LORA_RX_PRECISION
            lora_demod_set_clock_trim(trim);
#endif
            lora_demod_set_bandwidth(bw);
        }
#else
        *value = lora_demod_selftest(arg);
#endif
        return CTL_OK;
    case NBLORA_RESULTS:
        *value = lora_demod_count();
        return CTL_OK;
    case NBLORA_FETCH:
        if (arg > 1u)
            return CTL_BAD_ARGUMENT;
        if (lora_demod_count() == 0)
            return CTL_OK;
        lora_fetch = arg ? 2u : 1u;
        return CTL_OK;
    case NBLORA_STAT:
#ifdef GLORA_AIR14
        if (air14_stat(arg, value))
            return CTL_OK;
#endif
        if (!LORA_STAT_VALID(arg))
            return CTL_BAD_ARGUMENT;
        *value = lora_demod_stat(arg);
        return CTL_OK;
#endif
#ifdef ESPDR_TX
    case TX_OP_LO:
        return radio_tx_set(op, arg);
    case TX_OP_RATE:
    case TX_OP_DRIFT:
    case TX_OP_LIMIT:
    case TX_OP_RANGE:
        return radio_tx_set(op, arg);
#if defined(ESPDR_TX_CORE1) || defined(ESPDR_TX_GPTIMER)
    case TX_OP_TIMING:
        return radio_tx_timing(arg, value);
#endif
    case TX_OP_TEMP:
        *value = radio_tx_temp(arg);
        return CTL_OK;
#ifdef ESPDR_RAW_TX
#ifdef ESPDR_RX_HEAP
    case TX_OP_RAW_ONCE: {
        unsigned count = arg & 0xffffu, power = arg >> 16;
        if (!count || count > TX_RAW_MAX_SEGMENTS || power < TX_RAW_POWER_MIN || power > TX_RAW_POWER_MAX)
            return CTL_BAD_ARGUMENT;
        raw_upload_pending = arg;
        return CTL_OK;
    }
#endif
    case TX_OP_RAW_UPLOAD:
        if (!arg || arg > TX_RAW_MAX_SEGMENTS)
            return CTL_BAD_ARGUMENT;
        raw_upload_pending = arg;
        return CTL_OK;
    case TX_OP_RAW_SEND:
        return radio_raw_transmit(arg, value);
#endif
    case TX_OP_ANALOG_INFO:
        return radio_tx_analog_info(arg, value);
    case TX_OP_BEGIN:
        tx_pending = false;
        {
            unsigned power = arg >> TX_BEGIN_PBUS_SHIFT;
            if (power && (power < TX_RAW_POWER_MIN || power > TX_RAW_POWER_MAX))
                return CTL_BAD_ARGUMENT;
            tx_flags = (arg & TX_BEGIN_BUFFERED) | (power << TX_BEGIN_PBUS_SHIFT);
        }
        {
            uint8_t st = radio_tx_begin(value);
            tx_pending = st == CTL_OK;
            return st;
        }
#endif
    case ESP_STOP: /* the run, if any, has already ended */
    case ESP_ARG_HIGH: /* kept by the command loop */
        return CTL_OK;
    default:
        return radio_set(op, arg, value);
    }
}

void espdr_main(void)
{
    espdr_boot();
    uint8_t request[CTL_REQUEST_BYTES];
    unsigned received = 0;
    uint16_t arg_high = 0; /* from ESP_ARG_HIGH, for the next request only */
    uint32_t last_command = cpu_cycles(), last_byte = last_command;
    for (;;) {
        uint32_t now = cpu_cycles();
        if (outputs_enabled && now - last_command > IDLE_RELEASE_CYCLES)
            set_outputs(false);
        if (received && now - last_byte > PARTIAL_REQUEST_CYCLES) {
            received = 0; /* abandon a request whose sender went away */
            arg_high = 0;
        }

        int byte = serial_read();
        if (byte < 0)
            continue;
        last_byte = cpu_cycles();
        if (received == 0 && byte != CTL_REQUEST_MAGIC)
            continue;
        request[received++] = (uint8_t)byte;
        if (received < sizeof(request))
            continue;
        received = 0;
        if (load_le(request + 6, 4) != crc32(request, 6)) {
            /* Misaligned: resume from the next magic byte in what we have. A
             * high argument half belongs only to the request right after it. */
            arg_high = 0;
            for (unsigned i = 1; i < sizeof(request); i++) {
                if (request[i] != CTL_REQUEST_MAGIC)
                    continue;
                received = sizeof(request) - i;
                for (unsigned j = 0; j < received; j++)
                    request[j] = request[i + j];
                break;
            }
            continue;
        }

        uint8_t op = request[1];
        uint16_t arg = (uint16_t)load_le(request + 2, 2);
        uint16_t sequence = (uint16_t)load_le(request + 4, 2);
        uint32_t value = 0;
        uint8_t status = execute(op, (uint32_t)arg_high << 16 | arg, &value);
        arg_high = op == ESP_ARG_HIGH ? arg : 0;
        reply(op, status, sequence, value);
#ifdef ESPDR_LORA
        if (lora_fetch) {
            unsigned count = lora_demod_count();
            uint8_t head[4] = {'L', 'F', lora_fetch, (uint8_t)count};
            serial_write(head, sizeof(head));
            for (unsigned i = 0; i < count; i++) {
                const lora_result *frame = lora_demod_result(i);
                uint8_t rec[LORA_EXTENDED_RECORD_BYTES];
                if (lora_fetch == 2u) {
                    lora_result_pack_extended(frame, rec);
                    serial_write(rec, LORA_EXTENDED_RECORD_BYTES);
                } else {
                    lora_result_pack(frame, rec);
                    serial_write(rec, LORA_RECORD_BYTES);
                }
            }
            lora_fetch = 0;
        }
#endif
#ifdef ESPDR_TX
#ifdef ESPDR_RAW_TX
        if (raw_upload_pending) {
            uint8_t upload_status = radio_raw_upload(raw_upload_pending & 0xffffu, raw_upload_pending >> 16, &value);
            raw_upload_pending = 0;
            reply(TX_OP_END, upload_status, sequence, value);
        }
#endif
        if (tx_pending) {
            tx_pending = false;
            uint32_t summary = radio_tx_run(tx_flags);
            reply(TX_OP_END, CTL_OK, sequence, summary);
            received = 0;
        }
#endif
        last_command = cpu_cycles();
    }
}
