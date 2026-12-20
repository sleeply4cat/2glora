/*
 * Transmit protocol of the RAM TX=1 and ESP-IDF GLORA_TX builds.
 *
 * Session:  TX_OP_LO / TX_OP_RATE / TX_OP_DRIFT / TX_OP_LIMIT set the parameters, TX_OP_BEGIN prepares the transmitter (PLL
 * tuned, carrier still off) and is answered like any request. From then on the line carries a stream of 4-byte records
 * from the host and 8-byte status frames from the chip. The carrier comes on when the ring has filled to TX_PREFILL
 * records or the host has sent the end record. With TX_BEGIN_BUFFERED it waits for the end record, then plays without status polling.
 * The chip plays one record per update at the rate chosen, and the session
 * ends with a response frame of the op TX_OP_END whose value is the summary below. After that the receiver is set up
 * again and the chip takes ordinary requests.
 *
 * Record (little endian, one 32-bit word):
 *   bits  0..15  signed frequency offset from the programmed LO in 1/16 PLL word steps (1 step = 30 MHz / 65536 = 457.76 Hz)
 *   bits 16..23  gain code of the transmitter (clamped to TX_GAIN_SAFE_MIN .. TX_GAIN_WEAKEST)
 *   bits 24..31  flags, bit 0: end of the transmission (this record is the last one)
 *
 * Streaming status frame (every 5 ms while the unbuffered session runs):
 *   byte 0 TX_STATUS_MAGIC, 1 sequence, 2..3 ring fill in records, 4 underruns (saturating), 5 late updates (saturating),
 *   6 flags (bit 0: carrier on), 7 check byte = (0x100 - sum of bytes 0..6) & 0xFF.
 */
#pragma once

#define TX_OP_LO 40    /* Absolute RF centre in 100 Hz units for baseband raw I/Q. */
#define TX_OP_RATE 41  /* records per second, 8000 .. 40000 by default, GPTimer profile accepts up to 125000 via ESP_ARG_HIGH */
#define TX_OP_DRIFT 42 /* thermal drift to cancel at switch-on, signed Hz (default 0), time constant 32768 / rate seconds */
#define TX_OP_LIMIT 43 /* longest session, seconds (1 .. 3600, default 600) */
#define TX_OP_BEGIN 44 /* prepare; the value of the response is the programmed PLL word */
#define TX_BEGIN_BUFFERED 1u /* TX_OP_BEGIN argument: play a complete preloaded frame */
#define TX_BEGIN_PBUS_SHIFT 8u /* high byte: analog gain; 0 keeps legacy tone gain */
#define TX_OP_END 45   /* op of the final response frame; never sent as a request */
#define TX_OP_TEMP 46  /* the chip's temperature: arg = range 0..4 of its sensor (2 is the SDK default); value = range << 24 | sum of 16 raw readings.
                          Degrees C = 0.4386 * (sum / 16) - 27.88 * offset - 20.52 with the offsets -2, -1, 0, 1, 2 of the ranges. Between sessions only. */

#define TX_OP_RANGE 47 /* largest offset in PLL steps the records may carry (44 .. TX_MAX_STEPS_WIDE, reset to 44 after each session).
                          The full-word update covers a byte boundary. 137 steps fit BW125, 224 fit BW203.125. */
#define TX_OP_TIMING 48 /* SDK playback stats: 0 records, 1 min interval, 2 max interval, 3 max write; times in CPU cycles */

#define TX_OP_RAW_UPLOAD 98 /* segment count, then four LE u32 words per segment and CRC32 */
#define TX_OP_RAW_SEND 99   /* TX_RAW_PBUS | analog code, or legacy tone code for the default */
#define TX_OP_BENCH_POWER 100 /* query with 0, or set the beacon analog gain */
#define TX_OP_ANALOG_INFO 103 /* 0: analog control version; 1: programmed TX frequency in Hz */
/* Upload and play within one command. No persistent TX allocation.
 * Same segment stream and CRC as RAW_UPLOAD. END carries RAW_SEND stats. */
#define TX_OP_RAW_ONCE 104 /* bits 31:16 PBUS code, 15:0 segment count */
#define TX_RAW_PBUS 0x100u
#define TX_RAW_POWER_MIN 32u
#define TX_RAW_POWER_MAX 127u
#define TX_RAW_POWER_DEFAULT 119u
#define TX_RAW_IQ_PEAK 256u
#if defined(LORA_DEM_RING_RAM_BYTES) && LORA_DEM_RING_RAM_BYTES >= 24576u
#define TX_RAW_MAX_SEGMENTS 1536u
#else
#define TX_RAW_MAX_SEGMENTS 768u
#endif

/* Nominal RF centres. The default leaves 200 kHz at each band edge for
 * bandwidth and frequency error. This does not validate arbitrary samples. */
#ifndef TX_MIN_HZ
#define TX_MIN_HZ 2400200000u
#endif
#ifndef TX_MAX_HZ
#define TX_MAX_HZ 2483300000u
#endif
#define TX_LO_UNIT_HZ 100u

static inline int tx_lo_valid(unsigned lo_hz)
{
    return lo_hz >= TX_MIN_HZ && lo_hz <= TX_MAX_HZ;
}
#define TX_MAX_STEPS 44
#ifdef ESPDR_STANDARD_PHY
#define TX_MAX_STEPS_WIDE 224 /* 203.125 kHz span plus quantizer headroom */
#else
#define TX_MAX_STEPS_WIDE 137
#endif
#define TX_GAIN_STRONGEST 64
#define TX_GAIN_WEAKEST 127
/* Lab-safe default. The ordinary TX protocol never drives the PA above this
 * gain code. Raising it requires an explicit source-level change. */
#define TX_GAIN_SAFE_MIN 110

#define TX_RECORD_BYTES 4
#ifdef ESPDR_RX_HEAP
#define TX_RING_BYTES (2u * 65536u)
#else
#define TX_RING_BYTES (3u * 65536u) /* capture banks 0..2 */
#endif
#define TX_PREFILL 4000             /* records the ring holds before the carrier comes on (100 ms at 40 kHz) */
#define TX_FLAG_END 1u

#define TX_STATUS_MAGIC 0xB6
#define TX_STATUS_BYTES 8
#define TX_STATUS_CARRIER 1

/* Summary in the final response: bits 24..31 reason, 16..23 underruns, 0..15 late updates (both saturating). */
#define TX_END_REQUESTED 0 /* the host's end record */
#define TX_END_WATCHDOG 1  /* no data for 500 ms */
#define TX_END_LIMIT 2     /* longest session reached */
#define TX_END_FAILED 3    /* the receiver could not be set up again */
#define TX_END_OVERRUN 4   /* the sender wrote past the available ring space */
#define TX_END_TIMER 5     /* could not start or complete timed playback */
#define TX_END_ANALOG 6    /* could not set or restore analog TX gain */
