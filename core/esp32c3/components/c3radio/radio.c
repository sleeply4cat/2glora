#ifdef GLORA_FREQCAL
#include "freqcal.h"
#else
#define fc_corrected(hz) (hz)
#endif
#include "c3_radio.h"
#include "lora_enc.h"
#include "lora_txstep.h"
#include "tx_ramp.h"
#include "esp_cpu.h"
#include "esp_phy_init.h"
#include "esp_rom_regi2c.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/clk_gate_ll.h"
#include "heap_memory_layout.h"
#include "soc/syscon_reg.h"

#include <stdlib.h>
#include <string.h>

// A grant removes the entire 128 KiB block from the CPU address space.
// The writer uses the upper half of block 1 and the lower half of block 2.
// Block 1 also holds the history mirror and idle application objects.
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcd0000, c3_iq);
#define MMIO(x) (*(volatile uint32_t *)(x))
#define BB MMIO(0x6002600c)
#define RX_FORCE MMIO(0x6001c080)
#define RX_GAIN MMIO(0x6001c02c)
#define PBUS MMIO(0x60006110)
#define PBUS_CTRL MMIO(0x60006104)
#define PLL_OWNER MMIO(0x6000e0c4)
extern void set_chanfreq(unsigned, unsigned);
extern void phy_set_freq(unsigned, int);
extern void rom_pbus_workmode(void), rom_pbus_xpd_tx_off(void);
extern unsigned rom_pbus_rd(unsigned, unsigned);
extern void rom_pbus_xpd_rx_on(unsigned), rom_set_rxclk_en(unsigned);
extern void txcal_debuge_mode(void), txcal_work_mode(void);
extern void start_tx_tone_step(int, int, int, int, int, int);

static glora_config profile;
static uint32_t rx_hz;
static glora_receiver deliver;
static bool (*should_stop)(void);
static struct glora_rx_stats totals;
static bool sleeping;
static unsigned gain = 46;

unsigned c3_gain(void) { return gain; }

// Shared C3 PA selectors measured with a fixed digital tone code of 68.
// Nominal levels only. Requests -4 and -3 share a step. PBUS 104 is
// the relative +11 reference, not an absolute radiated-power measurement.
unsigned c3_power_code(int nominal)
{
    static const uint8_t codes[] = {
        32, 48, 48, 64, 80,                         // -5..-1
        36, 96, 52, 34, 68, 84, 56, 100, 72, 60,   // 0..9
        41, 104, 120, 45, 101, 117, 89, 46, 121, 62, 47 // 10..20
    };
    _Static_assert(sizeof codes == 26, "C3 power range");
    return nominal >= -5 && nominal <= 20 ? codes[nominal + 5] : 0;
}

// The C3 PHY sets the PA selector in PBUS block 5, index 1 when
// entering TX test mode. Change it only while the PHY owns the TX path.
static bool set_pa(unsigned code)
{
    unsigned fields = (code << 6) | (5u << 2) | (1u << 15);
    PBUS_CTRL = (PBUS_CTRL & 0xfffe0001u) | fields | 2u;
    unsigned start = esp_cpu_get_cycle_count();
    while (PBUS & 0x80000000u) {
        if (esp_cpu_get_cycle_count() - start > 16000u) {
            PBUS_CTRL &= ~2u;
            return false;
        }
    }
    PBUS_CTRL &= ~2u;
    return (rom_pbus_rd(5, 1) & 511u) == code;
}

static void tune(uint32_t hz)
{
    unsigned mhz = (hz + 500000) / 1000000;
    phy_set_freq(mhz, ((int) (hz - mhz * 1000000)) / 1000);
    esp_rom_delay_us(500);
}

void c3_set_gain(unsigned level)
{
    gain = level;
    RX_GAIN &= ~0x800000u;
    esp_rom_delay_us(2);
    RX_GAIN = (RX_GAIN & 0x007fffff) | 0x800000 | (gain << 24);
}

static void receive_mode(void)
{
    set_chanfreq(2412, 0);
    tune(rx_hz);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    BB |= 0x10000002;
    MMIO(0x6001c01c) |= 0x7f0000;
    MMIO(0x6001c034) |= 0x80;
    RX_FORCE |= 1;
    c3_set_gain(gain);
    PBUS |= 0xc000;
    esp_rom_delay_us(3000);
}

void glora_init(glora_receiver receive, bool (*stop)(void))
{
    deliver = receive;
    should_stop = stop;
    esp_wifi_bt_power_domain_on();
    periph_ll_enable_clk_clear_rst(PERIPH_WIFI_MODULE);
    MMIO(SYSTEM_WIFI_CLK_EN_REG) |= 1u << 6;
    esp_phy_enable(PHY_MODEM_WIFI);
    MMIO(SYSTEM_WIFI_CLK_EN_REG) |= 1u << 6;
}

static bool valid(const glora_config *cfg)
{
    return cfg && glora_valid_frequency(cfg->hz) &&
           glora_valid_modulation(cfg->bandwidth, cfg->sf, cfg->cr) &&
           c3_power_code(cfg->power) != 0;
}

bool glora_configure(const glora_config *cfg, int32_t offset)
{
    if (!valid(cfg)) return false;
    int64_t hz = (int64_t)fc_corrected(cfg->hz) + offset;
    if (hz < GLORA_MIN_HZ || hz > GLORA_MAX_HZ) return false;
    gain = 46;
    c3_reset_rx();
    profile = *cfg;
    rx_hz = hz;
    if (!sleeping) receive_mode();
    return true;
}

const struct glora_rx_stats *glora_stats(void) { return &totals; }
void glora_reset_stats(void) { memset(&totals, 0, sizeof totals); }
unsigned glora_poll(unsigned ms)
{
    if (sleeping || !rx_hz) return GLORA_INVALID;
    return c3_rx_run(&profile, ms, deliver, should_stop, &totals);
}

static void park(void)
{
    RX_FORCE &= ~0xc1u;
    PBUS &= ~0xcf00u;
    BB &= ~2u;
}

bool glora_sleep(void)
{
    if (!sleeping) {
        park();
        esp_phy_disable(PHY_MODEM_WIFI);
        sleeping = true;
    }
    return true;
}

bool glora_wake(void)
{
    if (sleeping) {
        esp_phy_enable(PHY_MODEM_WIFI);
        MMIO(SYSTEM_WIFI_CLK_EN_REG) |= 1u << 6;
        if (rx_hz) receive_mode();
        sleeping = false;
    }
    return true;
}

// Use the stopped dump bank for the encoder. No packet-dependent allocation.
struct waveform {
    lora_tx_upd pll;
    uint8_t symbols[LORA_MAX_FRAME_SYMBOLS];
    uint16_t words[GLORA_PREAMBLE + 7 + LORA_MAX_FRAME_SYMBOLS];
    int16_t ramp[256];
    unsigned period, fraction, n, count, limit;
};
_Static_assert(sizeof(struct waveform) <= 65536, "C3 TX workspace");

static unsigned IRAM_ATTR write_pll(lora_tx_upd *s, int record, int limit, unsigned deadline)
{
    uint32_t before = s->word;
    lora_tx_upd_step(s, record, limit);
    // Each byte takes effect immediately. Centre the high-byte write
    // on the usual deadline for large low-byte transitions. One ROM
    // byte write takes about 4 us at the nominal 160 MHz.
    bool split = s->wr == 3 && abs((int)(before & 255) - (int)s->b5) > 48;
    unsigned launch = deadline - (split ? 640u : 0u);
    unsigned started;
    do { started = esp_cpu_get_cycle_count(); } while ((int32_t)(started - launch) < 0);
    if (split)
        esp_rom_regi2c_write(0x63, 1, 5, ((before & 255) + s->b5) / 2);
    if (s->wr & 4) esp_rom_regi2c_write(0x63, 1, 3, s->b3);
    if (s->wr & 2) esp_rom_regi2c_write(0x63, 1, 4, s->b4);
    if (s->wr & 1) esp_rom_regi2c_write(0x63, 1, 5, s->b5);
    return started;
}

static unsigned IRAM_ATTR __attribute__((noinline)) play(struct waveform *w)
{
    uint32_t end = esp_cpu_get_cycle_count() + 1280u, fraction = 0;
    unsigned late = 0, skipped = 0;
    for (unsigned i = 0; i < w->count; i++) {
        unsigned token = w->words[i];
        unsigned chips = token == 257 ? w->n / 4 : w->n;
        unsigned stride = w->period < 1000 ? 4 : w->period < 1800 ? 3 : 2;
        for (unsigned j = 0; j < chips; ) {
            int record;
            unsigned run = c3_ramp_step(w->ramp, w->n, token, chips, j, stride, &record);
            unsigned started = write_pll(&w->pll, record, w->limit, end);
            j += run;
            fraction += w->fraction * run;
            end += w->period * run + (fraction >> 16);
            fraction &= 65535;
            if ((int32_t)(started - end) >= 0) skipped++;
            if ((int32_t)(esp_cpu_get_cycle_count() - end) > 0) late++;
        }
    }
    while ((int32_t)(esp_cpu_get_cycle_count() - end) < 0) {}
    return (skipped << 16) | (late > 65535 ? 65535 : late);
}

unsigned glora_send(const glora_config *cfg, const uint8_t *data, unsigned len, uint32_t *stats)
{
    if (!valid(cfg) || !data || !len || len > LORA_MAX_PAYLOAD || !rx_hz || sleeping)
        return GLORA_INVALID;
    struct waveform *w = (void *)0x3fcb0000;
    unsigned count = lora_frame_symbols_sf(data, len, cfg->cr - 4, 1, cfg->sf,
                                            w->symbols, sizeof w->symbols);
    if (!count) return GLORA_INVALID;
    unsigned k = GLORA_PREAMBLE;
    memset(w->words, 0, sizeof w->words);
    w->words[k++] = 24;
    w->words[k++] = 32;
    w->words[k++] = 256;
    w->words[k++] = 256;
    w->words[k++] = 257;
    if (cfg->sf == 6) k += 2;
    for (unsigned i = 0; i < count; i++) w->words[k++] = w->symbols[i];
    w->count = k;
    w->n = 1u << cfg->sf;
    unsigned bw = cfg->bandwidth;
    uint32_t centre = fc_corrected(cfg->hz);
    if (centre < GLORA_MIN_HZ || centre > GLORA_MAX_HZ) return GLORA_INVALID;
    uint32_t word = ((uint64_t)centre * 65536 + 15000000) / 30000000 - 32 * 65536;
    lora_tx_upd_init(&w->pll, word, 0, bw);
    uint64_t period = ((uint64_t)160000000 << 16) / bw;
    w->period = period >> 16;
    w->fraction = period & 65535;
    w->limit = (uint64_t)bw * 32768 / 30000000 + 2;
    for (int j = 0; j < (int)w->n; j++) {
        int64_t pos = 2 * j + 1 - (int)w->n;
        w->ramp[j] = pos * bw * 524288 / (30000000LL * w->n);
    }
    park();
    txcal_debuge_mode();
    tune(centre);
    unsigned saved = PLL_OWNER;
    PLL_OWNER |= 1u << 25;
    unsigned original = rom_pbus_rd(5, 1) & 511u;
    unsigned selector = c3_power_code(cfg->power);
    bool ready = set_pa(selector);
    unsigned late = 0;
    if (ready) {
        // Keep the digital tone below the compression seen at codes < 60.
        start_tx_tone_step(1, 0, 68, 0, 0, 0);
        UBaseType_t priority = uxTaskPriorityGet(NULL);
        vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);
        c3_irq_begin(false);
        late = play(w);
        c3_irq_end();
        start_tx_tone_step(0, 0, 0, 0, 0, 0);
        vTaskPrioritySet(NULL, priority);
    }
    bool restored = set_pa(original);
    txcal_work_mode();
    PLL_OWNER = saved;
    receive_mode();
    if (stats) *stats = late;
    return (!ready || !restored || (late >> 16)) ? GLORA_FAILED : GLORA_OK;
}

#ifdef GLORA_FREQCAL
extern unsigned c3_measure_clock(struct fc_result out[2]);
unsigned glora_freqcal(const glora_config *cfg, struct fc_result out[2])
{
    if (sleeping || !valid(cfg)) return GLORA_INVALID;
    rx_hz = FC_LO;
    receive_mode();
    c3_set_gain(58);
    unsigned status = c3_measure_clock(out);
    if (!glora_configure(cfg, 0)) return 255;
    return status;
}
#endif
