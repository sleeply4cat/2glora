/*
 * Receiver bring-up and settings.
 *
 * The vendor PHY library performs power-up calibration. Everything after it
 * is done here directly: the RF PLL is tuned by software, the Wi-Fi AGC is
 * disabled, the receive gain is forced, and the analog gain stages are owned
 * through the PBUS interface. The optional transmitter shares the RF PLL.
 *
 * A setting change hands the gain stages back to the hardware and repeats
 * the whole receive configuration, the sequence every setting was
 * characterised with. It runs between captures only: the ROM's analog
 * register helpers keep their state in capture bank 3, which capture.c
 * restores after every run.
 */
#include "radio.h"
#ifdef GLORA_FREQCAL
#include "freqcal.h"
#endif
#include "lo_plan.h"
#include "lora_txstep.h"
#ifdef ESPDR_RX_HEAP
#include "lora_demod.h"
#endif
#ifdef ESP_PLATFORM
#include "lora_agc.h"
#endif

#include <stdbool.h>
#include <string.h>

#include "control.h"
#include "link.h"
#include "esp_phy_init.h"
#if defined(ESPDR_BENCH_TX) || defined(ESPDR_AIRTEST) || defined(GLORA_PACKET_RADIO)
#include "esp_private/phy.h"
#include "esp_cpu.h"
#endif
#include "esp_rom_regi2c.h"
#include "hal/clk_gate_ll.h"
#include "phy_init_data.h"
#include "platform.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/sens_struct.h"
#include "soc/syscon_reg.h"
#include "soc/system_reg.h"

#define PBUS_TIMEOUT_CYCLES 24000u
#define IQ_FIELDS 0x1FFF0000u  /* I/Q correction: amplitude 20:16, phase 26:21, mode 28:27 */
#define IQ_MANUAL 0x08000000u  /* bit 27 set, bit 28 clear: the fields apply */

extern int register_chipv7_phy(const esp_phy_init_data_t *init, esp_phy_calibration_data_t *cal,
                               esp_phy_calibration_mode_t mode);
extern void phy_bbpll_en_usb(bool enable);
extern void phy_init_param_set(uint8_t param);
extern unsigned rom_pbus_rd(unsigned block, unsigned index);

/* Requested settings (control.h encodings). */
static struct {
    uint32_t lo_hz;
    unsigned rate, width, filter, gain;
    unsigned rf_gain, bb_gain;  /* or ESP_AUTO */
    unsigned dc[4];             /* or ESP_DC_AUTO */
    unsigned iq;                /* amplitude | phase << 8, or ESP_AUTO */
} settings = {
    .lo_hz = RADIO_LO_HZ,
#ifdef ESPDR_NARROWBAND
    .rate = ESP_RATE_16M, .width = 20, /* the on-chip decimator needs the 16 Msps dump */
    /* and the dump needs the narrow analog band: the code goes to both registers (first | second << 8) */
    .filter = RADIO_RC_FILTER | RADIO_RC_FILTER << 8,
#else
    .rate = ESP_RATE_80M, .width = 40, .filter = 0,
#endif
    .gain = RADIO_GAIN,
    .rf_gain = ESP_AUTO, .bb_gain = ESP_AUTO,
    .dc = {ESP_DC_AUTO, ESP_DC_AUTO, ESP_DC_AUTO, ESP_DC_AUTO}, .iq = ESP_AUTO,
};

/* The receiver as configured. */
static struct {
    unsigned status;                /* ESP_RADIO_* */
    uint32_t lo_hz, pll_hz;         /* nominal effective LO / normal PLL coordinate */
    uint32_t sdm_word;
    enum esp32s3_lo_mode lo_mode;
    unsigned pll_cap, pll_first, pll_length;
    bool owned;                     /* gain stages held through the PBUS */
    uint32_t pbus_ctrl, pbus_mode;  /* before taking them */
    uint32_t iq_register;           /* before a manual I/Q correction */
    unsigned rf_gain, bb_gain;      /* stage words written */
    unsigned dc[4], dc_hardware[4]; /* codes in effect, and as the hardware set them */
} receiver;

/* DC offset registers 0..3 (ESP_SET_DC) as PBUS block and index. */
static const uint8_t dc_block[4] = {3, 3, 2, 2}, dc_index[4] = {1, 2, 1, 2};

/* ---- analog register access ---------------------------------------------- */

static uint8_t analog_read(uint8_t block, uint8_t reg) { return esp_rom_regi2c_read(block, 1, reg); }

static void analog_write(uint8_t block, uint8_t reg, uint8_t value)
{
    esp_rom_regi2c_write(block, 1, reg, value);
}

static void analog_write_bits(uint8_t block, uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t old = analog_read(block, reg);
    analog_write(block, reg, (uint8_t)((old & ~mask) | (value & mask)));
}

/* ---- PHY power-up and calibration ------------------------------------------ */

static void power_up_modem(void)
{
    REG(RTC_CNTL_DIG_PWC_REG) &= ~RTC_CNTL_WIFI_FORCE_PD;
    delay_us(10);
    periph_ll_wifi_bt_module_enable_clk();
    REG(SYSCON_WIFI_RST_EN_REG) |= MODEM_RESET_FIELD_WHEN_PU;
    REG(SYSCON_WIFI_RST_EN_REG) &= ~MODEM_RESET_FIELD_WHEN_PU;
    REG(RTC_CNTL_DIG_ISO_REG) &= ~RTC_CNTL_WIFI_FORCE_ISO;
    periph_ll_wifi_bt_module_disable_clk();

    /* The sample dump engine needs the Wi-Fi MAC clock (bit 6), which the
     * public clock-gate mask does not include. */
    periph_ll_enable_clk_clear_rst(PERIPH_WIFI_MODULE);
    REG(SYSTEM_WIFI_CLK_EN_REG) |= 1u << 6;
}

static bool calibrate_phy(void)
{
    periph_ll_wifi_bt_module_enable_clk();
    periph_ll_phy_calibration_module_enable_clk_clear_rst();
    periph_ll_enable_clk_clear_rst(PERIPH_RNG_MODULE);
    periph_ll_wifi_module_enable_clk_clear_rst();
    periph_ll_enable_clk_clear_rst(PERIPH_BT_MODULE);
    phy_init_param_set(1);
    phy_bbpll_en_usb(true);

#if defined(ESP_PLATFORM) && defined(ESPDR_STANDARD_PHY)
    /* No capture is running at PHY init. IDF also releases its calibration
     * buffer after registration: the PHY retains its own copy. */
    _Static_assert(sizeof(esp_phy_calibration_data_t) <= CAPTURE_BANK_BYTES, "calibration workspace");
#ifdef ESPDR_RX_HEAP
    esp_phy_calibration_data_t *cal = (void *)CAPTURE_BANK_BASE;
#else
    esp_phy_calibration_data_t *cal = (void *)(CAPTURE_BANK_BASE + 2u * CAPTURE_BANK_BYTES);
#endif
#else
    static esp_phy_calibration_data_t calibration;
    esp_phy_calibration_data_t *cal = &calibration;
#endif
    memset(cal, 0, sizeof(*cal));
    read_mac(cal->mac);
    int result = register_chipv7_phy(&phy_init_data, cal, PHY_RF_CAL_FULL);

    /* The PHY and RNG clocks stay on: the dump registers stop responding
     * without them. The Bluetooth clock is not needed. */
    periph_ll_disable_clk_set_rst(PERIPH_BT_MODULE);

    /* A full calibration from an empty record reports 1 (stored data
     * invalid), which the SDK also treats as success. */
    return result == 0 || result == 1;
}

/* ---- RF PLL ------------------------------------------------------------------ */

static void set_pll_capacitor(unsigned cap)
{
    analog_write(I2C_RFPLL, 1, (uint8_t)cap);
    analog_write_bits(I2C_RFPLL, 2, 0x10, (uint8_t)((cap >> 8) << 4));
}

static void set_pll_manual_capacitor(bool manual)
{
    analog_write_bits(I2C_RFPLL, 11, 0x40, manual ? 0x40 : 0);
}

/*
 * Programs the sigma-delta word, waits for the PLL's own calibration, then
 * scans all 512 VCO capacitor codes and pins the capacitor to the middle of
 * the longest run of codes the PLL reports as locked.
 */
static bool tune_pll(uint32_t lo_hz)
{
    struct esp32s3_lo_plan plan;
    if (!esp32s3_plan_lo(lo_hz, ESP32S3_LO_AUTO, &plan))
        return false;
    uint32_t word = plan.sdm_word;
    receiver.lo_hz = plan.lo_hz;
    receiver.pll_hz = plan.pll_hz;
    receiver.sdm_word = word;
    receiver.lo_mode = plan.mode;

    /* Calibrate in normal conversion, as in the external-tone tests.
     * The final receive mode is applied after configure_receiver(). */
    analog_write_bits(ESP32S3_CKGEN_BLOCK, ESP32S3_CKGEN_REG, ESP32S3_CKGEN_5_6_BIT, 0);

    REG(RFPLL_OWNER_REG) |= 1u << 25;
    set_pll_manual_capacitor(false);
    analog_write(I2C_SDM, 0, 0x07);
    analog_write(I2C_SDM, 3, (uint8_t)(word >> 16));
    analog_write(I2C_SDM, 4, (uint8_t)(word >> 8));
    analog_write(I2C_SDM, 5, (uint8_t)word);
    analog_write(I2C_SDM, 0, 0x17);

    /* Restart calibration and wait for it to report done. */
    analog_write_bits(I2C_RFPLL, 0, 0x40, 0x40);
    analog_write_bits(I2C_RFPLL, 0, 0x20, 0x00);
    analog_write_bits(I2C_RFPLL, 0, 0x20, 0x20);
    analog_write_bits(I2C_RFPLL, 0, 0x40, 0x00);
    bool calibrated = false;
    for (unsigned poll = 0; poll < 100 && !calibrated; poll++) {
        delay_us(20);
        calibrated = analog_read(I2C_RFPLL, 7) & 2;
    }
    if (!calibrated)
        return false;
    delay_us(5);

    uint8_t saved_low = analog_read(I2C_RFPLL, 1);
    uint8_t saved_high = analog_read(I2C_RFPLL, 2);
    uint8_t saved_mode = analog_read(I2C_RFPLL, 11);
    set_pll_manual_capacitor(true);
    unsigned run_start = 0, run_length = 0, best_start = 0, best_length = 0;
    for (unsigned cap = 0; cap < 512; cap++) {
        set_pll_capacitor(cap);
        delay_us(20);
        bool locked = ((analog_read(I2C_RFPLL, 12) >> 2) & 3) == 0;
        if (!locked) {
            run_length = 0;
            continue;
        }
        if (run_length++ == 0)
            run_start = cap;
        if (run_length > best_length) {
            best_start = run_start;
            best_length = run_length;
        }
    }
    analog_write(I2C_RFPLL, 1, saved_low);
    analog_write_bits(I2C_RFPLL, 2, 0x10, saved_high);
    analog_write_bits(I2C_RFPLL, 11, 0x40, saved_mode);
    if (!best_length)
        return false;

    receiver.pll_first = best_start;
    receiver.pll_length = best_length;
    receiver.pll_cap = best_start + (best_length - 1) / 2;
    set_pll_capacitor(receiver.pll_cap);
    set_pll_manual_capacitor(true);
    return true;
}

/* ---- receive path -------------------------------------------------------------- */

/* Write one analog register through the PBUS interface. */
static bool pbus_write(unsigned block, unsigned index, unsigned value)
{
    uint32_t fields = ((value & 511u) << 6) | ((block & 15u) << 2) | ((index & 3u) << 15);
    REG(PBUS_CTRL_REG) = (REG(PBUS_CTRL_REG) & 0xFFFE0001u) | (fields & 0x1FFFCu) | 2u;
    uint32_t start = cpu_cycles();
    while (REG(PBUS_STATUS_REG) & 0x80000000u) {
        if (cpu_cycles() - start > PBUS_TIMEOUT_CYCLES) {
            REG(PBUS_CTRL_REG) &= ~2u;
            return false;
        }
    }
    REG(PBUS_CTRL_REG) &= ~2u;
    return true;
}

static void set_width(unsigned mhz)
{
    bool wide = mhz == 40;
    REG(FE_WIDTH_REG) = (REG(FE_WIDTH_REG) & ~0x003F0000u) | (wide ? 0x00120000u : 0);
    REG(BB_ENABLE_REG) = (REG(BB_ENABLE_REG) & ~0xCu) | (wide ? 0x4u : 0);
}

/* Dump engine stopped, RX forces and baseband off. */
static void park_receiver(void)
{
    REG(DUMP_CTRL_REG) &= ~DUMP_CTRL_RUN;
    REG(DUMP_BANK_SELECT_REG) &= ~15u;
    REG(AGC_RX_FORCE_REG) &= ~0xC1u;
    REG(PBUS_STATUS_REG) &= ~0xCF00u;
    REG(BB_ENABLE_REG) &= ~2u;
}

/* Parks the receiver and hands the gain stages, DC offsets and I/Q
 * correction back to the hardware as configure_receiver found them. */
static bool release_receiver(void)
{
    park_receiver();
    if (!receiver.owned)
        return true;
    bool ok = true;
    for (unsigned r = 0; r < 4; r++)
        if (receiver.dc[r] != receiver.dc_hardware[r])
            ok = pbus_write(dc_block[r], dc_index[r], receiver.dc_hardware[r]) && ok;
    ok = pbus_write(0, 1, 0) && pbus_write(1, 1, 0) && pbus_write(1, 2, 0) && ok;
    REG(PBUS_CTRL_REG) = receiver.pbus_ctrl;
    REG(PBUS_MODE_REG) = receiver.pbus_mode;
    REG(IQ_CORRECTION_REG) = receiver.iq_register;
    receiver.owned = false;
    return ok;
}

static bool configure_receiver(void)
{
    park_receiver();

    /* The width selects an analog RC bank when the baseband is enabled, so
     * it is programmed before the enable edge. */
    set_width(settings.width);

    /* Enable the baseband, disable the Wi-Fi AGC and force the RX gain. */
    REG(BB_ENABLE_REG) |= 0x10000000u;
    REG(BB_ENABLE_REG) &= ~2u;
    delay_us(1);
    REG(BB_ENABLE_REG) |= 2u;
    REG(AGC_CTRL_REG) = (REG(AGC_CTRL_REG) & 0xFF00FFFFu) | 0x007F0000u;
    REG(AGC_DISABLE_REG) |= 0x80u;
    REG(AGC_RX_FORCE_REG) |= 1u;
    REG(AGC_GAIN_FORCE_REG) =
        (REG(AGC_GAIN_FORCE_REG) & 0x007FFFFFu) | (settings.gain << 24) | 0x00800000u;
    REG(PBUS_STATUS_REG) |= 0xC000u;

    /* Baseband RC filter: registers 6/7 serve 40 MHz, 4/5 serve 20 MHz. */
    set_width(settings.width);
    unsigned filter = settings.width == 40 ? 6 : 4;
    analog_write(I2C_BB_FILTER, filter, settings.filter & 63);
    analog_write(I2C_BB_FILTER, filter + 1, (settings.filter >> 8) & 63);

    /* Let the forced gain settle, capture the gain stages it selected, then
     * take PBUS ownership and hold them there with the baseband disabled. */
    delay_us(100);
    unsigned bb = (REG(PBUS_BB_GAIN_REG) >> 9) & 511;
    unsigned rf = (REG(PBUS_RF_GAIN_REG) >> 18) & 511;
    if (settings.bb_gain != ESP_AUTO)
        bb = 0x180 | settings.bb_gain;
    if (settings.rf_gain != ESP_AUTO)
        rf = settings.rf_gain;
    receiver.pbus_ctrl = REG(PBUS_CTRL_REG);
    receiver.pbus_mode = REG(PBUS_MODE_REG);
    receiver.iq_register = REG(IQ_CORRECTION_REG);
    for (unsigned r = 0; r < 4; r++)
        receiver.dc[r] = receiver.dc_hardware[r] = 0;
    REG(PBUS_MODE_REG) &= ~0x08000000u;
    REG(PBUS_CTRL_REG) |= 1u;
    receiver.owned = true;
    REG(BB_ENABLE_REG) &= ~2u;

    /* Receive-only power configuration: both TX groups stay off. */
    bool ok = pbus_write(4, 1, 0) && pbus_write(5, 1, 0) && pbus_write(0, 1, 0x184) &&
              pbus_write(1, 1, 0x189) && pbus_write(1, 2, rf) && pbus_write(0, 1, bb);
    receiver.rf_gain = rf;
    receiver.bb_gain = bb;
    for (unsigned r = 0; r < 4 && ok; r++) {
        receiver.dc[r] = receiver.dc_hardware[r] = rom_pbus_rd(dc_block[r], dc_index[r]) & 511;
        if (settings.dc[r] != ESP_DC_AUTO && settings.dc[r] != receiver.dc[r]) {
            ok = pbus_write(dc_block[r], dc_index[r], settings.dc[r]);
            receiver.dc[r] = settings.dc[r];
        }
    }
    if (settings.iq != ESP_AUTO)
        REG(IQ_CORRECTION_REG) = (receiver.iq_register & ~IQ_FIELDS) | IQ_MANUAL |
                                 ((settings.iq & 31u) << 16) | (((settings.iq >> 8) & 63u) << 21);
    if (!ok)
        return false;

    REG(DUMP_CONFIG_REG) = DUMP_CONFIG_IQ;
    delay_us(100);
    REG(DUMP_CTRL_REG) = radio_dump_control();
#ifdef ESPDR_RX_HEAP
    /* A grant blocks CPU access even while RUN is clear. capture_run()
     * selects bank 0 after writing sentinels. Leave both banks CPU-owned
     * for the DSP test, TX staging and the first capture after tuning. */
    REG(DUMP_BANK_SELECT_REG) &= ~15u;
    memory_barrier();
#else
    REG(DUMP_BANK_SELECT_REG) = (REG(DUMP_BANK_SELECT_REG) & ~15u) | 1u;
#endif
    return true;
}

static unsigned reconfigure(bool retune)
{
    if (!release_receiver())
        return ESP_RADIO_PBUS_FAILED;
    if (retune && !tune_pll(settings.lo_hz))
        return ESP_RADIO_PLL_FAILED;
    if (!configure_receiver())
        return ESP_RADIO_PBUS_FAILED;
    /* Preserve every other CKGEN bit. On the tested PHY baseline this is
     * 0x63 -> 0x73 for 5/6, or back to 0x63 for normal conversion.
     * Reapply after every setting change, including failed-tune recovery. */
    uint8_t mode = receiver.lo_mode == ESP32S3_LO_5_6 ? ESP32S3_CKGEN_5_6_BIT : 0;
    analog_write_bits(ESP32S3_CKGEN_BLOCK, ESP32S3_CKGEN_REG, ESP32S3_CKGEN_5_6_BIT, mode);
    delay_us(3000);
    if ((analog_read(ESP32S3_CKGEN_BLOCK, ESP32S3_CKGEN_REG) & ESP32S3_CKGEN_5_6_BIT) != mode)
        return ESP_RADIO_PLL_FAILED;
#if defined(ESP_PLATFORM) && LORA_AGC
    /* A retune or TX-to-RX restore reinstates the configured stage words. */
    if (lora_agc_state.enabled || lora_agc_state.hold_steps) {
        if (settings.gain != lora_agc_clamp(settings.gain) ||
            settings.rf_gain != ESP_AUTO || settings.bb_gain != ESP_AUTO)
            lora_agc_enable(0);
        lora_agc_set_gain(settings.gain);
    }
#endif
    return ESP_RADIO_OK;
}

unsigned radio_init(void)
{
    power_up_modem();
    if (!calibrate_phy())
        receiver.status = ESP_RADIO_PHY_FAILED;
    else
        receiver.status = reconfigure(true);
    return receiver.status;
}

uint32_t radio_dump_control(void)
{
#ifdef ESPDR_RX_MEDIUM_RING
    _Static_assert(LINK_RING_PAIRS < (1u << 14), "short dump ring length");
    return (1u << 17) | DUMP_CTRL_16MSPS | LINK_RING_PAIRS;
#else
    return DUMP_CTRL_CIRCULAR | (settings.rate == ESP_RATE_16M ? DUMP_CTRL_16MSPS : 0);
#endif
}

unsigned radio_pairs_per_tick(void) { return settings.rate == ESP_RATE_16M ? 1 : 5; }

static bool valid_setting(unsigned op, uint32_t value)
{
    switch (op) {
    case ESP_SET_LO: return value >= ESP_LO_MIN_HZ && value <= ESP_LO_MAX_HZ;
#ifdef ESPDR_RX_MEDIUM_RING
    case ESP_SET_RATE: return value == ESP_RATE_16M;
#else
    case ESP_SET_RATE: return value == ESP_RATE_80M || value == ESP_RATE_16M;
#endif
    case ESP_SET_WIDTH: return value == 20 || value == 40;
    case ESP_SET_FILTER: return !(value & ~0x3F3Fu);
    case ESP_SET_GAIN: return value <= 127;
    case ESP_SET_RF_GAIN: return value <= 511 || value == ESP_AUTO;
    case ESP_SET_BB_GAIN: return value <= 127 || value == ESP_AUTO;
    case ESP_SET_DC: return value >> 12 <= 3 && ((value & 0xFFF) <= 511 || (value & 0xFFF) == ESP_DC_AUTO);
    case ESP_SET_IQ: return !(value & ~0x3F1Fu) || value == ESP_AUTO;
    default: return false;
    }
}

unsigned radio_set(unsigned op, uint32_t value, uint32_t *effective)
{
    if (!valid_setting(op, value))
        return op >= ESP_SET_LO && op <= ESP_SET_IQ ? CTL_BAD_ARGUMENT : CTL_UNKNOWN_OP;
    if (receiver.status == ESP_RADIO_PHY_FAILED)
        return CTL_NOT_READY;

    typeof(settings) previous = settings;
    unsigned stat = 0;
    switch (op) {
    case ESP_SET_LO: settings.lo_hz = value; stat = ESP_STAT_LO_HZ; break;
    case ESP_SET_RATE: settings.rate = value; stat = ESP_STAT_RATE; break;
    case ESP_SET_WIDTH: settings.width = value; stat = ESP_STAT_WIDTH; break;
    case ESP_SET_FILTER: settings.filter = value; stat = ESP_STAT_FILTER; break;
    case ESP_SET_GAIN: settings.gain = value; stat = ESP_STAT_GAIN; break;
    case ESP_SET_RF_GAIN: settings.rf_gain = value; stat = ESP_STAT_RF_GAIN; break;
    case ESP_SET_BB_GAIN: settings.bb_gain = value; stat = ESP_STAT_BB_GAIN; break;
    case ESP_SET_DC: settings.dc[value >> 12] = value & 0xFFF; stat = ESP_STAT_DC0 + (value >> 12); break;
    case ESP_SET_IQ: settings.iq = value; stat = ESP_STAT_IQ; break;
    }
    /* A retune also follows a failed one, whose PLL state is unknown. */
    bool retune = settings.lo_hz != previous.lo_hz || receiver.status == ESP_RADIO_PLL_FAILED;
    receiver.status = reconfigure(retune);
    if (receiver.status != ESP_RADIO_OK) {
        settings = previous;
        receiver.status = reconfigure(true);
        return CTL_FAILED;
    }
    *effective = radio_stat(stat);
    return CTL_OK;
}

uint32_t radio_stat(unsigned index)
{
    switch (index) {
    case ESP_STAT_RADIO: return receiver.status;
    case ESP_STAT_LO_HZ: return receiver.lo_hz;
    case ESP_STAT_RATE: return settings.rate;
    case ESP_STAT_WIDTH: return settings.width;
    case ESP_STAT_FILTER: return settings.filter;
    case ESP_STAT_GAIN: return settings.gain;
    case ESP_STAT_RF_GAIN: return receiver.rf_gain;
    case ESP_STAT_BB_GAIN: return receiver.bb_gain & 127;
    case ESP_STAT_DC0:
    case ESP_STAT_DC1:
    case ESP_STAT_DC2:
    case ESP_STAT_DC3: return receiver.dc[index - ESP_STAT_DC0];
    case ESP_STAT_IQ: {
        uint32_t iq = REG(IQ_CORRECTION_REG);
        return ((iq >> 16) & 31) | (((iq >> 21) & 63) << 8);
    }
    case ESP_STAT_AUTOMATIC: {
        uint32_t automatic = (settings.rf_gain == ESP_AUTO ? 1 : 0) | (settings.bb_gain == ESP_AUTO ? 2 : 0) |
                             (settings.iq == ESP_AUTO ? 64 : 0);
        for (unsigned r = 0; r < 4; r++)
            if (settings.dc[r] == ESP_DC_AUTO)
                automatic |= 4u << r;
        return automatic;
    }
    case ESP_STAT_PLL: return receiver.pll_cap | (receiver.pll_first << 9) | (receiver.pll_length << 18);
    case ESP_STAT_LO_MODE: return receiver.lo_mode;
    case ESP_STAT_PLL_HZ: return receiver.pll_hz;
    case ESP_STAT_SDM_WORD: return receiver.sdm_word;
    default: return 0;
    }
}

/* ---- hooks required by the vendor PHY library ---------------------------------- */

uint32_t phy_enter_critical(void)
{
    uint32_t ps;
    __asm__ volatile("rsil %0, 15" : "=a"(ps)::"memory");
    return ps;
}

void phy_exit_critical(uint32_t ps) { __asm__ volatile("wsr %0, ps; rsync" ::"a"(ps) : "memory"); }

int phy_printf(const char *format, ...)
{
    (void)format;
    return 0;
}

void coex_pti_print(void) {}

int64_t esp_timer_get_time(void) { return (int64_t)(timer_ticks() / 16); }

#ifdef ESPDR_TX
/* ---- transmitter (experimental) ---------------------------------------------------------------- */
#include "transmit.h"
#ifdef ESPDR_TX_GPTIMER
#include "driver/gptimer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define TX_TIMER_HZ 10000000u
#endif

extern void txcal_debuge_mode(void);
extern void txcal_work_mode(void);
extern void start_tx_tone_step(int a, int i, int g, int b, int q, int h);

#define TX_FRONTEND_I_REG (*(volatile uint32_t *)0x60006040u)
#define TX_RING_BASE CAPTURE_BANK_BASE /* capture banks 0..2; bank 3 holds the ROM's working memory */
_Static_assert(TX_RING_BYTES <= (CAPTURE_BANKS - 1) * CAPTURE_BANK_BYTES, "TX overlaps ROM working memory");
#define TX_RING_RECORDS (TX_RING_BYTES / TX_RECORD_BYTES)
#define TX_WATCHDOG_CYCLES 120000000u /* 500 ms */
#define TX_CARRIER_LEAD_US 20000u
#define TX_STATUS_PERIOD_US 5000u

static struct {
    uint32_t lo_hz, rate_hz, limit_s;
    int32_t drift_hz;
    uint32_t word;
    bool prepared, buffered;
    unsigned power;
    int32_t max_steps;
} tx = {.rate_hz = 40000, .limit_s = 600, .max_steps = TX_MAX_STEPS};

/* Bits 17:10 of the frontend register hold (-g) & 0xFF: the gain code; smaller g is stronger (0.28 dB per code for g <= 127). */
static inline void tx_set_gain(unsigned g)
{
    TX_FRONTEND_I_REG = (TX_FRONTEND_I_REG & ~(0xFFu << 10)) | (((0u - g) & 0xFFu) << 10);
}

struct tx_analog_state {
    unsigned pa;
};

/* The PHY's rom_pbus_xpd_tx_on writes TX gain to PBUS (5, 1).
 * The read path for block 5 ignores the index. It cannot save an auxiliary gain. */
static bool tx_analog_begin(struct tx_analog_state *saved, unsigned power)
{
    saved->pa = rom_pbus_rd(5, 1) & 511u;
    return pbus_write(5, 1, power);
}

static bool tx_analog_end(const struct tx_analog_state *saved)
{
    return pbus_write(5, 1, saved->pa);
}

unsigned radio_tx_analog_info(unsigned arg, uint32_t *value)
{
    switch (arg) {
    case 0:
        *value = 1;
        return CTL_OK;
    case 1:
        if (!tx.lo_hz)
            return CTL_NOT_READY;
        *value = tx.lo_hz;
        return CTL_OK;
    default:
        return CTL_BAD_ARGUMENT;
    }
}

unsigned radio_tx_set(unsigned op, uint32_t arg)
{
    switch (op) {
    case TX_OP_LO: {
        /* Check the wire value before multiplying to avoid overflow. */
        if (arg < TX_MIN_HZ / TX_LO_UNIT_HZ || arg > TX_MAX_HZ / TX_LO_UNIT_HZ)
            return CTL_BAD_ARGUMENT;
        tx.lo_hz = arg * TX_LO_UNIT_HZ;
        return CTL_OK;
    }
    case TX_OP_RATE:
#ifdef ESPDR_TX_GPTIMER
        if (arg < 8000 || arg > 125000 || TX_TIMER_HZ % arg)
#else
        if (arg < 8000 || arg > 40000)
#endif
            return CTL_BAD_ARGUMENT;
        tx.rate_hz = arg;
        return CTL_OK;
    case TX_OP_DRIFT: {
        int32_t drift = (int16_t)arg;
        if (drift < -2000 || drift > 2000)
            return CTL_BAD_ARGUMENT;
        tx.drift_hz = drift;
        return CTL_OK;
    }
    case TX_OP_LIMIT:
        if (arg < 1 || arg > 3600)
            return CTL_BAD_ARGUMENT;
        tx.limit_s = arg;
        return CTL_OK;
    case TX_OP_RANGE:
        if (arg < TX_MAX_STEPS || arg > TX_MAX_STEPS_WIDE)
            return CTL_BAD_ARGUMENT;
        tx.max_steps = (int32_t)arg;
        return CTL_OK;
    default:
        return CTL_UNKNOWN_OP;
    }
}


/* The chip's temperature sensor (part of the SAR ADC on the S3), driven as the SDK's sar_periph_ctrl does. 16 raw readings are summed. */
uint32_t radio_tx_temp(unsigned range)
{
    static const uint8_t dac[5] = {5, 7, 15, 11, 10};         /* I2C_SARADC_TSENS_DAC of the ranges (temperature_sensor_attributes) */
    if (range > 4)
        range = 2;
    REG(0x6000E044u) &= ~(1u << 18);                            /* ANA_CONFIG_REG, I2C_SAR_M: the I2C bus to the SAR block on */
    REG(0x6000E048u) |= (1u << 16);                             /* ANA_CONFIG2_REG, ANA_SAR_CFG2_M */
    REG(SYSTEM_PERIP_CLK_EN0_REG) |= SYSTEM_APB_SARADC_CLK_EN;
    REG(SYSTEM_PERIP_RST_EN0_REG) |= SYSTEM_APB_SARADC_RST;
    REG(SYSTEM_PERIP_RST_EN0_REG) &= ~SYSTEM_APB_SARADC_RST;
    SENS.sar_peri_clk_gate_conf.tsens_clk_en = 1;
    SENS.sar_peri_reset_conf.tsens_reset = 1;
    SENS.sar_peri_reset_conf.tsens_reset = 0;
    SENS.sar_tctrl.tsens_power_up_force = 1;
    SENS.sar_tctrl2.tsens_xpd_force = 1;
    SENS.sar_tctrl.tsens_power_up = 1;
    analog_write_bits(0x69, 6, 0x0F, dac[range]);               /* I2C_SAR_ADC, I2C_SARADC_TSENS_DAC */
    delay_us(400);
    uint32_t sum = 0;
    for (unsigned k = 0; k < 16; k++) {
        REG(0x60008850u) |= 1u << 24;                           /* tsens_dump_out */
        uint32_t t = cpu_cycles();
        while (!(REG(0x60008850u) & (1u << 8)) && cpu_cycles() - t < 240000u)       /* tsens_ready */
            ;
        REG(0x60008850u) &= ~(1u << 24);
        sum += REG(0x60008850u) & 0xFFu;                        /* tsens_out */
        delay_us(50);
    }
    return (range << 24) | sum;
}

unsigned radio_tx_begin(uint32_t *word)
{
    struct esp32s3_lo_plan plan;
    tx.prepared = false;
    /* The user limits apply to the on-air centre. Only the PLL uses the
     * oscillator correction, which can cross either nominal endpoint. */
    if (!tx_lo_valid(tx.lo_hz))
        return CTL_BAD_ARGUMENT;
    uint32_t hz = tx.lo_hz;
#ifdef GLORA_FREQCAL
    hz = fc_corrected(hz);
#endif
    if (!esp32s3_plan_lo(hz, ESP32S3_LO_NORMAL, &plan))
        return CTL_BAD_ARGUMENT;
    *word = plan.sdm_word;
    /* The update path writes the whole PLL word (lora_tx_upd_step), so the
     * records may carry across the word's byte boundary - the old low-byte
     * window (TX_LOW_MARGIN) is gone: at TX_OP_RANGE 137 it would be empty
     * and LoRa chirps of 125 kHz bandwidth would not fit. */
    if (receiver.status != ESP_RADIO_OK)
        return CTL_NOT_READY;
    bool ok = release_receiver() && tune_pll(hz);
    if (ok) {
        {
            txcal_debuge_mode(); /* the PHY's own transmit test mode; it may move the PLL, so tune again */
            ok = tune_pll(hz);
        }
    }
    if (!ok) {
        txcal_work_mode();
        receiver.status = reconfigure(true);
        return CTL_FAILED;
    }
    tx.word = plan.sdm_word;
    tx.prepared = true;
    return CTL_OK;
}

#if defined(ESPDR_RAW_TX) || defined(ESPDR_RAW_BATCH_TEST)
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "esp_heap_caps.h"
extern void rom_dac_rate_set(unsigned mode);
struct raw_segment {
    uint32_t end, phase, increment, acceleration;
};
static const struct raw_segment *raw_frame;
static unsigned raw_segments;
static DRAM_ATTR const uint32_t raw_phase_table[256] = {
#include "raw_tx_lut.inc"
};


static volatile uint32_t *const raw_dac = (volatile uint32_t *)0x60033d64u;
static volatile uint32_t *const raw_grant = (volatile uint32_t *)0x600c101cu;

static void raw_key(void)
{
    start_tx_tone_step(1, 0, TX_GAIN_WEAKEST, 0, 0, 0);
    TX_FRONTEND_I_REG &= ~(1u << 18);
    *(volatile uint32_t *)0x60006044u &= ~(1u << 18);
    *(volatile uint32_t *)0x6000604cu &= ~(1u << 18);
    rom_dac_rate_set(1);
}

static unsigned raw_finish(uint32_t grant, unsigned status)
{
    *raw_dac = 0;
    *raw_grant = grant;
    start_tx_tone_step(0, 0, 0, 0, 0, 0);
    txcal_work_mode();
    receiver.status = reconfigure(true);
    tx.prepared = false;
    return receiver.status == ESP_RADIO_OK ? status : CTL_FAILED;
}

static struct {
    uint32_t *out;
    unsigned at, count;
} raw_core1;

static __attribute__((noinline, optimize("O3"))) void raw_fill(uint32_t *dst, unsigned at, unsigned n)
{
    const uint32_t *table = raw_phase_table;
    unsigned lo = 0, hi = raw_segments;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2u;
        if (at < raw_frame[mid].end)
            hi = mid;
        else
            lo = mid + 1u;
    }
    unsigned index = lo;
    unsigned first = index ? raw_frame[index - 1u].end : 0u;
    while (n) {
        const struct raw_segment *segment = &raw_frame[index++];
        unsigned take = segment->end - at;
        if (take > n)
            take = n;
        unsigned from_start = at - first;
        unsigned left = take;
        int32_t acceleration = (int32_t)segment->acceleration;
        while (left) {
            unsigned run = left < 256u ? left : 256u;
            int64_t delta = (int64_t)acceleration * from_start;
            uint32_t phase = segment->phase + from_start * segment->increment +
                             (uint32_t)((delta * ((int64_t)from_start - 1)) >> 17);
            uint32_t increment = segment->increment + (uint32_t)(delta >> 16);
            /* Error from rounding Q48 acceleration to Q32 is bounded by
             * 0.004 cycles over 256 samples even with fractional carry. */
            uint32_t step = (uint32_t)(((int64_t)acceleration + 32768) >> 16);
#pragma GCC unroll 8
            for (unsigned i = 0; i < run; i++) {
                dst[i] = table[phase >> 24];
                phase += increment;
                increment += step;
            }
            dst += run;
            from_start += run;
            left -= run;
        }
        first = segment->end;
        at += take;
        n -= take;
    }
    __asm__ volatile("memw" ::: "memory");
}

/* Render one slice of the frame on both cores into a playback bank and pad
 * up to 128 samples past its end for DAC stop latency. The first call also warms the core-1
 * worker: a cold first launch inside the playback loop would push the first
 * bank switch past its buffer. Returns the render time in CPU cycles. */
static uint32_t raw_render_split(unsigned at, unsigned n, uint32_t *out, uint32_t *stat)
{
    uint32_t start = cpu_cycles();
    unsigned half = n / 2u;
    raw_core1.out = out + half;
    raw_core1.at = at + half;
    raw_core1.count = n - half;
    memory_barrier();
    radio_tx_core1_pending = true;
    raw_fill(out, at, half);
    while (radio_tx_core1_pending)
        ;
    memory_barrier();
    unsigned tail = n + 128u < 16128u ? n + 128u : 16128u;
    for (unsigned i = n; i < tail; i++)
        out[i] = out[n - 1u];
    __asm__ volatile("memw" ::: "memory");
    uint32_t fill = cpu_cycles() - start;
    if (fill > *stat)
        *stat = fill;
    return fill;
}

enum { RAW_BLOCK = 16128, RAW_CYCLES_PER_SAMPLE = 6 };

static unsigned raw_play(unsigned power, unsigned early_us, uint32_t *value)
{
#ifdef ESPDR_RX_HEAP
    uint32_t *const banks[] = {(uint32_t *)CAPTURE_BANK_BASE, (uint32_t *)(CAPTURE_BANK_BASE + CAPTURE_BANK_BYTES)};
    const unsigned grant_bits[] = {1u, 2u};
#else
    uint32_t *const banks[] = {(uint32_t *)0x3fcd0000u, (uint32_t *)0x3fcc0000u};
    const unsigned grant_bits[] = {4u, 2u};
#endif
    unsigned status = radio_tx_begin(value);
    if (status != CTL_OK)
        return status;

    unsigned length = raw_frame[raw_segments - 1].end;
    unsigned last_n = length < RAW_BLOCK ? length : RAW_BLOCK;
    uint32_t render_stat = 0, warm = 0;
    raw_render_split(0, last_n, banks[0], &warm);
    raw_key();
    uint32_t old_grant = *raw_grant;
    /* The DAC bypasses the tone's digital gain. Save the PHY settings and
     * program the RF gain only while the TX chain is keyed. */
    struct tx_analog_state analog;
    unsigned blocks = 0;
    if (!tx_analog_begin(&analog, power)) {
        status = CTL_FAILED;
        goto restore;
    }
    uint32_t grant_base = old_grant & ~15u;
    *raw_grant = grant_base | grant_bits[0];
    uint32_t control = RAW_BLOCK | (1u << 19);
    *raw_dac = control;
    uint32_t ps = phy_enter_critical();
    *raw_dac = control | (1u << 31);
    uint32_t start = cpu_cycles();
    phy_exit_critical(ps);

    uint32_t period = RAW_BLOCK * RAW_CYCLES_PER_SAMPLE - 240u * early_us;
    uint32_t boundary = start + period;
#ifdef ESPDR_RX_HEAP
    /* Reserve the last 64 us of the 403.2 us block for the DAC handoff.
     * With USB active a 20 us guard still allowed late bank switches. */
    const unsigned guard = 64u * 240u;
#else
    const unsigned guard = 720u;
#endif
    blocks = 1;
    for (unsigned at = RAW_BLOCK; at < length; at += RAW_BLOCK) {
        unsigned bank = blocks & 1u;
        last_n = length - at < RAW_BLOCK ? length - at : RAW_BLOCK;
        raw_render_split(at, last_n, banks[bank], &render_stat);
        /* Let ordinary interrupts run while rendering and during most of
         * the wait. Mask them only for the handoff window. */
        while ((int32_t)(cpu_cycles() - (boundary - guard)) < 0)
            ;
        ps = phy_enter_critical();
        if ((int32_t)(cpu_cycles() - boundary) > 120) {
            phy_exit_critical(ps);
            status = CTL_FAILED;
            break;
        }
        while ((int32_t)(cpu_cycles() - boundary) < 0)
            ;
        *raw_grant = grant_base | grant_bits[bank];
        phy_exit_critical(ps);
        boundary += period;
        blocks++;
    }
    if (status == CTL_OK) {
        uint32_t end = boundary - period + RAW_CYCLES_PER_SAMPLE * last_n;
        while ((int32_t)(cpu_cycles() - (end - guard)) < 0)
            ;
        ps = phy_enter_critical();
        while ((int32_t)(cpu_cycles() - end) < 0)
            ;
        *raw_dac = 0;
        phy_exit_critical(ps);
    }
restore:
    *raw_dac = 0;
    bool restored = tx_analog_end(&analog);
    *value = blocks | ((render_stat / 240u) << 16);
    return raw_finish(old_grant, restored ? status : CTL_FAILED);
}

#ifdef ESPDR_RAW_TX
static struct raw_segment *raw_uploaded;
static unsigned raw_uploaded_count;

static unsigned receive_segments(struct raw_segment *segments, unsigned count, uint32_t *value)
{
    uint32_t checksum = 0;
    unsigned bytes = count * sizeof(*segments);
    uint32_t last = cpu_cycles();
    for (unsigned i = 0; i < bytes + 4u;) {
        int byte = serial_try_read();
        if (byte >= 0) {
            if (i < bytes) {
                if (segments)
                    ((uint8_t *)segments)[i] = byte;
            }
            else
                checksum |= (uint32_t)byte << (8u * (i - bytes));
            i++;
            last = cpu_cycles();
        } else if (cpu_cycles() - last > 240000000u) {
            return CTL_FAILED;
        }
    }
    if (!segments)
        return CTL_FAILED;
    if (checksum != esp_rom_crc32_le(0, (const uint8_t *)segments, bytes))
        return CTL_BAD_ARGUMENT;
    unsigned end = 0;
    for (unsigned i = 0; i < count; i++) {
        const struct raw_segment *row = &segments[i];
        /* SF8, 62.5 kHz, CR 4/8, 255 bytes and 255 preamble symbols
         * take 128999168 samples at the 40 MHz DAC rate. */
        if (row->end <= end || row->end > 130000000u || row->end - end > 164000u ||
            (int32_t)row->acceleration < -120000000 || (int32_t)row->acceleration > 120000000)
            return CTL_BAD_ARGUMENT;
        end = row->end;
    }
    *value = end;
    return CTL_OK;
}

#ifdef ESPDR_RX_HEAP
static unsigned raw_play_once(const struct raw_segment *segments, unsigned count,
                              unsigned power, uint32_t *value)
{
    raw_frame = segments;
    raw_segments = count;
    unsigned status = raw_play(power, 0, value);
    raw_frame = NULL;
    raw_segments = 0;
    return status;
}
#endif

unsigned radio_raw_upload(unsigned count, unsigned once_power, uint32_t *value)
{
#ifdef ESPDR_RX_HEAP
    if (once_power) {
        /* The command loop serializes capture and raw_play. The first
         * history phase is idle until the next capture resets its cursors.
         * Keep any separately uploaded replayable frame intact. */
        _Static_assert(TX_RAW_MAX_SEGMENTS * sizeof(struct raw_segment) <= LORA_DEM_RING_RAM_BYTES,
                       "one-shot trajectory exceeds idle RX history");
        struct raw_segment *segments = (struct raw_segment *)stream_ram;
        unsigned status = receive_segments(segments, count, value);
        if (status != CTL_OK)
            return status;
        return raw_play_once(segments, count, once_power, value);
    }
#else
    (void)once_power;
#endif
    raw_uploaded_count = 0;
    heap_caps_free(raw_uploaded);
    raw_uploaded = heap_caps_malloc(count * sizeof(*raw_uploaded), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    unsigned status = receive_segments(raw_uploaded, count, value);
    if (status == CTL_OK) {
        raw_uploaded_count = count;
    } else {
        heap_caps_free(raw_uploaded);
        raw_uploaded = NULL;
    }
    return status;
}

unsigned radio_raw_transmit(unsigned arg, uint32_t *value)
{
    unsigned power = TX_RAW_POWER_DEFAULT;
    if (arg & TX_RAW_PBUS) {
        power = arg ^ TX_RAW_PBUS;
        if (power < TX_RAW_POWER_MIN || power > TX_RAW_POWER_MAX)
            return CTL_BAD_ARGUMENT;
    } else if (arg < TX_GAIN_SAFE_MIN || arg > TX_GAIN_WEAKEST) {
        return CTL_BAD_ARGUMENT;
    }
    if (!raw_uploaded_count)
        return CTL_NOT_READY;
    raw_frame = raw_uploaded;
    raw_segments = raw_uploaded_count;
    return raw_play(power, 0, value);
}
#endif

#endif

#if defined(ESPDR_TX_CORE1) || defined(ESPDR_TX_GPTIMER)
#include "esp_attr.h"
#define TX_HOT IRAM_ATTR __attribute__((noinline))
#define TX_TIMING 1

static struct {
    uint32_t records, min_interval, max_interval, max_write, previous, last_interval;
} tx_timing;

unsigned radio_tx_timing(unsigned arg, uint32_t *value)
{
    switch (arg) {
    case 0: *value = tx_timing.records; break;
    case 1: *value = tx_timing.min_interval; break;
    case 2: *value = tx_timing.max_interval; break;
    case 3: *value = tx_timing.max_write; break;
    default: return CTL_BAD_ARGUMENT;
    }
    return CTL_OK;
}
#else
#define TX_HOT
#define TX_TIMING 0
#endif

struct tx_stream {
    uint32_t head, tail, stage, overruns, underruns, late, last_rx;
    unsigned staged, seq;
};

static inline volatile uint32_t *tx_ring(void)
{
    return (volatile uint32_t *)TX_RING_BASE;
}

static inline uint32_t tx_fill(const struct tx_stream *stream)
{
    return stream->head >= stream->tail ? stream->head - stream->tail :
           stream->head + TX_RING_RECORDS - stream->tail;
}

/* Takes what the host has sent into the ring (at most one USB packet per call). */
static TX_HOT void tx_pull(struct tx_stream *stream)
{
    int c;
    for (unsigned budget = 64; budget && (c = serial_try_read()) >= 0; budget--) {
        stream->stage |= (uint32_t)c << (8 * stream->staged);
        stream->last_rx = cpu_cycles();
        if (++stream->staged == TX_RECORD_BYTES) {
            uint32_t next = stream->head + 1 == TX_RING_RECORDS ? 0 : stream->head + 1;
            if (next == stream->tail) {
                stream->overruns++;
            } else {
                tx_ring()[stream->head] = stream->stage;
                stream->head = next;
            }
            stream->stage = 0;
            stream->staged = 0;
        }
    }
}

static inline uint32_t sat8(uint32_t v) { return v > 255 ? 255 : v; }

static TX_HOT void tx_status(struct tx_stream *stream, uint8_t flags)
{
    uint32_t fill = tx_fill(stream);
    uint8_t frame[TX_STATUS_BYTES] = {TX_STATUS_MAGIC, (uint8_t)stream->seq++, (uint8_t)fill, (uint8_t)(fill >> 8),
                                     (uint8_t)sat8(stream->underruns), (uint8_t)sat8(stream->late), flags, 0};
    frame[7] = (uint8_t)(0x100 - (frame[0] + frame[1] + frame[2] + frame[3] + frame[4] + frame[5] + frame[6]));
    serial_try_write(frame, sizeof(frame));
}

static bool tx_prefill(struct tx_stream *stream)
{
    uint32_t started = cpu_cycles(), status_due = started;
    for (;;) {
        tx_pull(stream);
        uint32_t fill = tx_fill(stream);
        if (fill && ((tx_ring()[(stream->head ? stream->head : TX_RING_RECORDS) - 1] >> 24) & TX_FLAG_END))
            return true;
        if (stream->overruns)
            return false;
#ifndef ESPDR_TX_GPTIMER
        if (!tx.buffered && fill >= TX_PREFILL)
            return true;
#endif
        uint32_t now = cpu_cycles();
        if (now - started > 3u * 240000000u)
            return false;
        if (!tx.buffered && (int32_t)(now - status_due) >= 0) {
            tx_status(stream, 0);
            status_due += TX_STATUS_PERIOD_US * 240u;
        }
    }
}

static TX_HOT void tx_write_record(lora_tx_upd *upd, uint32_t record)
{
#if TX_TIMING
    uint32_t started = cpu_cycles();
#endif
    unsigned gain = (record >> 16) & 0xFF;
    gain = gain < TX_GAIN_SAFE_MIN ? TX_GAIN_SAFE_MIN : gain > TX_GAIN_WEAKEST ? TX_GAIN_WEAKEST : gain;
    uint32_t previous = upd->word;
    lora_tx_upd_step(upd, (int32_t)(int16_t)(record & 0xFFFF), tx.max_steps);
    if (!tx.power)
        tx_set_gain(gain);
    int32_t delta = (int32_t)upd->word - (int32_t)previous;
    bool straddle = upd->wr == 3u && delta > -128 && delta < 128;
    if (straddle) {
        /* The PLL sees each byte write. On a small step carrying into the
         * middle byte, straddle the target with two shorter excursions of
         * opposite signs instead of one nearly 256-step excursion. */
        unsigned middle = ((previous & 0xffu) + (upd->word & 0xffu)) / 2u;
        esp_rom_regi2c_write(I2C_SDM, 1, 5, middle);
    }
    if (upd->wr & 4u)
        esp_rom_regi2c_write(I2C_SDM, 1, 3, upd->b3);
    if (upd->wr & 2u)
        esp_rom_regi2c_write(I2C_SDM, 1, 4, upd->b4);
    if (upd->wr & 1u)
        esp_rom_regi2c_write(I2C_SDM, 1, 5, upd->b5);
#if TX_TIMING
    uint32_t elapsed = cpu_cycles() - started;
    if (elapsed > tx_timing.max_write)
        tx_timing.max_write = elapsed;
    if (tx_timing.records++) {
        uint32_t gap = started - tx_timing.previous;
        tx_timing.last_interval = gap;
        if (!tx_timing.min_interval || gap < tx_timing.min_interval)
            tx_timing.min_interval = gap;
        if (gap > tx_timing.max_interval)
            tx_timing.max_interval = gap;
    }
    tx_timing.previous = started;
#endif
}

#ifdef ESPDR_TX_GPTIMER
struct tx_alarm {
    TaskHandle_t waiter;
    lora_tx_upd *upd;
    uint32_t index, count, period;
    unsigned late;
    bool done;
};

static bool IRAM_ATTR tx_on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *context)
{
    (void)timer;
    (void)event;
    struct tx_alarm *alarm = context;
    if (alarm->done)
        return false;
    if (alarm->index == alarm->count) {
        /* This alarm arrives one full period after the final word. */
        BaseType_t wake = pdFALSE;
        alarm->done = true;
        vTaskNotifyGiveFromISR(alarm->waiter, &wake);
        return wake == pdTRUE;
    }
    uint32_t record = tx_ring()[alarm->index++];
    tx_write_record(alarm->upd, record);
    if (tx_timing.last_interval > alarm->period + alarm->period / 2)
        alarm->late++;
    if ((record >> 24) & TX_FLAG_END)
        alarm->count = alarm->index;
    return false;
}

static unsigned tx_play(struct tx_stream *stream, lora_tx_upd *upd)
{
    uint32_t limit = tx.limit_s * tx.rate_hz;
    uint32_t fill = tx_fill(stream);
    struct tx_alarm state = {
        .waiter = xTaskGetCurrentTaskHandle(), .upd = upd,
        .count = fill < limit ? fill : limit, .period = 240000000u / tx.rate_hz,
    };
    gptimer_handle_t timer = NULL;
    const gptimer_config_t config = {
        .clk_src = GPTIMER_CLK_SRC_APB, .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TX_TIMER_HZ, .intr_priority = 3,
    };
    const gptimer_alarm_config_t alarm = {
        .alarm_count = TX_TIMER_HZ / tx.rate_hz, .flags.auto_reload_on_alarm = true,
    };
    const gptimer_event_callbacks_t callbacks = {.on_alarm = tx_on_alarm};
    if (gptimer_new_timer(&config, &timer) != ESP_OK)
        return TX_END_TIMER;
    bool enabled = false, played = false;
    if (gptimer_register_event_callbacks(timer, &callbacks, &state) == ESP_OK &&
        gptimer_set_alarm_action(timer, &alarm) == ESP_OK &&
        gptimer_enable(timer) == ESP_OK) {
        enabled = true;
        vTaskDelay(pdMS_TO_TICKS(TX_CARRIER_LEAD_US / 1000u));
        if (gptimer_start(timer) == ESP_OK) {
            uint32_t wait_ms = 1000u + 1000u * state.count / tx.rate_hz;
            played = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms)) && state.done;
            gptimer_stop(timer);
        }
    }
    if (enabled)
        gptimer_disable(timer);
    gptimer_del_timer(timer);
    stream->late = state.late;
    if (!played)
        return TX_END_TIMER;
    return (tx_ring()[state.index - 1] >> 24) & TX_FLAG_END ? TX_END_REQUESTED : TX_END_LIMIT;
}
#else
/* Runs while the carrier is on. The ADC dump is stopped and the ROM scratch
 * in bank 3 is intact, so the PLL register writes can use the ROM helper. */
static TX_HOT unsigned tx_play(struct tx_stream *stream, lora_tx_upd *upd)
{
    const uint32_t period = 240000000u / tx.rate_hz;
    const uint32_t total = tx.limit_s * tx.rate_hz;
    const uint32_t status_every = tx.rate_hz / 200u;
    uint32_t lead_end = cpu_cycles() + TX_CARRIER_LEAD_US * 240u;
    while ((int32_t)(cpu_cycles() - lead_end) < 0) {
        if (!tx.buffered)
            tx_pull(stream);
    }

    uint32_t record = TX_GAIN_WEAKEST << 16;
    uint32_t next = cpu_cycles() + period, status_count = 0;
    for (uint32_t played = 0; played < total; played++) {
        if ((int32_t)(cpu_cycles() - next) > 0)
            stream->late++;
        while ((int32_t)(cpu_cycles() - next) < 0)
            ;
        next += period;
        bool end = false;
        if (stream->tail != stream->head) {
            record = tx_ring()[stream->tail];
            stream->tail = stream->tail + 1 == TX_RING_RECORDS ? 0 : stream->tail + 1;
            end = ((record >> 24) & TX_FLAG_END) != 0;
        } else {
            stream->underruns++;
            if (cpu_cycles() - stream->last_rx > TX_WATCHDOG_CYCLES)
                return TX_END_WATCHDOG;
        }
        tx_write_record(upd, record);
        if (end || played + 1 == total) {
            /* Hold the final PLL word for its whole record. */
            while ((int32_t)(cpu_cycles() - next) < 0)
                ;
            return end ? TX_END_REQUESTED : TX_END_LIMIT;
        }
        /* Drain USB after the PLL write so a full packet cannot move its edge. */
        if (!tx.buffered) {
            tx_pull(stream);
            if (++status_count >= status_every) {
                status_count = 0;
                tx_status(stream, TX_STATUS_CARRIER);
            }
        }
    }
    return TX_END_LIMIT;
}
#endif

static uint32_t tx_run_stream(void)
{
    struct tx_stream stream = {.last_rx = cpu_cycles()};
    unsigned reason = TX_END_WATCHDOG;
#if TX_TIMING
    memset(&tx_timing, 0, sizeof(tx_timing));
#endif
    if (tx_prefill(&stream)) {
        lora_tx_upd upd;
        lora_tx_upd_init(&upd, tx.word, tx.drift_hz, tx.rate_hz);
        struct tx_analog_state analog = {0};
        const unsigned power = tx.power;
        if (!power || tx_analog_begin(&analog, power)) {
            start_tx_tone_step(1, 0, TX_GAIN_WEAKEST, 0, 0, 0);
            reason = tx_play(&stream, &upd);
            start_tx_tone_step(0, 0, 0, 0, 0, 0);
        } else {
            reason = TX_END_ANALOG;
        }
        if (power && !tx_analog_end(&analog))
            reason = TX_END_ANALOG;
        analog_write(I2C_SDM, 3, (uint8_t)(tx.word >> 16));
        analog_write(I2C_SDM, 4, (uint8_t)(tx.word >> 8));
        analog_write(I2C_SDM, 5, (uint8_t)tx.word);
    }
    if (stream.overruns)
        reason = TX_END_OVERRUN;
    return (uint32_t)reason << 24 | sat8(stream.underruns) << 16 | (stream.late > 0xFFFF ? 0xFFFF : stream.late);
}


#ifdef ESPDR_TX_CORE1
/* The command task owns RF setup and the USB request/reply framing. It hands
 * both peripherals over to the interrupt-free core until playback is done.
 * Neither an RX capture nor a second TX can start during that handoff. */
volatile bool radio_tx_core1_pending;
static volatile uint32_t tx_summary;

void radio_tx_run_core1(void)
{
    memory_barrier();
#if defined(ESPDR_RAW_TX) || defined(ESPDR_RAW_BATCH_TEST)
    if (raw_core1.count) {
        raw_fill(raw_core1.out, raw_core1.at, raw_core1.count);
        raw_core1.count = 0;
    }
    else
        tx_summary = tx_run_stream();
#else
    tx_summary = tx_run_stream();
#endif
    memory_barrier();
    radio_tx_core1_pending = false;
}
#endif

uint32_t radio_tx_run(unsigned flags)
{
    tx.buffered = (flags & TX_BEGIN_BUFFERED) != 0;
    tx.power = flags >> TX_BEGIN_PBUS_SHIFT;
#ifdef ESPDR_TX_CORE1
    memory_barrier();
    radio_tx_core1_pending = true;
    while (radio_tx_core1_pending)
        platform_yield();
    memory_barrier();
    uint32_t summary = tx_summary;
#else
    uint32_t summary = tx_run_stream();
#endif
    tx.max_steps = TX_MAX_STEPS;
    tx.power = 0;

    txcal_work_mode();
    receiver.status = reconfigure(true);
    tx.prepared = false;
    if (receiver.status != ESP_RADIO_OK)
        summary = (summary & 0xFFFFFFu) | (uint32_t)TX_END_FAILED << 24;
    return summary;
}


#if defined(ESPDR_BENCH_TX) || defined(ESPDR_AIRTEST) || defined(GLORA_PACKET_RADIO)
/* This firmware registers the PHY directly, so pair the low-level RF
 * sleep/wake calls as well. Leave the USB clock and modem domain alone. */
static bool bench_asleep;

void radio_bench_sleep(void)
{
    if (bench_asleep)
        return;
    if (tx.prepared) {
        txcal_work_mode();
        tx.prepared = false;
    }
    if (!release_receiver())
        receiver.status = ESP_RADIO_PBUS_FAILED;
    phy_close_rf();
    phy_xpd_tsens();
    /* Playback is synchronous. The bare-metal worker would otherwise
     * poll the handoff flag at 240 MHz for the whole interframe gap. */
    esp_cpu_stall(1);
    bench_asleep = true;
}

void radio_bench_wake(void)
{
    if (!bench_asleep)
        return;
    esp_cpu_unstall(1);
    phy_wakeup_init();
    bench_asleep = false;
    receiver.status = reconfigure(true);
}

#endif


#endif

#ifdef GLORA_PACKET_RADIO
#include "s3_radio.h"
#include "lora_enc.h"
enum { GLORA_IQ_SEGMENTS = 1u + 2u * (32u + 7u + LORA_MAX_FRAME_SYMBOLS) };
_Static_assert(GLORA_IQ_SEGMENTS * sizeof(struct raw_segment) <= LORA_DEM_RING_RAM_BYTES,
               "Packet trajectory must fit the idle first RX history phase");
_Static_assert(sizeof(struct raw_segment) == sizeof(struct iq_segment), "DAC segment format changed");

static void emit_segment(void *context, unsigned index, const struct iq_segment *segment)
{
    struct raw_segment *rows = context;
    rows[index] = (struct raw_segment){
        segment->end, segment->phase, segment->increment, segment->acceleration
    };
}

unsigned espdr_send_iq(const struct iq_profile *profile, unsigned center_hz, unsigned pbus,
                      const uint8_t *payload, unsigned length, uint32_t *stats)
{
    if (!stats || !stream_ram || (REG(DUMP_BANK_SELECT_REG) & 15u) ||
        !tx_lo_valid(center_hz) ||
        pbus < TX_RAW_POWER_MIN || pbus > TX_RAW_POWER_MAX)
        return CTL_BAD_ARGUMENT;

    struct raw_segment *segments = (struct raw_segment *)stream_ram;
    const unsigned count = iq_build_frame(profile, payload, length, emit_segment, segments);
    if (!count)
        return CTL_BAD_ARGUMENT;
    const unsigned wire_center = (center_hz + TX_LO_UNIT_HZ / 2u) / TX_LO_UNIT_HZ;
    const unsigned result = radio_tx_set(TX_OP_LO, wire_center);
    if (result != CTL_OK)
        return result;
    // raw_finish reconfigures both RX stages from settings and resets the
    // gain law. Resume at the live selector, including the post-clip hold.
    // Capture is stopped here. The next lora_agc_begin clears partial blocks.
    if (!lora_agc_enabled())
        return raw_play_once(segments, count, pbus, stats);
    const struct lora_agc saved = lora_agc_state;
    settings.gain = saved.gain;
    const unsigned status = raw_play_once(segments, count, pbus, stats);
    if (status == CTL_OK && lora_agc_enabled())
        lora_agc_state = saved;
    return status;
}


#endif
