/* Shared hardware startup for the packet API and the standalone SDK. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "board.h"
#include "capture.h"
#include "control.h"
#include "hal/dedic_gpio_cpu_ll.h"
#include "hal/clk_gate_ll.h"
#include "hal/i2s_ll.h"
#include "platform.h"
#include "radio.h"
#ifdef ESPDR_NARROWBAND
#include "narrowband.h"
#include "stream.h"
#ifdef ESPDR_LORA
#include "lora_demod.h"
#ifdef ESPDR_SDK_COMMANDS
static uint8_t lora_fetch; /* NBLORA_FETCH answered: records go out after the reply */
#endif
#endif
#ifdef ESPDR_TX
#include "transmit.h"
#endif
#endif
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/io_mux_reg.h"
#include "soc/system_reg.h"

#define CPU_HZ 240000000u
#define IDLE_RELEASE_CYCLES CPU_HZ /* release the link after 1 s without commands */
#define PARTIAL_REQUEST_CYCLES (CPU_HZ / 10)

static const unsigned link_gpio[LINK_LINES] = {LINK_GPIOS};

/* Dedicated-GPIO output signals: bits 0..7 of each core's port. */
static const unsigned link_signal[LINK_LINES] = {
    PRO_ALONEGPIO_OUT0_IDX, PRO_ALONEGPIO_OUT1_IDX, PRO_ALONEGPIO_OUT2_IDX, PRO_ALONEGPIO_OUT3_IDX,
    PRO_ALONEGPIO_OUT4_IDX, PRO_ALONEGPIO_OUT5_IDX, PRO_ALONEGPIO_OUT6_IDX, PRO_ALONEGPIO_OUT7_IDX,
    CORE1_GPIO_OUT0_IDX,    CORE1_GPIO_OUT1_IDX,    CORE1_GPIO_OUT2_IDX,    CORE1_GPIO_OUT3_IDX,
    CORE1_GPIO_OUT4_IDX,    CORE1_GPIO_OUT5_IDX,    CORE1_GPIO_OUT6_IDX,    CORE1_GPIO_OUT7_IDX,
};

static uint8_t mac[6];
static bool outputs_enabled;

/* The on-board WS2812 retains its last colour through a CPU/RAM reload.
 * Send 24 zero bits on GPIO48; a static low alone does not clear it. */
static void rgb_led_off(void)
{
    REG(IO_MUX_GPIO48_REG) = (PIN_FUNC_GPIO << MCU_SEL_S) | (1u << FUN_DRV_S);
    REG(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * 48) = SIG_GPIO_OUT_IDX | GPIO_FUNC0_OEN_SEL;
    REG(GPIO_OUT1_W1TC_REG) = 1u << 16;
    REG(GPIO_ENABLE1_W1TS_REG) = 1u << 16;
    delay_us(300);
    for (unsigned bit = 0; bit < 24; ++bit) {
        uint32_t start = cpu_cycles();
        REG(GPIO_OUT1_W1TS_REG) = 1u << 16;
        while (cpu_cycles() - start < 72) {}
        REG(GPIO_OUT1_W1TC_REG) = 1u << 16;
        while (cpu_cycles() - start < 300) {}
    }
    delay_us(300);
}

/* Continuous hardware MCLK, independent of both CPU-driven data lanes.
 * The restored crystal feeds the ESP BBPLL; PLL240 / 12 gives 20 MHz on
 * GPIO41 -> Br B12/F4. No DMA, I2S data transfer or per-edge CPU writes. */
#ifndef ESPDR_NARROWBAND
static void init_forwarded_clock(void)
{
    REG(GPIO_ENABLE_W1TC_REG) = 1u << 8; /* release former clock pad */
    REG(GPIO_ENABLE1_W1TC_REG) = 1u << 9;
    periph_ll_enable_clk_clear_rst(PERIPH_I2S0_MODULE);
    I2S0.tx_clkm_conf.clk_en = 1;
    i2s_ll_tx_disable_clock(&I2S0);
    i2s_ll_tx_clk_set_src(&I2S0, I2S_CLK_SRC_PLL_240M);
    const hal_utils_clk_div_t divider = {.integer = 12, .denominator = 0, .numerator = 0};
    i2s_ll_tx_set_mclk(&I2S0, &divider);
    i2s_ll_mclk_bind_to_tx_clk(&I2S0);
    i2s_ll_tx_enable_clock(&I2S0);
    REG(PERIPHS_IO_MUX_GPIO0_U + 4 * 41) = (PIN_FUNC_GPIO << MCU_SEL_S) | FUN_IE | (1u << FUN_DRV_S);
    REG(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * 41) = I2S0_MCLK_OUT_IDX | GPIO_FUNC0_OEN_SEL;
    REG(GPIO_ENABLE1_W1TS_REG) = 1u << 9;
    memory_barrier();
}
#endif

/* ---- link pins ------------------------------------------------------------------ */

static void configure_pads(void)
{
    for (unsigned i = 0; i < LINK_LINES; i++) {
        unsigned gpio = link_gpio[i];
        unsigned drive = (gpio == 17 || gpio == 18) ? LINK_DRIVE_10MA_GPIO17_18 : LINK_DRIVE_10MA;
        REG(PERIPHS_IO_MUX_GPIO0_U + 4 * gpio) = (1u << MCU_SEL_S) | FUN_IE | (drive << FUN_DRV_S);
    }
    memory_barrier();
}

static void set_outputs(bool enable)
{
    uint32_t low = 0, high = 0;
    for (unsigned i = 0; i < LINK_LINES; i++) {
        unsigned gpio = link_gpio[i];
        if (gpio < 32)
            low |= 1u << gpio;
        else
            high |= 1u << (gpio - 32);
    }
    if (enable) {
        configure_pads();
        dedic_gpio_cpu_ll_write_all(0); /* core 1 keeps its port at 0 when idle */
        REG(GPIO_ENABLE_W1TS_REG) = low;
        REG(GPIO_ENABLE1_W1TS_REG) = high;
    } else {
        REG(GPIO_ENABLE_W1TC_REG) = low;
        REG(GPIO_ENABLE1_W1TC_REG) = high;
    }
    memory_barrier();
    outputs_enabled = enable;
}

static void init_link(void)
{
    configure_pads();
    set_outputs(false);
    REG(SYSTEM_CPU_PERI_CLK_EN_REG) |= SYSTEM_CLK_EN_DEDICATED_GPIO;
    for (unsigned i = 0; i < LINK_LINES; i++)
        REG(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * link_gpio[i]) = link_signal[i] | GPIO_FUNC0_OEN_SEL;
    dedic_gpio_cpu_ll_write_all(0);
}

void espdr_boot(void)
{
    platform_init();
    rgb_led_off();
    init_link();
    start_core1();
    read_mac(mac);
    radio_init();
#ifndef ESPDR_NARROWBAND
    init_forwarded_clock();
#endif

}

#ifdef ESPDR_SDK_COMMANDS
#include "../../../main/commands.inc"
#endif
