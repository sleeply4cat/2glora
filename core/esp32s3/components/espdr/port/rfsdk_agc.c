/*
 * The platform of the receive AGC's law (modem_c/lora/lora_agc.c): a gain step while a capture
 * runs. The vendor changes the gain only between captures, with its whole receive
 * configuration (radio.c: the selector is forced, the stages it selects are read back and
 * held over the PBUS). Inside a capture the stages are already held by software - the
 * receiver is "owned" - so the step is two PBUS writes: the RF stage (block 1, index 2) and
 * the baseband stage (block 0, index 1), with the words the PHY's gain table puts up for the
 * selector. The selector itself is left where it is: ESP_STAT_GAIN keeps the value of the
 * last tune, and the next one repeats the configuration from it.
 *
 * The streaming receiver writes at the bank flip on the RF core. The stock
 * receiver writes from the demodulator feed. Both use RAM code and tables.
 */
#include <stdint.h>

#include "lora_agc.h"

#if LORA_AGC

uint32_t lora_agc_debug[4]; /* the registers of the last PBUS write, for the bench */

#define PBUS_CTRL_REG 0x60006104u /* bit 0 software owner, bit 1 write strobe */
#define PBUS_STATUS_REG 0x60006110u /* bit 31 busy */
#define REG(address) (*(volatile uint32_t *)(address))
#if LORA_RX_SPLIT
/* Even a failed second write and rollback must fit the RF bank service. */
#define PBUS_TIMEOUT_CYCLES 4800u
#else
#define PBUS_TIMEOUT_CYCLES 24000u
#endif

/* The two stage words of each selector 0..127, the RF stage's nine bits above the baseband's
   low seven: read back from the receiver on the bench (experiments/agc/gain_table.py), the
   PHY's gain table as it stands for this PHY version. Bits 8 and 7 of the baseband word are
   those of ESP_SET_BB_GAIN's manual form (radio.c). */
static const uint16_t stage_words[128] = {
    0x0020u, 0x2020u, 0x4020u, 0x6020u, 0x8020u, 0xA020u, 0x1020u, 0x0004u,
    0x2004u, 0x4004u, 0x6004u, 0x8004u, 0xA004u, 0x1004u, 0x3004u, 0x5004u,
    0x7004u, 0x9004u, 0xB004u, 0x1404u, 0x000Eu, 0x200Eu, 0x400Eu, 0x600Eu,
    0x800Eu, 0xA00Eu, 0x100Eu, 0x300Eu, 0x500Eu, 0x700Eu, 0x0068u, 0x2068u,
    0x4068u, 0x6068u, 0x8068u, 0x006Eu, 0x206Eu, 0x406Eu, 0x606Eu, 0x806Eu,
    0xA06Eu, 0x106Eu, 0x306Eu, 0x506Eu, 0x706Eu, 0x906Eu, 0xB06Eu, 0x0052u,
    0x2052u, 0x4052u, 0x6052u, 0x8052u, 0xA052u, 0x1052u, 0x3052u, 0x8072u,
    0xA072u, 0x1072u, 0x3072u, 0x5072u, 0x8078u, 0xA078u, 0x1078u, 0x3078u,
    0x5078u, 0x7078u, 0x9078u, 0xB078u, 0x1478u, 0x507Eu, 0x707Eu, 0x907Eu,
    0xB07Eu, 0x147Eu, 0x347Eu, 0x547Eu, 0x747Eu, 0x947Eu, 0xB47Eu, 0x167Eu,
    0x367Eu, 0x567Eu, 0x767Eu, 0x0020u, 0x2020u, 0x4020u, 0x6020u, 0x8020u,
    0xA020u, 0x1020u, 0x0004u, 0x2004u, 0x4004u, 0x6004u, 0x8004u, 0xA004u,
    0x1004u, 0x3004u, 0x5004u, 0x0006u, 0x2006u, 0x4006u, 0x6006u, 0x8006u,
    0xA006u, 0x1006u, 0x3006u, 0x0062u, 0x2062u, 0x4062u, 0x6062u, 0x8062u,
    0x0068u, 0x2068u, 0x4068u, 0x6068u, 0x8068u, 0xA068u, 0x1068u, 0x3068u,
    0x0050u, 0x2050u, 0x4050u, 0x6050u, 0x8050u, 0xA050u, 0x1050u, 0x3050u,
};

static inline uint32_t cycles(void)
{
    uint32_t c;
    __asm__ volatile("rsr.ccount %0" : "=r"(c));
    return c;
}

static int pbus_write(unsigned block, unsigned index, unsigned value)
{
    uint32_t fields = ((value & 511u) << 6) | ((block & 15u) << 2) | ((index & 3u) << 15);
    REG(PBUS_CTRL_REG) = (REG(PBUS_CTRL_REG) & 0xFFFE0001u) | (fields & 0x1FFFCu) | 2u;
    uint32_t start = cycles(), waited = 0;
    while (REG(PBUS_STATUS_REG) & 0x80000000u) {
        waited = cycles() - start;
        if (waited > PBUS_TIMEOUT_CYCLES) {
            REG(PBUS_CTRL_REG) &= ~2u;
            lora_agc_debug[0] = REG(PBUS_STATUS_REG); /* what the bench reads: RFSDK_AGC_STAT 8 */
            lora_agc_debug[1] = REG(PBUS_CTRL_REG);  /* and 9 */
            lora_agc_debug[2] = waited;               /* cycles waited, and the tries */
            return 1;
        }
    }
    lora_agc_debug[2] = waited;
    REG(PBUS_CTRL_REG) &= ~2u;
    return 0;
}

static int write_stages(unsigned selector)
{
    uint16_t words = stage_words[selector];
    if (pbus_write(1u, 2u, words >> 7))
        return 1;
    return pbus_write(0u, 1u, 0x180u | (words & 127u));
}

int lora_agc_apply(unsigned selector)
{
    if (selector > 127u)
        return 1;
    if (!write_stages(selector))
        return 0;
    /* A failed second write may already have changed the RF stage. */
    write_stages(lora_agc_state.gain);
    return 1;
}

#endif /* LORA_AGC */
