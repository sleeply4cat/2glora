/*
 * Operation codes of the SDK image, answered by port/rfsdk_diag.c and mirrored in
 * s3_sdk/tools/diag.py. Free in the vendor's protocol: its own codes end at 74 (NBLORA_STAT),
 * the dump-engine probe has 100 and 101.
 */
#pragma once

#define RFSDK_INFO 112            /* value: RFSDK_INFO_VALUE, identifies the SDK image */
#define RFSDK_INFO_VALUE 0x53444B31u /* "SDK1" */
#define RFSDK_HEAP_FREE 113       /* bytes free in internal RAM now */
#define RFSDK_HEAP_MIN 114        /* fewest bytes free in internal RAM since the boot */
#define RFSDK_LARGEST_FREE 115    /* largest free block of internal RAM, bytes */
#define RFSDK_STACK_HWM 116       /* stack of the command task never used so far, bytes */
#define RFSDK_CORE1_STACK_HWM 117 /* of core 1's stack, never used so far, bytes */
#define RFSDK_AGC 120           /* receive AGC: bit 0 on, bit 1 measure only, bits 15:8 the selector it holds. After NBLORA_ENABLE */
#define RFSDK_AGC_STAT 121       /* value: lora_agc_stat(arg), see LORA_AGC_STAT_* in modem_c/lora/lora_agc.h */
#define RFSDK_AGC_FORCE 122      /* the bench: the selector of the next gain step, sent between two runs */

#define RFSDK_RESET 125         /* 0: SDK reason and ROM CPU0 reason in bytes 0 and 1, 1: uptime in ms */

/* core1_entry.S */
extern uint8_t rf_core1_stack[];
extern uint8_t rf_core1_stack_top[];
unsigned rf_core1_stack_unused(void);
