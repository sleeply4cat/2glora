/*
 * Entry of core 1 in the SDK image, started by start_core1() with ets_set_appcpu_boot_addr().
 * Same sequence as the vendor's core1_start (firmware/src/startup.S): interrupts off, windowed
 * register ABI reset, coprocessors 0 (FPU) and 3 (vector extension) enabled, then the vendor's
 * own stack frame for the windowed ABI. Two differences: the exception vectors are ESP-IDF's
 * (the window overflow handlers are all a bare-metal loop needs), and the stack is this file's
 * private allocation below.
 */
    .section .iram1.rf_core1_entry, "ax"
    .literal_position
    .align 4
    .global rf_core1_entry
    .type rf_core1_entry, @function
rf_core1_entry:
    movi    a2, 0
    wsr     a2, intenable
    wsr     a2, windowbase
    movi    a2, 1
    wsr     a2, windowstart
    movi    a2, 9                  /* CP0 (FPU) + CP3 (vector extension) */
    wsr     a2, cpenable
    movi    a2, _vector_table      /* ESP-IDF's vector table */
    wsr     a2, vecbase
    movi    a2, 0x4002f            /* WOE, UM, INTLEVEL 15 */
    wsr     a2, ps
    rsync
    movi    a1, rf_core1_stack_top
    mov     a2, a1
    addi    a1, a1, -32
    s32e    a2, a1, -12
    movi    a0, 0
    call8   core1_main
    /* core1_main() never returns. If it did: '!' to the host, then stop (fatal_error). */
    movi    a2, 0x60038000         /* USB_SERIAL_JTAG_EP1_REG */
    movi    a3, '!'
    s32i    a3, a2, 0
    movi    a3, 1                  /* USB_SERIAL_JTAG_EP1_CONF_REG: WR_DONE */
    s32i    a3, a2, 4
1:  j       1b
    .size rf_core1_entry, . - rf_core1_entry

#ifdef ESPDR_RX_HEAP
    /* The port paints this stack before releasing core 1. Put it before
     * .bss so the hot DSP data no longer shares a bank with decoder code. */
    .section .noinit.rf_core1_stack, "aw", @nobits
#else
    .section .bss.rf_core1_stack, "aw", @nobits
#endif
    .balign 16
    .global rf_core1_stack
rf_core1_stack:
#ifdef ESPDR_RX_HEAP
    .space 4096
#else
    .space 8192
#endif
    .global rf_core1_stack_top
rf_core1_stack_top:
