// void lora_dechirp_s3(int16_t *dst, const int8_t *iq,
//                      const int16_t *chirp, unsigned count)
// CS8 times Q15, with gain 128. Coefficients are in [-32767, 32767],
// so the rounded components fit in int16_t even at the CS8 endpoints.

    .macro dechirp name, stride
    .section .text.\name,"ax",@progbits
    .p2align 2
    .global \name
    .type \name,@function
\name:
    entry   a1, 16
    movi    a6, 128
    loop    a5, .Ldechirp_done\@
    .if \stride == 4
    l32i.n  a7, a3, 0
    extui   a8, a7, 8, 8
    .else
    l8ui    a7, a3, 0
    l8ui    a8, a3, 1
    .endif
    l16si   a9, a4, 0
    l16si   a10, a4, 2
    sext    a7, a7, 7
    sext    a8, a8, 7
    mul16s  a11, a7, a9
    mul16s  a12, a8, a10
    mul16s  a13, a7, a10
    mul16s  a14, a8, a9
    sub     a11, a11, a12
    add     a13, a13, a14
    add     a11, a11, a6
    add     a13, a13, a6
    srai    a11, a11, 8
    srai    a13, a13, 8
    s16i    a11, a2, 0
    s16i    a13, a2, 2
    addi    a3, a3, \stride
    addi    a4, a4, 4
    addi    a2, a2, 4
.Ldechirp_done\@:
    retw.n
    .size \name, .-\name
    .endm

    dechirp lora_dechirp_s3, 2
// AIR14 archive words hold two phases. Use the low I/Q pair of each word.
    dechirp lora_dechirp_archive_s3, 4
