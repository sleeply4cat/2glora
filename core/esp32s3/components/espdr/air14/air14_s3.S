// AIR14 kernels. One call processes the same bounded chunk as the C pump.

    .section .text.air14_pack_input,"ax",@progbits
    .p2align 2
    .global air14_pack_input
    .type air14_pack_input,@function
// void air14_pack_input(int16_t *dst, const int8_t *iq, const pair *rot,
//                       pair *phase, const pair *step)
// 128 complex values. IQ is at least halfword-aligned. Keep the recurrence
// in FPU registers and use the scale field of trunc.s for the Q7 output.
air14_pack_input:
    entry   a1, 16
    lsi     f0, a5, 0
    lsi     f1, a5, 4
    lsi     f2, a6, 0
    lsi     f3, a6, 4
    movi    a7, 128
    loop    a7, .Lpack_done
    lsi     f4, a4, 0
    lsi     f5, a4, 4
    l16si   a8, a3, 0
    mul.s   f6, f4, f0
    mul.s   f7, f5, f0
    sext    a9, a8, 7
    srai    a8, a8, 8
    float.s f8, a9, 0
    float.s f9, a8, 0
    msub.s  f6, f5, f1
    madd.s  f7, f4, f1
    mov.s   f10, f0
    mul.s   f0, f2, f0
    mul.s   f11, f2, f1
    mul.s   f12, f8, f6
    mul.s   f13, f9, f6
    msub.s  f0, f3, f1
    madd.s  f11, f3, f10
    msub.s  f12, f9, f7
    madd.s  f13, f8, f7
    mov.s   f1, f11
    addi.n  a3, a3, 2
    addi.n  a4, a4, 8
    trunc.s a8, f12, 7
    trunc.s a9, f13, 7
    s16i    a8, a2, 0
    s16i    a9, a2, 2
    addi.n  a2, a2, 4
.Lpack_done:
    ssi     f0, a5, 0
    ssi     f1, a5, 4
    retw.n
    .size air14_pack_input, .-air14_pack_input

    .section .text.air14_score_magnitudes,"ax",@progbits
    .p2align 2
    .global air14_score_magnitudes
    .type air14_score_magnitudes,@function
// float air14_score_magnitudes(float *out, const pair *bins, unsigned chips)
// Visit [0, chips-1, ..., 1] and preserve the FMA order of the SDK build.
air14_score_magnitudes:
    entry   a1, 16
    addi.n  a5, a4, -1
    movi.n  a6, 0
    const.s f8, 0                       // sum
    const.s f9, 3                       // 0.5
    loop    a4, .Lscore_done
    and     a7, a6, a5
    addx8   a7, a7, a3
    lsi     f0, a7, 4
    lsi     f1, a7, 0
    addi.n  a6, a6, -1
    mul.s   f0, f0, f0
    madd.s  f0, f1, f1

    // Xtensa ISA Summary 4.3.11.5, IEEE-754 single-precision square root.
    // Refine reciprocal sqrt in reduced range, then restore the exponent
    // and round with DIVN. Keep the score and sum in FPU registers.
    sqrt0.s f1, f0
    const.s f2, 0
    nexp01.s f3, f0
    mov.s   f4, f9
    maddn.s f2, f1, f1
    mov.s   f5, f3
    addexp.s f3, f9
    neg.s   f6, f5
    maddn.s f4, f2, f3
    const.s f2, 0
    const.s f7, 0
    maddn.s f1, f4, f1
    const.s f4, 0
    maddn.s f2, f6, f1
    maddn.s f7, f1, f3
    mov.s   f3, f9
    maddn.s f4, f9, f1
    maddn.s f5, f2, f2
    maddn.s f3, f7, f1
    neg.s   f6, f4
    maddn.s f2, f5, f6
    maddn.s f4, f3, f4
    mksadj.s f6, f0
    nexp01.s f5, f0
    neg.s   f4, f4
    maddn.s f5, f2, f2
    addexpm.s f2, f6
    addexp.s f4, f6
    divn.s  f2, f5, f4

    ssi     f2, a2, 0
    addi.n  a2, a2, 4
    madd.s  f8, f2, f2
.Lscore_done:
    rfr     a2, f8
    retw.n
    .size air14_score_magnitudes, .-air14_score_magnitudes

    .section .text.air14_fft_columns,"ax",@progbits
    .p2align 2
    .global air14_fft_columns
    .type air14_fft_columns,@function
// void air14_fft_columns(pair *data, const pair *tw, unsigned half,
//                       unsigned groups, unsigned tw_stride, int inverse)
// A short stage (half = 2, 4, 8). Reuse each twiddle across the groups.
// tw_stride is in bytes. Keep each complex product's FMA order.
air14_fft_columns:
    entry   a1, 16
    slli    a8, a4, 3                   // byte offset to the right half
    slli    a9, a4, 4                   // byte distance between groups
    // At least four groups for n >= 64, half <= 8. Process two
    // independent groups together. The twiddle stays in f0:f1.
    srli    a5, a5, 1
    add.n   a12, a9, a9
.Lfft_column:
    lsi     f0, a3, 0
    lsi     f1, a3, 4
    mov.n   a10, a2
    add.n   a11, a2, a8
    neg.s   f2, f1
    add.n   a13, a10, a9
    add.n   a14, a11, a9
    movnez.s f1, f2, a7
    loop    a5, .Lfft_column_done
    lsi     f2, a11, 0
    lsi     f3, a11, 4
    lsi     f4, a14, 0
    lsi     f5, a14, 4
    mul.s   f6, f2, f0
    mul.s   f7, f3, f0
    mul.s   f8, f4, f0
    mul.s   f9, f5, f0
    msub.s  f6, f3, f1
    madd.s  f7, f2, f1
    msub.s  f8, f5, f1
    madd.s  f9, f4, f1
    lsi     f2, a10, 0
    lsi     f3, a10, 4
    lsi     f4, a13, 0
    lsi     f5, a13, 4
    add.s   f10, f2, f6
    add.s   f11, f3, f7
    sub.s   f2, f2, f6
    sub.s   f3, f3, f7
    add.s   f12, f4, f8
    add.s   f13, f5, f9
    sub.s   f4, f4, f8
    sub.s   f5, f5, f9
    ssi     f10, a10, 0
    ssi     f11, a10, 4
    ssi     f2, a11, 0
    ssi     f3, a11, 4
    ssi     f12, a13, 0
    ssi     f13, a13, 4
    ssi     f4, a14, 0
    ssi     f5, a14, 4
    add.n   a10, a10, a12
    add.n   a11, a11, a12
    add.n   a13, a13, a12
    add.n   a14, a14, a12
.Lfft_column_done:
    add.n   a3, a3, a6
    addi.n  a2, a2, 8
    addi.n  a4, a4, -1
    bnez    a4, .Lfft_column
    retw.n
    .size air14_fft_columns, .-air14_fft_columns

// Same arguments as fft_columns. Two adjacent butterflies share pointer
// updates. Interleave their products to cover FPU dependencies.
    .section .text.air14_fft_rows,"ax",@progbits
    .p2align 2
    .global air14_fft_rows
    .type air14_fft_rows,@function
air14_fft_rows:
    entry   a1, 16
    slli    a8, a4, 3
    srli    a4, a4, 1
    // Conjugate the twiddle by swapping the two fused operations.
    .macro fft_rows real, imag
.Lrow\@:
    add.n   a9, a2, a8
    mov.n   a10, a3
    loop    a4, .Lend\@
    lsi     f0, a10, 0
    lsi     f1, a10, 4
    add.n   a10, a10, a6
    lsi     f2, a9, 0
    lsi     f3, a9, 4
    lsi     f4, a10, 0
    lsi     f5, a10, 4
    mul.s   f8, f2, f0
    mul.s   f9, f3, f0
    lsi     f6, a9, 8
    lsi     f7, a9, 12
    \real   f8, f3, f1
    \imag   f9, f2, f1
    mul.s   f10, f6, f4
    mul.s   f11, f7, f4
    lsi     f0, a2, 0
    lsi     f1, a2, 4
    \real   f10, f7, f5
    \imag   f11, f6, f5
    lsi     f2, a2, 8
    lsi     f3, a2, 12
    add.s   f4, f0, f8
    add.s   f5, f1, f9
    sub.s   f0, f0, f8
    sub.s   f1, f1, f9
    add.s   f6, f2, f10
    add.s   f7, f3, f11
    sub.s   f2, f2, f10
    sub.s   f3, f3, f11
    ssi     f4, a2, 0
    ssi     f5, a2, 4
    ssi     f6, a2, 8
    ssi     f7, a2, 12
    ssi     f0, a9, 0
    ssi     f1, a9, 4
    ssi     f2, a9, 8
    ssi     f3, a9, 12
    add.n   a10, a10, a6
    addi.n  a2, a2, 16
    addi.n  a9, a9, 16
.Lend\@:
    mov.n   a2, a9
    addi.n  a5, a5, -1
    bnez    a5, .Lrow\@
    retw.n
    .endm
    bnez    a7, .Linverse
    fft_rows msub.s, madd.s
.Linverse:
    fft_rows madd.s, msub.s
    .size air14_fft_rows, .-air14_fft_rows

// data[k] *= rot * chirp[k], rot *= step. Visit the upper half first,
// carrying the phase across the wrap without masking each sample index.
    .macro rotate_span
    loop    a4, .Lspan_end\@
    lsi     f4, a8, 0
    lsi     f5, a8, 4
    mul.s   f6, f0, f4
    mul.s   f7, f1, f4
    lsi     f8, a7, 0
    lsi     f9, a7, 4
    msub.s  f6, f1, f5
    madd.s  f7, f0, f5
    mul.s   f10, f0, f2
    mul.s   f11, f1, f2
    mul.s   f12, f8, f6
    mul.s   f13, f9, f6
    msub.s  f10, f1, f3
    madd.s  f11, f0, f3
    msub.s  f12, f9, f7
    madd.s  f13, f8, f7
    mov.s   f0, f10
    mov.s   f1, f11
    addi.n  a8, a8, 8
    ssi     f12, a7, 0
    ssi     f13, a7, 4
    addi.n  a7, a7, 8
.Lspan_end\@:
    .endm

    .section .text.air14_shift,"ax",@progbits
    .p2align 2
    .global air14_shift
    .type air14_shift,@function
air14_shift:
    entry   a1, 16
    lsi     f0, a5, 0
    lsi     f1, a5, 4
    lsi     f2, a6, 0
    lsi     f3, a6, 4
    addx8   a7, a4, a2
    addx8   a8, a4, a3
    movi.n  a9, 2
.Lspan:
    rotate_span
    mov.n   a7, a2
    mov.n   a8, a3
    addi.n  a9, a9, -1
    bnez    a9, .Lspan
    retw.n
    .size air14_shift, .-air14_shift

// Advance the same recurrence by one DMA block and retain its phase.
    .section .text.air14_shift_span,"ax",@progbits
    .p2align 2
    .global air14_shift_span
    .type air14_shift_span,@function
air14_shift_span:
    entry   a1, 16
    lsi     f0, a5, 0
    lsi     f1, a5, 4
    lsi     f2, a6, 0
    lsi     f3, a6, 4
    mov.n   a7, a2
    mov.n   a8, a3
    rotate_span
    ssi     f0, a5, 0
    ssi     f1, a5, 4
    retw.n
    .size air14_shift_span, .-air14_shift_span
