/*
 * Narrowband decimation: 16 Msps IQ -> CIC4 /16 -> FIR /R2.
 *
 * Output sample k is a function of input pairs only (never of earlier
 * output), so each capture unit can be computed independently, by either
 * core: the unit re-reads the end of the unit before it as filter history.
 * Every output belongs to exactly one unit: the one holding the last input
 * pair that influences it.
 *
 *   stage 1 output j  = CIC over the 61 input pairs ending at pair 16j+15
 *   stage 2 output k  = FIR over stage-1 outputs R2*k-(T-1) .. R2*k
 *
 * The CIC is evaluated as the FIR it is (kernel (1+z^-1+...+z^-15)^4, see dsp_cic_taps): block j needs the 64 samples of
 * blocks j-3..j, so a unit starts three blocks before the first stage-1 output its FIR needs, with the sample rings
 * zeroed, and every later output is exact. This equals integrating and combing in 32-bit arithmetic (nothing wraps:
 * 10-bit input times a kernel sum of 2^16 is at most 2^25), bit for bit.
 * Only 32-bit arithmetic is used: core 1 must never call into the ROM
 * (64-bit helpers would), because captures overwrite the ROM's data.
 *
 * DEC_N (2 or 4; s3_dsp/decim.h, the 2glora project's own code) builds stage 1 another way. On the
 * host both are the recursive form in plain C (s3_dsp/decim.h, wrapping 32-bit arithmetic, the
 * state restarted at every unit; an output is exact and units stay independent). On the ESP32-S3
 * both are the same filters as FIRs on the SIMD unit, in the lean form further down:
 *
 *   DEC_N = 4  the same filter as this file's: the stream is bit for bit the vendor's.
 *              NB_DSP_VERIFY holds the SIMD form against the FIR form in plain C.
 *   DEC_N = 2  the triangle (1 + ... + z^-15)^2, the square root of this file's kernel: four
 *              ee.vmulas.s16.accx a channel instead of eight. Half the stopband against what
 *              aliases into the passband (-23 dB against -46 dB for a carrier at the far edge of
 *              an alias zone). NB_DSP_VERIFY holds it against the recursive form in plain C.
 */
#include "dsp.h"

#include "dsp_taps.h"
#ifdef DEC_N
#include "decim.h"
#if defined(__XTENSA__) && DEC_N == 3
#error "DEC_N = 2 or 4 in the image; 3 exists for the host test of s3_dsp/decim.h"
#endif
#endif
/* The sample rings (the FIR form's and the SIMD unit's) and the FIR form in plain C: the
 * vendor's paths, and with DEC_N = 4 the reference the on-chip test holds the recursive form
 * against. */
#if !defined(DEC_N) || (defined(__XTENSA__) && DEC_N == 4)
#define CIC_RINGS 1
#endif
/* The lean SIMD stage 1 of DEC_N = 2 and 4 on the ESP32-S3. */
#ifdef DEC_N
#define DEC_LOOP 1 /* dsp_unit() works a run of blocks at a time */
#endif
#if defined(__XTENSA__) && defined(DEC_N) && (DEC_N == 2 || DEC_N == 4)
#define DEC_LEAN 1 /* ...on the SIMD unit */
#endif
#if defined(DEC_LEAN) && DEC_N == 4
#define DEC_LEAN_C4 1 /* the plain C reference is the vendor's FIR form: no recursive state */
#endif
#if !defined(DEC_N) || (defined(__XTENSA__) && DEC_N == 4)
#define CIC_FIR_FORM 1
#endif
#ifdef PROFILE
extern volatile uint32_t dsp_prof[4];
static inline uint32_t cc(void){uint32_t c; __asm__ volatile("rsr.ccount %0":"=a"(c)); return c;}
#define PT(i,e) (dsp_prof[i] += (e))
#else
#define cc() 0
#define PT(i,e) ((void)(e))
#endif

#ifdef __XTENSA__
/* Set by the on-chip test (NB_DSPBENCH) to compare the SIMD paths with the plain C ones. */
extern volatile uint32_t dsp_scalar_only;
#endif

#define R1 DSP_R1
#ifdef DEC_N
#define CIC_EXTRA (DEC_N + 1u) /* the recursive form: blocks of run-up before an output is exact */
#else
#define CIC_EXTRA 3u /* blocks before a block that its CIC output still needs */
#endif
#define HIST 128u    /* stage-1 history ring, power of two >= longest FIR */
#define CIC_SHIFT 11 /* CIC gain 2^16, 10-bit input: full scale -> +-2^14 */
#define IDLE_BLOCKS 32u

#ifndef DSP_FUNC
#define DSP_FUNC dsp_unit
#define DSP_ATTR
#endif

/* I is bits 0..9 and Q bits 10..19 of a capture word, two's complement. */
static inline int32_t sx_i(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int32_t sx_q(uint32_t w) { return (int32_t)(w << 12) >> 22; }

static inline int32_t clamp(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

#ifdef CIC_FIR_FORM
/*
 * Stage 1 for one block: unpacks its 16 pairs into the sample rings (each block twice, so that the four newest blocks are
 * always one contiguous run) and returns the CIC output, ci[0] for I and ci[1] for Q, before the final shift.
 * `slot` is the block number mod 4; the window of block j is the slots after it, in time order.
 */
static void DSP_ATTR __attribute__((noinline)) cic_block_c(const uint32_t *p, int16_t *ri, int16_t *rq, unsigned slot,
                                                          int32_t *ci)
{
    for (unsigned n = 0; n < R1; n++) {
        const uint32_t w = p[n];
        ri[R1 * slot + n] = ri[R1 * (slot + 4) + n] = (int16_t)sx_i(w);
        rq[R1 * slot + n] = rq[R1 * (slot + 4) + n] = (int16_t)sx_q(w);
    }
    const int16_t *wi = ri + R1 * ((slot + 1) & 3), *wq = rq + R1 * ((slot + 1) & 3);
    int32_t ai = 0, aq = 0;
    for (unsigned n = 0; n < 4 * R1; n++) {
        ai += (int32_t)dsp_cic_taps[n] * wi[n];
        aq += (int32_t)dsp_cic_taps[n] * wq[n];
    }
    ci[0] = ai;
    ci[1] = aq;
}
#endif

#if defined(__XTENSA__) && !defined(DEC_N)
/*
 * Stage 1 for one block on the S3's SIMD unit. Same job and same result as cic_block_c().
 *
 * Unpacking: the 16 words of the block (at any word alignment: ee.ld.128.usar.ip and ee.src.q realign them) become
 * four vectors of four words. I is the sign-extended low 10 bits: shift left 22, arithmetic shift right 22; Q is
 * bits 10..19: shift left 12, then right 22 (ssr sets the shift amount for ee.vsl.32 and ee.vsr.32). ee.vunzip.16
 * packs the 32-bit lanes of two vectors into 16-bit lanes, in order. The samples go into the rings twice, as in the
 * C version. The 64-tap FIR is eight ee.vmulas.s16.accx per channel (8 multiply-adds each, into the 40-bit ACCX).
 */
#define CIC_STEP(w, t) \
    "ee.vld.128.ip q1, %[" #w "], 16\n ee.vld.128.ip q2, %[" #t "], 16\n ee.vmulas.s16.accx q1, q2\n"
#define CIC_DOT(w, t) \
    "ee.zero.accx\n" CIC_STEP(w, t) CIC_STEP(w, t) CIC_STEP(w, t) CIC_STEP(w, t) \
    CIC_STEP(w, t) CIC_STEP(w, t) CIC_STEP(w, t) CIC_STEP(w, t)
#define CIC_STORE(d, d2) \
    "ee.vst.128.ip q1, %[" #d "], 16\n ee.vst.128.ip q3, %[" #d "], 0\n" \
    "ee.vst.128.ip q1, %[" #d2 "], 16\n ee.vst.128.ip q3, %[" #d2 "], 0\n"

static void DSP_ATTR __attribute__((noinline)) cic_block_pie(const uint32_t *p, int16_t *ri, int16_t *rq, unsigned slot,
                                                            int32_t *ci)
{
    int16_t *di = ri + R1 * slot, *di2 = ri + R1 * (slot + 4);
    int16_t *dq = rq + R1 * slot, *dq2 = rq + R1 * (slot + 4);
    const int16_t *wi = ri + R1 * ((slot + 1) & 3), *wq = rq + R1 * ((slot + 1) & 3);
    const int16_t *t1 = dsp_cic_taps, *t2 = dsp_cic_taps;
    int32_t acc_i, acc_q, k;
    __asm__ volatile(
        "ee.ld.128.usar.ip q0, %[src], 16\n ee.vld.128.ip q1, %[src], 16\n ee.vld.128.ip q2, %[src], 16\n"
        "ee.vld.128.ip q3, %[src], 16\n ee.vld.128.ip q4, %[src], 0\n"
        "ee.src.q q5, q0, q1\n ee.src.q q6, q1, q2\n ee.src.q q7, q2, q3\n ee.src.q q0, q3, q4\n"
        /* I: sign-extend bits 0..9 */
        "movi %[k], 22\n ssr %[k]\n"
        "ee.vsl.32 q1, q5\n ee.vsl.32 q2, q6\n ee.vsl.32 q3, q7\n ee.vsl.32 q4, q0\n"
        "ee.vsr.32 q1, q1\n ee.vsr.32 q2, q2\n ee.vsr.32 q3, q3\n ee.vsr.32 q4, q4\n"
        "ee.vunzip.16 q1, q2\n ee.vunzip.16 q3, q4\n"
        CIC_STORE(di, di2)
        /* Q: sign-extend bits 10..19 */
        "movi %[k], 12\n ssr %[k]\n"
        "ee.vsl.32 q1, q5\n ee.vsl.32 q2, q6\n ee.vsl.32 q3, q7\n ee.vsl.32 q4, q0\n"
        "movi %[k], 22\n ssr %[k]\n"
        "ee.vsr.32 q1, q1\n ee.vsr.32 q2, q2\n ee.vsr.32 q3, q3\n ee.vsr.32 q4, q4\n"
        "ee.vunzip.16 q1, q2\n ee.vunzip.16 q3, q4\n"
        CIC_STORE(dq, dq2)
        /* the two 64-tap dot products */
        CIC_DOT(wi, t1) "rur.accx_0 %[ai]\n"
        CIC_DOT(wq, t2) "rur.accx_0 %[aq]\n"
        : [src] "+a"(p), [di] "+a"(di), [di2] "+a"(di2), [dq] "+a"(dq), [dq2] "+a"(dq2), [wi] "+a"(wi), [wq] "+a"(wq),
          [t1] "+a"(t1), [t2] "+a"(t2), [k] "=&a"(k), [ai] "=a"(acc_i), [aq] "=a"(acc_q)
        :
        : "memory");
    ci[0] = acc_i;
    ci[1] = acc_q;
}
#undef CIC_STEP
#undef CIC_DOT
#undef CIC_STORE
#endif

#if defined(DEC_LEAN)
/*
 * Stage 1 on the SIMD unit, the lean form (2glora): one block at a time where the blocks do not lie
 * in a row, and whole turns of the sample ring otherwise (cic*_run_pie: four blocks a turn, the
 * history written on the way).
 *
 * No sample is sign-extended. A 10-bit two's complement field that ends at bit 15 of a 16-bit lane
 * is that lane's signed value, times 64: I, bits 0..9, is the low half of each 32-bit lane of
 * (w << 6); Q, bits 10..19, is the low half of (w >> 4) & 0xFFC0. Both channels come out scaled
 * by 64. The block is realigned as cic_block_pie does; ee.vunzip.16 turns two vectors of four lanes
 * into one of eight samples. Every vector is stored once into a ring of four blocks, and
 * ee.vmulas.s16.accx.ld.ip multiplies and loads the next tap vector together.
 *
 *   DEC_N = 4  this file's kernel (dsp_cic_taps, 64 taps), its taps unscaled: the stream is bit for
 *              bit the vendor's, and the history value is the accumulator shifted by 6 + 11. The
 *              dot product runs over the window in time order, from the oldest block: in the ring
 *              that is a run up to the ring's end, then the rest from its start.
 *   DEC_N = 2  the triangle, 31 taps in four vectors a channel: the taps of the triangle
 *              0, 256, ... of the N = 4 gain, divided by 64 (with the samples' 64 that is the x256
 *              triangle again), in the order a channel reads them. The new block is multiplied from
 *              its registers, the block before it is read from the ring; the history value is the
 *              accumulator shifted by 11.
 */
#define LX_REALIGN \
    "ee.ld.128.usar.ip q0, %[src], 16\n ee.vld.128.ip q1, %[src], 16\n ee.vld.128.ip q2, %[src], 16\n" \
    "ee.vld.128.ip q3, %[src], 16\n ee.vld.128.ip q4, %[src], 0\n" \
    "ee.src.q q5, q0, q1\n ee.src.q q6, q1, q2\n ee.src.q q7, q2, q3\n ee.src.q q0, q3, q4\n"
/* The realigned words stay in q5, q6, q7, q0: I into q1..q4 (samples 0..7 in q1, 8..15 in q3), then Q. */
#define LX_I \
    "ssai 6\n" \
    "ee.vsl.32 q1, q5\n ee.vsl.32 q2, q6\n ee.vsl.32 q3, q7\n ee.vsl.32 q4, q0\n" \
    "ee.vunzip.16 q1, q2\n ee.vunzip.16 q3, q4\n"
#define LX_Q \
    "ssai 4\n" \
    "ee.vsr.32 q1, q5\n ee.vsr.32 q2, q6\n ee.vsr.32 q3, q7\n ee.vsr.32 q4, q0\n" \
    "ee.vld.128.ip q5, %[mask], 0\n" \
    "ee.andq q1, q1, q5\n ee.andq q2, q2, q5\n ee.andq q3, q3, q5\n ee.andq q4, q4, q5\n" \
    "ee.vunzip.16 q1, q2\n ee.vunzip.16 q3, q4\n"
#define LX_STORE(d) "ee.vst.128.ip q1, %[" #d "], 16\n ee.vst.128.ip q3, %[" #d "], 0\n"
#define LX_WALK(d) "ee.vst.128.ip q1, %[" #d "], 16\n ee.vst.128.ip q3, %[" #d "], 16\n"
/* One vector of the N = 4 dot product; the tap pointer runs on through the whole window. */
#define LX_STEP(w, t) \
    "ee.vld.128.ip q2, %[" #w "], 16\n ee.vmulas.s16.accx.ld.ip q1, %[" #t "], 16, q2, q1\n"
#define LX_RUN(w, n, t) "loopnez %[" #n "], 9f\n" LX_STEP(w, t) "9:\n"
/* The history value, ACCX >> sh, at h and at h + HIST as everywhere in this file; h walks on by one. */
#define LX_HIST(v, h) \
    "ee.srs.accx %[" #v "], %[sh], 0\n s16i %[" #v "], %[" #h "], 0\n s16i %[" #v "], %[" #h "], 256\n" \
    "addi %[" #h "], %[" #h "], 2\n"
#define LX_R0(x)
#define LX_R2(x) x x
#define LX_R4(x) LX_R2(x) LX_R2(x)
#define LX_R6(x) LX_R4(x) LX_R2(x)
#define LX_R8(x) LX_R4(x) LX_R4(x)

/* The four newest blocks, one copy each: slot s is dec_r*[s], its two vectors in time order.
 * Zeroed at the start of every unit, as the vendor's rings are. Each build of this file has its own. */
#ifdef ESPDR_RX_HEAP
/* Scalar verification and vector capture each start with empty CIC state.
 * Only one decimator runs, and its implementation is fixed for the unit. */
#if !defined(DEC_LEAN_C4) || !defined(ESPDR_DECIM_CORE0)
#error "Heap decimator requires a single CIC4 instance"
#endif
struct decimator_workspace {
    union {
        struct { int16_t i[4][R1], q[4][R1]; } vector;
        struct { int16_t i[8 * R1], q[8 * R1]; } scalar;
    } cic;
    int16_t hi[2 * HIST], hq[2 * HIST];
};
static struct decimator_workspace *decimator;
void dsp_allocate_rx(void *(*allocate)(unsigned))
{
    decimator = allocate(sizeof(*decimator));
}
#define dec_ri decimator->cic.vector.i
#define dec_rq decimator->cic.vector.q
#else
static int16_t dec_ri[4][16] __attribute__((aligned(16))), dec_rq[4][16] __attribute__((aligned(16)));
#endif
#ifdef DSP_TAPS_EXTERN
extern const uint32_t dec_q_mask[4];
#else
/* The Q mask of LX_Q, a 32-bit lane each. */
const uint32_t dec_q_mask[4] __attribute__((aligned(16))) = {0xFFC0u, 0xFFC0u, 0xFFC0u, 0xFFC0u};
#endif

#if DEC_N == 4
#define DEC_SHIFT_TOTAL 17 /* the samples' 64 and CIC_SHIFT: what the run writes into the history */

static void DSP_ATTR __attribute__((noinline)) cic4_block_pie(const uint32_t *p, unsigned slot, int32_t *ci)
{
    /* The window in time order starts at the ring's vector v0 and leaves the ring after 8 - v0 vectors. */
    const unsigned v0 = 2u * ((slot + 1u) & 3u), na = 8u - v0;
    int16_t *di = dec_ri[slot], *dq = dec_rq[slot];
    const int16_t *ia = dec_ri[0] + 8 * v0, *qa = dec_rq[0] + 8 * v0, *ib = dec_ri[0], *qb = dec_rq[0];
    const int16_t *ti = dsp_cic_taps, *tq = dsp_cic_taps; /* a tap pointer a channel: each walks on to the table's end */
    const uint32_t *mask = dec_q_mask;
    int32_t acc_i, acc_q;
    __asm__ volatile(
        LX_REALIGN
        LX_I
        LX_STORE(di)
        LX_Q
        LX_STORE(dq)
        /* the two 64-tap dot products */
        "ee.zero.accx\n ee.vld.128.ip q1, %[ti], 16\n"
        LX_RUN(ia, na, ti) LX_RUN(ib, v0, ti)
        "rur.accx_0 %[ai]\n"
        "ee.zero.accx\n ee.vld.128.ip q1, %[tq], 16\n"
        LX_RUN(qa, na, tq) LX_RUN(qb, v0, tq)
        "rur.accx_0 %[aq]\n"
        : [src] "+a"(p), [di] "+a"(di), [dq] "+a"(dq), [ia] "+a"(ia), [qa] "+a"(qa), [ib] "+a"(ib),
          [qb] "+a"(qb), [ti] "+a"(ti), [tq] "+a"(tq), [mask] "+a"(mask), [ai] "=&a"(acc_i), [aq] "=&a"(acc_q)
        : [na] "a"(na), [v0] "a"(v0)
        : "memory");
    ci[0] = acc_i >> 6;
    ci[1] = acc_q >> 6;
}

/*
 * Stage 1 and the history of `turns` whole turns of the ring: four blocks a turn, the first at slot 0.
 * The ring pointers di, dq walk through the ring's 128 bytes once a turn and go back to its start. A
 * block at slot s is stored at ring + 32 s, so once its stores are done the pointer is at
 * ring + 32 (s + 1), where the window in time order starts as well, except for slot 3, whose window
 * starts at the ring's start. Whatever of the window does not fit before the ring's end is read from
 * the ring's start instead: the pointer less 32 (s + 1). One channel's dot product is NA vectors
 * from the pointer + OA, then NB vectors from the pointer + OB: the three blocks before, six
 * vectors. The new block's two vectors are multiplied from q1 and q3, where the unpack left them;
 * they are not read back from the ring. (Taps in q2, samples in q4 here; q1 and q3 are the samples.)
 */
#define LX_STEPR(w) "ee.vld.128.ip q4, %[" #w "], 16\n ee.vmulas.s16.accx.ld.ip q2, %[tt], 16, q4, q2\n"
#define C4_SCAN(w, d, oa, na, ob, nb) \
    "addi %[" #w "], %[" #d "], " #oa "\n ee.zero.accx\n ee.vld.128.ip q2, %[tt], 16\n" \
    na(LX_STEPR(w)) \
    "addi %[" #w "], %[" #d "], " #ob "\n" \
    nb(LX_STEPR(w)) \
    "ee.vmulas.s16.accx.ld.ip q2, %[tt], 16, q1, q2\n ee.vmulas.s16.accx q3, q2\n" \
    "addi %[tt], %[tt], -128\n"
/* These are the same four output registers as LX_REALIGN. The raw bank
 * geometry can give either alignment, so test the actual pointer once per
 * run. Every subsequent block starts 64 bytes after the previous one. */
#define C4_LOAD_ALIGNED \
    "ee.vld.128.ip q5, %[src], 16\n ee.vld.128.ip q6, %[src], 16\n" \
    "ee.vld.128.ip q7, %[src], 16\n ee.vld.128.ip q0, %[src], 16\n"
#define C4_SLOT(load, oa, na, ob, nb) \
    load LX_I LX_WALK(di) C4_SCAN(wi, di, oa, na, ob, nb) LX_HIST(v, h) \
    LX_Q LX_WALK(dq) C4_SCAN(wq, dq, oa, na, ob, nb) LX_HIST(v, hq)
#define C4_RUN(load) \
    __asm__ volatile( \
        "loopnez %[turns], 7f\n" \
        C4_SLOT(load, 0, LX_R6, -32, LX_R0) C4_SLOT(load, 0, LX_R4, -64, LX_R2) \
        C4_SLOT(load, 0, LX_R2, -96, LX_R4) C4_SLOT(load, -128, LX_R6, -128, LX_R0) \
        "addi %[di], %[di], -128\n addi %[dq], %[dq], -128\n" \
        "7:\n" \
        : [src] "+a"(p), [di] "+a"(di), [dq] "+a"(dq), [h] "+a"(h), [hq] "+a"(hq), [tt] "+a"(tt), \
          [wi] "=&a"(wi), [wq] "=&a"(wq), [v] "=&a"(v) \
        : [turns] "a"(turns), [mask] "a"(mask), [sh] "a"(sh) \
        : "memory")

static void DSP_ATTR __attribute__((noinline)) cic4_run_pie(const uint32_t *p, unsigned turns, int16_t *h,
                                                            int16_t *hq)
{
    int16_t *di = dec_ri[0], *dq = dec_rq[0];
    const int16_t *tt = dsp_cic_taps;
    const uint32_t *mask = dec_q_mask;
    const int32_t sh = DEC_SHIFT_TOTAL;
    int16_t *wi, *wq;
    int32_t v;
    if ((uintptr_t)p & 15u)
        C4_RUN(LX_REALIGN);
    else
        C4_RUN(C4_LOAD_ALIGNED);
}
#undef C4_RUN
#undef C4_SLOT
#undef C4_LOAD_ALIGNED
#undef C4_SCAN
#undef LX_STEPR
/* dsp_unit()'s stage 1: the SIMD kernel, or the vendor's plain C form NB_DSP_VERIFY holds it against. */
#define DEC_BLOCK(p, slot, ci) \
    do { \
        if (dsp_scalar_only) \
            cic_block_c(p, ri, rq, slot, ci); \
        else \
            cic4_block_pie(p, slot, ci); \
    } while (0)
#define DEC_RUN cic4_run_pie

#else /* DEC_N == 2 */
#define DEC_SHIFT_TOTAL 11 /* CIC_SHIFT: the taps carry the samples' 64 already */
#ifdef DSP_TAPS_EXTERN
extern const int16_t dec_cic2_taps[5][8];
#else
/* The triangle in four vectors in the order a channel reads them: the new block's w 16..31, then the
 * block before it (w 0..15); the fifth vector only receives the load that follows the last multiply. */
const int16_t dec_cic2_taps[5][8] __attribute__((aligned(16))) = {
    {64, 60, 56, 52, 48, 44, 40, 36}, {32, 28, 24, 20, 16, 12, 8, 4},
    {0, 4, 8, 12, 16, 20, 24, 28}, {32, 36, 40, 44, 48, 52, 56, 60}, {0, 0, 0, 0, 0, 0, 0, 0},
};
#endif

/* One channel's dot product: the new block from q1 and q3, the block before from the ring at w; q2
 * and q4 pass through taps and samples. The tap pointer t walks on by the five vectors. */
#define C2_MAC(w, t) \
    "ee.zero.accx\n ee.vld.128.ip q2, %[" #t "], 16\n" \
    "ee.vmulas.s16.accx.ld.ip q4, %[" #t "], 16, q1, q2\n ee.vmulas.s16.accx.ld.ip q2, %[" #t "], 16, q3, q4\n" \
    "ee.vld.128.ip q4, %[" #w "], 16\n ee.vmulas.s16.accx.ld.ip q1, %[" #t "], 16, q4, q2\n" \
    "ee.vld.128.ip q4, %[" #w "], 0\n ee.vmulas.s16.accx.ld.ip q3, %[" #t "], 16, q4, q1\n" \
    "addi %[" #t "], %[" #t "], -80\n"

static void DSP_ATTR __attribute__((noinline)) cic2_block_pie(const uint32_t *p, unsigned slot, int32_t *ci)
{
    int16_t *di = dec_ri[slot], *dq = dec_rq[slot];
    const int16_t *pi = dec_ri[(slot + 3u) & 3u], *pq = dec_rq[(slot + 3u) & 3u]; /* the block before */
    const int16_t *ti = &dec_cic2_taps[0][0], *tq = &dec_cic2_taps[0][0];          /* a pair of tap pointers */
    const uint32_t *mask = dec_q_mask;
    int32_t acc_i, acc_q;
    __asm__ volatile(
        LX_REALIGN
        LX_I
        LX_STORE(di)
        C2_MAC(pi, ti)
        "rur.accx_0 %[ai]\n"
        LX_Q
        LX_STORE(dq)
        C2_MAC(pq, tq)
        "rur.accx_0 %[aq]\n"
        : [src] "+a"(p), [di] "+a"(di), [dq] "+a"(dq), [pi] "+a"(pi), [pq] "+a"(pq),
          [ti] "+a"(ti), [tq] "+a"(tq), [mask] "+a"(mask), [ai] "=&a"(acc_i), [aq] "=&a"(acc_q)
        :
        : "memory");
    ci[0] = acc_i;
    ci[1] = acc_q;
}

/*
 * Stage 1 and the history of `turns` whole turns of the ring (see cic4_run_pie). The block before
 * the one at slot s lies at ring + 32 (s - 1): the walking ring pointer, once the block is stored,
 * less 64 bytes, except at slot 0, where it is 64 bytes on.
 */
#define C2_SLOT(o) \
    LX_REALIGN LX_I LX_WALK(di) "addi %[wi], %[di], " #o "\n" C2_MAC(wi, tt) LX_HIST(v, h) \
    LX_Q LX_WALK(dq) "addi %[wq], %[dq], " #o "\n" C2_MAC(wq, tt) LX_HIST(v, hq)

static void DSP_ATTR __attribute__((noinline)) cic2_run_pie(const uint32_t *p, unsigned turns, int16_t *h,
                                                            int16_t *hq)
{
    int16_t *di = dec_ri[0], *dq = dec_rq[0];
    const int16_t *tt = &dec_cic2_taps[0][0];
    const uint32_t *mask = dec_q_mask;
    const int32_t sh = DEC_SHIFT_TOTAL;
    int16_t *wi, *wq;
    int32_t v;
    __asm__ volatile(
        "loopnez %[turns], 7f\n"
        C2_SLOT(64) C2_SLOT(-64) C2_SLOT(-64) C2_SLOT(-64)
        "addi %[di], %[di], -128\n addi %[dq], %[dq], -128\n"
        "7:\n"
        : [src] "+a"(p), [di] "+a"(di), [dq] "+a"(dq), [h] "+a"(h), [hq] "+a"(hq), [tt] "+a"(tt),
          [wi] "=&a"(wi), [wq] "=&a"(wq), [v] "=&a"(v)
        : [turns] "a"(turns), [mask] "a"(mask), [sh] "a"(sh)
        : "memory");
}
#undef C2_SLOT
#undef C2_MAC
/* dsp_unit()'s stage 1: the SIMD kernel, or the recursive form NB_DSP_VERIFY holds it against. */
#define DEC_BLOCK(p, slot, ci) \
    do { \
        if (dsp_scalar_only) \
            dec_cic_block(&cic, p, ci); \
        else \
            cic2_block_pie(p, slot, ci); \
    } while (0)
#define DEC_RUN cic2_run_pie
#endif

#if defined(PROFILE) && !defined(DSP_TAPS_EXTERN)
#include "board.h"
/*
 * Cycles of the pieces of the lean stage 1, one block's worth a pass: 256 passes in one hardware loop.
 * NB_DSPBENCH | NB_DSP_PROFILE | seq << 8 | r2, read by `tools/dspbench.py --micro`. The pointers walk
 * through the capture banks, which are free while no capture runs.
 */
#define M_LD "ee.vld.128.ip q2, %[w], 16\n"
#define M_ST "ee.vst.128.ip q1, %[d], 16\n"
#define M_MAC "ee.vmulas.s16.accx q2, q1\n"
#define M_STEP "ee.vld.128.ip q2, %[w], 16\n ee.vmulas.s16.accx.ld.ip q1, %[t], 0, q2, q1\n"
#define M_FUSED "ee.vmulas.s16.accx.ld.ip q1, %[t], 0, q2, q1\n"
#define M_OLD "ee.vld.128.ip q2, %[w], 16\n ee.vld.128.ip q1, %[t], 0\n ee.vmulas.s16.accx q2, q1\n"
#define R4(x) x x x x
#define R8(x) R4(x) R4(x)
#define R16(x) R8(x) R8(x)
#define MICRO(body) \
    __asm__ volatile("loopnez %[n], 9f\n" body "9:\n" \
                     : [w] "+a"(w), [src] "+a"(src), [d] "+a"(d), [dq] "+a"(dq), [h] "+a"(h), [r] "=&a"(r), [v] "=&a"(v) \
                     : [n] "a"(n), [t] "a"(t), [mask] "a"(mask), [sh] "a"(17) : "memory")

/* Built once, into core 1's code bank, which core 0 may use while no capture runs. */
uint32_t __attribute__((section(".core1_text"), noinline)) dsp_micro(unsigned seq)
{
    uint32_t *bank = (uint32_t *)CAPTURE_BANK_BASE;
    const uint32_t *w = bank, *src = bank, *mask = dec_q_mask;
    const int16_t *t = dsp_cic_taps;
    int16_t *d = (int16_t *)(bank + 3u * CAPTURE_BANK_BYTES / 4u), *dq = (int16_t *)(bank + 2u * CAPTURE_BANK_BYTES / 4u);
    int16_t *h = (int16_t *)(bank + 3u * CAPTURE_BANK_BYTES / 4u) + 4096;
    int32_t v = 0;
    uint32_t r = 0, n = 256, t0 = cc();
    switch (seq) {
    case 1: MICRO(R4(M_LD)); break; /* four loads */
    case 2: MICRO(LX_REALIGN); break; /* the realignment: five loads, four ee.src.q */
    case 3: MICRO("ssai 6\n" R4("ee.vsl.32 q1, q5\n")); break; /* four shifts */
    case 4: MICRO("ee.vunzip.16 q1, q2\n ee.vunzip.16 q3, q4\n"); break; /* two unzips */
    case 5: MICRO(LX_I); break; /* I: four shifts, two unzips */
    case 6: MICRO(LX_Q); break; /* Q: four shifts, the mask load, four ands, two unzips */
    case 7: MICRO(R4(M_ST)); break; /* four stores */
    case 8: MICRO(R16(M_MAC)); break; /* sixteen multiplies into one accumulator, registers only */
    case 9: MICRO(R16(M_LD)); break; /* sixteen loads */
    case 10: MICRO(R16(M_FUSED)); break; /* sixteen multiplies, each with a tap load */
    case 11: MICRO(R8(M_STEP)); break; /* eight times a load and a multiply with a tap load */
    case 12: MICRO(R8(M_OLD)); break; /* eight times a load, a tap load and a multiply */
    case 13: MICRO("ee.zero.accx\n ee.srs.accx %[v], %[sh], 0\n s16i %[v], %[h], 0\n s16i %[v], %[h], 256\n"
                       "addi %[h], %[h], 2\n ee.zero.accx\n ee.srs.accx %[v], %[sh], 0\n s16i %[v], %[h], 0\n"
                       "s16i %[v], %[h], 256\n addi %[h], %[h], 2\n"); break; /* twice: ACCX >> sh into the history */
    case 15: MICRO(R8(R8(R4(M_LD)))); break; /* 192 loads: a loop body past the loop instruction's reach */
    case 14: MICRO(LX_REALIGN LX_I LX_STORE(dq) LX_Q LX_STORE(d)); break; /* the unpack with its stores */
    default: return 0; /* the profile: seq 0 */
    }
    return (cc() - t0) >> 8;
}
#undef MICRO
#undef R16
#undef R8
#undef R4
#undef M_OLD
#undef M_FUSED
#undef M_STEP
#undef M_MAC
#undef M_ST
#undef M_LD
#endif

#undef LX_R8
#undef LX_R6
#undef LX_R4
#undef LX_R2
#undef LX_R0
#undef LX_HIST
#undef LX_RUN
#undef LX_STEP
#undef LX_WALK
#undef LX_STORE
#undef LX_Q
#undef LX_I
#undef LX_REALIGN
#undef DEC_SHIFT_TOTAL
#endif

#if defined(DEC_N) && !defined(DEC_LEAN)
/* dsp_unit()'s stage 1 on the host: the recursive form. */
#define DEC_BLOCK(p, slot, ci) dec_cic_block(&cic, p, ci)
#endif

/*
 * Symmetric FIR over both channels at once: the taps are symmetric (odd length), so the two samples that
 * share a tap are added first. Own function so the pointers and accumulators stay in registers.
 */
static void DSP_ATTR __attribute__((noinline)) fir_sym(const int16_t *h, const int16_t *wi, const int16_t *wq,
                                                       unsigned taps, int32_t *out)
{
    const unsigned mid = taps / 2;
    const int16_t *ia = wi, *ib = wi + taps - 1, *qa = wq, *qb = wq + taps - 1;
    int32_t accI = (int32_t)h[mid] * wi[mid], accQ = (int32_t)h[mid] * wq[mid];
    for (unsigned n = 0; n < mid; n++) {
        const int32_t c = h[n];
        accI += c * ((int32_t)*ia++ + *ib--);
        accQ += c * ((int32_t)*qa++ + *qb--);
    }
    out[0] = accI;
    out[1] = accQ;
}

#ifdef __XTENSA__

/*
 * One FIR output from the ESP32-S3's SIMD unit: 8 multiply-accumulates per instruction into ACCX.
 * `w` is the 16-byte aligned start of the vectors covering the window, `t` the tap row shifted to match
 * (dsp_taps_pie_*), nvec vectors each. Taps outside the window are zero, so the extra samples are harmless.
 */
#ifndef DEC_LEAN
static int32_t DSP_ATTR __attribute__((noinline)) fir_pie(const int16_t *w, const int16_t *t, unsigned nvec)
{
    int32_t r;
    __asm__ volatile("ee.zero.accx\n"
                     "loopnez %3, 1f\n"
                     "ee.vld.128.ip q0, %0, 16\n"
                     "ee.vld.128.ip q1, %1, 16\n"
                     "ee.vmulas.s16.accx q0, q1\n"
                     "1:\n"
                     "rur.accx_0 %2\n"
                     : "+a"(w), "+a"(t), "=a"(r)
                     : "a"(nvec)
                     : "memory");
    return r;
}
#endif

#ifdef DEC_LEAN
/*
 * Stage 2 on the SIMD unit for both channels at once, the taps loaded once per vector: the loops
 * of two fir_pie() calls, with ee.vmulas.s16.accx.ld.ip for the taps. Same result as fir_sym().
 */
static void DSP_ATTR __attribute__((noinline)) fir2_pie(const int16_t *wi, const int16_t *wq, const int16_t *t,
                                                        unsigned nvec, int32_t *out)
{
    const int16_t *ti = t, *tq = t;
    int32_t r[2];
    __asm__ volatile("ee.zero.accx\n ee.vld.128.ip q1, %[ti], 16\n"
                     "loopnez %[n], 1f\n"
                     "ee.vld.128.ip q2, %[wi], 16\n ee.vmulas.s16.accx.ld.ip q1, %[ti], 16, q2, q1\n"
                     "1:\n"
                     "rur.accx_0 %[ai]\n"
                     "ee.zero.accx\n ee.vld.128.ip q1, %[tq], 16\n"
                     "loopnez %[n], 1f\n"
                     "ee.vld.128.ip q2, %[wq], 16\n ee.vmulas.s16.accx.ld.ip q1, %[tq], 16, q2, q1\n"
                     "1:\n"
                     "rur.accx_0 %[aq]\n"
                     : [wi] "+a"(wi), [wq] "+a"(wq), [ti] "+a"(ti), [tq] "+a"(tq), [ai] "=&a"(r[0]), [aq] "=&a"(r[1])
                     : [n] "a"(nvec)
                     : "memory");
    out[0] = r[0];
    out[1] = r[1];
}
#endif
#endif

unsigned DSP_ATTR DSP_FUNC(const dsp_config *cfg, const uint32_t *cur, const uint32_t *prev, unsigned first,
                           unsigned count, uint32_t start, int have_prev, uint8_t *out, void (*idle)(void))
{
    const unsigned r2 = cfg->r2;
    const unsigned taps = r2 == 2 ? DSP_TAPS_R2_2 : r2 == 3 ? DSP_TAPS_R2_3 : DSP_TAPS_R2_4;
    const int16_t *h = r2 == 2 ? dsp_taps_r2_2 : r2 == 3 ? dsp_taps_r2_3 : dsp_taps_r2_4;
#ifdef __XTENSA__
    const int16_t *pie_taps = r2 == 2   ? &dsp_taps_pie_r2_2[0][0]
                              : r2 == 3 ? &dsp_taps_pie_r2_3[0][0]
                                        : &dsp_taps_pie_r2_4[0][0];
    const unsigned pie_vecs = r2 == 2 ? DSP_PIE_VECS_R2_2 : r2 == 3 ? DSP_PIE_VECS_R2_3 : DSP_PIE_VECS_R2_4;
#endif
    const dsp_geometry g = dsp_geom(start, count, r2);

    /* Blocks are numbered relative to the unit's first complete block (rel 0). */
    int32_t rel = (int32_t)g.skip - (int32_t)(taps - 1u) - (int32_t)CIC_EXTRA;
    if (!have_prev && rel < 0)
        rel = 0;
    const int32_t rel_end = (int32_t)g.nb;

#ifdef ESPDR_RX_HEAP
    int16_t *ri = decimator->cic.scalar.i, *rq = decimator->cic.scalar.q;
    int16_t *hi = decimator->hi, *hq = decimator->hq;
    if (dsp_scalar_only) {
        for (unsigned n = 0; n < 8 * R1; n++)
            ri[n] = rq[n] = 0;
    } else {
        for (unsigned s = 0; s < 4; s++)
            for (unsigned n = 0; n < R1; n++)
                dec_ri[s][n] = dec_rq[s][n] = 0;
    }
#else
#ifdef CIC_RINGS
    /* The four newest blocks of samples, each stored twice (see cic_block_c). Static for the same reason as below. */
    static int16_t ri[8 * R1] __attribute__((aligned(16))), rq[8 * R1] __attribute__((aligned(16)));
    for (unsigned n = 0; n < 8 * R1; n++)
        ri[n] = rq[n] = 0;
#endif
#ifdef DEC_LEAN
    for (unsigned s = 0; s < 4; s++)
        for (unsigned n = 0; n < R1; n++)
            dec_ri[s][n] = dec_rq[s][n] = 0;
#endif
    /* Static, not on the stack: at stack offsets beyond 510 bytes every access costs three instructions.
     * Each build of this file (core 0's and core 1's copy) has its own, and each runs on one core only. */
    static int16_t hi[2 * HIST] __attribute__((aligned(16))), hq[2 * HIST] __attribute__((aligned(16)));
#endif
    for (unsigned n = 0; n < 2 * HIST; n++)
        hi[n] = hq[n] = 0;
#if defined(DEC_N) && !defined(DEC_LEAN_C4)
    static dec_cic cic; /* the running sums; static for the same reason, restarted for every unit */
    dec_cic_reset(&cic);
#endif
    unsigned pos = 0, produced = 0, tick = 0, blk = 0;
    int32_t trigger = (int32_t)g.skip; /* next block that triggers stage 2 */
    uint32_t tmp[R1];
    const unsigned shift = cfg->shift;

#ifdef DEC_LOOP
    /*
     * The same work a run at a time. A run is a row of blocks that lie in one bank, not past its
     * end, up to the idle tick and the end of the history ring: stage 1 and the history of all of
     * them first (whole turns of the sample ring in one call), then stage 2 for the outputs they
     * trigger. A block that crosses the end of a bank or the start of the unit is gathered first.
     */
    for (; rel < rel_end;) {
        const int32_t off = g.d - (int32_t)(R1 - 1u) + rel * (int32_t)R1;
        const unsigned idx = link_wrap((int)first + off);
        const uint32_t *p;
        unsigned n = 0;
        pos &= HIST - 1u; /* a run may have filled the history ring to its end */
        if (idx + R1 <= DSP_RING_PAIRS && (off >= 0 || off + (int32_t)R1 <= 0)) {
#ifdef ESPDR_RX_HEAP
            _Static_assert(DSP_PREFIX_PAIRS >= (DSP_TAPS_R2_4 + CIC_EXTRA) * R1, "short ADC history");
            if (off < 0 && have_prev == DSP_LINEAR_PREFIX)
                p = prev + off;
            else
#endif
                p = (off >= 0 ? cur : prev) + idx;
            n = (DSP_RING_PAIRS - idx) / R1;
            if (off < 0 && n > (unsigned)-off / R1) /* the unit starts inside the run */
                n = (unsigned)-off / R1;
            if (n > (unsigned)(rel_end - rel))
                n = (unsigned)(rel_end - rel);
            if (n > IDLE_BLOCKS - tick)
                n = IDLE_BLOCKS - tick;
            if (n > HIST - pos)
                n = HIST - pos;
        } else {
            for (unsigned m = 0; m < R1; m++) {
                const int32_t o = off + (int32_t)m;
                const unsigned at = link_wrap((int)first + o);
#ifdef ESPDR_RX_HEAP
                if (o < 0 && have_prev == DSP_LINEAR_PREFIX)
                    tmp[m] = prev[o];
                else
#endif
                    tmp[m] = o >= 0 ? cur[at] : prev[at];
            }
            p = tmp;
            n = 1;
        }
        while (n) {
            unsigned k;
            uint32_t c0 = cc();
#ifdef DEC_LEAN
            if (!(blk & 3u) && n >= 4u && !dsp_scalar_only) {
                k = n & ~3u;
                DEC_RUN(p, k >> 2, hi + pos, hq + pos);
            } else
#endif
            {
                /* Up to the start of a turn, or what is left of one: a block at a time. */
                k = (blk & 3u) ? 4u - (blk & 3u) : n;
                if (k > n)
                    k = n;
                for (unsigned b = 0; b < k; b++) {
                    int32_t ci[2];
                    DEC_BLOCK(p + b * R1, (blk + b) & 3u, ci);
                    hi[pos + b] = hi[pos + b + HIST] = (int16_t)(ci[0] >> CIC_SHIFT);
                    hq[pos + b] = hq[pos + b + HIST] = (int16_t)(ci[1] >> CIC_SHIFT);
                }
            }
            PT(0, cc() - c0);
            for (unsigned b = 0; b < k; b++, p += R1) {
                blk++, pos++, tick++;
                if (rel == trigger) {
                    trigger += (int32_t)r2;
                    uint32_t c3 = cc();
                    int32_t acc[2];
                    const unsigned s = (pos - taps) & (HIST - 1);
    #ifdef DEC_LEAN
                    const unsigned a = s & 7;
                    if (!dsp_scalar_only)
                        fir2_pie(hi + (s - a), hq + (s - a), pie_taps + a * (pie_vecs * 8), pie_vecs, acc);
                    else
    #endif
                        fir_sym(h, hi + s, hq + s, taps, acc);
                    int32_t yi = (acc[0] + (1 << 14)) >> 15;
                    int32_t yq = (acc[1] + (1 << 14)) >> 15;
                    if (shift) {
                        yi = (yi + (1 << (shift - 1))) >> shift;
                        yq = (yq + (1 << (shift - 1))) >> shift;
                    }
                    if (cfg->format == 0) {
                        yi = clamp(yi, -32768, 32767);
                        yq = clamp(yq, -32768, 32767);
                        uint8_t *o = out + produced * 4;
                        o[0] = (uint8_t)yi;
                        o[1] = (uint8_t)(yi >> 8);
                        o[2] = (uint8_t)yq;
                        o[3] = (uint8_t)(yq >> 8);
                    } else {
                        uint8_t *o = out + produced * 2;
                        o[0] = (uint8_t)(int8_t)clamp(yi, -128, 127);
                        o[1] = (uint8_t)(int8_t)clamp(yq, -128, 127);
                    }
                    produced++;
                    PT(2, cc() - c3);
                }
                rel++;
            }
            if (tick == IDLE_BLOCKS) {
                tick = 0;
                if (idle)
                    idle();
            }
            n -= k;
        }
    }
#else
    uint32_t cs = cc(); (void)cs;
    for (; rel < rel_end; rel++) {
        /* The block's first pair, relative to the unit's first pair. */
        const int32_t off = g.d - (int32_t)(R1 - 1u) + rel * (int32_t)R1;
        const uint32_t *p;
        if (off >= 0) {
            unsigned idx = link_wrap((int)first + off);
            if (idx + R1 <= DSP_RING_PAIRS) {
                p = cur + idx;
                goto have_block;
            }
        } else if (off + (int32_t)R1 <= 0) {
            unsigned idx = link_wrap((int)first + off);
            if (idx + R1 <= DSP_RING_PAIRS) {
                p = prev + idx;
                goto have_block;
            }
        }
        for (unsigned n = 0; n < R1; n++) {
            int32_t o = off + (int32_t)n;
            unsigned idx = link_wrap((int)first + o);
            tmp[n] = o >= 0 ? cur[idx] : prev[idx];
        }
        p = tmp;
    have_block:;

        /* Stage 1 */
        uint32_t c0 = cc();
        int32_t ci[2];
#if defined(DEC_LEAN)
#if DEC_N == 2
        if (dsp_scalar_only) /* the recursive form in plain C, for NB_DSP_VERIFY */
            dec_cic_block(&cic, p, ci);
        else
            cic2_block_pie(p, blk & 3u, ci);
#else
        if (dsp_scalar_only) /* the vendor's FIR form in plain C, for NB_DSP_VERIFY */
            cic_block_c(p, ri, rq, blk & 3u, ci);
        else
            cic4_block_pie(p, blk & 3u, ci);
#endif
#elif defined(DEC_N)
        dec_cic_block(&cic, p, ci);
#else
#ifdef __XTENSA__
        if (!dsp_scalar_only)
            cic_block_pie(p, ri, rq, blk & 3u, ci);
        else
#endif
            cic_block_c(p, ri, rq, blk & 3u, ci);
#endif
        blk++;
        uint32_t c1 = cc(); PT(0, c1 - c0);
        hi[pos] = hi[pos + HIST] = (int16_t)(ci[0] >> CIC_SHIFT);
        hq[pos] = hq[pos + HIST] = (int16_t)(ci[1] >> CIC_SHIFT);
        pos = (pos + 1) & (HIST - 1);

        uint32_t c2 = cc(); PT(1, c2 - c1);
        if (idle && ++tick == IDLE_BLOCKS) {
            tick = 0;
            idle();
        }

        /* Stage 2: every R2-th stage-1 output from the first trigger on. */
        if (rel != trigger)
            continue;
        trigger += (int32_t)r2;
        const int16_t *wi = hi + ((pos - taps) & (HIST - 1));
        const int16_t *wq = hq + ((pos - taps) & (HIST - 1));
        uint32_t c3 = cc();
        int32_t acc[2];
#ifdef __XTENSA__
        if (!dsp_scalar_only) {
            const unsigned s = (pos - taps) & (HIST - 1), a = s & 7;
#ifdef DEC_LEAN
            fir2_pie(hi + (s - a), hq + (s - a), pie_taps + a * (pie_vecs * 8), pie_vecs, acc);
#else
            acc[0] = fir_pie(hi + (s - a), pie_taps + a * (pie_vecs * 8), pie_vecs);
            acc[1] = fir_pie(hq + (s - a), pie_taps + a * (pie_vecs * 8), pie_vecs);
#endif
        } else
#endif
        fir_sym(h, wi, wq, taps, acc);
        const int32_t accI = acc[0], accQ = acc[1];
        int32_t yi = (accI + (1 << 14)) >> 15;
        int32_t yq = (accQ + (1 << 14)) >> 15;
        if (shift) {
            yi = (yi + (1 << (shift - 1))) >> shift;
            yq = (yq + (1 << (shift - 1))) >> shift;
        }
        if (cfg->format == 0) {
            yi = clamp(yi, -32768, 32767);
            yq = clamp(yq, -32768, 32767);
            uint8_t *o = out + produced * 4;
            o[0] = (uint8_t)yi;
            o[1] = (uint8_t)(yi >> 8);
            o[2] = (uint8_t)yq;
            o[3] = (uint8_t)(yq >> 8);
        } else {
            uint8_t *o = out + produced * 2;
            o[0] = (uint8_t)(int8_t)clamp(yi, -128, 127);
            o[1] = (uint8_t)(int8_t)clamp(yq, -128, 127);
        }
        produced++;
        PT(2, cc() - c3);
    }
#endif
    return produced;
}
