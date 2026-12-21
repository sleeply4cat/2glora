/* Deferred soft-decision receiver. A single pump owns the queue and all
 * mutable profile state. The input is resampled to two CS8 samples/chip. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "lora_phy.h"
#include "bandwidth.h"
#include "air14.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#define NOW() esp_cpu_get_cycle_count()
#else
#define NOW() 0u
#define IRAM_ATTR
#define heap_caps_malloc(n, c) malloc(n)
#define heap_caps_calloc(n, k, c) calloc(n, k)
#endif
static unsigned sf, chips, width, prefix;
#define N (2u * chips)
#define POOL_BYTES 913408u
#define POOL_ROWS (POOL_BYTES / (4 * chips))
static uint16_t rev[512];
static uint8_t whitening[256], codes[4][16];
static uint8_t basis_store[4][56][16], other[56][4];
static uint8_t (*bases)[16];
static unsigned counts[4];
static unsigned nbases;
static uint8_t (*headers)[8];
/* Coordinates of every independent four-column basis. Enumerate the
 * 16 nibbles to invert each basis without a matrix library. */
static void set_code(unsigned m)
{
    if (width == m)
        return;
    width = m;
    bases = basis_store[m - 5];
    nbases = counts[m - 5];
}
static void prepare_code(unsigned m)
{
    set_code(m);
    const uint8_t *h = codes[m - 5];
    for (unsigned a = 0; a < m; a++)
        for (unsigned b = a + 1; b < m; b++)
            for (unsigned c = b + 1; c < m; c++)
                for (unsigned d = c + 1; d < m; d++) {
                    unsigned idx[] = {a, b, c, d}, seen = 0;
                    uint8_t inv[16];
                    for (unsigned n = 0; n < 16; n++) {
                        unsigned x = 0;
                        for (unsigned i = 0; i < 4; i++)
                            x |= ((h[n] >> (m - 1 - idx[i])) & 1) << i;
                        seen |= 1u << x;
                        inv[x] = n;
                    }
                    if (seen != 65535)
                        continue;
                    uint8_t *p = bases[nbases];
                    memset(p, 0, 16);
                    for (unsigned i = 0; i < 4; i++) {
                        p[i] = idx[i];
                        unsigned n = inv[1u << i];
                        for (unsigned j = 0; j < 4; j++)
                            p[4 + j] |= ((n >> j) & 1) << i;
                        for (unsigned j = 0; j < m; j++)
                            p[8 + j] |= ((h[n] >> (m - 1 - j)) & 1) << i;
                    }
                    if (m == 8)
                        for (unsigned i = 0; i < 4; i++)
                            for (unsigned j = 0; j < 8; j++)
                                if (p[8 + j] == (15 ^ (1u << i)))
                                    other[nbases][i] = j;
                    nbases++;
                }
    counts[m - 5] = nbases;
}
typedef struct {
    float r, i;
} pair;
typedef struct {
    float cost;
    uint8_t d[524];
} path;
typedef struct {
    float cost;
    uint8_t d[8];
} word;
typedef struct {
    pair a[512], rot[512], tw[512], chirp[512];
    float (*score)[256];
    float (*by_bits)[256];
    path picked;
    float diff[60];
    word best;

} workspace;
static inline pair mul(pair a, pair b) { return (pair){a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r}; }
static pair phase(float v) { return (pair){cosf(v * 6.28318530718f), sinf(v * 6.28318530718f)}; }
static void transform(pair *a, const pair *tw, int inv)
{
    for (unsigned i = 0; i < N; i++) {
        unsigned j = rev[i];
        if (i < j) {
            pair tmp = a[i];
            a[i] = a[j];
            a[j] = tmp;
        }
    }
    /* Reuse a twiddle across butterflies. The stride halves on each pass. */
    for (unsigned h = 1, stride = N / 2; h < N; h *= 2, stride /= 2) {
        for (unsigned k = 0; k < h; k++) {
            pair v = tw[k * stride];
            if (inv)
                v.i = -v.i;
            for (unsigned j = k; j < N; j += 2 * h) {
                pair l = a[j], r = mul(a[j + h], v);
                a[j] = (pair){l.r + r.r, l.i + r.i};
                a[j + h] = (pair){l.r - r.r, l.i - r.i};
            }
        }
    }
}
static unsigned rol(unsigned x, unsigned i) { return ((x << i) | (x >> (sf - i))) & (chips - 1); }
static unsigned gray(unsigned s)
{
    unsigned g = (s - 1) & (chips - 1);
    return g ^ (g >> 1);
}
static unsigned inverse(unsigned v)
{
    v ^= v >> 1;
    v ^= v >> 2;
    v ^= v >> 4;
    return (v + 1) & (chips - 1);
}
/* Hamming(8,4): for each basis the four remaining columns are the
 * XOR of all selected columns except one. Score directly in column
 * coordinates. Preserve original basis, depth, and summation order. */
typedef struct {
    uint8_t tops[8][3];
    float loss[8][3], maximum[8], bound, high;
    unsigned winner, selected[4];
} search_state;

static void column(workspace *w, search_state *q, unsigned used, unsigned i)
{
    uint8_t (*tops)[3] = q->tops;
    float (*loss)[3] = q->loss;
    float best[3] = {-1, -1, -1};
    unsigned v0 = 0, v1 = 0, v2 = 0;
    for (unsigned s = 0; s < chips; s++) {
        unsigned v = rol(gray(s), i % sf);
        float a = w->score[i][s];
        w->by_bits[i][v] = a;
        if (v >= (1u << used) || a <= best[2])
            continue;
        if (a > best[0]) {
            best[2] = best[1];
            best[1] = best[0];
            best[0] = a;
            v2 = v1;
            v1 = v0;
            v0 = v;
        } else if (a > best[1]) {
            best[2] = best[1];
            best[1] = a;
            v2 = v1;
            v1 = v;
        } else {
            best[2] = a;
            v2 = v;
        }
    }
    tops[i][0] = v0;
    tops[i][1] = v1;
    tops[i][2] = v2;
    q->maximum[i] = best[0];
    q->bound += best[0];
    for (unsigned k = 0; k < 3; k++)
        loss[i][k] = best[0] - best[k];
}

static __attribute__((noinline)) void IRAM_ATTR basis_step(workspace *w, search_state *q, unsigned b)
{
    const uint8_t (*tops)[3] = q->tops;
    const float (*loss)[3] = q->loss, *maximum = q->maximum;
    float bound = q->bound, high = q->high;
    unsigned *selected = q->selected;

    const uint8_t *basis = bases[b];
    unsigned a = basis[0], c = basis[1], d = basis[2], e = basis[3];
    unsigned bits[8];
    const uint8_t *par = other[b];
    const float *s0 = w->by_bits[par[0]], *s1 = w->by_bits[par[1]];
    const float *s2 = w->by_bits[par[2]], *s3 = w->by_bits[par[3]];
    float remaining = maximum[par[1]] + maximum[par[2]] + maximum[par[3]];
    /* Deeper ranks cannot improve a failed upper bound. Only prune
     * outside a rounding allowance (eight normalized float scores). */
    for (unsigned l = 0; l < 3; l++) {
        float bl = bound - loss[e][l];
        if (bl + .0001f < high)
            break;
        unsigned vl = bits[e] = tops[e][l];
        for (unsigned k = 0; k < 3; k++) {
            float bk = bl - loss[d][k];
            if (bk + .0001f < high)
                break;
            unsigned vk = bits[d] = tops[d][k];
            for (unsigned j = 0; j < 3; j++) {
                float bj = bk - loss[c][j];
                if (bj + .0001f < high)
                    break;
                unsigned vj = bits[c] = tops[c][j];
                unsigned mix = vl ^ vk ^ vj;
                /* The first parity column depends only on l,k,j.
                 * It bounds the entire innermost loop. */
                bj -= maximum[par[0]] - s0[mix];
                if (bj + .0002f < high)
                    continue;
                bits[par[0]] = mix;
                for (unsigned i = 0; i < 3; i++) {
                    float ceiling = bj - loss[a][i];
                    if (ceiling + .0002f < high)
                        break;
                    unsigned vi = bits[a] = tops[a][i];
                    unsigned all = mix ^ vi;

                    float tail = s1[all ^ vj] + s2[all ^ vk] + s3[all ^ vl];
                    if (ceiling - remaining + tail + .0002f < high)
                        continue;
                    /* Compare contenders with the exact original order. */
                    bits[par[1]] = all ^ vj;
                    bits[par[2]] = all ^ vk;
                    bits[par[3]] = all ^ vl;
                    float score = 0;
                    for (unsigned h = 0; h < 8; h++)
                        score += w->by_bits[h][bits[h]];
                    if (score <= high)
                        continue;
                    high = score;
                    q->winner = b;
                    selected[0] = vi;
                    selected[1] = vj;
                    selected[2] = vk;
                    selected[3] = vl;
                }
            }
        }
    }
    q->high = high;
}

/* Punctured codes and the distinct CR 4/5 parity code. As for 4/8,
 * visit the three best legal values of each independent column. */
static void short_step(workspace *w, search_state *q, unsigned b)
{
    const uint8_t *p = bases[b];
    for (unsigned id = 0; id < 81; id++) {
        unsigned x = id, v[4];
        float limit = q->bound;
        for (unsigned i = 0; i < 4; i++) {
            v[i] = q->tops[p[i]][x % 3];
            limit -= q->loss[p[i]][x % 3];
            x /= 3;
        }
        if (limit + .0002f < q->high)
            continue;
        float score = 0;
        for (unsigned i = 0; i < width; i++) {
            unsigned val = 0;
            for (unsigned k = 0; k < 4; k++)
                if (p[8 + i] & (1u << k))
                    val ^= v[k];
            score += w->by_bits[i][val];
        }
        if (score > q->high) {
            q->high = score;
            q->winner = b;
            memcpy(q->selected, v, sizeof v);
            if (score >= q->bound)
                break;
        }
    }
}
static void winner_step(workspace *w, const search_state *q)
{

    float high = q->high;
    unsigned winner = q->winner;
    const unsigned *selected = q->selected;
    word item = {.cost = high};
    for (unsigned i = 0; i < 4; i++) {
        unsigned v = 0;
        for (unsigned j = 0; j < 4; j++)
            if (bases[winner][4 + i] & (1u << j))
                v ^= selected[j];
        for (unsigned r = 0; r < sf; r++)
            item.d[r] |= ((v >> r) & 1) << i;
    }
    w->best = item;
}

static __attribute__((noinline, optimize("O2"))) void merge(workspace *w, unsigned b, unsigned len)
{

    w->picked.cost += w->best.cost;
    unsigned pos = prefix + b * sf;
    memcpy(w->picked.d + pos, w->best.d, sf);
    const uint8_t *hamming = codes[width - 5];
    /* Evaluate the 60 coupled nibble changes without recomputing FFTs. */
    if (len >= 2 && pos + sf > 2 * len - 4) {
        for (unsigned col = 0; col < width; col++) {
            unsigned bits = 0;
            for (unsigned row = 0; row < sf; row++)
                bits |= ((hamming[w->best.d[row]] >> (width - 1 - col)) & 1) << row;
            unsigned s = inverse(rol(bits, (sf - col % sf) % sf));
            for (unsigned j = 0; j < 4; j++) {
                unsigned a = 2 * len - 4 + j, c = 2 * len + (j ^ 2);
                unsigned mask = 0;
                if (a - pos < sf)
                    mask |= 1u << (a - pos);
                if (c - pos < sf)
                    mask |= 1u << (c - pos);
                if (!mask)
                    continue;
                unsigned alt = inverse(rol(bits ^ mask, (sf - col % sf) % sf));
                float delta = w->score[col][s] - w->score[col][alt];
                for (unsigned k = 1; k < 16; k++)
                    if (hamming[k] & (1u << (width - 1 - col)))
                        w->diff[j * 15 + k - 1] += delta;
            }
        }
    }
}
#define checksum lora_frame_crc
/* Core 0 only. Absolute chip positions, two complex CS8 samples per chip.
 * Jobs retain metadata until all samples arrive. The first eight snapshot rows are
 * scratch for headers. The rest are shared by resident payloads. */

static unsigned *archive, archive_stats[8], archive_off;
static lora_result *spool;
static unsigned spool_n;
enum { CAP = 8, OUTPUT_CAP = 64, NORMAL_HISTORY = 262144, MAX_BYTES = 256 };
/* Reuse the snapshot pool for live history on the widest profile. The
 * last 8 KiB hold the header and ring-seam scratch even at SF8. */
enum { ARENA_BYTES = NORMAL_HISTORY * 4 + POOL_BYTES, WIDE_HISTORY = (ARENA_BYTES - 8192) / 4 };
static unsigned history = NORMAL_HISTORY, write_pos;
_Static_assert(WIDE_HISTORY % 64 == 0, "aligned archive writes");

typedef struct {
    unsigned at, rows, bytes;
    float freq, frac, quality;
    unsigned base, trial;
    float best_tail, best_ends;
    unsigned suspect, received_crc;
    uint8_t order[9];
    int16_t shift;
    uint8_t columns, first, clear;

    uint8_t fallback, background;
    unsigned frame_start, phase;
    float snr;
} job;

#define PILOTS14 23
typedef struct {
    workspace w;
    pair temp[256];
    /* The frequency projection is identical within three header offsets
     * or the timing pilots. Cache only while this job owns the workspace. */
    pair (*fft)[512];
    search_state list;
    job pending[CAP], active, done[32];
    uint8_t (*delivered)[MAX_BYTES];
    unsigned count, next, stage, row, pass, index, trial, basis, header, high_pass, chunk;
    float high, pilot_score[PILOTS14];
    unsigned pilot, order[PILOTS14];
    unsigned probe, fast;
    float residual[8], bin;
    pair step, rotation;
    unsigned input_begin;
    float coherent[PILOTS14];
    float costs[86];
    unsigned tail, early;
    int offset, winning;
    float floor;
    unsigned checking, lowest_at, patch_start, patch_end;
    /* Every pinned >=128-byte job occupies at least 165 rows
     * (33 blocks at CR 4/5). Its pool start identifies an exclusive slot. */
    uint8_t (*reference)[MAX_BYTES];
    float peaks[8], window, lowest;
    job spare;
    unsigned matched;

    uint8_t scratch[MAX_BYTES];
} receiver;
static receiver *q;
static int8_t *pool;
#define snapshot_at(i) (pool + (i) * 4 * chips)
enum {
    OFFER,
    JOIN,
    CANCEL,
    EVICT,
    EXPIRE,
    START,
    INVALID,
    ACCEPT,
    FAIL,
    SUCCESS,
    PEAK,
    STEPS,
    CYCLES,
    LONGEST,
    DRAIN,
    PARTIAL,
    FULL,
    READY,
    ATTEMPTS,
    BLOCKS,
    LAST_AT,
    LAST_FREQ,
    LAST_FRAC,
    LAST_HEADER,
    LAST_SCORE,
    LAST_PASS,
    LAG,
    GAPS,
    AT_STOP,
    LIVE_OK,
    LIVE_CYC,
    OUT_COUNT,
    WORST_STAGE,
    END_LAG,
    TRUNCATED,
    BUDGET,
    YIELDS,
    RESUMES,
    PRUNED,
    SAVED,
    WEAK_TAIL,
    RELOAD,
    RECHECK,
    BURST_SKIP,
    STATS
};
static unsigned metrics[STATS];
/* A job keeps its original identity for coalescing.
 * The selected half-symbol displacement only addresses stored IQ. */
static unsigned sfd_stats14[6];
enum {
    IDLE,
    COPY,
    ROTATE,
    INPUT,
    FORWARD,
    SHIFT,
    FOLD,
    INVERSE,
    SCORE,
    HEADER,
    COLUMN,
    BASIS,
    MERGE,
    CHECK,
    CACHE_READ,
    CACHE_WRITE,
    FOLDED_PEAK
};
void air14_init(void)
{
    if (q)
        return;
    archive = heap_caps_malloc(ARENA_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#ifdef GLORA_PACKET_RADIO
    spool = heap_caps_calloc(1, sizeof *spool, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    spool = heap_caps_calloc(OUTPUT_CAP, sizeof *spool, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
    if (!archive || !spool)
        goto failed;
    archive_stats[3] = history * 4;
    pool = (int8_t *)(archive + NORMAL_HISTORY);
#ifdef ESP_PLATFORM
    archive_stats[0] = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#endif
    q = heap_caps_calloc(1, sizeof *q, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!q)
        goto failed;
    archive_stats[1] = sizeof *q;
    q->w.score = heap_caps_malloc(8 * sizeof *q->w.score, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    q->w.by_bits = heap_caps_malloc(8 * sizeof *q->w.by_bits, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!q->w.score || !q->w.by_bits)
        goto failed;
    archive_stats[2] = 8 * (sizeof *q->w.score + sizeof *q->w.by_bits);
    q->fft = heap_caps_malloc(8 * sizeof *q->fft, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    headers = heap_caps_malloc(1020 * 8, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    q->reference =
        heap_caps_malloc((POOL_BYTES / (64 * 4 * 165) + 1) * MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    q->delivered = heap_caps_malloc(32 * MAX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!q->delivered || !q->reference || !headers || !q->fft)
        goto failed;
    lora_whitening_seq(whitening, 256);
    for (unsigned m = 1; m <= 4; m++)
        for (unsigned n = 0; n < 16; n++)
            codes[m - 1][n] = lora_hamming_encode(n, m);
    for (unsigned m = 5; m <= 8; m++)
        prepare_code(m);
    /* Store the five header rows before diagonal rotation. SF6 and SF8
     * have a sixth row carrying the first whitened payload nibble. */
    for (unsigned i = 0; i < 1020; i++) {
        uint8_t h[5];
        lora_header_nibbles(i / 4 + 1, i % 4 + 1, 1, h);
        for (unsigned j = 0; j < 8; j++) {
            unsigned x = 0;
            for (unsigned k = 0; k < 5; k++)
                x |= ((codes[3][h[k]] >> (7 - j)) & 1) << k;
            headers[i][j] = x;
        }
    }
    return;
failed:
    /* Preserve the standard receiver if PSRAM or internal RAM is absent. */
    if (q) {
        free(q->delivered);
        free(q->reference);
        free(q->fft);
        free(q->w.score);
        free(q->w.by_bits);
    }
    free(q);
    free(headers);
    free(spool);
    free(archive);
    q = NULL;
    archive = NULL;
    spool = NULL;
    pool = NULL;
    headers = NULL;
    archive_stats[3] = 0;
}
static uint8_t symbols[8][64];
static void configure(unsigned bits)
{
    if (sf == bits)
        return;
    sf = bits;
    chips = 1u << sf;
    prefix = LORA_HEADER_ROWS(sf) - 5;
    unsigned rows = 5 + prefix;
    for (unsigned j = 0; j < 8; j++)
        for (unsigned x = 0; x < (1u << rows); x++) {
            unsigned i = j % rows;
            unsigned v = ((x >> i) | (x << (rows - i))) & ((1u << rows) - 1);
            if (sf != 6)
                v = (v << 2) | (__builtin_parity(v) << 1);
            symbols[j][x] = inverse(v);
        }
    for (unsigned i = 0; i < N; i++) {
        unsigned v = 0;
        for (unsigned k = 0; k <= sf; k++)
            v = (v << 1) | ((i >> k) & 1);
        rev[i] = v;
    }
    workspace *w = &q->w;
    for (unsigned i = 0; i < N; i++) {
        w->tw[i] = phase(-(float)i / N);
        w->chirp[i] = phase((float)i * i / (4.f * N) - i * .25f);
    }
    transform(w->chirp, w->tw, 0);
    for (unsigned i = 0; i < N; i++)
        w->chirp[i].i = -w->chirp[i].i;
}
static unsigned priority_stats14[3];
/* Single writer: the application core also owns the PSRAM ring. Read one
 * row at a time into the otherwise idle header scratch. Never pin a fourth
 * snapshot or evict an older retry. Stop if its IQ is no longer present. */
static unsigned direct_stats14[3];
void air14_reset(unsigned bits, unsigned hz)
{
    memset(direct_stats14, 0, sizeof direct_stats14);
    memset(priority_stats14, 0, sizeof priority_stats14);
    memset(sfd_stats14, 0, sizeof sfd_stats14);
    memset(metrics, 0, sizeof metrics);
    if (!q)
        return;
    history = hz == NBLORA_BW_WIDE ? WIDE_HISTORY : NORMAL_HISTORY;
    pool = (int8_t *)(archive + history);
    write_pos = 0;
    archive_stats[3] = history * 4;
    archive_off = spool_n = archive_stats[4] = archive_stats[5] = archive_stats[6] = 0;
    configure(bits);
    metrics[READY] = sizeof *q;
    q->spare.rows = q->matched = 0;
    q->count = q->stage = q->next = 0;
    memset(q->done, 0, sizeof q->done);
}
static int same(unsigned at, float freq, unsigned other, float f)
{
    int32_t dt = (int32_t)(at - other);
    float df = fabsf(freq - f);
    return dt >= -2 && dt <= 2 && (df <= 2 || fabsf(df - chips) <= 2);
}
static void remove14(unsigned i) { q->pending[i] = q->pending[--q->count]; }
static void expire14(unsigned now)
{
    for (unsigned i = q->count; i--;) {
        if (!q->pending[i].base && (int32_t)(now - q->pending[i].at) > (int32_t)history) {
            remove14(i);
            metrics[EXPIRE]++;
        }
    }
}
/* Prefer one chance for a fresh detection over spending the entire queue
 * on late attempts. Keep quality ordering within each round. */
static int lower14(const job *a, const job *b)
{
    if (a->trial != b->trial)
        return a->trial > b->trial;
    return a->quality < b->quality;
}
static void put14(job j)
{
    if (q->count == CAP) {
        unsigned low = 0;
        for (unsigned i = 1; i < CAP; i++)
            if (lower14(q->pending + i, q->pending + low))
                low = i;
        metrics[EVICT]++;
        if (!lower14(q->pending + low, &j))
            return;
        remove14(low);
    }
    q->pending[q->count++] = j;
    if (q->count > metrics[PEAK])
        metrics[PEAK] = q->count;
}
int air14_ready(void) { return q && !archive_off; }
int air14_busy(void)
{
    return air14_ready() && (q->count || q->stage || q->spare.rows);
}

/* Independent synchronization hypotheses can already be queued before
 * the first one succeeds. Compare the actual decoded bytes at delivery.
 * An identical later transmission, or a different colliding packet, must pass. */
static int delivered14(const job *a)
{
    for (unsigned i = 0; i < 32; i++) {
        const job *d = &q->done[i];
        int32_t dt = (int32_t)((a->at + a->shift) - (d->at + d->shift));
        if (d->rows && d->bytes == a->bytes && dt >= -8 && dt <= 8 &&
            !memcmp(q->scratch, q->delivered[i], a->bytes))
            return 1;
    }
    return 0;
}
void air14_offer(unsigned at, float freq, float frac, float quality, unsigned frame_start, unsigned phase,
                 float snr)
{
    if (!air14_ready())
        return;
    metrics[OFFER]++;
    expire14(archive_stats[4]);
    for (unsigned i = 0; i < 32; i++) {
        job *d = q->done + i;
        if (d->rows && (int32_t)(archive_stats[4] - d->at) > (int32_t)history)
            d->rows = 0;
        if (d->rows && same(at, freq, d->at, d->freq)) {
            metrics[JOIN]++;
            return;
        }
    }
    if (q->stage && same(at, freq, q->active.at, q->active.freq)) {
        metrics[JOIN]++;
        return;
    }
    job j = {.at = at,
             .frame_start = frame_start,
             .phase = phase,
             .snr = snr,
             .rows = 8,
             .freq = freq,
             .frac = frac,
             .quality = quality};
    for (unsigned i = 0; i < q->count; i++) {
        job *p = q->pending + i;
        if (same(at, freq, p->at, p->freq)) {
            if (!p->bytes && p->quality < quality)
                *p = j;
            metrics[JOIN]++;
            return;
        }
    }
    /* A background retry never owns an archive slot ahead of a new
     * detection. Discard partial work at a step boundary. */
    if (q->stage && q->active.background) {
        q->stage = IDLE;
        priority_stats14[2]++;
    }
    if (q->spare.rows && same(at, freq, q->spare.at, q->spare.freq))
        q->spare.rows = 0;
    put14(j);
}
/* Negative turns in units of 1/N. The FFT table handles the nearest
 * whole bin. The residual in radians is at most pi/N. */
static pair rotate14(const workspace *w, float bins)
{
    int i = (int)(bins + (bins >= 0 ? .5f : -.5f));
    float x = (bins - i) * (-6.28318530718f / N);
    return mul(w->tw[(unsigned)i & (N - 1)], (pair){1 - .5f * x * x, x * (1 - x * x / 6)});
}
static void butterflies(pair *a, const pair *tw, unsigned n, unsigned h, int inv)
{
    /* Unit twiddles need no rotation. For wide stages traverse both
     * half-spans linearly to avoid restarting a loop per butterfly. */
    if (h == 1) {
        for (unsigned j = 0; j < n; j += 2) {
            pair l = a[j], r = a[j + 1];
            a[j] = (pair){l.r + r.r, l.i + r.i};
            a[j + 1] = (pair){l.r - r.r, l.i - r.i};
        }
        return;
    }
    if (h >= 16) {
        unsigned stride = chips / h;
        for (unsigned base = 0; base < n; base += h * 2) {
            for (unsigned k = 0; k < h; k++) {
                pair v = tw[k * stride];
                if (inv)
                    v.i = -v.i;
                pair l = a[base + k], r = mul(a[base + k + h], v);
                a[base + k] = (pair){l.r + r.r, l.i + r.i};
                a[base + k + h] = (pair){l.r - r.r, l.i - r.i};
            }
        }
        return;
    }
    for (unsigned k = 0; k < h; k++) {
        pair v = tw[k * (chips / h)];
        if (inv)
            v.i = -v.i;
        for (unsigned j = k; j < n; j += 2 * h) {
            pair l = a[j], r = mul(a[j + h], v);
            a[j] = (pair){l.r + r.r, l.i + r.i};
            a[j + h] = (pair){l.r - r.r, l.i - r.i};
        }
    }
}
/* Snapshot rows are owned only by active/pending jobs. Removing a job
 * releases its interval without a free list or a heap operation. */
static unsigned fit14(unsigned rows)
{
    unsigned start = 8;
    for (;;) {
        unsigned next = start;
        for (unsigned i = 0; i < q->count; i++) {
            const job *j = q->pending + i;
            if (!j->base)
                continue;
            unsigned end = j->base + j->rows - 8;
            if (start < end && j->base < start + rows && end > next)
                next = end;
        }
        if (next == start)
            return start + rows <= POOL_ROWS ? start : 0;
        start = next;
    }
}
static unsigned row14(unsigned i) { return i < 8 ? i : q->active.base + i - 8; }
static int margin14(workspace *w)
{
    for (unsigned i = 0; i < 60; i++)
        if (q->active.bytes > 1 && !(prefix && q->active.bytes == 2 && i < 15) && w->diff[i] < 1.6f)
            return 0;
    return 1;
}
static void retry14(void)
{
    /* Only the last eight nibbles affect the coupled margin. Evaluate
     * their two blocks first, in original order. */
    unsigned n = 2 * q->active.bytes;
    q->tail = 8 + width * (n > 4 + prefix ? (n - 4 - prefix) / sf : 0);
    q->w.picked.d[0] = q->active.first;
    q->early = 0;
    q->matched = 0;
    q->row = q->tail;
    q->stage = INPUT;
    metrics[ATTEMPTS]++;
    q->patch_end = 0;
    q->checking = q->active.suspect;
    q->lowest = 1.e9f;
    q->lowest_at = 0;
    if (q->checking) {
        q->row = q->checking;
        q->window = 0;
        metrics[RECHECK]++;
    }
    memset(q->w.diff, 0, sizeof q->w.diff);
    q->w.picked.cost = 0;
}
/* Start with eight dispersed peaks. On strong long packets a shifted
 * tone can still peak sharply. Check a complete block at 3/4 length
 * against a symmetric fixed bank. Keep at most nine full passes.
 * No oscillator, carrier or state of the next frame is changed. */
static unsigned pilot_row(unsigned i)
{
    if (q->probe)
        return 8 + width * (((q->active.rows - 8) / width) * 3 / 4) + i;
    return 8 + (q->active.rows - 9) * (2 * i + 1) / 16;
}
enum { MAX_PASSES = 9 };
static void begin_data(void)
{
    for (unsigned i = 0; i < PILOTS14; i++)
        q->order[i] = i;
    q->pilot = 0;
    if (q->fast) {
        /* The one-FFT pass reads blocks in chronological order. Only its
         * local demodulation basis follows phase within this frame. */
        retry14();
        q->tail = q->row = 8;
        q->bin = 0;
        q->step = (pair){1, 0};
        return;
    }
    if (q->active.trial) {
        for (unsigned i = 0; i < MAX_PASSES; i++)
            q->order[i] = q->active.order[i];
        retry14();
        return;
    }
    if (q->active.bytes < 64) {
        retry14();
        return;
    }
    memset(q->pilot_score, 0, sizeof q->pilot_score);
    q->probe = 0;
    memset(q->coherent, 0, sizeof q->coherent);
    q->pilot = 1;
    q->row = pilot_row(0);
}
static void advance_pilot14(void)
{
    q->stage = INPUT;
    if (++q->pilot <= (q->probe ? width : 8)) {
        q->row = pilot_row(q->pilot - 1);
        return;
    }
    unsigned count = 9;
    if (q->probe)
        count = sf == 8 ? PILOTS14 : 15;
    if (++q->trial < count) {
        q->pilot = 1;
        q->row = pilot_row(0);
        return;
    }
    if (!q->probe && q->active.bytes >= 128) {
        float best = 0;
        for (unsigned i = 0; i < 9; i++)
            if (q->pilot_score[i] > best)
                best = q->pilot_score[i];
        /* Strong off-grid tones can also have a sharp peak. In the
         * dedicated receiver keep the coded probe for those frames. */
        if (best > 8 * 5.f) {
            q->probe = 1;
            q->trial = 0;
            q->pilot = 1;
            q->row = pilot_row(0);
            return;
        }
    }
    if (q->probe) {
        float best = 0;
        for (unsigned i = 0; i < count; i++)
            if (q->coherent[i] > best)
                best = q->coherent[i];
        /* A locally erased probe gives no reason to displace any of
         * the original nine passes. Keep their dispersed ranking. */
        if (best < width * 5.f)
            count = 9;
        else
            memcpy(q->pilot_score, q->coherent, sizeof q->coherent);
    }
    for (unsigned i = 1; i < count; i++) {
        unsigned j = i;
        while (j && q->pilot_score[q->order[j - 1]] < q->pilot_score[i]) {
            q->order[j] = q->order[j - 1];
            j--;
        }
        q->order[j] = i;
    }
    q->pilot = q->trial = 0;
    retry14();
}
static void rank_step(const float *out)
{
    unsigned top = 0;
    for (unsigned j = 1; j < chips; j++)
        if (out[j] > out[top])
            top = j;
    if (q->probe) {
        unsigned i = q->pilot - 1;
        q->list.maximum[i] = out[top];
        q->list.tops[i][0] = rol(gray(top), i % sf);
        if (i == width - 1) {
            q->basis = 0;
            q->stage = BASIS;
            return;
        }
    } else
        q->pilot_score[q->trial] += out[top];
    advance_pilot14();
}
/* Score valid Hamming words from the hard peaks. Resolve the four
 * dependent columns directly in the original spectrum. Four bases per
 * scheduler step bound the time away from the input pump. */
static void probe_step14(void)
{
    for (unsigned n = 0; n < 4 && q->basis < nbases; n++) {
        const uint8_t *p = bases[q->basis++];
        float score = 0;
        for (unsigned col = 0; col < width; col++) {
            unsigned bits = 0;
            for (unsigned k = 0; k < 4; k++)
                if (p[8 + col] & (1u << k))
                    bits ^= q->list.tops[p[k]][0];
            score += q->w.score[col][inverse(rol(bits, (sf - col % sf) % sf))];
        }
        if (score > q->coherent[q->trial])
            q->coherent[q->trial] = score;
    }
    if (q->basis == nbases)
        advance_pilot14();
}
/* Empirical load shedding, separate from the exact margin guard.
 * Legacy 32-byte guard and CS8-specific checks below. Keep the
 * complete search for lone candidates. */
/* Empirical pressure guard. The two ends use different thresholds because
 * the last block can contain padding. The competing score is local to one
 * candidate, and expires with that job. No signal or timing state is shared. */
static int weak_grid14(job *a, float cost, int ends)
{
    if (q->fast || a->background)
        return 0;
    /* The cutoffs below are expressed per 16 observations at the tail.
     * The last block may be shortened by padding, and the first block
     * may already contain a payload nibble. */
    unsigned observations = a->rows - q->tail + (ends == 2 ? 6 : ends ? 2 : 0) * width;
    cost *= ((ends == 2 ? 64.f : ends ? 32.f : 16.f) / observations);
    if (a->bytes != 32 && a->bytes < 128)
        return 0;
    float *best = ends ? &a->best_ends : &a->best_tail;
    if (ends != 2 && cost > *best)
        *best = cost;
    if (!q->count)
        return 0;
    if (ends == 2)
        return cost < 2.15f * 64;
    if (a->bytes == 32) {
        /* A good absolute tail can still be below the best timing due to
         * isolated noise. Ask for the two leading blocks in that case. */
        if (!ends)
            return cost < 2.f * 16 || (cost < 2.2f * 16 && cost < .92f * (*best));
        return cost < 2.125f * 32 || cost < .90f * (*best);
    }
    float floor = 2.10f * 32;
    float cutoff = (ends ? .885f : .82f) * (*best);
    if (ends && cutoff < floor)
        cutoff = floor;
    if (cost >= cutoff)
        return 0;
    /* A matching local correction is evidence for a *full* retry only.
     * It is never used as an output packet or a substitute for valid14. */
    if (q->matched) {
        priority_stats14[0]++;
        return 0;
    } else if (!a->fallback &&
               cost >= .97f * cutoff
               /* Leave weak packets on their ordinary search. A strong
                * displaced grid may narrowly lose a relative comparison. */
               && cost >= 3.f * (ends ? 32 : 16)) {
        a->fallback = q->order[q->trial] + 1;
    }
    return 1;
}
static int weak_tail14(void)
{
    if (!weak_grid14(&q->active, q->w.picked.cost, 0))
        return 0;
    metrics[WEAK_TAIL]++;
    return 1;
}
/* A failed strong packet with a local loss of correlation can consume
 * all nine passes. Revisit that span on each new grid. A better peak
 * restores normal decoding. Never use this evidence outside this job. */
static int burst14(const float *out)
{
    job *a = &q->active;
    if (a->bytes < 128 || (!q->checking && (a->trial || q->row >= q->tail)))
        return 0;
    float peak = 0;
    for (unsigned i = 0; i < chips; i++)
        if (out[i] > peak)
            peak = out[i];
    if (q->checking) {
        q->window += peak;
        q->stage = INPUT;
        if (++q->row == q->checking + width) {
            q->checking = 0;
            if (q->window < width * 2.65f) {
                /* The peak test alone misses correctable partial fades.
                 * Re-decode the affected blocks and both neighbours before
                 * deciding whether this grid needs a full traversal. */
                unsigned start = 8 + (a->suspect - 8) / width * width;
                q->patch_start = start > 8 ? start - width : 8;
                q->patch_end = start + (a->suspect == start ? 2 : 3) * width;
                if (q->patch_end > q->tail)
                    q->patch_end = q->tail;
                q->row = q->patch_start;
            } else
                q->row = q->tail;
        }
        return 1;
    }
    /* Payload body is contiguous even though the tail ran first. */
    if (q->row == 8)
        q->window = 0;
    unsigned slot = (q->row - 8) % width;
    if (q->row >= 8 + width)
        q->window -= q->peaks[slot];
    q->window += peak;
    q->peaks[slot] = peak;
    if (q->row >= 7 + width && q->window < q->lowest) {
        q->lowest = q->window;
        q->lowest_at = q->row + 1 - width;
    }
    return 0;
}
static int patch_possible14(const job *a)
{
    /* This test only schedules a complete retry. Output always passes the
     * ordinary full-frame search, margin and CRC checks on that same grid. */
    uint8_t *data = q->scratch;
    memcpy(data, q->reference[a->base / 165], a->bytes);
    for (unsigned i = prefix + sf * ((q->patch_start - 8) / width);
         i < prefix + sf * ((q->patch_end - 8) / width); i++) {
        unsigned shift = 4 * (i & 1), k = i / 2;
        unsigned v = ((unsigned)q->w.picked.d[i] << shift) ^ whitening[k];
        data[k] = (data[k] & ~(15u << shift)) | (v & (15u << shift));
    }
    return checksum(data, a->bytes) == a->received_crc;
}
static int valid14(unsigned len)
{
    workspace *w = &q->w;
    if (q->early)
        return 0;
    /* Preserve the exact floating-point addition order of the reference. */
    float cost = 0;
    for (unsigned i = 0; i < (q->active.rows - 8) / width; i++)
        cost += q->costs[i];
    int strong = cost >= 2.f * (q->active.rows - 8) && margin14(w);
    uint8_t *p = w->picked.d, *data = q->scratch;
    for (unsigned i = 0; i < len; i++)
        data[i] = (p[2 * i] | p[2 * i + 1] << 4) ^ whitening[i];
    p += 2 * len;
    return strong && checksum(data, len) == (p[0] | p[1] << 4 | p[2] << 8 | p[3] << 12);
}
/* Copy aligned whole chips, including a split at the ring boundary.
 * Keep PSRAM accesses word-wide even in freestanding SDK builds. */
static unsigned ring_index(unsigned at)
{
    /* Use age, so a wrapping absolute chip count also works for a
     * non-power-of-two ring. The owner checks the age before each read. */
    unsigned age = archive_stats[4] - at;
    return write_pos >= age ? write_pos - age : write_pos + history - age;
}
/* The streaming candidate can already belong to a later packet. Use
 * the 128 phase-zero samples before this job's last symbol instead. */
unsigned air14_packet_power(void)
{
    const job *a = &q->active;
    unsigned at = a->at + a->shift + (a->rows - 1) * chips - 128;
    unsigned age = archive_stats[4] - at;
    if (age < 128 || age > history)
        return 0;
    unsigned pos = ring_index(at), sum = 0;
    for (unsigned i = 0; i < 128; i++) {
        unsigned v = archive[pos++];
        int re = (int8_t)v, im = (int8_t)(v >> 8);
        sum += re * re + im * im;
        if (pos == history)
            pos = 0;
    }
    return sum;
}

static void copy_row(int8_t *dst, unsigned at, unsigned count)
{
    unsigned *out = (unsigned *)dst, pos = ring_index(at);
    for (unsigned i = 0; i < count; i++) {
        out[i] = archive[pos++];
        if (pos == history)
            pos = 0;
    }
}
static int step14(void)
{
    job *a = &q->active;
    workspace *w = &q->w;
    unsigned now = archive_stats[4];
    switch (q->stage) {
    case IDLE: {
        expire14(now);
        if (!q->count && q->spare.rows) {
            job spare = q->spare;
            q->spare.rows = 0;
            if (now - spare.at > history - chips / 2) {
                priority_stats14[2]++;
                return 0;
            }
            put14(spare);
            priority_stats14[1]++;
        }
        int pick = -1;
        unsigned slot = 0;
        for (unsigned i = 0; i < q->count; i++) {
            job *j = q->pending + i;
            if ((int32_t)(now - j->at) < (int32_t)(chips * j->rows))
                continue;
            if (!j->base &&
                (int32_t)(now - j->at) < (int32_t)(chips * j->rows) + (j->bytes ? j->shift : (int)chips / 2))
                continue;
            unsigned base = j->base;
            if (j->bytes && !base && history == NORMAL_HISTORY) {
                base = fit14(j->rows - 8);
                if (!base && (j->trial || now - j->at > history - chips))
                    continue;
            }
            /* First pass before retries, then least attempts, then oldest. */
            if (pick < 0 || j->trial < q->pending[pick].trial ||
                (j->trial == q->pending[pick].trial && (int32_t)(j->at - q->pending[pick].at) < 0)) {
                pick = i;
                slot = base;
            }
        }
        if (pick < 0)
            return 0;
        *a = q->pending[pick];
        remove14(pick);
        if (!a->base && now - a->at > metrics[LAG])
            metrics[LAG] = now - a->at;
        q->input_begin = q->chunk = q->probe = q->pass = q->pilot = q->index = 0;
        q->high = -1;
        q->trial = a->trial;
        q->offset = a->shift;
        q->winning = 0;
        q->floor = 0;
        q->fast = a->bytes >= 64 && a->clear && !a->trial;
        if (a->bytes)
            set_code(a->columns);
        q->row = a->bytes ? 8 : 0;
        q->stage = a->base ? ROTATE : COPY;
        if (a->trial)
            metrics[RESUMES]++;
        if (a->trial && !a->base)
            metrics[RELOAD]++;
        a->base = slot;
        if (a->bytes && !slot) {
            q->stage = ROTATE;
            direct_stats14[0]++;
        }
        if (!a->bytes)
            metrics[START]++;
        break;
    }
    case COPY: {
        unsigned at = a->at + chips * q->row;
        at += q->offset;
        if (now - at > history) {
            metrics[EXPIRE]++;
            q->stage = IDLE;
            break;
        }
        copy_row(snapshot_at(row14(q->row)) + 4 * q->chunk, at + q->chunk, 64);
        q->chunk += 64;
        if (q->chunk < chips)
            break;
        q->chunk = 0;
        if (++q->row == a->rows) {
            q->stage = ROTATE;
            q->index = 0;
        }
        break;
    }
    case ROTATE: {
        float f = a->freq;
        f += q->offset;
        if (q->pass >= 3)
            f += f < 0 ? (int)chips : -(int)chips;
        for (unsigned i = 0; i < 8; i++) {
            unsigned k = q->index++;
            w->rot[k] = rotate14(w, f * k);
            if (q->fast) {
                float ref = .25f * k * ((float)k - N) - .5f * a->frac * k;
                w->rot[k] = mul(w->rot[k], rotate14(w, ref));
            }
        }
        if (q->index == N) {
            q->row = 0;
            q->stage = INPUT;
            if (a->bytes)
                begin_data();
        }
        break;
    }
    case INPUT:
        if ((q->pilot && q->trial) || (!a->bytes && q->pass % 3)) {
            q->chunk = 0;
            q->stage = CACHE_READ;
            break;
        }
        const int8_t *row;
        if (a->bytes && !a->base) {
            unsigned at = a->at + chips * q->row + q->offset;
            if (now - at > history) {
                direct_stats14[2]++;
                metrics[EXPIRE]++;
                q->stage = IDLE;
                break;
            }
            unsigned pos = ring_index(at);
            if (pos + chips <= history)
                row = (const int8_t *)(archive + pos);
            else {
                copy_row(snapshot_at(0), at, chips);
                row = snapshot_at(0);
            }
        } else
            row = snapshot_at(row14(q->row));
        unsigned begin = q->input_begin, end = begin + 128;
        if (q->fast) {
            pair u = begin ? q->rotation : (pair){1, 0};
            for (unsigned i = begin; i < end; i++) {
                const int8_t *p = row + 2 * i;
                w->a[rev[i]] = mul((pair){p[0], p[1]}, mul(w->rot[i], u));
                u = mul(u, q->step);
            }
            q->rotation = u;
        } else
            for (unsigned i = begin; i < end; i++) {
                const int8_t *p = row + 2 * i;
                w->a[rev[i]] = mul((pair){p[0], p[1]}, w->rot[i]);
            }
        q->input_begin = end;
        if (end < N)
            break;
        q->input_begin = 0;
        q->index = 1;
        q->stage = FORWARD;
        break;
    case FORWARD:
        butterflies(w->a, w->tw, N, q->index, 0);
        if ((q->index *= 2) == N) {
            q->chunk = 0;
            q->stage = q->fast ? FOLDED_PEAK : (q->pilot || !a->bytes) ? CACHE_WRITE : SHIFT;
        }
        break;
    case FOLDED_PEAK: {
        /* A wrapped chirp divides energy between two bins exactly one
         * bandwidth apart. Retain all soft scores for the same FEC search. */
        unsigned col = (q->row - 8) % width, top = 0;
        float *out = w->score[col], sum = 0;
        for (unsigned i = 0; i < chips; i++) {
            pair x = w->a[i], y = w->a[i + chips];
            float e = x.r * x.r + x.i * x.i + y.r * y.r + y.i * y.i;
            out[i] = e;
            sum += e;
            if (e > out[top])
                top = i;
        }
        float scale = chips / (sum + 1.e-9f);
        for (unsigned i = 0; i < chips; i++)
            out[i] = sqrtf(out[i] * scale);
        pair x = w->a[top], y = w->a[top + chips];
        if (y.r * y.r + y.i * y.i > x.r * x.r + x.i * x.i)
            top += chips;
        pair l = w->a[(top - 1) & (N - 1)], z = w->a[top], h = w->a[(top + 1) & (N - 1)];
        pair d = {2 * z.r - l.r - h.r, 2 * z.i - l.i - h.i};
        float err = ((l.r - h.r) * d.r + (l.i - h.i) * d.i) / (d.r * d.r + d.i * d.i + 1.e-9f);
        /* Median of three-bin interpolants rejects isolated weak symbols.
         * This state is local to one pass. It never reaches RX/TX settings. */
        unsigned j = col;
        while (j && q->residual[j - 1] > err) {
            q->residual[j] = q->residual[j - 1];
            j--;
        }
        q->residual[j] = err;
        q->row++;
        q->stage = INPUT;
        if (col + 1 == width) {
            float shift = .5f * (q->residual[width / 2] + q->residual[(width - 1) / 2]);
            q->bin += fminf(.45f, fmaxf(-.45f, shift));
            q->step = rotate14(w, q->bin);
            q->stage = COLUMN;
            q->index = 0;
            q->list = (search_state){.high = -1};
        }
        break;
    }
    case CACHE_READ:
    case CACHE_WRITE: {
        /* A whole SF8 projection spans 4096 PSRAM bytes. Yield between
         * cache-line groups even when the bus is cold. */
        pair *cached = q->fft[q->pilot ? q->pilot - 1 : q->row] + q->chunk;
        pair *hot = w->a + q->chunk;
        if (q->stage == CACHE_READ)
            for (unsigned i = 0; i < 64; i++)
                hot[i] = cached[i];
        else
            for (unsigned i = 0; i < 64; i++)
                cached[i] = hot[i];
        q->chunk += 64;
        if (q->chunk == N)
            q->stage = SHIFT;
        break;
    }
    case SHIFT: {
        static const int slope[] = {0, -48, 48, -40, 40};
        static const float offset[] = {0, -.4f, .4f};
        float delta = a->frac;
        if (!a->bytes)
            delta += .45f * ((int)(q->pass % 3) - 1);
        else {
            unsigned grid = q->order[q->trial];
            if (grid < 15)
                delta += offset[grid % 3] + (q->row + 20.75f) * N * slope[grid / 3] * 1.e-6f;
            else {
                /* Intermediate time offsets for long SF8 frames. Measure
                 * the slope in samples across this frame only. */
                int samples = (int)((grid - 15) / 2 + 1);
                delta += (grid & 1 ? -samples : samples) * (q->row + 20.75f) / (a->rows + 20.75f);
            }
        }
        pair step = rotate14(w, -delta), rot = rotate14(w, delta * chips);
        for (unsigned j = 0; j < N; j++) {
            unsigned k = (j + chips) & (N - 1);
            w->a[k] = mul(w->a[k], mul(rot, w->chirp[k]));
            rot = mul(rot, step);
        }
        q->stage = FOLD;
        break;
    }
    case FOLD:
        for (unsigned i = 0; i < chips; i++) {
            pair l = w->a[i], r = w->a[i + chips];
            q->temp[rev[i] >> 1] = (pair){l.r + r.r, l.i + r.i};
        }
        q->index = 1;
        q->stage = INVERSE;
        break;
    case INVERSE:
        butterflies(q->temp, w->tw, chips, q->index, 1);
        if ((q->index *= 2) == chips)
            q->stage = SCORE;
        break;
    case SCORE: {
        float sum = 0, *out = w->score[!a->bytes              ? q->row
                                       : q->pilot && q->probe ? q->pilot - 1
                                                              : (q->row - 8) % width];
        for (unsigned i = 0; i < chips; i++) {
            pair v = q->temp[(-i) & (chips - 1)];
            out[i] = sqrtf(v.r * v.r + v.i * v.i);
            sum += out[i] * out[i];
        }
        float scale = sqrtf((float)chips / (sum + 1.e-9f));
        for (unsigned i = 0; i < chips; i++)
            out[i] *= scale;
        q->index = 0;
        if (q->pilot) {
            rank_step(out);
            break;
        }
        if (burst14(out))
            break;
        ++q->row;
        if (a->bytes ? (q->row - 8) % width : q->row < 8)
            q->stage = INPUT;
        else if (!a->bytes)
            q->stage = HEADER;
        else {
            q->stage = COLUMN;
            q->list = (search_state){.high = -1};
        }
        break;
    }
    case HEADER:
        for (unsigned n = 0; n < (prefix ? 6 : 24) && q->index < 1020; n++) {
            unsigned i = q->index++;
            float cost = 0;
            unsigned first = 0;
            if (!prefix) {
                for (unsigned j = 0; j < 8; j++)
                    cost += w->score[j][symbols[j][headers[i][j]]];
            } else {
                float v[8][2], upper = 0;
                for (unsigned j = 0; j < 8; j++) {
                    unsigned x = headers[i][j];
                    v[j][0] = w->score[j][symbols[j][x]];
                    v[j][1] = w->score[j][symbols[j][x + 32]];
                    upper += fmaxf(v[j][0], v[j][1]);
                }
                if (upper <= q->high)
                    continue;
                for (unsigned k = 0; k < 16; k++) {
                    float sum = 0;
                    for (unsigned j = 0; j < 8; j++)
                        sum += v[j][(codes[3][k] >> (7 - j)) & 1];
                    if (sum > cost) {
                        cost = sum;
                        first = k;
                    }
                }
            }
            if (q->offset && cost < q->floor)
                continue;
            if (cost > q->high) {
                q->high = cost;
                q->header = i;
                a->first = first;
                q->high_pass = q->pass;
                q->winning = q->offset;
            }
        }
        if (q->index < 1020)
            break;
        q->index = q->row = 0;
        /* For an exceptionally clear header, skip the remaining projections.
         * Scale the bound with the RMS-normalized matched-filter peak. */
        if (++q->pass < 6 && q->high < 6.f * sqrtf((float)chips)) {
            q->stage = q->pass == 3 ? ROTATE : INPUT;
            break;
        }
        {
            /* Preserve a strong original. Require clear evidence to
             * replace a weak one, and never accept an invalid header. */
            if (!q->offset) {
                q->floor = fmaxf(14.f, q->high + 1.f);
                sfd_stats14[0]++;
            }
            if (q->high < 40.f && q->offset != (int)chips / 2) {
                int next = chips / 2;
                if (!q->offset && a->at >= chips / 2 && now - a->at <= history - chips / 2)
                    next = -(int)chips / 2;
                q->offset = next;
                q->chunk = q->pass = 0;
                q->stage = COPY;
                sfd_stats14[1]++;
                break;
            }
            a->shift = q->winning;
        }
        metrics[LAST_AT] = a->at;
        metrics[LAST_FREQ] = (int)(a->freq * 1000);
        metrics[LAST_FRAC] = (int)(a->frac * 1000);
        metrics[LAST_HEADER] = q->header;
        metrics[LAST_SCORE] = q->high * 100;
        metrics[LAST_PASS] = q->high_pass;
        q->stage = IDLE;
        if (q->high < 14) {
            metrics[INVALID]++;
            break;
        }
        if (a->shift)
            sfd_stats14[a->shift < 0 ? 2 : 3]++;
        if (q->high_pass >= 3)
            a->freq += a->freq + a->shift < 0 ? (int)chips : -(int)chips;
        a->clear = q->high > 5.6f * sqrtf((float)chips);
        a->bytes = q->header / 4 + 1;
        a->columns = 5 + q->header % 4;
        a->rows = 8 + a->columns * ((2 * a->bytes + 4 - prefix + sf - 1) / sf);
        put14(*a);
        metrics[ACCEPT]++;
        break;
    case COLUMN: {
        unsigned rem = 2 * a->bytes + 4 - prefix - ((q->row - 8) / width - 1) * sf;
        column(w, &q->list, rem < sf ? rem : sf, q->index);
        if (++q->index == width) {
            q->basis = 0;
            q->stage = BASIS;
        }
        break;
    }
    case BASIS:
        if (q->pilot) {
            probe_step14();
            break;
        }
        if (width == 8)
            basis_step(w, &q->list, q->basis);
        else
            short_step(w, &q->list, q->basis);
        if (++q->basis == nbases)
            q->stage = MERGE;
        /* Sum of independent maxima in the same float order is an exact
         * upper bound. Ties retain the first winner in the old traversal. */
        if (q->list.high >= q->list.bound)
            q->stage = MERGE;
        break;
    case MERGE:
        winner_step(w, &q->list);
        merge(w, (q->row - 8) / width - 1, a->bytes);
        metrics[BLOCKS]++;
        q->costs[(q->row - 8) / width - 1] = w->best.cost;
        q->stage = INPUT;
        if (q->patch_end) {
            if (q->row != q->patch_end)
                break;
            int possible = patch_possible14(a);
            q->patch_end = 0;
            if (possible) {
                q->matched = 1;
                q->row = q->tail;
                w->picked.cost = 0;
            } else {
                q->early = 1;
                q->stage = CHECK;
                metrics[BURST_SKIP]++;
            }
            break;
        }
        if (q->row == a->rows) {
            if (q->tail == 8)
                q->stage = CHECK;
            else if (!margin14(w) || weak_tail14()) {
                q->early = 1;
                q->stage = CHECK;
                metrics[PRUNED]++;
                metrics[SAVED] += (q->tail - 8) / width;
            } else
                q->row = 8;
        } else if (q->row == q->tail)
            q->stage = CHECK;
        /* Under load, check the evidence across both ends before
         * spending the body of a frame on an unlikely timing grid. */
        else if ((q->row == 8 + 2 * width && weak_grid14(a, w->picked.cost, 1)) ||
                 (a->bytes >= 128 && q->row == 8 + 6 * width && weak_grid14(a, w->picked.cost, 2))) {
            q->early = 1;
            q->stage = CHECK;
            metrics[PRUNED]++;
            metrics[SAVED] += (q->tail - q->row) / width;
        }
        break;
    case CHECK:
        q->stage = IDLE;
        if (valid14(a->bytes)) {
            if (delivered14(a)) {
                metrics[JOIN]++;
                break;
            }
            if (!a->base)
                direct_stats14[1]++;
#ifndef GLORA_PACKET_RADIO
            if (metrics[OUT_COUNT] == OUTPUT_CAP) {
                metrics[FULL]++;
                break;
            }
#endif
            unsigned lag = now - a->at - chips * a->rows;
            if (lag > metrics[END_LAG])
                metrics[END_LAG] = lag;

            metrics[OUT_COUNT]++;
            metrics[SUCCESS]++;
            unsigned slot = q->next++ % 32;
            q->done[slot] = *a;
            memcpy(q->delivered[slot], q->scratch, a->bytes);

            if (a->bytes <= 255)
                air14_publish(q->scratch, a->bytes, a->frame_start + a->shift, a->phase, a->snr,
                              a->freq + a->shift, a->quality);
        } else if (q->fast) {
            /* The complete correlation search remains available on CRC failure. */
            a->clear = 0;
            a->trial = 0;
            q->trial = 0;
            put14(*a);
        } else if (++q->trial < MAX_PASSES) {
            /* Always return to the scheduler. The pinned snapshot survives
             * rollover and the timing pilot does not need to run twice. */
            if (q->trial == 1 && a->base && a->bytes >= 128 && !q->early && q->lowest < width * 2.60f &&
                w->picked.cost > 4.f * (a->rows - 8)) {
                a->suspect = q->lowest_at;
                const uint8_t *c = w->picked.d + 2 * a->bytes;
                a->received_crc = c[0] | c[1] << 4 | c[2] << 8 | c[3] << 12;
                memcpy(q->reference[a->base / 165], q->scratch, a->bytes);
            }

            a->trial = q->trial;
            for (unsigned i = 0; i < MAX_PASSES; i++)
                a->order[i] = q->order[i];
            metrics[YIELDS]++;
            put14(*a);
        } else if (a->fallback && !a->background && now - a->at <= history - chips / 2) {
            /* Keep metadata only. The original snapshot becomes reusable
             * immediately. Recreate a single final grid from ring IQ. */
            if (q->spare.rows)
                priority_stats14[2]++;
            q->spare = *a;
            q->spare.base = q->spare.suspect = 0;
            q->spare.background = 1;
            q->spare.trial = 8;
            q->spare.order[8] = a->fallback - 1;
            ++metrics[YIELDS];
        } else
            metrics[FAIL]++;
        break;
    }
    return 1;
}
int air14_idle(void)
{
    if (!air14_ready())
        return 0;
    if (!q->count && !q->stage && !q->spare.rows)
        return 0;
    uint32_t t = NOW();
    unsigned stage = q->stage;
    int timing_header = stage != IDLE && !q->active.bytes;
    int work = step14();
    unsigned dt = NOW() - t;
    if (timing_header) {
        sfd_stats14[4] += dt;
        if (dt > sfd_stats14[5])
            sfd_stats14[5] = dt;
    }
    metrics[STEPS] += work;
    metrics[CYCLES] += dt;
    if (dt > metrics[LONGEST]) {
        metrics[LONGEST] = dt;
        metrics[WORST_STAGE] = stage;
    }
    return work;
}
void air14_finish(void)
{
    if (!q)
        return;
    metrics[AT_STOP] = q->count + !!q->stage;
    metrics[AT_STOP] += !!q->spare.rows;
    metrics[LIVE_OK] = metrics[OUT_COUNT];
    metrics[LIVE_CYC] = metrics[CYCLES];
    unsigned t = NOW();
#ifndef GLORA_PACKET_RADIO
    /* Only the bounded SDK measurement window may drain offline.
     * A packet radio stop request must return promptly for TX. */
    while (NOW() - t < 240000000u && air14_idle()) {
    }
#endif
    metrics[DRAIN] = NOW() - t;
    metrics[PARTIAL] = q->count + !!q->stage;
    metrics[PARTIAL] += !!q->spare.rows;
    q->spare.rows = 0;
    for (unsigned i = 0; i < q->count; i++) {
        job *j = q->pending + i;
        if ((int32_t)(archive_stats[4] - j->at) < (int32_t)(chips * j->rows))
            metrics[TRUNCATED]++;
    }
    metrics[BUDGET] = metrics[PARTIAL] - metrics[TRUNCATED];
    q->count = q->stage = 0;
}
void air14_gap(void)
{
    if (!q)
        return;
    metrics[GAPS] += q->count + !!q->stage;
    metrics[GAPS] += !!q->spare.rows;
    q->spare.rows = 0;
    q->count = q->stage = 0;
}

int air14_stat(unsigned i, uint32_t *value)
{
    if (i >= 300 && i < 308)
        *value = archive_stats[i - 300];
    else if (i >= 410 && i < 446)
        *value = metrics[i - 410];
    else if (i >= 490 && i < 498)
        *value = metrics[i - 490 + 36];
    else if (i >= 520 && i < 526)
        *value = sfd_stats14[i - 520];
    else if (i >= 534 && i <= 536)
        *value = priority_stats14[i - 534];
    else if (i >= 542 && i <= 544)
        *value = direct_stats14[i - 542];
    else
        return 0;
    return 1;
}
void air14_clear(void) { spool_n = 0; }
unsigned air14_count(void) { return spool_n; }
const lora_result *air14_result(unsigned i) { return i < spool_n ? spool + i : NULL; }
lora_result *air14_push(void)
{
#ifdef GLORA_PACKET_RADIO
    /* Consumers copy in the synchronous packet callback. A continuous
     * receiver has no USB window boundary at which to empty the spool. */
    spool_n = 1;
    return spool;
#else
    return spool_n < OUTPUT_CAP ? spool + spool_n++ : NULL;
#endif
}
unsigned air14_cursor(void) { return archive_stats[4]; }
void air14_overrun(void)
{
    air14_gap();
    archive_off = 1;
    archive_stats[3] = 0;
}
void air14_append(const uint8_t *x, const uint8_t *y)
{
    unsigned t = NOW();
    unsigned *out = archive + write_pos;
    for (unsigned i = 0; i < 64; i++)
        out[i] = x[2 * i] | x[2 * i + 1] << 8 | y[2 * i] << 16 | (unsigned)y[2 * i + 1] << 24;
    write_pos += 64;
    if (write_pos == history)
        write_pos = 0;
    archive_stats[4] += 64;
    unsigned dt = NOW() - t;
    archive_stats[5] += dt;
    if (dt > archive_stats[6])
        archive_stats[6] = dt;
}
