#include <assert.h>
#include <stdio.h>
#include "lora_enc.h"
#include <stdlib.h>

/* Fail each init allocation in turn, including partially built row tables. */
static unsigned attempt, fail_at, live;
static void *test_alloc(size_t count, size_t bytes, int clear)
{
    if (++attempt == fail_at)
        return NULL;
    void *p = clear ? calloc(count, bytes) : malloc(bytes);
    assert(p);
    live++;
    return p;
}
static void test_free(void *p)
{
    if (p) {
        assert(live);
        live--;
        free(p);
    }
}
#define malloc(n) test_alloc(1, (n), 0)
#define calloc(n, k) test_alloc((n), (k), 1)
#define free(p) test_free(p)
#include "air14.c"
#undef free
#undef calloc
#undef malloc
/* This unit test supplies decoded symbols directly and never starts acquisition. */
void air14_residual_fft(const unsigned *src, int8_t *sample, int16_t *fft, int16_t *bins)
{
    (void)src; (void)sample; (void)fft; (void)bins;
    abort();
}
static uint8_t sent[256];
static unsigned received, length;
void air14_publish(const uint8_t *data, unsigned n, unsigned start, unsigned phase, float snr, float bins,
                   float quality)
{
    (void)start;
    (void)phase;
    (void)snr;
    (void)bins;
    (void)quality;
    assert(n == length && !memcmp(data, sent, n));
    received++;
}
/* Explicit lengths stop at 255. Exercise each internal 256-byte path
 * separately, after header parsing, without changing the wire format. */
static void check_boundary(unsigned cr)
{
    set_code(cr + 4);
    unsigned at = history - 39;
    uint8_t nibbles[524] = {0};
    for (unsigned i = 0; i < 256; i++) {
        sent[i] = rand();
        unsigned v = sent[i] ^ whitening[i];
        nibbles[i * 2] = v & 15;
        nibbles[i * 2 + 1] = v >> 4;
    }
    unsigned crc = lora_frame_crc(sent, 256);
    for (unsigned i = 0; i < 4; i++)
        nibbles[512 + i] = (crc >> (4 * i)) & 15;
    unsigned rows = 8;
    for (unsigned pos = prefix; pos < 516; pos += sf) {
        for (unsigned col = 0; col < width; col++) {
            unsigned v = 0;
            for (unsigned j = 0; j < sf; j++) {
                unsigned b = lora_hamming_encode(nibbles[pos + (col + j) % sf], cr);
                v |= ((b >> (width - 1 - col)) & 1) << j;
            }
            unsigned symbol = inverse(v);
            for (unsigned k = 0; k < N; k++) {
                unsigned x = (k + 2 * symbol) % N;
                double t = 2 * M_PI * ((double)x * x / (4 * N) - .25 * x);
                int8_t *p = (int8_t *)(archive + ((at + rows * chips + k / 2) % history)) + 2 * (k % 2);
                p[0] = round(50 * cos(t));
                p[1] = round(50 * sin(t));
            }
            rows++;
        }
    }
    archive_stats[4] = at + rows * chips;
    write_pos = archive_stats[4] % history;
    put14((job){.at = at, .rows = rows, .bytes = 256, .columns = width, .first = nibbles[0]});
    while (air14_idle()) {
    }
    assert(metrics[SUCCESS] == 1 && !memcmp(q->scratch, sent, 256));
    assert(!air14_count());
}
/* Simple enumeration is the oracle for the packed 4/5 to 4/7 search.
 * Compare after every basis, including exact ties and padded last blocks. */
static void reference_step(workspace *w, search_state *q, unsigned b)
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

static uint32_t seed = 20071987;
static unsigned random_word(void) {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}
static void check_short_codes(void)
{
    unsigned tests = 0, blocks = 0;
    for (sf = 6; sf <= 8; sf++) {
        chips = 1u << sf;
        for (unsigned m = 5; m <= 7; m++) {
            set_code(m);
            for (unsigned n = 0; n < 4000; n++) {
                unsigned used = 1 + n % sf;
                search_state a = {.high = -1};
                for (unsigned j = 0; j < m; j++) {
                    for (unsigned i = 0; i < chips; i++) {
                        unsigned x = random_word();
                        q->w.score[j][i] = n%4 == 0 ? (float)(x%4) :
                            n%4 == 1 ? 1.f + (x%50)*1.e-7f : (x%1000001)*.00001f;
                    }
                    column(&q->w, &a, used, j);
                }
                search_state b = a;
                for (unsigned k = 0; k < nbases; k++) {
                    short_step(&q->w, &a, k);
                    reference_step(&q->w, &b, k);
                    assert(a.high == b.high && a.winner == b.winner &&
                           memcmp(a.selected,b.selected,sizeof a.selected)==0);
                    tests++;
                }
                blocks++;
            }
        }
    }
    printf("%u blocks, %u basis comparisons OK\n",blocks,tests);
}

int main(void)
{
    for (fail_at = 1; ; fail_at++) {
        attempt = 0;
        air14_init();
        if (air14_ready()) {
            assert(attempt < fail_at);
            break;
        }
        assert(attempt >= fail_at && !live);
    }
    assert(counts[0] <= 5 && counts[1] <= 15 && counts[2] <= 35 && counts[3] == 56);
    /* A coherent capture may overwrite every byte of SF8's upper vectors. */
    air14_reset(8, 203125);
    pair saved[512];
    memcpy(saved, q->w.chirp, sizeof saved);
    air14_reset(7, 203125);
    air14_start_coherent();
    memset(vectors.sf7.re, 0xa5, sizeof vectors.sf7.re);
    memset(vectors.sf7.im, 0x5a, sizeof vectors.sf7.im);
    memset(&vectors.sf7.sic, 0xff, sizeof vectors.sf7.sic);
    air14_reset(8, 203125);
    assert(!memcmp(saved, q->w.chirp, sizeof saved));
    unsigned total = 0;
    unsigned bands[] = {62500, 125000, 203125};
    for (unsigned band = 0; band < 3; band++)
        for (unsigned bits = 6; bits <= 8; bits++)
            for (unsigned cr = 1; cr <= 4; cr++) {
                unsigned lengths[] = {1, 2, 3, 4, 7, 8, 17, 32, 63, 64, 128, 254, 255};
                for (unsigned l = 0; l < sizeof lengths / sizeof *lengths; l++) {
                    air14_reset(bits, bands[band]);
                    received = 0;
                    length = lengths[l];
                    for (unsigned j = 0; j < length; j++)
                        sent[j] = rand();
                    uint8_t syms[700];
                    unsigned rows = lora_frame_symbols_sf(sent, length, cr, 1, bits, syms, sizeof syms);
                    unsigned at = history - 39;
                    for (unsigned i = 0; i < rows; i++)
                        for (unsigned k = 0; k < N; k++) {
                            unsigned x = (k + 2 * syms[i]) % N;
                            double t = 2 * M_PI * ((double)x * x / (4 * N) - .25 * x);
                            int8_t *p =
                                (int8_t *)(archive + ((at + i * chips + k / 2) % history)) + 2 * (k % 2);
                            p[0] = round(50 * cos(t));
                            p[1] = round(50 * sin(t));
                        }
                    archive_stats[4] = at + rows * chips;
                    write_pos = archive_stats[4] % history;
                    air14_offer(at, 0, 0, 10, 0, 0, 10);
                    while (air14_idle()) {
                    }
                    if (received != 1) {
                        fprintf(stderr, "FAIL sf%u cr%u len%u header%u high%u tries%u blocks%u first%u\n", sf,
                                cr, length, metrics[LAST_HEADER], metrics[LAST_SCORE], metrics[ATTEMPTS],
                                metrics[BLOCKS], q->active.first);
                        return 1;
                    }
                    /* Multiple candidates for the same actual IQ, a different
                     * colliding payload, and a later identical transmission. */
                    job copy = q->done[0];
                    copy.at += 3;
                    assert(delivered14(&copy));
                    q->scratch[0] ^= 1;
                    assert(!delivered14(&copy));
                    q->scratch[0] ^= 1;
                    copy.at += rows * chips;
                    assert(!delivered14(&copy));
                    total++;
                    if (bands[band] == 203125 && length == 255) {
                        /* The soft search visits the tail before the head. Overwrite
                         * the whole IQ ring between the copy and the first pilot. */
                        air14_reset(bits, bands[band]);
                        received = 0;
                        archive_stats[4] = at + rows * chips;
                        write_pos = archive_stats[4] % history;
                        copy.at = at;
                        copy.base = copy.clear = copy.trial = 0;
                        put14(copy);
                        assert(air14_idle() && q->stage == COPY && q->active.base);
                        while (q->stage == COPY)
                            assert(air14_idle());
                        memset(archive, 0, history * sizeof *archive);
                        archive_stats[4] += history;
                        while (air14_idle()) {}
                        assert(received == 1 && !metrics[EXPIRE] && !direct_stats14[2]);
                    }
                    if (length == 17) {
                        air14_reset(bits, bands[band]);
                        received = 0;
                        archive_stats[4] = at + rows * chips;
                        write_pos = archive_stats[4] % history;
                        air14_offer(at, 0, 0, 10, 0, 0, 10);
                        assert(air14_idle());
                        air14_gap();
                        assert(!air14_idle() && metrics[GAPS] == 1 && !received);
                        air14_offer(at, 0, 0, 10, 0, 0, 10);
                        archive_stats[4] = at + history + 1;
                        write_pos = archive_stats[4] % history;
                        assert(!air14_idle() && metrics[EXPIRE] == 1);
                    }
                }
                air14_reset(bits, bands[band]);
                check_boundary(cr);
            }
    /* A blank header forces both half-symbol projections. Overwrite the
     * archive after the shared copy. The result must be an invalid header,
     * never an expired projection or a read from the new capture. */
    for (unsigned bits = 6; bits <= 8; ++bits) {
        air14_reset(bits, 203125);
        memset(archive, 0, history * sizeof *archive);
        unsigned at = history - 39;
        archive_stats[4] = at + 9 * chips;
        write_pos = archive_stats[4] % history;
        air14_offer(at, 0, 0, 10, 0, 0, 10);
        assert(air14_idle() && q->stage == COPY);
        while (q->stage == COPY)
            assert(air14_idle());
        memset(archive, 0x55, history * sizeof *archive);
        archive_stats[4] += history;
        while (air14_idle()) {}
        assert(sfd_stats14[1] == 2 && metrics[INVALID] == 1 && !metrics[EXPIRE]);
    }
    check_short_codes();
    printf("%u packets OK, workspace %zu\n", total, sizeof *q);
}
