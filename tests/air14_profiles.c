#include <assert.h>
#include <stdio.h>
#include "lora_enc.h"
#include "air14.c"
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
int main(void)
{
    air14_init();
    assert(air14_ready());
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
    printf("%u packets OK, workspace %zu\n", total, sizeof *q);
}
