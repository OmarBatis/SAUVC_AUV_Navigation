#include "ook_rx.h"
#include <math.h>

enum { OOK_IDLE = 0, OOK_RX = 1 };

void ook_init(ook_rx_t *r, float sample_hz, int block, float carrier_hz, float bit_s) {
    goertzel_init(&r->tone, carrier_hz, sample_hz, block);
    r->blocks_per_bit = (int)(bit_s * sample_hz / (float)block + 0.5f);
    r->noise = -1.0f; r->signal = 0.0f; r->acc = 0.0f; r->acc_n = 0;
    r->state = OOK_IDLE; r->on_run = 0; r->block = 0; r->start_block = 0; r->byte = 0; r->line_len = 0;
}

static float threshold(const ook_rx_t *r) {
    float floor = r->noise > 1.0f ? r->noise : 1.0f;
    float top = r->signal > 10.0f * floor ? r->signal : 10.0f * floor;
    return sqrtf(floor * top);                     /* geometric mean of the off and on levels */
}

int ook_update(ook_rx_t *r, const int16_t *x, int stride) {
    float p = goertzel_power(&r->tone, x, stride);
    int done = 0;
    r->block++;
    if (r->noise < 0.0f) { r->noise = p; return 0; }
    float thr = threshold(r);
    int on = p > thr;
    if (r->state == OOK_IDLE) {
        if (!on) r->noise += 0.05f * (p - r->noise);
        r->on_run = on ? r->on_run + 1 : 0;
        if (r->on_run == 3) {                      /* start-bit edge two blocks ago */
            r->state = OOK_RX; r->start_block = r->block - 3; r->byte = 0; r->acc = 0.0f; r->acc_n = 0;
        }
        return 0;
    }
    if (on) r->signal += 0.05f * (p - r->signal);
    uint32_t pos = r->block - r->start_block;
    int k = (int)(pos / (uint32_t)r->blocks_per_bit), within = (int)(pos % (uint32_t)r->blocks_per_bit);
    int lo = r->blocks_per_bit / 4, hi = 3 * r->blocks_per_bit / 4;
    if (within >= lo && within < hi) { r->acc += p; r->acc_n++; }
    if (within == hi && r->acc_n > 0) {
        int level = r->acc / (float)r->acc_n > thr;
        r->acc = 0.0f; r->acc_n = 0;
        if (k == 0 && !level) { r->state = OOK_IDLE; r->on_run = 0; }          /* false start */
        else if (k >= 1 && k <= 8) r->byte |= (uint8_t)(level << (k - 1));
        else if (k == 9) {
            r->state = OOK_IDLE; r->on_run = 0;
            if (!level) {                                                    /* valid stop bit */
                if (r->byte == '\n') { r->line[r->line_len] = 0; done = r->line_len > 0; r->line_len = 0; }
                else if (r->line_len < (int)sizeof(r->line) - 1) r->line[r->line_len++] = (char)r->byte;
                else r->line_len = 0;                                        /* overflow: drop */
            }
        }
    }
    return done;
}
