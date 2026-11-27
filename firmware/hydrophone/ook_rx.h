/* Low-cost acoustic text link (flare order) received by the hydrophone board.
 * Top side (starting zone) keys a 38 kHz carrier on/off: UART-like framing, 50 bit/s,
 * idle = carrier off, start bit = on, 8 data bits LSB first (on = 1), stop bit = off.
 * 38 kHz stays clear of the 45 kHz pinger detector (guard bands at 40 / 50 kHz). */
#ifndef OOK_RX_H
#define OOK_RX_H
#include <stdint.h>
#include "goertzel.h"

typedef struct {
    goertzel_t tone;
    float noise, signal, acc;
    int state, blocks_per_bit, on_run, acc_n;
    uint32_t block, start_block;
    uint8_t byte;
    char line[128];
    int line_len;
} ook_rx_t;

void ook_init(ook_rx_t *r, float sample_hz, int block, float carrier_hz, float bit_s);
/* Feed one block (block samples, `stride` between them). Returns 1 when a complete
 * '\n'-terminated line is in r->line (NUL-terminated, without the newline). */
int ook_update(ook_rx_t *r, const int16_t *x, int stride);
#endif
