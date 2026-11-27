/* Single-frequency detection for the 45 kHz pinger (RJE ULB-362B/45) on a small MCU. */
#ifndef GOERTZEL_H
#define GOERTZEL_H
#include <stdint.h>
typedef struct { float coeff, cos_w, sin_w; int n; } goertzel_t;
void goertzel_init(goertzel_t *g, float target_hz, float sample_hz, int block);
/* Power at the target frequency of one block of n samples (int16 ADC values). */
float goertzel_power(const goertzel_t *g, const int16_t *x, int stride);

/* Ping onset: block power above an adaptive noise floor by snr_db for `confirm` blocks. */
typedef struct {
    goertzel_t tone, guard_low, guard_high;  /* 45 kHz and two out-of-band guards (e.g. 40/50 kHz) */
    float noise, alpha, threshold;           /* noise floor (EMA), its rate, power ratio */
    int confirm, run;
} ping_detector_t;
void ping_init(ping_detector_t *d, float sample_hz, int block, float target_hz, float snr_db);
/* Returns 1 on the block where a ping onset is confirmed. */
int ping_update(ping_detector_t *d, const int16_t *x, int stride);
#endif
