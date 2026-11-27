#include "goertzel.h"
#include <math.h>

void goertzel_init(goertzel_t *g, float target_hz, float sample_hz, int block) {
    int k = (int)(0.5f + block * target_hz / sample_hz);   /* nearest bin */
    float w = 2.0f * (float)M_PI * (float)k / (float)block;
    g->cos_w = cosf(w); g->sin_w = sinf(w); g->coeff = 2.0f * g->cos_w; g->n = block;
}

float goertzel_power(const goertzel_t *g, const int16_t *x, int stride) {
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < g->n; ++i) {
        float s0 = (float)x[i * stride] + g->coeff * s1 - s2;
        s2 = s1; s1 = s0;
    }
    return s1 * s1 + s2 * s2 - g->coeff * s1 * s2;
}

void ping_init(ping_detector_t *d, float sample_hz, int block, float target_hz, float snr_db) {
    goertzel_init(&d->tone, target_hz, sample_hz, block);
    goertzel_init(&d->guard_low, target_hz - 5000.0f, sample_hz, block);
    goertzel_init(&d->guard_high, target_hz + 5000.0f, sample_hz, block);
    d->noise = -1.0f; d->alpha = 0.02f; d->threshold = powf(10.0f, snr_db / 10.0f);
    d->confirm = 2; d->run = 0;
}

int ping_update(ping_detector_t *d, const int16_t *x, int stride) {
    float p = goertzel_power(&d->tone, x, stride);
    float guard = goertzel_power(&d->guard_low, x, stride) + goertzel_power(&d->guard_high, x, stride);
    if (d->noise < 0.0f) { d->noise = p + 1.0f; return 0; }
    /* in band, well above the floor AND dominant over the neighbouring bands (rejects
     * broadband clicks, thruster noise and out-of-band pingers of other teams) */
    int hit = p > d->threshold * d->noise && p > 4.0f * guard;
    if (!hit) d->noise += d->alpha * (p - d->noise);
    d->run = hit ? d->run + 1 : 0;
    return d->run == d->confirm;
}
