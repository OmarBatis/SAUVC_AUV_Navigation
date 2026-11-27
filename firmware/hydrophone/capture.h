/* N-channel ping capture: ring buffer of interleaved ADC samples, onset trigger on
 * channel 0, window [onset - pre, onset + post) sent as CAPTURE_HEADER/DATA frames.
 * XYZ Octagon: 2 piezo hydrophones (port / starboard, 0.42 m baseline) -> CAP_CHANNELS 2.
 * Build with -DCAP_CHANNELS=4 for the v3 four-element array. */
#ifndef CAPTURE_H
#define CAPTURE_H
#include <stdint.h>
#include <stddef.h>
#include "goertzel.h"

#ifndef CAP_CHANNELS
#define CAP_CHANNELS 2
#endif
#define CAP_RING 8192                 /* samples per channel (power of two) */
typedef struct {
    int16_t ring[CAP_RING * CAP_CHANNELS];   /* interleaved: s0c0 s0c1 [s0c2 s0c3] s1c0 ... */
    uint32_t write;                          /* total samples per channel written */
    ping_detector_t detector;
    int block, pre, post;
    uint32_t sample_hz, skew_ns, trigger_at; /* trigger_at: sample index of the onset, 0 = idle */
    uint16_t capture_id;
    uint32_t holdoff_until;                  /* one capture per ping (pings are 1 s apart) */
} capture_t;

void capture_init(capture_t *c, uint32_t sample_hz, uint32_t skew_ns, int block, int pre, int post, float snr_db);
/* Append n interleaved scans (n * CAP_CHANNELS values). Returns 1 when a capture is ready. */
int capture_push(capture_t *c, const int16_t *scans, int n);
/* Emit the ready capture as frames through write(frame, len); returns frames sent. */
int capture_emit(capture_t *c, void (*write)(const uint8_t *, size_t));
#endif
