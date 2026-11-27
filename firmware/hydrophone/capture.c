#include "capture.h"
#include "../common/sauvc_protocol.h"

void capture_init(capture_t *c, uint32_t sample_hz, uint32_t skew_ns, int block, int pre, int post, float snr_db) {
    c->write = 0; c->block = block; c->pre = pre; c->post = post;
    c->sample_hz = sample_hz; c->skew_ns = skew_ns; c->trigger_at = 0; c->capture_id = 0; c->holdoff_until = 0;
    ping_init(&c->detector, (float)sample_hz, block, 45000.0f, snr_db);
}

int capture_push(capture_t *c, const int16_t *scans, int n) {
    int ready = 0;
    for (int i = 0; i < n; ++i) {
        uint32_t slot = (c->write & (CAP_RING - 1)) * CAP_CHANNELS;
        for (int k = 0; k < CAP_CHANNELS; ++k) c->ring[slot + k] = scans[i * CAP_CHANNELS + k];
        c->write++;
        if (c->trigger_at == 0 && c->write % (uint32_t)c->block == 0 && c->write >= c->holdoff_until &&
            c->write >= (uint32_t)(c->block + c->pre)) {
            uint32_t start = ((c->write - (uint32_t)c->block) & (CAP_RING - 1)) * CAP_CHANNELS;
            if (start + (uint32_t)c->block * CAP_CHANNELS <= CAP_RING * CAP_CHANNELS &&
                ping_update(&c->detector, &c->ring[start], CAP_CHANNELS))
                c->trigger_at = c->write - (uint32_t)c->block;   /* onset within this block */
        }
        if (c->trigger_at && c->write >= c->trigger_at + (uint32_t)c->post) ready = 1;
    }
    return ready;
}

int capture_emit(capture_t *c, void (*write)(const uint8_t *, size_t)) {
    if (!c->trigger_at) return 0;
    uint8_t payload[SP_MAX_PAYLOAD], frame[SP_MAX_FRAME];
    uint16_t samples = (uint16_t)(c->pre + c->post);
    uint32_t first = c->trigger_at - (uint32_t)c->pre;
    int frames = 0;
    sp_put_u16(payload, c->capture_id);
    sp_put_u32(payload + 2, c->sample_hz);
    payload[6] = CAP_CHANNELS;
    sp_put_u16(payload + 7, samples);
    sp_put_u16(payload + 9, (uint16_t)c->skew_ns);
    sp_put_u32(payload + 11, 0);
    write(frame, sp_encode(SP_CAPTURE_HEADER, payload, 15, frame)); frames++;
    /* channel-major data, 120 values per frame */
    uint32_t total = (uint32_t)samples * CAP_CHANNELS, offset = 0;
    while (offset < total) {
        uint32_t n = total - offset < 120 ? total - offset : 120;
        sp_put_u16(payload, c->capture_id);
        sp_put_u16(payload + 2, (uint16_t)offset);
        for (uint32_t j = 0; j < n; ++j) {
            uint32_t index = offset + j, channel = index / samples, sample = index % samples;
            uint32_t slot = ((first + sample) & (CAP_RING - 1)) * CAP_CHANNELS + channel;
            sp_put_u16(payload + 4 + 2 * j, (uint16_t)c->ring[slot]);
        }
        write(frame, sp_encode(SP_CAPTURE_DATA, payload, (uint8_t)(4 + 2 * n), frame)); frames++;
        offset += n;
    }
    c->capture_id++;
    c->holdoff_until = c->write + c->sample_hz / 2;   /* ignore echoes for 0.5 s */
    c->trigger_at = 0;
    return frames;
}
