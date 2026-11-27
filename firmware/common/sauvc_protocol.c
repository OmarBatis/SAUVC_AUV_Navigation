#include "sauvc_protocol.h"

uint16_t sp_crc16(const uint8_t *data, size_t length, uint16_t crc) {
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t sp_encode(uint8_t type, const uint8_t *payload, uint8_t length, uint8_t *out) {
    out[0] = SP_MAGIC0; out[1] = SP_MAGIC1; out[2] = type; out[3] = length;
    for (uint8_t i = 0; i < length; ++i) out[4 + i] = payload[i];
    sp_put_u16(out + 4 + length, sp_crc16(out + 2, (size_t)length + 2u, 0xFFFFu));
    return (size_t)length + 6u;
}

enum { WAIT_M0, WAIT_M1, TYPE, LENGTH, PAYLOAD, CRC_LO, CRC_HI };

void sp_decoder_init(sp_decoder_t *d) { d->state = WAIT_M0; d->crc_errors = 0; }

int sp_decoder_feed(sp_decoder_t *d, uint8_t byte) {
    switch (d->state) {
    case WAIT_M0: if (byte == SP_MAGIC0) d->state = WAIT_M1; return 0;
    case WAIT_M1: d->state = (byte == SP_MAGIC1) ? TYPE : (byte == SP_MAGIC0 ? WAIT_M1 : WAIT_M0); return 0;
    case TYPE: d->type = byte; d->state = LENGTH; return 0;
    case LENGTH: d->length = byte; d->index = 0; d->state = byte ? PAYLOAD : CRC_LO; return 0;
    case PAYLOAD: d->payload[d->index++] = byte; if (d->index == d->length) d->state = CRC_LO; return 0;
    case CRC_LO: d->crc_rx = byte; d->state = CRC_HI; return 0;
    case CRC_HI: {
        d->crc_rx |= (uint16_t)byte << 8;
        d->state = WAIT_M0;
        uint8_t head[2] = {d->type, d->length};
        uint16_t crc = sp_crc16(d->payload, d->length, sp_crc16(head, 2, 0xFFFFu));
        if (crc == d->crc_rx) return 1;
        d->crc_errors++;
        return 0;
    }
    default: d->state = WAIT_M0; return 0;
    }
}
