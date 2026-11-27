/* SAUVC host <-> STM32 serial protocol (same bytes as src/auv_hardware/auv_hardware/protocol.py).
 *
 *   0xA5 0x5A | type u8 | length u8 | payload | CRC-16/CCITT-FALSE (little endian)
 *
 * CRC over type, length, payload (poly 0x1021, init 0xFFFF). Portable C99, no malloc. */
#ifndef SAUVC_PROTOCOL_H
#define SAUVC_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>

#define SP_MAGIC0 0xA5u
#define SP_MAGIC1 0x5Au
#define SP_MAX_PAYLOAD 255u
#define SP_MAX_FRAME (SP_MAX_PAYLOAD + 6u)

enum sp_type {
    SP_THRUST = 0x01, SP_ARM = 0x02, SP_DISARM = 0x03, SP_ESTOP = 0x04, SP_PING = 0x05, SP_SERVO = 0x06,
    SP_WINCH = 0x07,
    SP_STATUS = 0x81, SP_SENSORS = 0x82, SP_CAPTURE_HEADER = 0x90, SP_CAPTURE_DATA = 0x91
};
#define SP_ARM_KEY 0x41524D21u   /* 'ARM!' */

uint16_t sp_crc16(const uint8_t *data, size_t length, uint16_t crc);
/* Encode a frame into out (>= length + 6 bytes); returns the frame size. */
size_t sp_encode(uint8_t type, const uint8_t *payload, uint8_t length, uint8_t *out);

/* Streaming decoder: feed one byte at a time; returns 1 when a valid frame is complete
 * (type/length/payload valid until the next call), 0 otherwise. Bad CRCs are counted. */
typedef struct {
    uint8_t state, type, length, index;
    uint8_t payload[SP_MAX_PAYLOAD];
    uint16_t crc_rx;
    uint32_t crc_errors;
} sp_decoder_t;
void sp_decoder_init(sp_decoder_t *d);
int sp_decoder_feed(sp_decoder_t *d, uint8_t byte);

static inline void sp_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void sp_put_u32(uint8_t *p, uint32_t v) { sp_put_u16(p, (uint16_t)v); sp_put_u16(p + 2, (uint16_t)(v >> 16)); }
static inline uint16_t sp_get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t sp_get_u32(const uint8_t *p) { return (uint32_t)sp_get_u16(p) | ((uint32_t)sp_get_u16(p + 2) << 16); }
#endif
