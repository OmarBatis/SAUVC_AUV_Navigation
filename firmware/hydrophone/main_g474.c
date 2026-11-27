/* Board glue for the hydrophone capture board on an STM32G474 (WeAct core board, HAL).
 *
 * NOT COMPILED IN THIS REPOSITORY (needs the CubeMX project). goertzel.c, capture.c and
 * ook_rx.c are the tested logic (tests/test_host.c).
 *   XYZ Octagon: TWO piezo hydrophones (port / starboard on the lower frame, 0.42 m apart):
 *   ADC1 and ADC2 in dual simultaneous mode, triggered by TIM1 TRGO at 500 kHz (skew 0),
 *   DMA circular into `scans` (interleaved), 12 bit, offset-binary -> int16 centred at 0
 *   (subtract 2048). Analog inputs PA0 (ADC1_IN1, port) and PA1 (ADC2_IN2, starboard), each
 *   from a piezo charge preamp + 45 kHz band-pass biased at 1.65 V. Keep both channels
 *   identical (same parts, same cable length): a channel-to-channel delay goes straight into
 *   the bearing; measure it (docs/ACOUSTICS_HARDWARE.md) and set channel_delays_s.
 *   USB-CDC full speed to the Jetson: one 2 x 1536-sample capture per second is ~6 kB.
 * With an STM32F411 instead: one ADC scanning 2 ranks at 1 Msps total -> 500 kS/s per
 * channel with 1000 ns skew between the channels: set skew_ns = 1000 in capture_init; the
 * host removes it (auv_hardware.hydrophone_link.deskew).
 */
#include "main.h"
#include "capture.h"
#include "ook_rx.h"
#include "../common/sauvc_protocol.h"

#define BLOCK 256
static int16_t scans[2][BLOCK * CAP_CHANNELS];   /* ping-pong halves filled by DMA */
static volatile int ready_half = -1;
static capture_t cap;
static ook_rx_t ook;

static void usb_write(const uint8_t *data, size_t n) { while (CDC_Transmit_FS((uint8_t *)data, (uint16_t)n) == USBD_BUSY) {} }

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h) { (void)h; ready_half = 0; }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h) { (void)h; ready_half = 1; }

int app_main(void) {
    capture_init(&cap, 500000, 0, BLOCK, 512, 1024, 12.0f);   /* 1 ms pre-trigger, 2 ms after onset */
    ook_init(&ook, 500000.0f, BLOCK, 38000.0f, 0.02f);
    /* start TIM1 + ADC DMA here (CubeMX handles) */
    uint8_t frame[SP_MAX_FRAME];
    for (;;) {
        if (ready_half < 0) continue;
        int16_t *block = scans[ready_half];
        ready_half = -1;
        for (int i = 0; i < BLOCK * CAP_CHANNELS; ++i) block[i] = (int16_t)(block[i] - 2048);
        if (capture_push(&cap, block, BLOCK)) capture_emit(&cap, usb_write);
        if (ook_update(&ook, block, CAP_CHANNELS)) {             /* channel 0 */
            size_t n = 0;
            while (ook.line[n] && n < 200) n++;
            usb_write(frame, sp_encode(0x92, (const uint8_t *)ook.line, (uint8_t)n, frame));
        }
    }
}
