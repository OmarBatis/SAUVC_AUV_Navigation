/* STM32 thruster hub: arming, link failsafe, e-stop latch, saturation, slew limiting, and the
 * XYZ Octagon ball winch (NEMA-17 stepper rope payout + electromagnet).
 * Same behaviour as src/auv_hardware/auv_hardware/hub_model.py (reference model). */
#ifndef HUB_H
#define HUB_H
#include <stdint.h>
#include "../common/sauvc_protocol.h"

#define HUB_CHANNELS 8              /* XYZ Octagon: 4 vectored horizontal + 4 vertical ESCs */
#define HUB_NEUTRAL_US 1500u
enum hub_state { HUB_DISARMED = 0, HUB_ARMED = 1, HUB_FAILSAFE = 2, HUB_ESTOP = 3 };

typedef struct {
    uint16_t min_us, max_us;        /* saturation (ESC range) */
    float slew_us_per_ms;           /* 2.0 -> neutral to full in 0.2 s */
    uint32_t link_timeout_ms;       /* 250 */
    uint16_t low_battery_mv;        /* 13600 for 4S Li-ion/LiPo */
    float winch_steps_per_mm;       /* stepper steps per mm of rope (microsteps x gear 50/30 / spool circumference) */
    float winch_max_mm_s;           /* 120 mm/s */
    float winch_accel_mm_s2;        /* 400 mm/s^2 */
    uint16_t winch_max_mm;          /* 800: rope payout limit */
} hub_config_t;

/* Ball winch: open-loop step count (the stepper never slips at these loads; the winch is
 * homed against its upper stop at power-up: rope wound in = 0 mm). */
typedef struct {
    float position;                 /* steps */
    float target;                   /* steps */
    float rate;                     /* steps/s commanded to the step generator */
    uint8_t magnet;                 /* electromagnet power */
} hub_winch_t;

typedef struct {
    hub_config_t cfg;
    uint8_t state;
    float applied[HUB_CHANNELS];
    uint16_t target[HUB_CHANNELS];
    uint32_t now_ms, last_rx_ms;
    uint16_t seq, rx_errors;
    hub_winch_t winch;
    sp_decoder_t decoder;
} hub_t;

void hub_init(hub_t *hub, const hub_config_t *cfg);
void hub_receive_byte(hub_t *hub, uint8_t byte);   /* call for every received byte */
void hub_tick(hub_t *hub, uint32_t dt_ms);         /* 1 kHz control loop: safety + outputs */
size_t hub_status_frame(const hub_t *hub, uint8_t *out);
uint16_t hub_output_us(const hub_t *hub, uint8_t channel);
uint16_t hub_winch_mm(const hub_t *hub);
#endif
