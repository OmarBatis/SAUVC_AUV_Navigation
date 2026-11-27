#include "hub.h"
#include "hal.h"

static int all_neutral(const uint16_t *pulses) {
    for (int i = 0; i < HUB_CHANNELS; ++i) if (pulses[i] != HUB_NEUTRAL_US) return 0;
    return 1;
}

static void set_neutral(hub_t *hub, int clear_target) {
    for (int i = 0; i < HUB_CHANNELS; ++i) {
        hub->applied[i] = HUB_NEUTRAL_US;
        if (clear_target) hub->target[i] = HUB_NEUTRAL_US;
    }
}

void hub_init(hub_t *hub, const hub_config_t *cfg) {
    hub->cfg = *cfg;
    hub->state = HUB_DISARMED;
    hub->winch.position = hub->winch.target = hub->winch.rate = 0.f;
    hub->winch.magnet = 1;                   /* the ball is loaded on the energized magnet before the run */
    hal_magnet_write(1);
    hub->now_ms = hub->last_rx_ms = 0;
    hub->seq = hub->rx_errors = 0;
    set_neutral(hub, 1);
    sp_decoder_init(&hub->decoder);
}

static void on_frame(hub_t *hub) {
    const uint8_t *p = hub->decoder.payload;
    uint8_t n = hub->decoder.length;
    hub->last_rx_ms = hub->now_ms;
    switch (hub->decoder.type) {
    case SP_THRUST:
        if (n >= 3 && n >= 3 + 2 * p[2]) {
            hub->seq = sp_get_u16(p);
            for (int i = 0; i < HUB_CHANNELS && i < p[2]; ++i) {
                uint16_t us = sp_get_u16(p + 3 + 2 * i);
                if (us < hub->cfg.min_us) us = hub->cfg.min_us;
                if (us > hub->cfg.max_us) us = hub->cfg.max_us;
                hub->target[i] = us;
            }
            if (hub->state == HUB_FAILSAFE && all_neutral(hub->target)) hub->state = HUB_ARMED;
        }
        break;
    case SP_ARM:
        if (n == 4 && sp_get_u32(p) == SP_ARM_KEY && hub->state == HUB_DISARMED && !hal_kill_switch_open() &&
            !hal_leak_detected() && all_neutral(hub->target))
            hub->state = HUB_ARMED;
        break;
    case SP_DISARM: hub->state = HUB_DISARMED; set_neutral(hub, 1); break;
    case SP_ESTOP: hub->state = HUB_ESTOP; set_neutral(hub, 1); break;
    case SP_PING: if (n == 2) hub->seq = sp_get_u16(p); break;
    case SP_SERVO: if (n == 3) hal_servo_write_us(p[0], sp_get_u16(p + 1)); break;
    case SP_WINCH:
        /* target rope payout mm u16, magnet u8. Accepted in every state: the winch is not
         * propulsion; ESTOP / FAILSAFE only freeze the rope (hub_tick) and never drop the ball. */
        if (n == 3) {
            uint16_t mm = sp_get_u16(p);
            if (mm > hub->cfg.winch_max_mm) mm = hub->cfg.winch_max_mm;
            hub->winch.target = (float)mm * hub->cfg.winch_steps_per_mm;
            hub->winch.magnet = p[2] ? 1 : 0;
            hal_magnet_write(hub->winch.magnet);
        }
        break;
    default: break;
    }
}

void hub_receive_byte(hub_t *hub, uint8_t byte) {
    uint32_t before = hub->decoder.crc_errors;
    if (sp_decoder_feed(&hub->decoder, byte)) on_frame(hub);
    if (hub->decoder.crc_errors != before) hub->rx_errors++;
}

void hub_tick(hub_t *hub, uint32_t dt_ms) {
    hub->now_ms += dt_ms;
    if ((hal_kill_switch_open() || hal_leak_detected()) && hub->state != HUB_DISARMED) hub->state = HUB_ESTOP;
    if (hub->state == HUB_ARMED && hub->now_ms - hub->last_rx_ms > hub->cfg.link_timeout_ms) hub->state = HUB_FAILSAFE;
    if (hub->state != HUB_ARMED) {
        /* Stopping is never rate limited. FAILSAFE keeps the target so a neutral frame re-arms. */
        set_neutral(hub, hub->state != HUB_FAILSAFE);
    } else {
        float step = hub->cfg.slew_us_per_ms * (float)dt_ms;
        for (int i = 0; i < HUB_CHANNELS; ++i) {
            float delta = (float)hub->target[i] - hub->applied[i];
            if (delta > step) delta = step;
            if (delta < -step) delta = -step;
            hub->applied[i] += delta;
        }
    }
    for (uint8_t i = 0; i < HUB_CHANNELS; ++i) hal_pwm_write_us(i, hub_output_us(hub, i));
    /* Winch: position P-loop with a speed and acceleration limit; frozen in ESTOP / FAILSAFE. */
    {
        hub_winch_t *w = &hub->winch;
        const float dt = (float)dt_ms / 1000.f, spm = hub->cfg.winch_steps_per_mm;
        const float max_rate = hub->cfg.winch_max_mm_s * spm, accel = hub->cfg.winch_accel_mm_s2 * spm * dt;
        float desired = 0.f;
        if (hub->state != HUB_ESTOP && hub->state != HUB_FAILSAFE) {
            float error = w->target - w->position;
            desired = 8.f * error;                          /* 1/8 s time constant */
            if (desired > max_rate) desired = max_rate;
            if (desired < -max_rate) desired = -max_rate;
            if (error < .5f && error > -.5f) desired = 0.f;
        }
        float delta = desired - w->rate;
        if (delta > accel) delta = accel;
        if (delta < -accel) delta = -accel;
        w->rate += delta;
        if (hub->state == HUB_ESTOP || hub->state == HUB_FAILSAFE) w->rate = 0.f;   /* stopping is not rate limited */
        w->position += w->rate * dt;
        hal_stepper_rate((int32_t)w->rate);
    }
}

uint16_t hub_winch_mm(const hub_t *hub) {
    float mm = hub->winch.position / hub->cfg.winch_steps_per_mm;
    if (mm < 0.f) mm = 0.f;
    return (uint16_t)(mm + .5f);
}

uint16_t hub_output_us(const hub_t *hub, uint8_t channel) {
    return (uint16_t)(hub->applied[channel] + 0.5f);
}

size_t hub_status_frame(const hub_t *hub, uint8_t *out) {
    uint8_t payload[15 + 2 * HUB_CHANNELS + 3];
    uint8_t flags = (uint8_t)((hal_kill_switch_open() ? 1 : 0) | (hal_leak_detected() ? 2 : 0) |
                              (hal_battery_mv() < hub->cfg.low_battery_mv ? 4 : 0) | (hal_claw_presence() ? 16 : 0));
    sp_put_u16(payload, hub->seq);
    payload[2] = hub->state;
    payload[3] = flags;
    sp_put_u16(payload + 4, hal_battery_mv());
    sp_put_u16(payload + 6, hal_current_ca());
    sp_put_u32(payload + 8, hub->now_ms);
    sp_put_u16(payload + 12, hub->rx_errors);
    payload[14] = HUB_CHANNELS;
    for (int i = 0; i < HUB_CHANNELS; ++i) sp_put_u16(payload + 15 + 2 * i, hub_output_us(hub, (uint8_t)i));
    sp_put_u16(payload + 15 + 2 * HUB_CHANNELS, hub_winch_mm(hub));      /* winch rope payout mm */
    payload[17 + 2 * HUB_CHANNELS] = hub->winch.magnet;                   /* electromagnet power */
    return sp_encode(SP_STATUS, payload, (uint8_t)sizeof(payload), out);
}
