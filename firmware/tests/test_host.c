/* Host unit tests for the firmware logic (gcc, no hardware). make -C firmware test */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../common/sauvc_protocol.h"
#include "../thruster_hub/hub.h"
#include "../thruster_hub/hal.h"
#include "../hydrophone/goertzel.h"
#include "../hydrophone/capture.h"
#include "../hydrophone/ook_rx.h"

static int failures = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

/* HAL stubs */
static uint16_t pwm[HUB_CHANNELS];
static int kill_open = 0, leak = 0;
void hal_pwm_write_us(uint8_t ch, uint16_t us) { if (ch < HUB_CHANNELS) pwm[ch] = us; }
void hal_servo_write_us(uint8_t ch, uint16_t us) { (void)ch; (void)us; }
void hal_uart_write(const uint8_t *d, size_t n) { (void)d; (void)n; }
int hal_kill_switch_open(void) { return kill_open; }
int hal_leak_detected(void) { return leak; }
uint16_t hal_battery_mv(void) { return 16000; }
uint16_t hal_current_ca(void) { return 0; }
int hal_claw_presence(void) { return 1; }
static int32_t stepper_rate = 0; static uint8_t magnet_on = 0;
void hal_stepper_rate(int32_t r) { stepper_rate = r; }
void hal_magnet_write(uint8_t on) { magnet_on = on; }

static void feed(hub_t *hub, const uint8_t *f, size_t n) { for (size_t i = 0; i < n; ++i) hub_receive_byte(hub, f[i]); }
static size_t thrust_n(uint8_t *out, uint16_t seq, const uint16_t *us, int count) {
    uint8_t p[3 + 2 * 16];
    sp_put_u16(p, seq); p[2] = (uint8_t)count;
    for (int i = 0; i < count; ++i) sp_put_u16(p + 3 + 2 * i, us[i]);
    return sp_encode(SP_THRUST, p, (uint8_t)(3 + 2 * count), out);
}
static size_t thrust(uint8_t *out, uint16_t seq, const uint16_t *us) { return thrust_n(out, seq, us, HUB_CHANNELS); }
static size_t winch(uint8_t *out, uint16_t mm, uint8_t magnet) {
    uint8_t p[3]; sp_put_u16(p, mm); p[2] = magnet; return sp_encode(SP_WINCH, p, 3, out);
}
static size_t arm(uint8_t *out) { uint8_t p[4]; sp_put_u32(p, SP_ARM_KEY); return sp_encode(SP_ARM, p, 4, out); }

static void test_protocol(void) {
    CHECK(sp_crc16((const uint8_t *)"123456789", 9, 0xFFFF) == 0x29B1);
    /* identical bytes to tests_autonomy/test_hardware.py (Python implementation) */
    const uint16_t us[6] = {1500, 1600, 1400, 1500, 1550, 1450};
    uint8_t f[64];
    size_t n = thrust_n(f, 7, us, 6);
    const uint8_t expected[] = {0xa5, 0x5a, 0x01, 0x0f, 0x07, 0x00, 0x06, 0xdc, 0x05, 0x40, 0x06, 0x78, 0x05, 0xdc,
                                0x05, 0x0e, 0x06, 0xaa, 0x05, 0x22, 0x47};
    CHECK(n == sizeof expected && memcmp(f, expected, n) == 0);
    sp_decoder_t d; sp_decoder_init(&d);
    int got = 0;
    const uint8_t noise[] = {0x00, 0xA5, 0x13, 0xA5};
    for (size_t i = 0; i < sizeof noise; ++i) got += sp_decoder_feed(&d, noise[i]);
    f[8] ^= 0x01;                                               /* corrupt one byte */
    for (size_t i = 0; i < n; ++i) got += sp_decoder_feed(&d, f[i]);
    CHECK(got == 0 && d.crc_errors == 1);
    f[8] ^= 0x01;
    for (size_t i = 0; i < n; ++i) got += sp_decoder_feed(&d, f[i]);
    CHECK(got == 1 && d.type == SP_THRUST && d.length == 15 && sp_get_u16(d.payload + 3) == 1500);
}

static void test_hub(void) {
    hub_t hub; const hub_config_t cfg = {1100, 1900, 2.0f, 250, 13600, 14.15f, 120.f, 400.f, 800};
    uint8_t f[64]; uint16_t neutral[HUB_CHANNELS], full[HUB_CHANNELS];
    for (int i = 0; i < HUB_CHANNELS; ++i) neutral[i] = full[i] = 1500;
    full[0] = 2500; full[1] = 1000; full[7] = 1700;
    hub_init(&hub, &cfg);
    feed(&hub, f, thrust(f, 1, full)); feed(&hub, f, arm(f));
    CHECK(hub.state == HUB_DISARMED);                           /* arming refused: not neutral */
    feed(&hub, f, thrust(f, 2, neutral));
    kill_open = 1; feed(&hub, f, arm(f)); CHECK(hub.state == HUB_DISARMED); kill_open = 0;
    feed(&hub, f, arm(f)); CHECK(hub.state == HUB_ARMED);
    feed(&hub, f, thrust(f, 3, full));
    hub_tick(&hub, 50); CHECK(pwm[0] == 1600 && pwm[1] == 1400 && pwm[7] == 1600);   /* slew 2 us/ms, 8th ESC */
    for (int i = 0; i < 20; ++i) { feed(&hub, f, thrust(f, 4, full)); hub_tick(&hub, 20); }
    CHECK(pwm[0] == 1900 && pwm[1] == 1100);                                 /* saturation */
    hub_tick(&hub, 251); CHECK(hub.state == HUB_FAILSAFE && pwm[0] == 1500); /* link timeout */
    feed(&hub, f, thrust(f, 5, full)); hub_tick(&hub, 1); CHECK(hub.state == HUB_FAILSAFE);
    feed(&hub, f, thrust(f, 6, neutral)); CHECK(hub.state == HUB_ARMED);
    feed(&hub, f, thrust(f, 7, full)); hub_tick(&hub, 10);
    feed(&hub, f, sp_encode(SP_ESTOP, NULL, 0, f)); hub_tick(&hub, 1);
    CHECK(hub.state == HUB_ESTOP && pwm[0] == 1500);
    feed(&hub, f, thrust(f, 8, neutral)); feed(&hub, f, arm(f)); CHECK(hub.state == HUB_ESTOP);  /* latched */
    feed(&hub, f, sp_encode(SP_DISARM, NULL, 0, f)); CHECK(hub.state == HUB_DISARMED);
    feed(&hub, f, arm(f)); CHECK(hub.state == HUB_ARMED);
    leak = 1; hub_tick(&hub, 1); CHECK(hub.state == HUB_ESTOP); leak = 0;
    uint8_t status[SP_MAX_FRAME]; size_t sn = hub_status_frame(&hub, status);
    sp_decoder_t d; sp_decoder_init(&d); int ok = 0;
    for (size_t i = 0; i < sn; ++i) ok += sp_decoder_feed(&d, status[i]);
    CHECK(ok == 1 && d.type == SP_STATUS && d.payload[2] == HUB_ESTOP && d.payload[14] == HUB_CHANNELS);
    CHECK((d.payload[3] & 16) != 0);                            /* claw presence flag */
}

static void test_winch(void) {
    /* XYZ Octagon ball winch: rope payout follows the WINCH frame with speed / acceleration
     * limits, freezes in ESTOP and FAILSAFE without dropping the ball, reports mm + magnet. */
    hub_t hub; const hub_config_t cfg = {1100, 1900, 2.0f, 250, 13600, 14.15f, 120.f, 400.f, 800};
    uint8_t f[64];
    hub_init(&hub, &cfg);
    CHECK(magnet_on == 1 && hub_winch_mm(&hub) == 0);          /* loaded ball held at power-up */
    feed(&hub, f, winch(f, 300, 1));
    hub_tick(&hub, 10); CHECK(stepper_rate > 0 && stepper_rate <= (int32_t)(400.f * 14.15f * 0.01f) + 1);  /* accel limit */
    for (int i = 0; i < 400; ++i) { hub_tick(&hub, 10); CHECK(stepper_rate <= (int32_t)(120.f * 14.15f) + 1); }
    CHECK(hub_winch_mm(&hub) >= 299 && hub_winch_mm(&hub) <= 301 && stepper_rate == 0);  /* at 300 mm, holding */
    feed(&hub, f, winch(f, 900, 0));                            /* beyond the travel: clamped; magnet off = release */
    CHECK(magnet_on == 0);
    for (int i = 0; i < 600; ++i) hub_tick(&hub, 10);
    CHECK(hub_winch_mm(&hub) >= 799 && hub_winch_mm(&hub) <= 801);
    feed(&hub, f, winch(f, 0, 1)); hub_tick(&hub, 200);
    uint16_t before = hub_winch_mm(&hub);
    feed(&hub, f, sp_encode(SP_ESTOP, NULL, 0, f)); hub_tick(&hub, 1);
    for (int i = 0; i < 100; ++i) hub_tick(&hub, 10);
    CHECK(hub.state == HUB_ESTOP && stepper_rate == 0 && magnet_on == 1);   /* frozen, ball kept */
    CHECK(hub_winch_mm(&hub) <= before && hub_winch_mm(&hub) + 2 >= before - 40);
    uint8_t status[SP_MAX_FRAME]; size_t sn = hub_status_frame(&hub, status);
    sp_decoder_t d; sp_decoder_init(&d); int ok = 0;
    for (size_t i = 0; i < sn; ++i) ok += sp_decoder_feed(&d, status[i]);
    CHECK(ok == 1 && d.length == 15 + 2 * HUB_CHANNELS + 3);
    CHECK(sp_get_u16(d.payload + 15 + 2 * HUB_CHANNELS) == hub_winch_mm(&hub) && d.payload[17 + 2 * HUB_CHANNELS] == 1);
    feed(&hub, f, sp_encode(SP_DISARM, NULL, 0, f));             /* disarmed: the winch still works */
    for (int i = 0; i < 1200; ++i) hub_tick(&hub, 10);
    CHECK(hub_winch_mm(&hub) == 0);
}

static int16_t tone(double f, double fs, int i, double amp, double phase) {
    return (int16_t)lrint(amp * sin(2 * M_PI * f * i / fs + phase));
}

static void test_goertzel(void) {
    const float fs = 500000.0f; const int block = 256;
    goertzel_t g; goertzel_init(&g, 45000.0f, fs, block);
    int16_t in_band[256], out_band[256];
    for (int i = 0; i < block; ++i) { in_band[i] = tone(45000, fs, i, 800, 0); out_band[i] = tone(40000, fs, i, 800, 0); }
    CHECK(goertzel_power(&g, in_band, 1) > 50.0f * goertzel_power(&g, out_band, 1));
}

static int frames_out = 0;
static void count(const uint8_t *d, size_t n) { (void)d; (void)n; frames_out++; }

static void test_capture(void) {
    static capture_t cap;
    capture_init(&cap, 500000, 500, 256, 512, 1024, 12.0f);
    int16_t scan[CAP_CHANNELS * 256];
    unsigned seed = 1;
    int ready = 0, onset_block = 40;
    for (int b = 0; b < 80 && !ready; ++b) {
        for (int i = 0; i < 256; ++i) {
            seed = seed * 1103515245u + 12345u;
            int noise = (int)((seed >> 16) % 41) - 20;          /* +-20 LSB noise */
            int n = b * 256 + i;
            for (int k = 0; k < CAP_CHANNELS; ++k)
                scan[i * CAP_CHANNELS + k] = (int16_t)(noise + (b >= onset_block ? tone(45000, 500000, n, 300, 0.3 * k) : 0));
        }
        ready = capture_push(&cap, scan, 256);
    }
    CHECK(ready == 1);
    CHECK(cap.trigger_at >= (uint32_t)(onset_block * 256) && cap.trigger_at <= (uint32_t)((onset_block + 2) * 256));
    int sent = capture_emit(&cap, count);
    CHECK(sent == 1 + (1536 * CAP_CHANNELS + 119) / 120 && frames_out == sent);
}


static void test_ook_link(void) {
    /* 50 bit/s, 38 kHz carrier, 500 kS/s, 256-sample blocks, noise +-40 LSB, carrier 120 LSB */
    const char *msg = "$SAUVC,ORDER,R-B-Y*55\n";        /* = auv_autonomy.comms.encode_order("R-B-Y") */
    const float fs = 500000.0f, bit_s = 0.02f;
    const int block = 256, spb = (int)(fs * bit_s);
    static ook_rx_t rx;
    ook_init(&rx, fs, block, 38000.0f, bit_s);
    unsigned seed = 7;
    int16_t buf[256];
    long n = 0, total = (long)(strlen(msg) * 10 + 20) * spb;
    int lines = 0;
    char got[128] = {0};
    for (long b = 0; b * block < total; ++b) {
        for (int i = 0; i < block; ++i, ++n) {
            long bit_index = n / spb - 10;                    /* 10 idle bits first */
            int on = 0;
            if (bit_index >= 0 && bit_index < (long)strlen(msg) * 10) {
                int k = (int)(bit_index % 10);
                unsigned char c = (unsigned char)msg[bit_index / 10];
                on = k == 0 ? 1 : (k == 9 ? 0 : (c >> (k - 1)) & 1);
            }
            seed = seed * 1103515245u + 12345u;
            int noise = (int)((seed >> 16) % 81) - 40;
            buf[i] = (int16_t)(noise + (on ? tone(38000, fs, (int)n, 120, 0) : 0));
        }
        if (ook_update(&rx, buf, 1)) { lines++; snprintf(got, sizeof got, "%s", rx.line); }
    }
    CHECK(lines == 1);
    CHECK(strcmp(got, "$SAUVC,ORDER,R-B-Y*55") == 0);
}

int main(void) {
    test_protocol(); test_hub();
    test_winch(); test_goertzel(); test_capture(); test_ook_link();
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
