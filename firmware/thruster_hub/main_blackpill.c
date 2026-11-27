/* Board glue for an STM32F411CEU6 "BlackPill" thruster hub (STM32CubeIDE project, HAL).
 *
 * NOT COMPILED IN THIS REPOSITORY: it needs the CubeMX-generated startup code, clock tree
 * and peripheral init. hub.c / sauvc_protocol.c are the tested logic; this file shows the
 * wiring. Pin choice (BlackPill V3.0):
 *   ESC 1-4  TIM1 CH1-CH4  PA8  PA9  PA10 PA11     ESC 5-8  TIM3 CH1-CH4  PA6 PA7 PB0 PB1
 *   winch stepper driver (TMC2209 / A4988 / DRV8825, 1/4 step): STEP TIM2 CH3 PB10 (frequency =
 *     step rate), DIR PB2, EN PB5 (low = enabled); electromagnet MOSFET gate PB15 (flyback diode
 *     across the magnet!); hall sensor at the magnet face PB14 (open drain, low = ball held)
 *   servo 1-2 TIM4 CH1-CH2 PB6  PB7                kill switch sense  PB12 (pull-up, open = 1)
 *   leak probe PB13 (pull-up, water pulls low via a BC547 stage)   claw presence switch PB14 (to GND)
 *   battery    PA0 ADC1_IN0 through 100k/10k divider (24 V max -> 2.18 V)
 *   host link  USB-CDC (PA11/PA12 are then USB: move ESC 4 to TIM2 CH1 PA15 if USB is used)
 * Timers: 96 MHz / (95 + 1) = 1 MHz tick, ARR 2499 -> 400 Hz ESC frame (1 us resolution);
 * use ARR 19999 (50 Hz) for ESCs that require servo-rate input.
 * Safety: IWDG ~100 ms (a hung loop resets the MCU; outputs default LOW = no pulses, which
 * BLHeli/BlueESC treat as "no signal" -> motor off); the kill switch also opens the
 * thruster power relay/contactor in hardware (rulebook: kill switch turns off propulsion).
 */
#include "main.h"            /* CubeMX */
#include "hub.h"
#include "hal.h"

extern TIM_HandleTypeDef htim1, htim2, htim3, htim4;
extern ADC_HandleTypeDef hadc1;
extern IWDG_HandleTypeDef hiwdg;
static hub_t hub;
static volatile uint32_t ticks;

void hal_pwm_write_us(uint8_t ch, uint16_t us) {
    static TIM_HandleTypeDef *const tim[HUB_CHANNELS] = {&htim1, &htim1, &htim1, &htim1, &htim3, &htim3, &htim3, &htim3};
    static const uint32_t chan[HUB_CHANNELS] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4,
                                                TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
    if (ch < HUB_CHANNELS) __HAL_TIM_SET_COMPARE(tim[ch], chan[ch], us);
}
void hal_servo_write_us(uint8_t ch, uint16_t us) {
    if (us < 500) us = 500;
    if (us > 2500) us = 2500;
    if (ch == 0) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, us);
    if (ch == 1) __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, us);
}
void hal_uart_write(const uint8_t *data, size_t n) { CDC_Transmit_FS((uint8_t *)data, (uint16_t)n); }
int hal_kill_switch_open(void) { return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_SET; }
int hal_leak_detected(void) { return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET; }
uint16_t hal_battery_mv(void) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 1);
    uint32_t raw = HAL_ADC_GetValue(&hadc1);              /* 12 bit, 3.3 V */
    return (uint16_t)(raw * 3300u * 11u / 4095u);          /* 100k/10k divider */
}
uint16_t hal_current_ca(void) { return 0; }                /* fit an ACS758 on ADC1_IN1 if needed */
int hal_claw_presence(void) { return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET; } /* PB14: hall sensor low = ball */
void hal_magnet_write(uint8_t on) { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void hal_stepper_rate(int32_t rate) {
    /* TIM2 runs at 1 MHz; the STEP pin toggles once per period (PWM 50 %): f_step = 1e6 / (ARR + 1). */
    uint32_t speed = (uint32_t)(rate < 0 ? -rate : rate);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, rate < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);   /* DIR: set = pay out */
    if (speed < 20u) { __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0); return; }      /* hold, no steps */
    uint32_t arr = 1000000u / speed - 1u;
    __HAL_TIM_SET_AUTORELOAD(&htim2, arr);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (arr + 1u) / 2u);
}

/* USB-CDC receive callback (usbd_cdc_if.c): forward every byte to the protocol decoder. */
void hub_usb_receive(const uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) hub_receive_byte(&hub, buf[i]);
}

void HAL_SYSTICK_Callback(void) { ticks++; }               /* 1 kHz */

int app_main(void) {                                        /* called from CubeMX main() after init */
    /* winch: 200 steps x 1/4 microstep x 50/30 gear / (pi x 30 mm spool) = 14.15 steps/mm */
    const hub_config_t cfg = {1100, 1900, 2.0f, 250, 13600, 14.15f, 120.f, 400.f, 800};
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);   /* stepper driver enabled (holding torque) */
    hub_init(&hub, &cfg);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3); HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1); HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    uint32_t last = ticks, status_due = 0;
    uint8_t frame[SP_MAX_FRAME];
    for (;;) {
        uint32_t now = ticks;
        if (now != last) {
            hub_tick(&hub, now - last);            /* neutral at power-up: ESCs arm on 1500 us */
            last = now;
            if (now >= status_due) {               /* 20 Hz status */
                hal_uart_write(frame, hub_status_frame(&hub, frame));
                status_due = now + 50;
            }
            HAL_IWDG_Refresh(&hiwdg);
        }
    }
}
