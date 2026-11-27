/* Board abstraction used by hub.c. Implemented by the board file (main_blackpill.c) on
 * the STM32 and by tests/test_host.c on the PC. */
#ifndef HUB_HAL_H
#define HUB_HAL_H
#include <stdint.h>
#include <stddef.h>
void hal_pwm_write_us(uint8_t channel, uint16_t microseconds);  /* ESC outputs, 50-400 Hz frame */
void hal_servo_write_us(uint8_t channel, uint16_t microseconds);/* claw / release servos */
void hal_uart_write(const uint8_t *data, size_t length);        /* USB-CDC or UART to the computer */
int hal_kill_switch_open(void);   /* 1 = kill switch pulled (it ALSO cuts thruster power in hardware) */
int hal_leak_detected(void);      /* 1 = water on a leak probe */
uint16_t hal_battery_mv(void);    /* ADC through a divider */
uint16_t hal_current_ca(void);    /* current sensor, centi-amps (0 if not fitted) */
int hal_claw_presence(void);      /* 1 = ball held: hall sensor at the electromagnet face (v3: claw microswitch) */
void hal_stepper_rate(int32_t steps_per_second);   /* winch step generator: signed rate, 0 = hold (driver enabled) */
void hal_magnet_write(uint8_t on);                 /* electromagnet MOSFET */
#endif
