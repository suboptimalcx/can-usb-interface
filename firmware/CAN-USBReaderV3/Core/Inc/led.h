/**
 * led.h - one status LED per channel (CAN_LED1 = PA5, CAN_LED2 = PA2).
 *
 *   LED_OFF    channel closed or bus-off
 *   LED_ON     channel open (also when error-warning/passive); each frame
 *              received or sent makes it flicker off briefly
 * Bus errors are shown on the PC ("# BUS" lines), not on the LED.
 *
 * Never waits: led_poll() is called from the main loop and switches the pins
 * at the right times.
 */
#ifndef LED_H
#define LED_H

#include <stdint.h>

typedef enum {
    LED_OFF = 0,
    LED_ON
} led_mode_t;

void led_init(void);
void led_set_mode(uint8_t ch, led_mode_t mode);
void led_activity(uint8_t ch);          /* a frame was received or sent */
void led_poll(uint32_t now_ms);

#endif /* LED_H */
