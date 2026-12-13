/**
 * led.c - status LEDs, see led.h.
 *
 * Flicker: on traffic the LED goes off for FLICKER_MS, then stays on for at
 * least FLICKER_MS before the next flicker. So steady traffic gives a visible
 * ~16 Hz flicker instead of an LED that just looks off.
 */
#include "led.h"
#include <stdbool.h>
#include "main.h"   /* CAN_LEDx pins, HAL_GPIO_WritePin */

#define LED_NUM      2u
#define FLICKER_MS   30u
#define LED_LIT      GPIO_PIN_SET    /* pin level that lights the LED */
#define LED_DARK     GPIO_PIN_RESET

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    led_mode_t    mode;
    bool          pending;       /* traffic seen, flicker not started yet */
    bool          flickering;    /* currently in the "off" part           */
    uint32_t      flicker_ms;    /* when the current flicker phase began  */
    bool          lit;           /* what the pin shows now                */
} led_t;

static led_t leds[LED_NUM] = {
    { CAN_LED1_GPIO_Port, CAN_LED1_Pin, LED_OFF, false, false, 0u, false },
    { CAN_LED2_GPIO_Port, CAN_LED2_Pin, LED_OFF, false, false, 0u, false },
};

static void led_write(led_t *l, bool lit)
{
    if (lit != l->lit) {
        HAL_GPIO_WritePin(l->port, l->pin, lit ? LED_LIT : LED_DARK);
        l->lit = lit;
    }
}

void led_init(void)
{
    for (uint8_t i = 0u; i < LED_NUM; i++) {
        leds[i].mode = LED_OFF;
        leds[i].lit  = true;          /* force the first write */
        led_write(&leds[i], false);
    }
}

void led_set_mode(uint8_t ch, led_mode_t mode)
{
    if (ch < LED_NUM) {
        leds[ch].mode = mode;
    }
}

void led_activity(uint8_t ch)
{
    if (ch < LED_NUM) {
        leds[ch].pending = true;
    }
}

void led_poll(uint32_t now_ms)
{
    for (uint8_t i = 0u; i < LED_NUM; i++) {
        led_t *const l = &leds[i];
        const uint32_t since = now_ms - l->flicker_ms;

        /* Flicker timing: off phase, then a minimum on phase. */
        if (l->flickering) {
            l->pending = false;             /* traffic during the off phase: no extra flicker */
            if (since >= FLICKER_MS) {
                l->flickering = false;      /* start the minimum on phase */
                l->flicker_ms = now_ms;
            }
        } else if (l->pending && (since >= FLICKER_MS)) {
            l->pending    = false;
            l->flickering = true;
            l->flicker_ms = now_ms;
        }

        led_write(l, (l->mode == LED_ON) && !l->flickering);
    }
}
