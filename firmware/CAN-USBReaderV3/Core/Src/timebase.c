/**
 * timebase.c - microsecond clocks for timestamps (TIM2 and TIM3, both 1 MHz).
 */
#include "timebase.h"
#include "tim.h"

void timebase_init(void)
{
    /* CubeMX only configures the timers; it does not start them. Without
     * these calls the counters would stay at 0 forever. */
    (void)HAL_TIM_Base_Start(&htim2);
    (void)HAL_TIM_Base_Start(&htim3);
}

uint32_t time_us(void)
{
    /* Reading the counter register is a single 32-bit read, so it is
     * safe to do from both the main loop and interrupts. */
    return __HAL_TIM_GET_COUNTER(&htim2);
}

uint32_t time_us_from_hw(uint16_t hw_ts)
{
    /* Read both clocks right after each other ("now" on both). */
    const uint16_t now16 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    const uint32_t now32 = __HAL_TIM_GET_COUNTER(&htim2);

    /* How many µs ago the frame started. The 16-bit subtraction gives the
     * right answer even if TIM3 wrapped from 65535 to 0 in between. */
    const uint16_t age = (uint16_t)(now16 - hw_ts);

    /* The same moment on the 32-bit clock (also correct across TIM2 wrap). */
    return now32 - age;
}
