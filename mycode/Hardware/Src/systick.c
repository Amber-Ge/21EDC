#include "mycode/Hardware/Inc/systick.h"

#include "ti_msp_dl_config.h"

static volatile uint32_t g_systick_ms;
static volatile uint8_t g_systick_10ms_flag;

uint32_t Systick_GetMs(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t tick;

    __disable_irq();
    tick = g_systick_ms;
    if (primask == 0U) {
        __enable_irq();
    }

    return tick;
}

bool Systick_IsPeriodElapsed(uint32_t *last_tick, uint32_t period_ms)
{
    uint32_t now;

    if ((last_tick == 0) || (period_ms == 0U)) {
        return false;
    }

    now = Systick_GetMs();
    if ((uint32_t) (now - *last_tick) >= period_ms) {
        *last_tick = now;
        return true;
    }

    return false;
}

bool Systick_Consume10msFlag(void)
{
    uint32_t primask = __get_PRIMASK();
    bool flag;

    __disable_irq();
    flag = (g_systick_10ms_flag != 0U);
    g_systick_10ms_flag = 0U;
    if (primask == 0U) {
        __enable_irq();
    }

    return flag;
}

void SysTick_Handler(void)
{
    g_systick_ms++;
    if ((g_systick_ms % 10U) == 0U) {
        g_systick_10ms_flag = 1U;
    }
}
