#include "ti_msp_dl_config.h"

#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Task/Inc/task_basic.h"

#define HEARTBEAT_PERIOD_MS  (500U)

int main(void)
{
    uint32_t heartbeat_tick;

    SYSCFG_DL_init();
    __enable_irq();

    Task_Basic_Init();
    heartbeat_tick = Systick_GetMs();

    while (1)
    {
        Task_Basic_Run();

        if (Systick_IsPeriodElapsed(&heartbeat_tick, HEARTBEAT_PERIOD_MS)) {
            DL_GPIO_togglePins(State_led_B_PORT, State_led_B_Board_led_PIN);
        }
    }
}
