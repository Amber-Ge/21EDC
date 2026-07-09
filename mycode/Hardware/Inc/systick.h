#ifndef MYCODE_HARDWARE_SYSTICK_H_
#define MYCODE_HARDWARE_SYSTICK_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 获取 SysTick 毫秒计数。
 *
 * 当前 SysConfig 将 SysTick 配成 1ms 中断一次。
 *
 * @return 从启动后累计的毫秒数。
 */
uint32_t Systick_GetMs(void);

/**
 * @brief 判断指定周期是否到达。
 *
 * 周期到达后会更新 last_tick，适合在主循环里轮询调用。
 *
 * @param[in,out] last_tick 上一次触发时刻。
 * @param[in] period_ms     周期，单位 ms。
 *
 * @retval true  周期已到。
 * @retval false 周期未到。
 */
bool Systick_IsPeriodElapsed(uint32_t *last_tick, uint32_t period_ms);

bool Systick_Consume10msFlag(void);

#endif
