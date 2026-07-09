#ifndef MYCODE_TASK_TASK_SPEED_TEST_H_
#define MYCODE_TASK_TASK_SPEED_TEST_H_

#include <stdint.h>

/**
 * @brief 初始化速度环 PID 测试任务。
 *
 * 内部初始化编码器、电机、PC 串口和左右速度环 PID。
 * 请在 SYSCFG_DL_init() 之后调用。
 */
void Task_SpeedTest_Init(void);

/**
 * @brief 速度环 PID 测试任务轮询函数。
 *
 * 放在主循环中调用，内部每 10ms 执行一次速度环。
 */
void Task_SpeedTest_Run(void);

/**
 * @brief 设置速度环目标值。
 *
 * @param[in] left_target  左轮目标速度，单位为每 10ms 编码器计数。
 * @param[in] right_target 右轮目标速度，单位为每 10ms 编码器计数。
 */
void Task_SpeedTest_SetTarget(int32_t left_target, int32_t right_target);

#endif
