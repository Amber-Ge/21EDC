#ifndef MYCODE_HARDWARE_ENCODER_H_
#define MYCODE_HARDWARE_ENCODER_H_

#include <stdint.h>

/**
 * @brief 左编码器方向修正。
 *
 * 如果实际前进时左轮计数方向反了，把 1 改成 -1。
 */
#define ENCODER_LEFT_DIR   (-1)

/**
 * @brief 右编码器方向修正。
 *
 * 如果实际前进时右轮计数方向反了，把 1 改成 -1。
 */
#define ENCODER_RIGHT_DIR  (1)

/**
 * @brief 初始化编码器计数和 GPIO 中断。
 *
 * @note 请在 SYSCFG_DL_init() 之后调用。
 */
void Encoder_Init(void);

/**
 * @brief 获取左右轮速度计数。
 *
 * 读取后会把内部速度计数清零。
 *
 * @param[out] left_speed  左轮速度计数指针，可以传 NULL。
 * @param[out] right_speed 右轮速度计数指针，可以传 NULL。
 */
void Encoder_GetSpeed(int32_t *left_speed, int32_t *right_speed);

/**
 * @brief 获取左右编码器中断触发次数。
 *
 * 仅用于临时调试，判断 GPIO 中断是否进入。
 *
 * @param[out] left_isr_count  左编码器中断次数指针，可以传 NULL。
 * @param[out] right_isr_count 右编码器中断次数指针，可以传 NULL。
 */
void Encoder_GetIsrCount(uint32_t *left_isr_count, uint32_t *right_isr_count);

/**
 * @brief 获取左右轮距离增量。
 *
 * 函数会把内部距离增量累加到传入变量，读取后内部距离增量清零。
 *
 * @param[in,out] left_distance  左轮距离累计变量指针，可以传 NULL。
 * @param[in,out] right_distance 右轮距离累计变量指针，可以传 NULL。
 */
void Encoder_GetDistance(int32_t *left_distance, int32_t *right_distance);

/**
 * @brief 清零速度计数和距离增量计数。
 */
void Encoder_ClearAll(void);

#endif
