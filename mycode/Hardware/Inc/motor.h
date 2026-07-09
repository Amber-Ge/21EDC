#ifndef MYCODE_HARDWARE_MOTOR_H_
#define MYCODE_HARDWARE_MOTOR_H_

#include <stdint.h>

/**
 * @brief 左右电机方向修正。
 *
 * 如果上层给正值时某个轮子反转，把对应宏改成 -1。
 */
#define MOTOR_LEFT_DIR   (1)
#define MOTOR_RIGHT_DIR  (-1)

/**
 * @brief 初始化电机驱动。
 *
 * @note 请在 SYSCFG_DL_init() 之后调用。
 */
void Motor_Init(void);

/**
 * @brief 设置左电机 signed PWM。
 *
 * @param[in] speed 范围 -1000~1000。
 */
void Motor_SetLeft(int16_t speed);

/**
 * @brief 设置右电机 signed PWM。
 *
 * @param[in] speed 范围 -1000~1000。
 */
void Motor_SetRight(int16_t speed);

/**
 * @brief 设置左右电机 signed PWM。
 *
 * @param[in] left_speed  左电机 signed PWM，范围 -1000~1000。
 * @param[in] right_speed 右电机 signed PWM，范围 -1000~1000。
 */
void Motor_Set(int16_t left_speed, int16_t right_speed);

/**
 * @brief 双电机滑行停止。
 */
void Motor_Stop(void);

/**
 * @brief 双电机刹车。
 */
void Motor_Brake(void);

#endif
