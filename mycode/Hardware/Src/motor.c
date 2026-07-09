#include "mycode/Hardware/Inc/motor.h"

#include "mycode/Hardware/Inc/tb6612.h"

/**
 * @brief 初始化电机驱动。
 */
void Motor_Init(void)
{
    TB6612_Init();
}

/**
 * @brief 设置左电机 signed PWM。
 */
void Motor_SetLeft(int16_t speed)
{
    TB6612_SetMotor(TB6612_CHANNEL_A, (int16_t) (speed * MOTOR_LEFT_DIR));
}

/**
 * @brief 设置右电机 signed PWM。
 */
void Motor_SetRight(int16_t speed)
{
    TB6612_SetMotor(TB6612_CHANNEL_B, (int16_t) (speed * MOTOR_RIGHT_DIR));
}

/**
 * @brief 设置左右电机 signed PWM。
 */
void Motor_Set(int16_t left_speed, int16_t right_speed)
{
    Motor_SetLeft(left_speed);
    Motor_SetRight(right_speed);
}

/**
 * @brief 双电机滑行停止。
 */
void Motor_Stop(void)
{
    TB6612_CoastAll();
}

/**
 * @brief 双电机刹车。
 */
void Motor_Brake(void)
{
    TB6612_BrakeAll();
}
