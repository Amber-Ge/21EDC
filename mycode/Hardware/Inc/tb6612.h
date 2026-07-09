#ifndef MYCODE_HARDWARE_TB6612_H_
#define MYCODE_HARDWARE_TB6612_H_

#include <stdint.h>

/**
 * @brief TB6612 PWM 最大占空比。
 *
 * 上层使用 0~1000 表示 0%~100%。
 */
#define TB6612_PWM_MAX  (1000)

/**
 * @brief PWM 计数周期。
 *
 * 必须与 SysConfig 中 PWM.timerCount 保持一致。
 */
#define TB6612_PWM_TIMER_COUNT  (4000U)

/**
 * @brief TB6612 电机通道。
 */
typedef enum {
    TB6612_CHANNEL_A = 0,
    TB6612_CHANNEL_B = 1,
} TB6612_Channel;

/**
 * @brief 初始化 TB6612 输出为停止状态。
 *
 * @note 请在 SYSCFG_DL_init() 之后调用。
 */
void TB6612_Init(void);

/**
 * @brief 设置单通道电机输出。
 *
 * speed 范围为 -1000~1000，正负表示方向，绝对值表示 PWM 占空比。
 *
 * @param[in] channel 电机通道。
 * @param[in] speed   signed PWM，占空比范围 -1000~1000。
 */
void TB6612_SetMotor(TB6612_Channel channel, int16_t speed);

/**
 * @brief 设置双通道电机输出。
 *
 * @param[in] speed_a A 通道 signed PWM。
 * @param[in] speed_b B 通道 signed PWM。
 */
void TB6612_SetMotors(int16_t speed_a, int16_t speed_b);

/**
 * @brief 单通道滑行停止。
 *
 * IN1=0、IN2=0，PWM=0。
 *
 * @param[in] channel 电机通道。
 */
void TB6612_Coast(TB6612_Channel channel);

/**
 * @brief 单通道刹车。
 *
 * IN1=1、IN2=1，PWM=100%。
 *
 * @param[in] channel 电机通道。
 */
void TB6612_Brake(TB6612_Channel channel);

/**
 * @brief 双通道滑行停止。
 */
void TB6612_CoastAll(void);

/**
 * @brief 双通道刹车。
 */
void TB6612_BrakeAll(void);

#endif
