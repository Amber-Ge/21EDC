#include "mycode/Hardware/Inc/tb6612.h"

#include "ti_msp_dl_config.h"

static uint16_t TB6612_LimitDuty(int16_t speed);
static void TB6612_SetDuty(TB6612_Channel channel, uint16_t duty);
static void TB6612_SetForward(TB6612_Channel channel);
static void TB6612_SetReverse(TB6612_Channel channel);
static void TB6612_SetCoastPins(TB6612_Channel channel);
static void TB6612_SetBrakePins(TB6612_Channel channel);

/**
 * @brief 初始化 TB6612 输出为停止状态。
 */
void TB6612_Init(void)
{
    TB6612_CoastAll();
}

/**
 * @brief 设置单通道电机输出。
 */
void TB6612_SetMotor(TB6612_Channel channel, int16_t speed)
{
    uint16_t duty = TB6612_LimitDuty(speed);

    if (speed > 0) {
        TB6612_SetForward(channel);
        TB6612_SetDuty(channel, duty);
    } else if (speed < 0) {
        TB6612_SetReverse(channel);
        TB6612_SetDuty(channel, duty);
    } else {
        TB6612_Coast(channel);
    }
}

/**
 * @brief 设置双通道电机输出。
 */
void TB6612_SetMotors(int16_t speed_a, int16_t speed_b)
{
    TB6612_SetMotor(TB6612_CHANNEL_A, speed_a);
    TB6612_SetMotor(TB6612_CHANNEL_B, speed_b);
}

/**
 * @brief 单通道滑行停止。
 */
void TB6612_Coast(TB6612_Channel channel)
{
    TB6612_SetCoastPins(channel);
    TB6612_SetDuty(channel, 0U);
}

/**
 * @brief 单通道刹车。
 */
void TB6612_Brake(TB6612_Channel channel)
{
    TB6612_SetBrakePins(channel);
    TB6612_SetDuty(channel, TB6612_PWM_MAX);
}

/**
 * @brief 双通道滑行停止。
 */
void TB6612_CoastAll(void)
{
    TB6612_Coast(TB6612_CHANNEL_A);
    TB6612_Coast(TB6612_CHANNEL_B);
}

/**
 * @brief 双通道刹车。
 */
void TB6612_BrakeAll(void)
{
    TB6612_Brake(TB6612_CHANNEL_A);
    TB6612_Brake(TB6612_CHANNEL_B);
}

/**
 * @brief 将 signed PWM 转成 0~1000 占空比。
 */
static uint16_t TB6612_LimitDuty(int16_t speed)
{
    int16_t duty = speed;

    if (duty < 0) {
        duty = (int16_t) -duty;
    }
    if (duty > TB6612_PWM_MAX) {
        duty = TB6612_PWM_MAX;
    }

    return (uint16_t) duty;
}

/**
 * @brief 设置 PWM 占空比。
 *
 * SysConfig 当前 PWM.timerCount 为 TB6612_PWM_TIMER_COUNT。
 * 比较值等于 TB6612_PWM_TIMER_COUNT 时约等于 0%，比较值 0 约等于 100%。
 */
static void TB6612_SetDuty(TB6612_Channel channel, uint16_t duty)
{
    uint32_t compare;

    if (duty > TB6612_PWM_MAX) {
        duty = TB6612_PWM_MAX;
    }

    compare = TB6612_PWM_TIMER_COUNT -
              (((uint32_t) duty * TB6612_PWM_TIMER_COUNT) / TB6612_PWM_MAX);

    if (channel == TB6612_CHANNEL_A) {
        DL_TimerG_setCaptureCompareValue(PWM_INST, compare, GPIO_PWM_C0_IDX);
    } else {
        DL_TimerG_setCaptureCompareValue(PWM_INST, compare, GPIO_PWM_C1_IDX);
    }
}

/**
 * @brief 设置通道正转方向。
 */
static void TB6612_SetForward(TB6612_Channel channel)
{
    if (channel == TB6612_CHANNEL_A) {
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_AIN1_PIN);
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_AIN2_PIN);
    } else {
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_BIN1_PIN);
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_BIN2_PIN);
    }
}

/**
 * @brief 设置通道反转方向。
 */
static void TB6612_SetReverse(TB6612_Channel channel)
{
    if (channel == TB6612_CHANNEL_A) {
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_AIN1_PIN);
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_AIN2_PIN);
    } else {
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_BIN1_PIN);
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_BIN2_PIN);
    }
}

/**
 * @brief 设置通道滑行停止方向脚。
 */
static void TB6612_SetCoastPins(TB6612_Channel channel)
{
    if (channel == TB6612_CHANNEL_A) {
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_AIN1_PIN | TB6612_Output_AIN2_PIN);
    } else {
        DL_GPIO_clearPins(TB6612_Output_PORT, TB6612_Output_BIN1_PIN | TB6612_Output_BIN2_PIN);
    }
}

/**
 * @brief 设置通道刹车方向脚。
 */
static void TB6612_SetBrakePins(TB6612_Channel channel)
{
    if (channel == TB6612_CHANNEL_A) {
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_AIN1_PIN | TB6612_Output_AIN2_PIN);
    } else {
        DL_GPIO_setPins(TB6612_Output_PORT, TB6612_Output_BIN1_PIN | TB6612_Output_BIN2_PIN);
    }
}
