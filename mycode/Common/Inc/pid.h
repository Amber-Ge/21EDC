#ifndef MYCODE_COMMON_PID_H_
#define MYCODE_COMMON_PID_H_

#include <stdint.h>

/**
 * @brief 位置式 PID 控制器。
 *
 * 结构体同时保存对象编号、PID 参数和运行状态。kp/ki/kd 使用整数定点参数，
 * 实际系数 = 参数 / scale。例如 scale=1000 时，kp=350 表示 Kp=0.350。
 */
typedef struct {
    uint8_t motor_id;       /**< 电机编号，左轮为 0，右轮为 1。 */
    int32_t kp;             /**< 比例系数，定点整数。 */
    int32_t ki;             /**< 积分系数，定点整数。 */
    int32_t kd;             /**< 微分系数，定点整数。 */
    int32_t scale;          /**< 系数缩放值，必须大于 0。 */
    int32_t output_min;     /**< 输出下限。 */
    int32_t output_max;     /**< 输出上限。 */
    int32_t integral_min;   /**< 积分下限。 */
    int32_t integral_max;   /**< 积分上限。 */
    int32_t integral;       /**< 积分累计值。 */
    int32_t last_error;     /**< 上一次误差。 */
    int32_t output;         /**< 上一次输出。 */
} PID_Position_t;

/**
 * @brief 初始化位置式 PID 运行状态。
 *
 * 参数请在调用前填入 PID_Position_t。本函数只修正 scale 并清除运行状态。
 *
 * @param[in,out] pid PID 控制器指针。
 */
void PID_Position_Init(PID_Position_t *pid);

/**
 * @brief 清除 PID 运行状态。
 *
 * 只清积分、上次误差和输出，不修改 motor_id/kp/ki/kd/限幅参数。
 *
 * @param[in,out] pid PID 控制器指针。
 */
void PID_Position_Reset(PID_Position_t *pid);

/**
 * @brief 执行一次位置式 PID 计算。
 *
 * @param[in,out] pid PID 控制器指针。
 * @param[in] target 目标值。
 * @param[in] feedback 反馈值。
 *
 * @return int32_t 限幅后的 PID 输出。
 */
int32_t PID_Position_Calc(PID_Position_t *pid, int32_t target, int32_t feedback);

#endif
