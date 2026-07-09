#include "mycode/Common/Inc/pid.h"

static int32_t PID_Clamp(int32_t value, int32_t min_value, int32_t max_value);
static int32_t PID_Clamp64To32(int64_t value, int32_t min_value, int32_t max_value);

/**
 * @brief 初始化位置式 PID。
 */
void PID_Position_Init(PID_Position_t *pid)
{
    if (pid == 0) {
        return;
    }

    if (pid->scale <= 0) {
        pid->scale = 1;
    }

    PID_Position_Reset(pid);
}

/**
 * @brief 清除 PID 运行状态。
 */
void PID_Position_Reset(PID_Position_t *pid)
{
    if (pid == 0) {
        return;
    }

    pid->integral = 0;
    pid->last_error = 0;
    pid->output = 0;
}

/**
 * @brief 执行一次位置式 PID 计算。
 */
int32_t PID_Position_Calc(PID_Position_t *pid, int32_t target, int32_t feedback)
{
    int32_t error;
    int32_t derivative;
    int64_t output_temp;
    int32_t output;

    if (pid == 0) {
        return 0;
    }

    error = target - feedback;
    derivative = error - pid->last_error;

    pid->integral += error;
    pid->integral = PID_Clamp(pid->integral, pid->integral_min, pid->integral_max);

    output_temp = (((int64_t) pid->kp * error) +
                   ((int64_t) pid->ki * pid->integral) +
                   ((int64_t) pid->kd * derivative)) / pid->scale;

    output = PID_Clamp64To32(output_temp, pid->output_min, pid->output_max);

    pid->last_error = error;
    pid->output = output;

    return output;
}

/**
 * @brief 整数限幅。
 */
static int32_t PID_Clamp(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}

/**
 * @brief int64_t 中间结果限幅到 int32_t 输出范围。
 */
static int32_t PID_Clamp64To32(int64_t value, int32_t min_value, int32_t max_value)
{
    if (value < (int64_t) min_value) {
        return min_value;
    }
    if (value > (int64_t) max_value) {
        return max_value;
    }

    return (int32_t) value;
}
