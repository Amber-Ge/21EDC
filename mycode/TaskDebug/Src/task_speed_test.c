#include "mycode/TaskDebug/Inc/task_speed_test.h"

#include <stdbool.h>
#include <stdint.h>

#include "mycode/Common/Inc/pid.h"
#include "mycode/Hardware/Inc/encoder.h"
#include "mycode/Hardware/Inc/motor.h"
#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Hardware/Inc/uart_pc.h"

#define SPEED_TEST_TARGET          (30)
#define SPEED_TEST_UART_PERIOD_MS  (30U)
#define SPEED_TEST_UART_BUF_SIZE   (64U)

#define SPEED_TEST_MOTOR_L         (0U)
#define SPEED_TEST_MOTOR_R         (1U)
#define SPEED_TEST_MOTOR_NUM       (2U)

static PID_Position_t g_speed_test_pid[SPEED_TEST_MOTOR_NUM] = {
    {
        SPEED_TEST_MOTOR_L,
        13000,
        3000,
        0,
        1000,
        -1000,
        1000,
        -20000,
        20000,
        0,
        0,
        0,
    },
    {
        SPEED_TEST_MOTOR_R,
        13000,
        3000,
        0,
        1000,
        -1000,
        1000,
        -20000,
        20000,
        0,
        0,
        0,
    },
};

static uint32_t g_speed_test_uart_tick;
static int32_t g_speed_test_target[SPEED_TEST_MOTOR_NUM];
static int32_t g_speed_test_actual[SPEED_TEST_MOTOR_NUM];

static void Task_SpeedTest_ControlOnce(void);
static void Task_SpeedTest_SendUart(void);
static uint16_t Task_SpeedTest_AppendString(char *buffer, uint16_t index, const char *string);
static uint16_t Task_SpeedTest_AppendInt(char *buffer, uint16_t index, int32_t value);
static int32_t Task_SpeedTest_LimitReverse(int32_t pwm, int32_t target);

void Task_SpeedTest_Init(void)
{
    Encoder_Init();
    Motor_Init();
    UART_PC_Init();

    PID_Position_Init(&g_speed_test_pid[SPEED_TEST_MOTOR_L]);
    PID_Position_Init(&g_speed_test_pid[SPEED_TEST_MOTOR_R]);

    g_speed_test_target[SPEED_TEST_MOTOR_L] = SPEED_TEST_TARGET;
    g_speed_test_target[SPEED_TEST_MOTOR_R] = SPEED_TEST_TARGET;
    g_speed_test_actual[SPEED_TEST_MOTOR_L] = 0;
    g_speed_test_actual[SPEED_TEST_MOTOR_R] = 0;
    g_speed_test_uart_tick = Systick_GetMs();

    Encoder_ClearAll();
    Motor_Stop();
}

void Task_SpeedTest_Run(void)
{
    if (Systick_Consume10msFlag()) {
        Task_SpeedTest_ControlOnce();
    }

    if (Systick_IsPeriodElapsed(&g_speed_test_uart_tick, SPEED_TEST_UART_PERIOD_MS)) {
        Task_SpeedTest_SendUart();
    }
}

void Task_SpeedTest_SetTarget(int32_t left_target, int32_t right_target)
{
    g_speed_test_target[SPEED_TEST_MOTOR_L] = left_target;
    g_speed_test_target[SPEED_TEST_MOTOR_R] = right_target;
    PID_Position_Reset(&g_speed_test_pid[SPEED_TEST_MOTOR_L]);
    PID_Position_Reset(&g_speed_test_pid[SPEED_TEST_MOTOR_R]);
    Encoder_ClearAll();
}

static void Task_SpeedTest_ControlOnce(void)
{
    int32_t left_pwm;
    int32_t right_pwm;

    Encoder_GetSpeed(&g_speed_test_actual[SPEED_TEST_MOTOR_L],
                     &g_speed_test_actual[SPEED_TEST_MOTOR_R]);

    left_pwm = PID_Position_Calc(&g_speed_test_pid[SPEED_TEST_MOTOR_L],
                                 g_speed_test_target[SPEED_TEST_MOTOR_L],
                                 g_speed_test_actual[SPEED_TEST_MOTOR_L]);
    right_pwm = PID_Position_Calc(&g_speed_test_pid[SPEED_TEST_MOTOR_R],
                                  g_speed_test_target[SPEED_TEST_MOTOR_R],
                                  g_speed_test_actual[SPEED_TEST_MOTOR_R]);

    left_pwm = Task_SpeedTest_LimitReverse(left_pwm, g_speed_test_target[SPEED_TEST_MOTOR_L]);
    right_pwm = Task_SpeedTest_LimitReverse(right_pwm, g_speed_test_target[SPEED_TEST_MOTOR_R]);

    Motor_Set((int16_t) left_pwm, (int16_t) right_pwm);
}

static void Task_SpeedTest_SendUart(void)
{
    char buffer[SPEED_TEST_UART_BUF_SIZE];
    uint16_t index = 0U;

    index = Task_SpeedTest_AppendString(buffer, index, "samples:");
    index = Task_SpeedTest_AppendInt(buffer, index, g_speed_test_target[SPEED_TEST_MOTOR_L]);
    buffer[index++] = ',';
    index = Task_SpeedTest_AppendInt(buffer, index, g_speed_test_target[SPEED_TEST_MOTOR_R]);
    buffer[index++] = ',';
    index = Task_SpeedTest_AppendInt(buffer, index, g_speed_test_actual[SPEED_TEST_MOTOR_L]);
    buffer[index++] = ',';
    index = Task_SpeedTest_AppendInt(buffer, index, g_speed_test_actual[SPEED_TEST_MOTOR_R]);
    buffer[index++] = '\r';
    buffer[index++] = '\n';
    buffer[index] = '\0';

    UART_PC_SendStringBlocking(buffer);
}

static uint16_t Task_SpeedTest_AppendString(char *buffer, uint16_t index, const char *string)
{
    while (*string != '\0') {
        buffer[index++] = *string;
        string++;
    }

    return index;
}

static uint16_t Task_SpeedTest_AppendInt(char *buffer, uint16_t index, int32_t value)
{
    char temp[11];
    uint8_t count = 0U;
    uint32_t abs_value;

    if (value < 0) {
        buffer[index++] = '-';
        abs_value = (uint32_t) (-value);
    } else {
        abs_value = (uint32_t) value;
    }

    do {
        temp[count++] = (char) ('0' + (abs_value % 10U));
        abs_value /= 10U;
    } while (abs_value != 0U);

    while (count > 0U) {
        count--;
        buffer[index++] = temp[count];
    }

    return index;
}

static int32_t Task_SpeedTest_LimitReverse(int32_t pwm, int32_t target)
{
    if ((target > 0) && (pwm < 0)) {
        return 0;
    }
    if ((target < 0) && (pwm > 0)) {
        return 0;
    }

    return pwm;
}
