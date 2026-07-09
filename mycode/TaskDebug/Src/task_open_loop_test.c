#include "mycode/TaskDebug/Inc/task_open_loop_test.h"

#include <stdint.h>

#include "mycode/Hardware/Inc/encoder.h"
#include "mycode/Hardware/Inc/motor.h"
#include "mycode/Hardware/Inc/oled.h"
#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Hardware/Inc/uart_pc.h"

#define OPEN_LOOP_TEST_PERIOD_MS       (10U)
#define OPEN_LOOP_TEST_DISPLAY_MS      (100U)
#define OPEN_LOOP_TEST_UART_PERIOD_MS  (50U)
#define OPEN_LOOP_TEST_TARGET          (60)
#define OPEN_LOOP_TEST_UART_BUF_SIZE   (64U)

#define OPEN_LOOP_TEST_MOTOR_L         (0U)
#define OPEN_LOOP_TEST_MOTOR_R         (1U)
#define OPEN_LOOP_TEST_MOTOR_NUM       (2U)

static uint32_t g_open_loop_control_tick;
static uint32_t g_open_loop_display_tick;
static uint32_t g_open_loop_uart_tick;
static int32_t g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_NUM];
static int32_t g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_NUM];

static void Task_OpenLoopTest_ControlOnce(void);
static void Task_OpenLoopTest_UpdateDistance(void);
static void Task_OpenLoopTest_UpdateDisplay(void);
static void Task_OpenLoopTest_SendUart(void);
static uint16_t Task_OpenLoopTest_AppendString(char *buffer, uint16_t index, const char *string);
static uint16_t Task_OpenLoopTest_AppendInt(char *buffer, uint16_t index, int32_t value);

void Task_OpenLoopTest_Init(void)
{
    Encoder_Init();
    Motor_Init();
    OLED_Init();
    UART_PC_Init();

    g_open_loop_control_tick = Systick_GetMs();
    g_open_loop_display_tick = g_open_loop_control_tick;
    g_open_loop_uart_tick = g_open_loop_control_tick;
    g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_L] = 0;
    g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_R] = 0;
    g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_L] = 0;
    g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_R] = 0;

    Encoder_ClearAll();
    Motor_Set(OPEN_LOOP_TEST_TARGET, OPEN_LOOP_TEST_TARGET);

    OLED_PrintLine(1U, "OPEN LOOP");
    OLED_PrintLine(2U, "AUTO RUN");
    OLED_PrintLine(3U, "VL:     VR:");
    OLED_PrintLine(4U, "DL:     DR:");
}

void Task_OpenLoopTest_Run(void)
{
    OLED_Task();

    if (Systick_IsPeriodElapsed(&g_open_loop_control_tick, OPEN_LOOP_TEST_PERIOD_MS)) {
        Task_OpenLoopTest_UpdateDistance();
        Task_OpenLoopTest_ControlOnce();
    }

    if (Systick_IsPeriodElapsed(&g_open_loop_display_tick, OPEN_LOOP_TEST_DISPLAY_MS)) {
        Task_OpenLoopTest_UpdateDisplay();
    }

    if (Systick_IsPeriodElapsed(&g_open_loop_uart_tick, OPEN_LOOP_TEST_UART_PERIOD_MS)) {
        Task_OpenLoopTest_SendUart();
    }
}

static void Task_OpenLoopTest_ControlOnce(void)
{
    Encoder_GetSpeed(&g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_L],
                     &g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_R]);
    Motor_Set(OPEN_LOOP_TEST_TARGET, OPEN_LOOP_TEST_TARGET);
}

static void Task_OpenLoopTest_UpdateDistance(void)
{
    Encoder_GetDistance(&g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_L],
                        &g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_R]);
}

static void Task_OpenLoopTest_UpdateDisplay(void)
{
    OLED_ShowString(3U, 1U, "VL:");
    OLED_ShowSignedNum(3U, 4U, g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_L], 4U);
    OLED_ShowString(3U, 9U, "VR:");
    OLED_ShowSignedNum(3U, 12U, g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_R], 4U);
    OLED_ShowString(4U, 1U, "DL:");
    OLED_ShowSignedNum(4U, 4U, g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_L], 4U);
    OLED_ShowString(4U, 9U, "DR:");
    OLED_ShowSignedNum(4U, 12U, g_open_loop_distance[OPEN_LOOP_TEST_MOTOR_R], 4U);
}

static void Task_OpenLoopTest_SendUart(void)
{
    char buffer[OPEN_LOOP_TEST_UART_BUF_SIZE];
    uint16_t index = 0U;

    index = Task_OpenLoopTest_AppendString(buffer, index, "samples:");
    index = Task_OpenLoopTest_AppendInt(buffer, index, OPEN_LOOP_TEST_TARGET);
    buffer[index++] = ',';
    index = Task_OpenLoopTest_AppendInt(buffer, index, OPEN_LOOP_TEST_TARGET);
    buffer[index++] = ',';
    index = Task_OpenLoopTest_AppendInt(buffer, index, g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_L]);
    buffer[index++] = ',';
    index = Task_OpenLoopTest_AppendInt(buffer, index, g_open_loop_actual[OPEN_LOOP_TEST_MOTOR_R]);
    buffer[index++] = '\r';
    buffer[index++] = '\n';
    buffer[index] = '\0';

    UART_PC_SendStringBlocking(buffer);
}

static uint16_t Task_OpenLoopTest_AppendString(char *buffer, uint16_t index, const char *string)
{
    while (*string != '\0') {
        buffer[index++] = *string;
        string++;
    }

    return index;
}

static uint16_t Task_OpenLoopTest_AppendInt(char *buffer, uint16_t index, int32_t value)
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
