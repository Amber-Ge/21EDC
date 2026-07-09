#include "mycode/TaskDebug/Inc/task_track_distance_test.h"

#include <stdbool.h>
#include <stdint.h>

#include "mycode/Common/Inc/pid.h"
#include "mycode/Hardware/Inc/encoder.h"
#include "mycode/Hardware/Inc/keys.h"
#include "mycode/Hardware/Inc/motor.h"
#include "mycode/Hardware/Inc/oled.h"
#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Hardware/Inc/track_sensor.h"

#define TRACK_DISTANCE_DISPLAY_MS      (200U)

#define TRACK_DISTANCE_BASE_SPEED      (15)
#define TRACK_DISTANCE_TARGET_MAX      (80)
#define TRACK_DISTANCE_KP              (30)
#define TRACK_DISTANCE_KP_SCALE        (1000)
#define TRACK_DISTANCE_CORRECTION_MAX  (50)

#define TRACK_DISTANCE_MOTOR_L         (0U)
#define TRACK_DISTANCE_MOTOR_R         (1U)
#define TRACK_DISTANCE_MOTOR_NUM       (2U)

static PID_Position_t g_track_distance_pid[TRACK_DISTANCE_MOTOR_NUM] = {
    {
        TRACK_DISTANCE_MOTOR_L,
        12000,
        1000,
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
        TRACK_DISTANCE_MOTOR_R,
        12000,
        1000,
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

static bool g_track_distance_running;
static uint32_t g_track_distance_display_tick;
static int32_t g_track_distance_left;
static int32_t g_track_distance_right;
static int32_t g_track_distance_target[TRACK_DISTANCE_MOTOR_NUM];

static void Task_TrackDistanceTest_Start(void);
static void Task_TrackDistanceTest_Stop(void);
static void Task_TrackDistanceTest_ClearDistance(void);
static void Task_TrackDistanceTest_ControlOnce(void);
static void Task_TrackDistanceTest_UpdateTarget(void);
static void Task_TrackDistanceTest_SpeedLoop(void);
static void Task_TrackDistanceTest_UpdateDistance(void);
static void Task_TrackDistanceTest_UpdateDisplay(void);
static void Task_TrackDistanceTest_WriteSigned5(char *buffer, int32_t value);
static void Task_TrackDistanceTest_WriteSigned6(char *buffer, int32_t value);
static int32_t Task_TrackDistanceTest_Limit(int32_t value, int32_t min_value, int32_t max_value);

void Task_TrackDistanceTest_Init(void)
{
    Keys_Init();
    TrackSensor_Init();
    Encoder_Init();
    Motor_Init();
    OLED_Init();

    PID_Position_Init(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_L]);
    PID_Position_Init(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_R]);

    g_track_distance_running = false;
    g_track_distance_display_tick = Systick_GetMs();
    g_track_distance_left = 0;
    g_track_distance_right = 0;
    g_track_distance_target[TRACK_DISTANCE_MOTOR_L] = 0;
    g_track_distance_target[TRACK_DISTANCE_MOTOR_R] = 0;

    Encoder_ClearAll();
    Motor_Stop();

    OLED_PrintLine(1U, "DIST TRACK STOP");
    OLED_PrintLine(2U, "K1 RUN K2 STOP");
    OLED_PrintLine(3U, "L+00000 R+00000");
    OLED_PrintLine(4U, "AVG+000000 K3CL");
}

void Task_TrackDistanceTest_Run(void)
{
    Keys_Run();

    if (Keys_GetPressEvent(KEYS_ID_1)) {
        Task_TrackDistanceTest_Start();
    }
    if (Keys_GetPressEvent(KEYS_ID_2)) {
        Task_TrackDistanceTest_Stop();
    }
    if (Keys_GetPressEvent(KEYS_ID_3)) {
        Task_TrackDistanceTest_ClearDistance();
    }

    if (Systick_Consume10msFlag()) {
        Task_TrackDistanceTest_UpdateDistance();

        if (g_track_distance_running) {
            Task_TrackDistanceTest_ControlOnce();
        }
    }

    if (Systick_IsPeriodElapsed(&g_track_distance_display_tick, TRACK_DISTANCE_DISPLAY_MS)) {
        Task_TrackDistanceTest_UpdateDisplay();
    }

    OLED_Task();
}

static void Task_TrackDistanceTest_Start(void)
{
    int32_t discard_left;
    int32_t discard_right;

    g_track_distance_running = true;
    PID_Position_Reset(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_L]);
    PID_Position_Reset(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_R]);
    Encoder_GetSpeed(&discard_left, &discard_right);
    OLED_PrintLine(1U, "DIST TRACK RUN ");
}

static void Task_TrackDistanceTest_Stop(void)
{
    int32_t discard_left;
    int32_t discard_right;

    g_track_distance_running = false;
    g_track_distance_target[TRACK_DISTANCE_MOTOR_L] = 0;
    g_track_distance_target[TRACK_DISTANCE_MOTOR_R] = 0;
    PID_Position_Reset(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_L]);
    PID_Position_Reset(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_R]);
    Encoder_GetSpeed(&discard_left, &discard_right);
    Motor_Stop();
    OLED_PrintLine(1U, "DIST TRACK STOP");
}

static void Task_TrackDistanceTest_ClearDistance(void)
{
    g_track_distance_left = 0;
    g_track_distance_right = 0;
    Encoder_ClearAll();
    Task_TrackDistanceTest_UpdateDisplay();
}

static void Task_TrackDistanceTest_ControlOnce(void)
{
    Task_TrackDistanceTest_UpdateTarget();
    Task_TrackDistanceTest_SpeedLoop();
}

static void Task_TrackDistanceTest_UpdateTarget(void)
{
    int16_t error = TrackSensor_GetError();
    int32_t correction;
    int32_t left_target;
    int32_t right_target;

    correction = ((int32_t) error * TRACK_DISTANCE_KP) / TRACK_DISTANCE_KP_SCALE;
    correction = Task_TrackDistanceTest_Limit(correction,
                                              -TRACK_DISTANCE_CORRECTION_MAX,
                                              TRACK_DISTANCE_CORRECTION_MAX);

    left_target = TRACK_DISTANCE_BASE_SPEED + correction;
    right_target = TRACK_DISTANCE_BASE_SPEED - correction;

    g_track_distance_target[TRACK_DISTANCE_MOTOR_L] =
        Task_TrackDistanceTest_Limit(left_target, 0, TRACK_DISTANCE_TARGET_MAX);
    g_track_distance_target[TRACK_DISTANCE_MOTOR_R] =
        Task_TrackDistanceTest_Limit(right_target, 0, TRACK_DISTANCE_TARGET_MAX);
}

static void Task_TrackDistanceTest_SpeedLoop(void)
{
    int32_t left_actual;
    int32_t right_actual;
    int32_t left_pwm;
    int32_t right_pwm;

    Encoder_GetSpeed(&left_actual, &right_actual);

    left_pwm = PID_Position_Calc(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_L],
                                 g_track_distance_target[TRACK_DISTANCE_MOTOR_L],
                                 left_actual);
    right_pwm = PID_Position_Calc(&g_track_distance_pid[TRACK_DISTANCE_MOTOR_R],
                                  g_track_distance_target[TRACK_DISTANCE_MOTOR_R],
                                  right_actual);

    Motor_Set((int16_t) left_pwm, (int16_t) right_pwm);
}

static void Task_TrackDistanceTest_UpdateDistance(void)
{
    Encoder_GetDistance(&g_track_distance_left, &g_track_distance_right);
}

static void Task_TrackDistanceTest_UpdateDisplay(void)
{
    int32_t average = (g_track_distance_left + g_track_distance_right) / 2;
    char line3[17] = "L+00000 R+00000";
    char line4[17] = "AVG+000000 K3CL";

    Task_TrackDistanceTest_WriteSigned5(&line3[1], g_track_distance_left);
    Task_TrackDistanceTest_WriteSigned5(&line3[9], g_track_distance_right);
    Task_TrackDistanceTest_WriteSigned6(&line4[3], average);

    OLED_PrintLine(2U, g_track_distance_running ? "K1 RUNNING K2ST" : "K1 RUN K2 STOP");
    OLED_PrintLine(3U, line3);
    OLED_PrintLine(4U, line4);
}

static void Task_TrackDistanceTest_WriteSigned5(char *buffer, int32_t value)
{
    uint32_t abs_value;

    if (value < 0) {
        buffer[0] = '-';
        abs_value = (uint32_t) (-value);
    } else {
        buffer[0] = '+';
        abs_value = (uint32_t) value;
    }

    if (abs_value > 99999U) {
        abs_value = 99999U;
    }

    buffer[1] = (char) ('0' + ((abs_value / 10000U) % 10U));
    buffer[2] = (char) ('0' + ((abs_value / 1000U) % 10U));
    buffer[3] = (char) ('0' + ((abs_value / 100U) % 10U));
    buffer[4] = (char) ('0' + ((abs_value / 10U) % 10U));
    buffer[5] = (char) ('0' + (abs_value % 10U));
}

static void Task_TrackDistanceTest_WriteSigned6(char *buffer, int32_t value)
{
    uint32_t abs_value;

    if (value < 0) {
        buffer[0] = '-';
        abs_value = (uint32_t) (-value);
    } else {
        buffer[0] = '+';
        abs_value = (uint32_t) value;
    }

    if (abs_value > 999999U) {
        abs_value = 999999U;
    }

    buffer[1] = (char) ('0' + ((abs_value / 100000U) % 10U));
    buffer[2] = (char) ('0' + ((abs_value / 10000U) % 10U));
    buffer[3] = (char) ('0' + ((abs_value / 1000U) % 10U));
    buffer[4] = (char) ('0' + ((abs_value / 100U) % 10U));
    buffer[5] = (char) ('0' + ((abs_value / 10U) % 10U));
    buffer[6] = (char) ('0' + (abs_value % 10U));
}

static int32_t Task_TrackDistanceTest_Limit(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}
