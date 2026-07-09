#include "mycode/TaskDebug/Inc/task_track.h"

#include <stdint.h>

#include "mycode/Common/Inc/pid.h"
#include "mycode/Hardware/Inc/encoder.h"
#include "mycode/Hardware/Inc/motor.h"
#include "mycode/Hardware/Inc/oled.h"
#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Hardware/Inc/track_sensor.h"

#define TRACK_BASE_SPEED       (25)
#define TRACK_TARGET_SPEED_MAX (80)

#define TRACK_KP               (30)
#define TRACK_KP_SCALE         (1000)
#define TRACK_CORRECTION_MAX   (50)

#define TRACK_MOTOR_L          (0U)
#define TRACK_MOTOR_R          (1U)
#define TRACK_MOTOR_NUM        (2U)

static PID_Position_t g_track_speed_pid[TRACK_MOTOR_NUM] = {
    {
        TRACK_MOTOR_L,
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
        TRACK_MOTOR_R,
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

static int32_t g_track_target[TRACK_MOTOR_NUM];

static void Task_Track_ControlOnce(void);
static void Task_Track_UpdateTarget(void);
static void Task_Track_SpeedLoop(void);
static int32_t Task_Track_Limit(int32_t value, int32_t min_value, int32_t max_value);

void Task_Track_Init(void)
{
    TrackSensor_Init();
    Encoder_Init();
    Motor_Init();
    OLED_Init();

    PID_Position_Init(&g_track_speed_pid[TRACK_MOTOR_L]);
    PID_Position_Init(&g_track_speed_pid[TRACK_MOTOR_R]);

    g_track_target[TRACK_MOTOR_L] = TRACK_BASE_SPEED;
    g_track_target[TRACK_MOTOR_R] = TRACK_BASE_SPEED;

    Encoder_ClearAll();
    Motor_Stop();

    OLED_PrintLine(1U, "TRACK AUTO");
    OLED_PrintLine(2U, "BASIC REV");
}

void Task_Track_Run(void)
{
    if (Systick_Consume10msFlag()) {
        Task_Track_ControlOnce();
    }

    OLED_Task();
}

static void Task_Track_ControlOnce(void)
{
    Task_Track_UpdateTarget();
    Task_Track_SpeedLoop();
}

static void Task_Track_UpdateTarget(void)
{
    int16_t error = TrackSensor_GetError();
    int32_t correction;
    int32_t left_target;
    int32_t right_target;

    correction = ((int32_t) error * TRACK_KP) / TRACK_KP_SCALE;
    correction = Task_Track_Limit(correction, -TRACK_CORRECTION_MAX, TRACK_CORRECTION_MAX);

    left_target = TRACK_BASE_SPEED + correction;
    right_target = TRACK_BASE_SPEED - correction;

    g_track_target[TRACK_MOTOR_L] = Task_Track_Limit(left_target, 0, TRACK_TARGET_SPEED_MAX);
    g_track_target[TRACK_MOTOR_R] = Task_Track_Limit(right_target, 0, TRACK_TARGET_SPEED_MAX);
}

static void Task_Track_SpeedLoop(void)
{
    int32_t left_actual;
    int32_t right_actual;
    int32_t left_pwm;
    int32_t right_pwm;

    Encoder_GetSpeed(&left_actual, &right_actual);

    left_pwm = PID_Position_Calc(&g_track_speed_pid[TRACK_MOTOR_L],
                                 g_track_target[TRACK_MOTOR_L],
                                 left_actual);
    right_pwm = PID_Position_Calc(&g_track_speed_pid[TRACK_MOTOR_R],
                                  g_track_target[TRACK_MOTOR_R],
                                  right_actual);

    Motor_Set((int16_t) left_pwm, (int16_t) right_pwm);
}

static int32_t Task_Track_Limit(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}
