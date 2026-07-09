#include "mycode/Task/Inc/task_basic.h"

#include <stdbool.h>
#include <stdint.h>

#include "ti_msp_dl_config.h"

#include "mycode/Common/Inc/pid.h"
#include "mycode/Hardware/Inc/encoder.h"
#include "mycode/Hardware/Inc/keys.h"
#include "mycode/Hardware/Inc/motor.h"
#include "mycode/Hardware/Inc/oled.h"
#include "mycode/Hardware/Inc/systick.h"
#include "mycode/Hardware/Inc/track_sensor.h"
#include "mycode/Hardware/Inc/uart_k230.h"

#define BASIC_TURN_MAX_MS        (3000U)
#define BASIC_TURN_HOLD_MS       (960U)
#define BASIC_HALF_TURN_HOLD_MS  (960U)
#define BASIC_MARK_CORNER_DELAY_MS  (150U)
#define BASIC_INFRARED_ACTION_DELAY_MS  (500U)
#define BASIC_UTURN_MS           (950U)
#define BASIC_UTURN_LEAVE_HOLD_MS  (630U)
#define BASIC_TURN_EXIT_CONFIRM_COUNT  (3U)
#define BASIC_TURN_CENTER_CONFIRM_COUNT  (3U)
#define BASIC_CORNER_FULL_BLACK_COUNT  (7U)

#define BASIC_BASE_SPEED         (25)
#define BASIC_MARK_SPEED         (10)
#define BASIC_TURN_SPEED         (13)
#define BASIC_UTURN_SPEED        (13)
#define BASIC_TARGET_SPEED_MAX   (80)

#define BASIC_TRACK_KP           (23)
#define BASIC_TRACK_KP_SCALE     (1000)
#define BASIC_CORRECTION_MAX     (50)

#define BASIC_MOTOR_L            (0U)
#define BASIC_MOTOR_R            (1U)
#define BASIC_MOTOR_NUM          (2U)

#define BASIC_CENTER_MASK        (TRACK_SENSOR_BIT_L4 | TRACK_SENSOR_BIT_R4)
#define BASIC_TURN_EXIT_MASK     (TRACK_SENSOR_BIT_L2 | TRACK_SENSOR_BIT_R2)
#define BASIC_LEFT_HALF_MASK     (TRACK_SENSOR_BIT_L1 | TRACK_SENSOR_BIT_L2 | \
                                  TRACK_SENSOR_BIT_L3 | TRACK_SENSOR_BIT_L4)
#define BASIC_RIGHT_HALF_MASK    (TRACK_SENSOR_BIT_R4 | TRACK_SENSOR_BIT_R3 | \
                                  TRACK_SENSOR_BIT_R2 | TRACK_SENSOR_BIT_R1)
#define BASIC_ALL_SENSOR_MASK    (TRACK_SENSOR_BIT_L1 | TRACK_SENSOR_BIT_L2 | \
                                  TRACK_SENSOR_BIT_L3 | TRACK_SENSOR_BIT_L4 | \
                                  TRACK_SENSOR_BIT_R4 | TRACK_SENSOR_BIT_R3 | \
                                  TRACK_SENSOR_BIT_R2 | TRACK_SENSOR_BIT_R1)

typedef enum {
    BASIC_STATE_WAIT_START = 0,
    BASIC_STATE_TRACK,
    BASIC_STATE_AFTER_MARK,
    BASIC_STATE_TURN,
    BASIC_STATE_WAIT_UTURN,
    BASIC_STATE_UTURN
} Basic_State_t;

static PID_Position_t g_basic_speed_pid[BASIC_MOTOR_NUM] = {
    {
        BASIC_MOTOR_L,
        12000,
        900,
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
        BASIC_MOTOR_R,
        12000,
        900,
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

static Basic_State_t g_basic_state;
static UART_K230_Dir_t g_basic_turn_dir;
static UART_K230_Dir_t g_basic_last_turn_dir;
static bool g_basic_turn_left_center;
static bool g_basic_after_uturn;
static bool g_basic_on_middle_line;
static bool g_basic_middle_line_slow;
static bool g_basic_turn_from_half_corner;
static bool g_basic_half_turn_k230_ok;
static uint8_t g_basic_turn_center_count;
static uint8_t g_basic_corner_black_count;
static uint8_t g_basic_before_uturn_turn_count;
static uint8_t g_basic_after_uturn_turn_count;
static uint32_t g_basic_state_tick;
static uint32_t g_basic_turn_leave_tick;
static bool g_basic_infrared_stable_active;
static bool g_basic_infrared_last_raw_active;
static bool g_basic_infrared_start_pending;
static bool g_basic_infrared_uturn_pending;
static uint32_t g_basic_infrared_change_tick;
static uint32_t g_basic_infrared_start_tick;
static uint32_t g_basic_infrared_uturn_tick;
static int32_t g_basic_target[BASIC_MOTOR_NUM];

static void Task_Basic_Start(void);
static void Task_Basic_StartUturn(void);
static void Task_Basic_Stop(void);
static void Task_Basic_ControlOnce(void);
static void Task_Basic_UpdateState(const UART_K230_Data_t *k230_data, bool has_k230);
static void Task_Basic_UpdateTrackTarget(void);
static void Task_Basic_UpdateTurnTarget(void);
static void Task_Basic_UpdateUturnTarget(void);
static void Task_Basic_SpeedLoop(void);
static void Task_Basic_ClearK230Pending(void);
static void Task_Basic_ResetRouteState(void);
static void Task_Basic_PrepareTurnFromCorner(void);
static void Task_Basic_FinishTurn(void);
static UART_K230_Dir_t Task_Basic_GetReverseDir(UART_K230_Dir_t dir);
static bool Task_Basic_ShouldStop(UART_K230_Data_t *k230_data, bool *has_k230, bool *dash_stop);
static bool Task_Basic_CenterLineDetected(void);
static bool Task_Basic_AllSensorsDetected(void);
static bool Task_Basic_HalfCornerDetected(void);
static void Task_Basic_InfraredInit(void);
static void Task_Basic_InfraredRun(void);
static bool Task_Basic_InfraredReadRawActive(void);
static bool Task_Basic_InfraredGetStartEvent(void);
static bool Task_Basic_InfraredGetUturnEvent(void);
static void Task_Basic_LedInit(void);
static void Task_Basic_SetRedLed(bool on);
static void Task_Basic_SetGreenLed(bool on);
static uint8_t Task_Basic_CountBits(uint8_t value);
static int32_t Task_Basic_Limit(int32_t value, int32_t min_value, int32_t max_value);

/**
 * @brief 初始化基础任务。
 */
void Task_Basic_Init(void)
{
    Keys_Init();
    TrackSensor_Init();
    Encoder_Init();
    Motor_Init();
    UART_K230_Init();
    Task_Basic_InfraredInit();
    Task_Basic_LedInit();

    PID_Position_Init(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Init(&g_basic_speed_pid[BASIC_MOTOR_R]);

    g_basic_state = BASIC_STATE_WAIT_START;
    g_basic_turn_dir = UART_K230_DIR_NONE;
    g_basic_last_turn_dir = UART_K230_DIR_NONE;
    g_basic_turn_left_center = false;
    g_basic_turn_center_count = 0U;
    g_basic_corner_black_count = 0U;
    g_basic_target[BASIC_MOTOR_L] = 0;
    g_basic_target[BASIC_MOTOR_R] = 0;
    g_basic_state_tick = Systick_GetMs();
    g_basic_turn_leave_tick = g_basic_state_tick;
    Task_Basic_ResetRouteState();

    Encoder_ClearAll();
    Motor_Stop();

    OLED_Init();
    OLED_PrintLine(1U, "WAIT K1");
    OLED_PrintLine(2U, "K230 READY");
}

/**
 * @brief 基础任务轮询函数。
 */
void Task_Basic_Run(void)
{
    if (Systick_Consume10msFlag()) {
        Task_Basic_ControlOnce();
    }

    Keys_Run();
    Task_Basic_InfraredRun();
    if (Keys_GetPressEvent(KEYS_ID_1) || Task_Basic_InfraredGetStartEvent()) {
        Task_Basic_Start();
    }
    if (Keys_GetPressEvent(KEYS_ID_2) || Task_Basic_InfraredGetUturnEvent()) {
        Task_Basic_SetRedLed(false);
        Task_Basic_StartUturn();
    }

    OLED_Task();
}

static void Task_Basic_Start(void)
{
    if (g_basic_state != BASIC_STATE_WAIT_START) {
        return;
    }

    Encoder_ClearAll();
    Task_Basic_ClearK230Pending();
    Task_Basic_SetRedLed(false);
    Task_Basic_SetGreenLed(false);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
    g_basic_turn_dir = UART_K230_DIR_NONE;
    g_basic_last_turn_dir = UART_K230_DIR_NONE;
    g_basic_turn_left_center = false;
    g_basic_turn_center_count = 0U;
    Task_Basic_ResetRouteState();
    g_basic_state = BASIC_STATE_TRACK;
    g_basic_state_tick = Systick_GetMs();
    g_basic_turn_leave_tick = g_basic_state_tick;

    OLED_PrintLine(1U, "TRACK");
}

static void Task_Basic_StartUturn(void)
{
    if (g_basic_state != BASIC_STATE_WAIT_UTURN) {
        return;
    }

    g_basic_state = BASIC_STATE_UTURN;
    g_basic_turn_dir = Task_Basic_GetReverseDir(g_basic_last_turn_dir);
    g_basic_turn_left_center = false;
    g_basic_turn_center_count = 0U;
    g_basic_state_tick = Systick_GetMs();
    g_basic_turn_leave_tick = g_basic_state_tick;
    Encoder_ClearAll();
    Task_Basic_ClearK230Pending();
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
    OLED_PrintLine(1U, "UTURN");
}

static void Task_Basic_Stop(void)
{
    g_basic_target[BASIC_MOTOR_L] = 0;
    g_basic_target[BASIC_MOTOR_R] = 0;
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
    Motor_Stop();
}

static void Task_Basic_ControlOnce(void)
{
    UART_K230_Data_t k230;
    bool has_k230 = false;
    bool dash_stop = false;

    if ((g_basic_state == BASIC_STATE_WAIT_START) || (g_basic_state == BASIC_STATE_WAIT_UTURN)) {
        Task_Basic_Stop();
        return;
    }

    if ((g_basic_state != BASIC_STATE_UTURN) && Task_Basic_ShouldStop(&k230, &has_k230, &dash_stop)) {
        if (!g_basic_after_uturn && (g_basic_last_turn_dir != UART_K230_DIR_NONE)) {
            g_basic_state = BASIC_STATE_WAIT_UTURN;
            g_basic_turn_dir = UART_K230_DIR_NONE;
            g_basic_turn_left_center = false;
            g_basic_turn_center_count = 0U;
            g_basic_state_tick = Systick_GetMs();
            Task_Basic_ClearK230Pending();
            Task_Basic_Stop();
            Task_Basic_SetRedLed(true);
            Task_Basic_SetGreenLed(false);
            OLED_PrintLine(1U, "WAIT K2");
            OLED_PrintLine(2U, "UTURN");
            return;
        } else {
            g_basic_state = BASIC_STATE_WAIT_START;
            g_basic_turn_dir = UART_K230_DIR_NONE;
            g_basic_turn_left_center = false;
            g_basic_turn_center_count = 0U;
            Task_Basic_ClearK230Pending();
            Task_Basic_Stop();
            Task_Basic_SetRedLed(false);
            if (g_basic_after_uturn) {
                Task_Basic_SetGreenLed(true);
            }
            OLED_PrintLine(1U, "STOP");
            OLED_PrintLine(2U, dash_stop ? "DASH END" : "LINE END");
            return;
        }
    } else {
        if (g_basic_state == BASIC_STATE_UTURN) {
            has_k230 = UART_K230_Read(&k230);
        }
        Task_Basic_UpdateState(&k230, has_k230);
    }

    if (g_basic_state == BASIC_STATE_UTURN) {
        Task_Basic_UpdateUturnTarget();
    } else if (g_basic_state == BASIC_STATE_TURN) {
        Task_Basic_UpdateTurnTarget();
    } else {
        Task_Basic_UpdateTrackTarget();
    }

    Task_Basic_SpeedLoop();
}

static void Task_Basic_UpdateState(const UART_K230_Data_t *k230_data, bool has_k230)
{
    uint32_t now = Systick_GetMs();

    if (g_basic_state == BASIC_STATE_UTURN) {
        bool center_detected = Task_Basic_CenterLineDetected();
        bool leave_hold_done;
        bool uturn_hold_done = ((uint32_t) (now - g_basic_state_tick) >= BASIC_UTURN_MS);

        if (!center_detected) {
            if (!g_basic_turn_left_center) {
                g_basic_turn_leave_tick = now;
                g_basic_turn_left_center = true;
            }
            g_basic_turn_center_count = 0U;
        }

        leave_hold_done = g_basic_turn_left_center &&
                          ((uint32_t) (now - g_basic_turn_leave_tick) >= BASIC_UTURN_LEAVE_HOLD_MS);

        if (center_detected && leave_hold_done && uturn_hold_done &&
            (g_basic_turn_center_count < BASIC_TURN_CENTER_CONFIRM_COUNT)) {
            g_basic_turn_center_count++;
        } else if (!leave_hold_done || !uturn_hold_done || !center_detected) {
            g_basic_turn_center_count = 0U;
        }

        if (g_basic_turn_center_count >= BASIC_TURN_CENTER_CONFIRM_COUNT) {
            g_basic_state = BASIC_STATE_TRACK;
            g_basic_turn_dir = UART_K230_DIR_NONE;
            g_basic_turn_left_center = false;
            g_basic_turn_center_count = 0U;
            g_basic_after_uturn = true;
            g_basic_on_middle_line = false;
            g_basic_after_uturn_turn_count = 0U;
            g_basic_state_tick = now;
            Task_Basic_ClearK230Pending();
            PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
            PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
            OLED_PrintLine(1U, "TRACK");
        }

        return;
    }

    bool target_frame = ((g_basic_state == BASIC_STATE_TRACK) && has_k230 && (k230_data != 0) &&
                        k230_data->target_found &&
                        (k230_data->dir != UART_K230_DIR_NONE) &&
                        (k230_data->dir != UART_K230_DIR_DASH) &&
                        (k230_data->dir != UART_K230_DIR_STOP) &&
                        (k230_data->dir != UART_K230_DIR_RETURN_ALIGN_OK));

    if (target_frame) {
        g_basic_turn_dir = k230_data->dir;
        g_basic_state = BASIC_STATE_AFTER_MARK;
        g_basic_state_tick = now;
        g_basic_corner_black_count = 0U;
        g_basic_half_turn_k230_ok = false;
        g_basic_on_middle_line = false;
        OLED_PrintLine(1U, "MARK FOUND");
    }

    if (g_basic_state == BASIC_STATE_AFTER_MARK) {
        bool corner_delay_done = ((uint32_t) (now - g_basic_state_tick) >= BASIC_MARK_CORNER_DELAY_MS);
        bool full_black_detected;
        bool half_corner_detected = false;
        bool corner_detected;

        if (has_k230 && (k230_data != 0) &&
            (k230_data->dir == UART_K230_DIR_RETURN_ALIGN_OK)) {
            g_basic_half_turn_k230_ok = true;
        }

        if (!corner_delay_done) {
            g_basic_corner_black_count = 0U;
            return;
        }

        full_black_detected = Task_Basic_AllSensorsDetected();
        if (g_basic_after_uturn && !g_basic_on_middle_line) {
            bool need_half_k230_ok = (g_basic_after_uturn_turn_count == 0U);
            half_corner_detected = Task_Basic_HalfCornerDetected();
            corner_detected = (full_black_detected ||
                               (half_corner_detected &&
                                (!need_half_k230_ok || g_basic_half_turn_k230_ok)));
        } else {
            corner_detected = full_black_detected;
        }

        if (corner_detected) {
            if (g_basic_corner_black_count < BASIC_TURN_EXIT_CONFIRM_COUNT) {
                g_basic_corner_black_count++;
            }
        } else {
            g_basic_corner_black_count = 0U;
        }

        if (g_basic_corner_black_count >= BASIC_TURN_EXIT_CONFIRM_COUNT) {
            bool need_half_k230_ok = (g_basic_after_uturn &&
                                      !g_basic_on_middle_line &&
                                      (g_basic_after_uturn_turn_count == 0U));
            g_basic_turn_from_half_corner = (half_corner_detected &&
                                             (!need_half_k230_ok || g_basic_half_turn_k230_ok) &&
                                             !full_black_detected);
            Task_Basic_PrepareTurnFromCorner();
        }
    }

    if (g_basic_state == BASIC_STATE_TURN) {
        uint8_t sensor_state = TrackSensor_Read();
        bool all_detected = ((sensor_state & BASIC_ALL_SENSOR_MASK) == BASIC_ALL_SENSOR_MASK);
        bool any_detected = ((sensor_state & BASIC_ALL_SENSOR_MASK) != 0U);
        uint8_t turn_exit_mask = g_basic_turn_from_half_corner ? BASIC_CENTER_MASK : BASIC_TURN_EXIT_MASK;
        bool exit_line_detected = ((sensor_state & turn_exit_mask) != 0U);
        uint32_t turn_hold_ms = g_basic_turn_from_half_corner ? BASIC_HALF_TURN_HOLD_MS : BASIC_TURN_HOLD_MS;
        bool hold_done = ((uint32_t) (now - g_basic_state_tick) >= turn_hold_ms);

        if (hold_done && !all_detected && any_detected && exit_line_detected &&
            (g_basic_turn_center_count < BASIC_TURN_EXIT_CONFIRM_COUNT)) {
            g_basic_turn_center_count++;
        } else if (!hold_done || all_detected || !any_detected || !exit_line_detected) {
            g_basic_turn_center_count = 0U;
        }

        if (((uint32_t) (now - g_basic_state_tick) >= BASIC_TURN_MAX_MS) ||
            (g_basic_turn_center_count >= BASIC_TURN_EXIT_CONFIRM_COUNT)) {
            Task_Basic_FinishTurn();
        }
    }
}

static void Task_Basic_UpdateTrackTarget(void)
{
    int16_t error = TrackSensor_GetError();
    int32_t base_speed;
    int32_t correction;
    int32_t left_target;
    int32_t right_target;

    if ((g_basic_state == BASIC_STATE_TRACK) &&
        g_basic_on_middle_line &&
        !g_basic_middle_line_slow) {
        base_speed = BASIC_BASE_SPEED;
    } else {
        base_speed = BASIC_MARK_SPEED;
    }

    correction = ((int32_t) error * BASIC_TRACK_KP) / BASIC_TRACK_KP_SCALE;
    correction = Task_Basic_Limit(correction, -BASIC_CORRECTION_MAX, BASIC_CORRECTION_MAX);

    left_target = base_speed + correction;
    right_target = base_speed - correction;

    g_basic_target[BASIC_MOTOR_L] = Task_Basic_Limit(left_target, 0, BASIC_TARGET_SPEED_MAX);
    g_basic_target[BASIC_MOTOR_R] = Task_Basic_Limit(right_target, 0, BASIC_TARGET_SPEED_MAX);
}

static void Task_Basic_UpdateTurnTarget(void)
{
    int32_t turn_speed = BASIC_TURN_SPEED;

    if (g_basic_turn_dir == UART_K230_DIR_LEFT) {
        g_basic_target[BASIC_MOTOR_L] = turn_speed;
        g_basic_target[BASIC_MOTOR_R] = 0;
    } else if (g_basic_turn_dir == UART_K230_DIR_RIGHT) {
        g_basic_target[BASIC_MOTOR_L] = 0;
        g_basic_target[BASIC_MOTOR_R] = turn_speed;
    } else {
        g_basic_target[BASIC_MOTOR_L] = BASIC_BASE_SPEED;
        g_basic_target[BASIC_MOTOR_R] = BASIC_BASE_SPEED;
    }
}

static void Task_Basic_UpdateUturnTarget(void)
{
    if (g_basic_turn_dir == UART_K230_DIR_LEFT) {
        g_basic_target[BASIC_MOTOR_L] = BASIC_UTURN_SPEED;
        g_basic_target[BASIC_MOTOR_R] = -BASIC_UTURN_SPEED;
    } else if (g_basic_turn_dir == UART_K230_DIR_RIGHT) {
        g_basic_target[BASIC_MOTOR_L] = -BASIC_UTURN_SPEED;
        g_basic_target[BASIC_MOTOR_R] = BASIC_UTURN_SPEED;
    } else {
        g_basic_target[BASIC_MOTOR_L] = -BASIC_UTURN_SPEED;
        g_basic_target[BASIC_MOTOR_R] = BASIC_UTURN_SPEED;
    }
}

static void Task_Basic_SpeedLoop(void)
{
    int32_t left_actual;
    int32_t right_actual;
    int32_t left_pwm;
    int32_t right_pwm;

    Encoder_GetSpeed(&left_actual, &right_actual);

    left_pwm = PID_Position_Calc(&g_basic_speed_pid[BASIC_MOTOR_L],
                                 g_basic_target[BASIC_MOTOR_L],
                                 left_actual);
    right_pwm = PID_Position_Calc(&g_basic_speed_pid[BASIC_MOTOR_R],
                                  g_basic_target[BASIC_MOTOR_R],
                                  right_actual);

    Motor_Set((int16_t) left_pwm, (int16_t) right_pwm);
}

static void Task_Basic_ClearK230Pending(void)
{
    UART_K230_Data_t discard;

    while (UART_K230_Read(&discard)) {
    }
}

static void Task_Basic_ResetRouteState(void)
{
    g_basic_after_uturn = false;
    g_basic_on_middle_line = true;
    g_basic_middle_line_slow = false;
    g_basic_turn_from_half_corner = false;
    g_basic_half_turn_k230_ok = false;
    g_basic_corner_black_count = 0U;
    g_basic_before_uturn_turn_count = 0U;
    g_basic_after_uturn_turn_count = 0U;
}

static void Task_Basic_PrepareTurnFromCorner(void)
{
    uint32_t now = Systick_GetMs();

    g_basic_state = BASIC_STATE_TURN;
    g_basic_state_tick = now;
    g_basic_turn_left_center = false;
    g_basic_turn_center_count = 0U;
    g_basic_corner_black_count = 0U;

    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
    OLED_PrintLine(1U, "TURN");
}

static void Task_Basic_FinishTurn(void)
{
    uint32_t now = Systick_GetMs();

    g_basic_last_turn_dir = g_basic_turn_dir;
    g_basic_state = BASIC_STATE_TRACK;
    g_basic_turn_dir = UART_K230_DIR_NONE;
    g_basic_turn_left_center = false;
    g_basic_turn_from_half_corner = false;
    g_basic_half_turn_k230_ok = false;
    g_basic_turn_center_count = 0U;
    g_basic_state_tick = now;

    if (!g_basic_after_uturn) {
        if (g_basic_before_uturn_turn_count < 255U) {
            g_basic_before_uturn_turn_count++;
        }
    } else if (!g_basic_on_middle_line) {
        if (g_basic_after_uturn_turn_count < 255U) {
            g_basic_after_uturn_turn_count++;
        }
        if (g_basic_after_uturn_turn_count >= g_basic_before_uturn_turn_count) {
            g_basic_on_middle_line = true;
            g_basic_middle_line_slow = false;
        }
    }

    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_L]);
    PID_Position_Reset(&g_basic_speed_pid[BASIC_MOTOR_R]);
    OLED_PrintLine(1U, "TRACK");
}

static UART_K230_Dir_t Task_Basic_GetReverseDir(UART_K230_Dir_t dir)
{
    if (dir == UART_K230_DIR_LEFT) {
        return UART_K230_DIR_RIGHT;
    }
    if (dir == UART_K230_DIR_RIGHT) {
        return UART_K230_DIR_LEFT;
    }

    return UART_K230_DIR_NONE;
}

static bool Task_Basic_ShouldStop(UART_K230_Data_t *k230_data, bool *has_k230, bool *dash_stop)
{
    if (has_k230 != 0) {
        *has_k230 = false;
    }
    if (dash_stop != 0) {
        *dash_stop = false;
    }

    if ((k230_data != 0) && UART_K230_Read(k230_data)) {
        if (has_k230 != 0) {
            *has_k230 = true;
        }
        if (k230_data->dir == UART_K230_DIR_DASH) {
            if (g_basic_on_middle_line) {
                g_basic_middle_line_slow = true;
            }
        }
        if (k230_data->dir == UART_K230_DIR_STOP) {
            if (dash_stop != 0) {
                *dash_stop = true;
            }
            return true;
        }
    }

    return false;
}

static bool Task_Basic_CenterLineDetected(void)
{
    return ((TrackSensor_Read() & BASIC_CENTER_MASK) != 0U);
}

static bool Task_Basic_AllSensorsDetected(void)
{
    uint8_t state = TrackSensor_Read();

    return (Task_Basic_CountBits((uint8_t) (state & BASIC_ALL_SENSOR_MASK)) >= BASIC_CORNER_FULL_BLACK_COUNT);
}

static bool Task_Basic_HalfCornerDetected(void)
{
    uint8_t state = TrackSensor_Read();
    uint8_t left_count = Task_Basic_CountBits((uint8_t) (state & BASIC_LEFT_HALF_MASK));
    uint8_t right_count = Task_Basic_CountBits((uint8_t) (state & BASIC_RIGHT_HALF_MASK));

    return ((left_count >= 3U) || (right_count >= 3U));
}

static void Task_Basic_InfraredInit(void)
{
    uint32_t now = Systick_GetMs();

    g_basic_infrared_stable_active = Task_Basic_InfraredReadRawActive();
    g_basic_infrared_last_raw_active = g_basic_infrared_stable_active;
    g_basic_infrared_start_pending = g_basic_infrared_stable_active;
    g_basic_infrared_uturn_pending = false;
    g_basic_infrared_change_tick = now;
    g_basic_infrared_start_tick = now;
    g_basic_infrared_uturn_tick = now;
}

static void Task_Basic_InfraredRun(void)
{
    bool raw_active = Task_Basic_InfraredReadRawActive();
    uint32_t now = Systick_GetMs();

    if (raw_active != g_basic_infrared_last_raw_active) {
        g_basic_infrared_last_raw_active = raw_active;
        g_basic_infrared_change_tick = now;
    }

    if (((uint32_t) (now - g_basic_infrared_change_tick) >= KEYS_DEBOUNCE_MS) &&
        (raw_active != g_basic_infrared_stable_active)) {
        bool was_active = g_basic_infrared_stable_active;

        g_basic_infrared_stable_active = raw_active;
        if (raw_active) {
            g_basic_infrared_start_pending = true;
            g_basic_infrared_start_tick = now;
        } else if (was_active) {
            g_basic_infrared_uturn_pending = true;
            g_basic_infrared_uturn_tick = now;
        }
    }
}

static bool Task_Basic_InfraredReadRawActive(void)
{
    return (DL_GPIO_readPins(Infrared_PORT, Infrared_Infrared_sensor_PIN) == 0U);
}

static bool Task_Basic_InfraredGetStartEvent(void)
{
    if (!g_basic_infrared_start_pending) {
        return false;
    }
    if ((uint32_t) (Systick_GetMs() - g_basic_infrared_start_tick) < BASIC_INFRARED_ACTION_DELAY_MS) {
        return false;
    }

    g_basic_infrared_start_pending = false;
    return true;
}

static bool Task_Basic_InfraredGetUturnEvent(void)
{
    if (!g_basic_infrared_uturn_pending) {
        return false;
    }
    if ((uint32_t) (Systick_GetMs() - g_basic_infrared_uturn_tick) < BASIC_INFRARED_ACTION_DELAY_MS) {
        return false;
    }

    g_basic_infrared_uturn_pending = false;
    return true;
}

static void Task_Basic_LedInit(void)
{
    Task_Basic_SetRedLed(false);
    Task_Basic_SetGreenLed(false);
}

static void Task_Basic_SetRedLed(bool on)
{
    if (on) {
        DL_GPIO_clearPins(LED_A_PORT, LED_A_LED_red_PIN);
    } else {
        DL_GPIO_setPins(LED_A_PORT, LED_A_LED_red_PIN);
    }
}

static void Task_Basic_SetGreenLed(bool on)
{
    if (on) {
        DL_GPIO_clearPins(LED_A_PORT, LED_A_LED_green_PIN);
    } else {
        DL_GPIO_setPins(LED_A_PORT, LED_A_LED_green_PIN);
    }
}

static uint8_t Task_Basic_CountBits(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U) {
        count = (uint8_t) (count + (value & 1U));
        value = (uint8_t) (value >> 1);
    }

    return count;
}

static int32_t Task_Basic_Limit(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}
