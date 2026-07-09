#include "mycode/Hardware/Inc/keys.h"

#include "ti_msp_dl_config.h"

#include "mycode/Hardware/Inc/systick.h"

typedef struct {
    bool stable_pressed;
    bool last_raw_pressed;
    uint32_t change_tick;
} Keys_State;

static Keys_State g_keys[KEYS_ID_COUNT];
static uint8_t g_keys_press_events;
static uint8_t g_keys_release_events;

static bool Keys_ReadRaw(Keys_Id id);
static uint8_t Keys_Mask(Keys_Id id);
static bool Keys_IsValidId(Keys_Id id);

/**
 * @brief 初始化按键状态机。
 */
void Keys_Init(void)
{
    Keys_Id id;
    uint32_t now = Systick_GetMs();

    g_keys_press_events = 0U;
    g_keys_release_events = 0U;

    for (id = KEYS_ID_1; id < KEYS_ID_COUNT; id++) {
        g_keys[id].stable_pressed = Keys_ReadRaw(id);
        g_keys[id].last_raw_pressed = g_keys[id].stable_pressed;
        g_keys[id].change_tick = now;
    }
}

/**
 * @brief 按键非阻塞状态机轮询函数。
 */
void Keys_Run(void)
{
    Keys_Id id;
    bool raw_pressed;
    uint32_t now = Systick_GetMs();

    for (id = KEYS_ID_1; id < KEYS_ID_COUNT; id++) {
        raw_pressed = Keys_ReadRaw(id);

        if (raw_pressed != g_keys[id].last_raw_pressed) {
            g_keys[id].last_raw_pressed = raw_pressed;
            g_keys[id].change_tick = now;
        }

        if (((uint32_t) (now - g_keys[id].change_tick) >= KEYS_DEBOUNCE_MS) &&
            (raw_pressed != g_keys[id].stable_pressed)) {
            g_keys[id].stable_pressed = raw_pressed;

            if (raw_pressed) {
                g_keys_press_events |= Keys_Mask(id);
            } else {
                g_keys_release_events |= Keys_Mask(id);
            }
        }
    }
}

/**
 * @brief 查询按键当前稳定状态。
 */
bool Keys_IsPressed(Keys_Id id)
{
    if (!Keys_IsValidId(id)) {
        return false;
    }

    return g_keys[id].stable_pressed;
}

/**
 * @brief 获取并清除按下事件。
 */
bool Keys_GetPressEvent(Keys_Id id)
{
    uint8_t mask;

    if (!Keys_IsValidId(id)) {
        return false;
    }

    mask = Keys_Mask(id);
    if ((g_keys_press_events & mask) == 0U) {
        return false;
    }

    g_keys_press_events &= (uint8_t) ~mask;
    return true;
}

/**
 * @brief 获取并清除松开事件。
 */
bool Keys_GetReleaseEvent(Keys_Id id)
{
    uint8_t mask;

    if (!Keys_IsValidId(id)) {
        return false;
    }

    mask = Keys_Mask(id);
    if ((g_keys_release_events & mask) == 0U) {
        return false;
    }

    g_keys_release_events &= (uint8_t) ~mask;
    return true;
}

/**
 * @brief 读取按键原始状态。
 *
 * 三个按键均为内部上拉，低电平表示按下。
 */
static bool Keys_ReadRaw(Keys_Id id)
{
    switch (id) {
        case KEYS_ID_1:
            return (DL_GPIO_readPins(Key_B_PORT, Key_B_Key1_PIN) == 0U);

        case KEYS_ID_2:
            return (DL_GPIO_readPins(Key_B_PORT, Key_B_Key2_PIN) == 0U);

        case KEYS_ID_3:
            return (DL_GPIO_readPins(Key_A_PORT, Key_A_Key3_PIN) == 0U);

        default:
            return false;
    }
}

/**
 * @brief 获取按键事件位掩码。
 */
static uint8_t Keys_Mask(Keys_Id id)
{
    return (uint8_t) (1U << (uint8_t) id);
}

/**
 * @brief 判断按键编号是否合法。
 */
static bool Keys_IsValidId(Keys_Id id)
{
    return (id < KEYS_ID_COUNT);
}
