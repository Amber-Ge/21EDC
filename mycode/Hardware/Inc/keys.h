#ifndef MYCODE_HARDWARE_KEYS_H_
#define MYCODE_HARDWARE_KEYS_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 按键消抖时间，单位 ms。
 */
#define KEYS_DEBOUNCE_MS  (10U)

/**
 * @brief 按键编号。
 */
typedef enum {
    KEYS_ID_1 = 0,
    KEYS_ID_2,
    KEYS_ID_3,
    KEYS_ID_COUNT,
} Keys_Id;

/**
 * @brief 初始化按键状态机。
 *
 * @note 请在 SYSCFG_DL_init() 之后调用。
 */
void Keys_Init(void);

/**
 * @brief 按键非阻塞状态机轮询函数。
 *
 * 放在主循环中高频调用即可，内部不会阻塞。
 */
void Keys_Run(void);

/**
 * @brief 查询按键当前稳定状态。
 *
 * @param[in] id 按键编号。
 *
 * @retval true  按键处于按下状态。
 * @retval false 按键处于松开状态。
 */
bool Keys_IsPressed(Keys_Id id);

/**
 * @brief 获取并清除按下事件。
 *
 * @param[in] id 按键编号。
 *
 * @retval true  发生过一次新的按下事件。
 * @retval false 没有新的按下事件。
 */
bool Keys_GetPressEvent(Keys_Id id);

/**
 * @brief 获取并清除松开事件。
 *
 * @param[in] id 按键编号。
 *
 * @retval true  发生过一次新的松开事件。
 * @retval false 没有新的松开事件。
 */
bool Keys_GetReleaseEvent(Keys_Id id);

#endif
