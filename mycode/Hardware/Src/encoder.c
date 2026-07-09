#include "mycode/Hardware/Inc/encoder.h"

#include "ti_msp_dl_config.h"

/** @brief 速度计数，周期读取后清零。 */
static volatile int32_t g_left_speed_count;
static volatile int32_t g_right_speed_count;

/** @brief 距离增量计数，读取后清零。 */
static volatile int32_t g_left_distance_delta;
static volatile int32_t g_right_distance_delta;

/** @brief 编码器 GPIO 中断次数，仅用于调试。 */
static volatile uint32_t g_left_isr_count;
static volatile uint32_t g_right_isr_count;

/** @brief 上一次 AB 相状态，bit1=A，bit0=B。 */
static uint8_t g_left_last_state;
static uint8_t g_right_last_state;

/**
 * @brief 四倍频状态转移表。
 *
 * 下标 = 上一次状态 << 2 | 当前状态。
 * 合法相邻跳变返回 +1/-1，未变化或非法跨步返回 0。
 */
static const int8_t g_encoder_table[16] = {
    0,  1, -1,  0,
   -1,  0,  0,  1,
    1,  0,  0, -1,
    0, -1,  1,  0,
};

/**
 * @brief 初始化编码器计数和 GPIO 中断。
 */
void Encoder_Init(void)
{
    g_left_speed_count = 0;
    g_right_speed_count = 0;
    g_left_distance_delta = 0;
    g_right_distance_delta = 0;
    g_left_isr_count = 0;
    g_right_isr_count = 0;

    g_left_last_state = 0U;
    g_right_last_state = 0U;

    if (DL_GPIO_readPins(Encoder_L_PORT, Encoder_L_L_A_PIN) != 0U) {
        g_left_last_state |= 0x02U;
    }
    if (DL_GPIO_readPins(Encoder_L_PORT, Encoder_L_L_B_PIN) != 0U) {
        g_left_last_state |= 0x01U;
    }
    if (DL_GPIO_readPins(Encoder_R_PORT, Encoder_R_R_A_PIN) != 0U) {
        g_right_last_state |= 0x02U;
    }
    if (DL_GPIO_readPins(Encoder_R_PORT, Encoder_R_R_B_PIN) != 0U) {
        g_right_last_state |= 0x01U;
    }

    DL_GPIO_clearInterruptStatus(Encoder_L_PORT, Encoder_L_L_A_PIN | Encoder_L_L_B_PIN);
    DL_GPIO_clearInterruptStatus(Encoder_R_PORT, Encoder_R_R_A_PIN | Encoder_R_R_B_PIN);

    NVIC_ClearPendingIRQ(Encoder_L_INT_IRQN);
    NVIC_ClearPendingIRQ(Encoder_R_INT_IRQN);
    NVIC_EnableIRQ(Encoder_L_INT_IRQN);
    NVIC_EnableIRQ(Encoder_R_INT_IRQN);
}

/**
 * @brief 获取左右轮速度计数，读取后清零。
 */
void Encoder_GetSpeed(int32_t *left_speed, int32_t *right_speed)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (left_speed != 0) {
        *left_speed = g_left_speed_count;
    }
    if (right_speed != 0) {
        *right_speed = g_right_speed_count;
    }

    g_left_speed_count = 0;
    g_right_speed_count = 0;

    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 获取左右轮距离增量，读取后清零。
 */
void Encoder_GetDistance(int32_t *left_distance, int32_t *right_distance)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (left_distance != 0) {
        *left_distance += g_left_distance_delta;
    }
    if (right_distance != 0) {
        *right_distance += g_right_distance_delta;
    }

    g_left_distance_delta = 0;
    g_right_distance_delta = 0;

    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 获取左右编码器中断触发次数。
 */
void Encoder_GetIsrCount(uint32_t *left_isr_count, uint32_t *right_isr_count)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (left_isr_count != 0) {
        *left_isr_count = g_left_isr_count;
    }
    if (right_isr_count != 0) {
        *right_isr_count = g_right_isr_count;
    }

    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 清零速度计数和距离增量计数。
 */
void Encoder_ClearAll(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    g_left_speed_count = 0;
    g_right_speed_count = 0;
    g_left_distance_delta = 0;
    g_right_distance_delta = 0;
    g_left_isr_count = 0;
    g_right_isr_count = 0;

    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief GROUP1 中断入口，处理左右编码器 GPIO 中断。
 */
void GROUP1_IRQHandler(void)
{
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
        case Encoder_L_INT_IIDX:
        {
            uint8_t state = 0U;
            int32_t delta;
            uint32_t pin = DL_GPIO_getPendingInterrupt(Encoder_L_PORT);

            if ((pin == Encoder_L_L_A_IIDX) || (pin == Encoder_L_L_B_IIDX)) {
                g_left_isr_count++;
                DL_GPIO_clearInterruptStatus(Encoder_L_PORT, Encoder_L_L_A_PIN | Encoder_L_L_B_PIN);

                if (DL_GPIO_readPins(Encoder_L_PORT, Encoder_L_L_A_PIN) != 0U) {
                    state |= 0x02U;
                }
                if (DL_GPIO_readPins(Encoder_L_PORT, Encoder_L_L_B_PIN) != 0U) {
                    state |= 0x01U;
                }

                delta = (int32_t) g_encoder_table[(g_left_last_state << 2) | state];
                delta *= ENCODER_LEFT_DIR;
                g_left_speed_count += delta;
                g_left_distance_delta += delta;
                g_left_last_state = state;
            }
            break;
        }

        case Encoder_R_INT_IIDX:
        {
            uint8_t state = 0U;
            int32_t delta;
            uint32_t pin = DL_GPIO_getPendingInterrupt(Encoder_R_PORT);

            if ((pin == Encoder_R_R_A_IIDX) || (pin == Encoder_R_R_B_IIDX)) {
                g_right_isr_count++;
                DL_GPIO_clearInterruptStatus(Encoder_R_PORT, Encoder_R_R_A_PIN | Encoder_R_R_B_PIN);

                if (DL_GPIO_readPins(Encoder_R_PORT, Encoder_R_R_A_PIN) != 0U) {
                    state |= 0x02U;
                }
                if (DL_GPIO_readPins(Encoder_R_PORT, Encoder_R_R_B_PIN) != 0U) {
                    state |= 0x01U;
                }

                delta = (int32_t) g_encoder_table[(g_right_last_state << 2) | state];
                delta *= ENCODER_RIGHT_DIR;
                g_right_speed_count += delta;
                g_right_distance_delta += delta;
                g_right_last_state = state;
            }
            break;
        }

        default:
            break;
    }
}
