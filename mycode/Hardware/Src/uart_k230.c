#include "mycode/Hardware/Inc/uart_k230.h"

#include "ti_msp_dl_config.h"

#define K230_FRAME_HEAD      (0xAAU)
#define K230_FRAME_TAIL      (0x55U)
#define K230_FRAME_LEN       (0x02U)

typedef enum {
    K230_RX_HEAD1 = 0,
    K230_RX_HEAD2,
    K230_RX_LEN,
    K230_RX_ROOM,
    K230_RX_DIR,
    K230_RX_XOR,
    K230_RX_TAIL1,
    K230_RX_TAIL2
} k230_rx_state_t;

static void UART_K230_ParseByte(uint8_t byte);
static uint8_t UART_K230_CalcXor(uint8_t room_id, uint8_t dir);
static UART_K230_Dir_t UART_K230_ParseDir(uint8_t dir);
static void UART_K230_ResetParser(void);
static bool UART_K230_CopyLatest(UART_K230_Data_t *data);

static volatile UART_K230_Data_t g_k230_latest;
static volatile bool g_k230_has_new;
static volatile uint8_t g_k230_room_temp;
static volatile uint8_t g_k230_dir_temp;
static volatile uint8_t g_k230_xor_temp;
static volatile k230_rx_state_t g_k230_state;

/**
 * @brief 初始化 K230 串口接收。
 */
void UART_K230_Init(void)
{
    g_k230_latest.room_id = 0U;
    g_k230_latest.dir = UART_K230_DIR_NONE;
    g_k230_latest.target_found = false;
    g_k230_latest.frame_count = 0U;
    g_k230_has_new = false;
    UART_K230_ResetParser();

    NVIC_ClearPendingIRQ(UART_K230_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_K230_INST_INT_IRQN);
}

/**
 * @brief 读取 K230 最新有效帧。
 */
bool UART_K230_Read(UART_K230_Data_t *data)
{
    uint32_t primask;
    bool copied;

    if (data == 0) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (!g_k230_has_new) {
        if (primask == 0U) {
            __enable_irq();
        }
        return false;
    }

    copied = UART_K230_CopyLatest(data);
    g_k230_has_new = false;

    if (primask == 0U) {
        __enable_irq();
    }

    return copied;
}

/**
 * @brief 获取最近一次 K230 有效结果。
 */
bool UART_K230_GetLatest(UART_K230_Data_t *data)
{
    uint32_t primask;
    bool copied;

    if (data == 0) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    copied = UART_K230_CopyLatest(data);
    if (primask == 0U) {
        __enable_irq();
    }

    return copied;
}

/**
 * @brief 判断最近一次结果是否找到目标。
 */
bool UART_K230_IsTargetFound(void)
{
    return g_k230_latest.target_found;
}

/**
 * @brief 获取最近一次目标方向。
 */
UART_K230_Dir_t UART_K230_GetDir(void)
{
    return g_k230_latest.dir;
}

/**
 * @brief 获取最近一次目标房间号。
 */
uint8_t UART_K230_GetRoomId(void)
{
    return g_k230_latest.room_id;
}

/**
 * @brief UART1 中断入口。
 */
void UART1_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_K230_INST)) {
        case DL_UART_MAIN_IIDX_RX:
            UART_K230_ParseByte(DL_UART_Main_receiveData(UART_K230_INST));
            break;

        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        case DL_UART_MAIN_IIDX_BREAK_ERROR:
        case DL_UART_MAIN_IIDX_PARITY_ERROR:
        case DL_UART_MAIN_IIDX_FRAMING_ERROR:
            UART_K230_ResetParser();
            break;

        default:
            break;
    }
}

static void UART_K230_ParseByte(uint8_t byte)
{
    switch (g_k230_state) {
        case K230_RX_HEAD1:
            if (byte == K230_FRAME_HEAD) {
                g_k230_state = K230_RX_HEAD2;
            }
            break;

        case K230_RX_HEAD2:
            g_k230_state = (byte == K230_FRAME_HEAD) ? K230_RX_LEN : K230_RX_HEAD1;
            break;

        case K230_RX_LEN:
            g_k230_state = (byte == K230_FRAME_LEN) ? K230_RX_ROOM : K230_RX_HEAD1;
            break;

        case K230_RX_ROOM:
            g_k230_room_temp = byte;
            g_k230_state = K230_RX_DIR;
            break;

        case K230_RX_DIR:
            g_k230_dir_temp = byte;
            g_k230_state = K230_RX_XOR;
            break;

        case K230_RX_XOR:
            g_k230_xor_temp = byte;
            g_k230_state = (byte == UART_K230_CalcXor(g_k230_room_temp, g_k230_dir_temp)) ?
                           K230_RX_TAIL1 : K230_RX_HEAD1;
            break;

        case K230_RX_TAIL1:
            g_k230_state = (byte == K230_FRAME_TAIL) ? K230_RX_TAIL2 : K230_RX_HEAD1;
            break;

        case K230_RX_TAIL2:
            if (byte == K230_FRAME_TAIL) {
                g_k230_latest.room_id = g_k230_room_temp;
                g_k230_latest.dir = UART_K230_ParseDir(g_k230_dir_temp);
                g_k230_latest.target_found = (g_k230_room_temp != 0U);
                g_k230_latest.frame_count++;
                g_k230_has_new = true;
            }
            g_k230_state = K230_RX_HEAD1;
            break;

        default:
            UART_K230_ResetParser();
            break;
    }
}

static uint8_t UART_K230_CalcXor(uint8_t room_id, uint8_t dir)
{
    return (uint8_t) (K230_FRAME_LEN ^ room_id ^ dir);
}

static UART_K230_Dir_t UART_K230_ParseDir(uint8_t dir)
{
    if (dir == (uint8_t) UART_K230_DIR_LEFT) {
        return UART_K230_DIR_LEFT;
    }
    if (dir == (uint8_t) UART_K230_DIR_RIGHT) {
        return UART_K230_DIR_RIGHT;
    }
    if (dir == (uint8_t) UART_K230_DIR_DASH) {
        return UART_K230_DIR_DASH;
    }
    if (dir == (uint8_t) UART_K230_DIR_STOP) {
        return UART_K230_DIR_STOP;
    }
    if (dir == (uint8_t) UART_K230_DIR_RETURN_ALIGN_OK) {
        return UART_K230_DIR_RETURN_ALIGN_OK;
    }

    return UART_K230_DIR_NONE;
}

static bool UART_K230_CopyLatest(UART_K230_Data_t *data)
{
    if (g_k230_latest.frame_count == 0U) {
        return false;
    }

    data->room_id = g_k230_latest.room_id;
    data->dir = g_k230_latest.dir;
    data->target_found = g_k230_latest.target_found;
    data->frame_count = g_k230_latest.frame_count;

    return true;
}

static void UART_K230_ResetParser(void)
{
    g_k230_room_temp = 0U;
    g_k230_dir_temp = 0U;
    g_k230_xor_temp = 0U;
    g_k230_state = K230_RX_HEAD1;
}
