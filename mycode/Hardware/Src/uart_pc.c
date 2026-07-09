#include "mycode/Hardware/Inc/uart_pc.h"

#include "ti_msp_dl_config.h"

#include "mycode/Hardware/Inc/dma_user.h"

static volatile bool g_uart_pc_tx_busy;
static uint8_t g_uart_pc_tx_buffer[UART_PC_TX_BUFFER_SIZE];

/**
 * @brief 初始化 PC 串口 DMA 发送状态。
 */
void UART_PC_Init(void)
{
    g_uart_pc_tx_busy = false;

    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_clearInterruptStatus(DMA, DL_DMA_INTERRUPT_CHANNEL0);
    NVIC_ClearPendingIRQ(DMA_INT_IRQn);
    NVIC_EnableIRQ(DMA_INT_IRQn);
}

/**
 * @brief 查询 PC 串口 DMA 是否正在发送。
 */
bool UART_PC_IsBusy(void)
{
    if (g_uart_pc_tx_busy && !DL_DMA_isChannelEnabled(DMA, DMA_CH0_CHAN_ID)) {
        g_uart_pc_tx_busy = false;
    }

    return g_uart_pc_tx_busy;
}

/**
 * @brief 使用 DMA 非阻塞发送一段数据。
 */
bool UART_PC_SendData(const uint8_t *data, uint16_t len)
{
    uint32_t primask;
    uint16_t i;

    if ((data == 0) || (len == 0U) || (len > UART_PC_TX_BUFFER_SIZE)) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (UART_PC_IsBusy()) {
        if (primask == 0U) {
            __enable_irq();
        }
        return false;
    }

    g_uart_pc_tx_busy = true;

    if (primask == 0U) {
        __enable_irq();
    }

    for (i = 0U; i < len; i++) {
        g_uart_pc_tx_buffer[i] = data[i];
    }

    DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
    DL_DMA_setSrcAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t) &g_uart_pc_tx_buffer[0]);
    DL_DMA_setDestAddr(DMA, DMA_CH0_CHAN_ID, (uint32_t) &UART_PC_INST->TXDATA);
    DL_DMA_setTransferSize(DMA, DMA_CH0_CHAN_ID, len);
    DL_DMA_clearInterruptStatus(DMA, DL_DMA_INTERRUPT_CHANNEL0);
    DL_DMA_enableChannel(DMA, DMA_CH0_CHAN_ID);

    return true;
}

/**
 * @brief 使用 DMA 非阻塞发送字符串。
 */
bool UART_PC_SendString(const char *str)
{
    uint16_t len = 0U;

    if (str == 0) {
        return false;
    }

    while (str[len] != '\0') {
        len++;
        if (len > UART_PC_TX_BUFFER_SIZE) {
            return false;
        }
    }

    return UART_PC_SendData((const uint8_t *) str, len);
}

/**
 * @brief UART_PC TX DMA 完成回调。
 */
void UART_PC_SendStringBlocking(const char *str)
{
    if (str == 0) {
        return;
    }

    while (*str != '\0') {
        DL_UART_transmitDataBlocking(UART_PC_INST, (uint8_t) *str);
        str++;
    }
}

void UART_PC_DMA_TxDoneISR(void)
{
    g_uart_pc_tx_busy = false;
}
