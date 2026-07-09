#include "mycode/Hardware/Inc/dma_user.h"

#include "ti_msp_dl_config.h"

/**
 * @brief DMA 中断统一分发入口。
 */
void DMA_IRQHandler(void)
{
    switch (DL_DMA_getPendingInterrupt(DMA)) {
        case DL_DMA_EVENT_IIDX_DMACH0:
            DL_DMA_clearInterruptStatus(DMA, DL_DMA_INTERRUPT_CHANNEL0);
            DL_DMA_disableChannel(DMA, DMA_CH0_CHAN_ID);
            UART_PC_DMA_TxDoneISR();
            break;

        case DL_DMA_EVENT_IIDX_DMACH1:
            DL_DMA_clearInterruptStatus(DMA, DL_DMA_INTERRUPT_CHANNEL1);
            break;

        default:
            break;
    }
}
