#ifndef MYCODE_HARDWARE_UART_PC_H_
#define MYCODE_HARDWARE_UART_PC_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief PC 调试串口 DMA 发送缓冲区大小。
 *
 * 单次发送长度超过该值会直接返回 false，不会阻塞等待。
 */
#define UART_PC_TX_BUFFER_SIZE  (128U)

/**
 * @brief 初始化 PC 串口 DMA 发送状态。
 *
 * @note 请在 SYSCFG_DL_init() 之后调用。
 */
void UART_PC_Init(void);

/**
 * @brief 查询 PC 串口 DMA 是否正在发送。
 *
 * @retval true  DMA 正在发送，暂时不能启动新的发送。
 * @retval false DMA 空闲，可以启动新的发送。
 */
bool UART_PC_IsBusy(void);

/**
 * @brief 使用 DMA 非阻塞发送一段数据。
 *
 * 函数会先把数据复制到内部缓冲区，再启动 DMA。若 DMA 忙、长度为 0、
 * 或长度超过 UART_PC_TX_BUFFER_SIZE，则不会发送并返回 false。
 *
 * @param[in] data 要发送的数据地址。
 * @param[in] len  要发送的数据长度，单位：字节。
 *
 * @retval true  已成功启动 DMA 发送。
 * @retval false 未发送。
 */
bool UART_PC_SendData(const uint8_t *data, uint16_t len);

/**
 * @brief 使用 DMA 非阻塞发送字符串。
 *
 * 不会自动追加换行。字符串长度不能超过 UART_PC_TX_BUFFER_SIZE。
 *
 * @param[in] str 以 '\0' 结尾的字符串。
 *
 * @retval true  已成功启动 DMA 发送。
 * @retval false 未发送。
 */
bool UART_PC_SendString(const char *str);

void UART_PC_SendStringBlocking(const char *str);

#endif
