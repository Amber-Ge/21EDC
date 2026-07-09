#ifndef MYCODE_HARDWARE_OLED_H_
#define MYCODE_HARDWARE_OLED_H_

#include <stdint.h>

/**
 * @brief 初始化 SSD1306 OLED。
 */
void OLED_Init(void);

/**
 * @brief 清屏。
 */
void OLED_Clear(void);

/**
 * @brief 显示一个 5x7 ASCII 字符。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 列号，范围 1~16。
 * @param[in] ch 字符。
 */
void OLED_ShowChar(uint8_t line, uint8_t column, char ch);

/**
 * @brief 显示字符串。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 起始列号，范围 1~16。
 * @param[in] string 字符串指针。
 */
void OLED_ShowString(uint8_t line, uint8_t column, const char *string);

/**
 * @brief 设置某一整行的非阻塞显示内容。
 * @param[in] line 行号，范围 1~4。
 * @param[in] string 字符串指针，最多显示 16 个字符。
 */
void OLED_PrintLine(uint8_t line, const char *string);

/**
 * @brief OLED 非阻塞刷新任务。
 * @note 主循环中周期调用，每次最多发送一个小包。
 */
void OLED_Task(void);

/**
 * @brief 显示无符号十进制数。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 起始列号，范围 1~16。
 * @param[in] number 要显示的数字。
 * @param[in] length 显示位数。
 */
void OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);

/**
 * @brief 显示有符号十进制数。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 起始列号，范围 1~16。
 * @param[in] number 要显示的数字。
 * @param[in] length 数字位数，不含符号位。
 */
void OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length);

/**
 * @brief 显示十六进制数。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 起始列号，范围 1~16。
 * @param[in] number 要显示的数字。
 * @param[in] length 显示位数。
 */
void OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);

/**
 * @brief 显示二进制数。
 * @param[in] line 行号，范围 1~4。
 * @param[in] column 起始列号，范围 1~16。
 * @param[in] number 要显示的数字。
 * @param[in] length 显示位数。
 */
void OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length);

#endif
