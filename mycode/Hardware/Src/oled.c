#include "mycode/Hardware/Inc/oled.h"

#include <stdbool.h>

#include "ti_msp_dl_config.h"

#define OLED_I2C_ADDR      (0x3CU)
#define OLED_WAIT_TIMEOUT  (200000UL)

#define OLED_WIDTH         (128U)
#define OLED_PAGE_NUM      (8U)
#define OLED_LINE_NUM      (4U)
#define OLED_LINE_CHARS    (16U)
#define OLED_CHAR_WIDTH    (8U)
#define OLED_DATA_CHUNK    (7U)

static void OLED_ResetTaskState(void);
static void OLED_WriteCommand(uint8_t command);
static bool OLED_WriteByte(uint8_t control, uint8_t value);
static bool OLED_WriteBytes(uint8_t control, const uint8_t *data, uint8_t len);
static void OLED_WriteDataBlock(const uint8_t *data, uint8_t len);
static void OLED_SetCursor(uint8_t page, uint8_t column);
static void OLED_BuildCharTop(char ch, uint8_t data[OLED_CHAR_WIDTH]);
static void OLED_WriteCharTop(uint8_t line, uint8_t column, char ch);
static void OLED_WriteCharBottom(uint8_t line, uint8_t column);
static int8_t OLED_FindDirtyLine(void);
static uint32_t OLED_Pow(uint32_t x, uint32_t y);
static const uint8_t *OLED_GetGlyph5x7(char ch);
static bool OLED_WaitIdle(void);
static bool OLED_WaitBusFree(void);

static char g_oled_line_buf[OLED_LINE_NUM][OLED_LINE_CHARS];
static volatile bool g_oled_line_dirty[OLED_LINE_NUM];
static uint8_t g_oled_task_line;
static uint8_t g_oled_task_column;
static uint8_t g_oled_task_half;

/**
 * @brief 初始化 SSD1306 OLED。
 */
void OLED_Init(void)
{
    delay_cycles(CPUCLK_FREQ / 10U);

    OLED_WriteCommand(0xAEU);
    OLED_WriteCommand(0xD5U);
    OLED_WriteCommand(0x80U);
    OLED_WriteCommand(0xA8U);
    OLED_WriteCommand(0x3FU);
    OLED_WriteCommand(0xD3U);
    OLED_WriteCommand(0x00U);
    OLED_WriteCommand(0x40U);
    OLED_WriteCommand(0xA1U);
    OLED_WriteCommand(0xC8U);
    OLED_WriteCommand(0xDAU);
    OLED_WriteCommand(0x12U);
    OLED_WriteCommand(0x81U);
    OLED_WriteCommand(0xCFU);
    OLED_WriteCommand(0xD9U);
    OLED_WriteCommand(0xF1U);
    OLED_WriteCommand(0xDBU);
    OLED_WriteCommand(0x30U);
    OLED_WriteCommand(0xA4U);
    OLED_WriteCommand(0xA6U);
    OLED_WriteCommand(0x8DU);
    OLED_WriteCommand(0x14U);
    OLED_WriteCommand(0xAFU);

    OLED_Clear();
    OLED_ResetTaskState();
}

/**
 * @brief 清屏。
 */
void OLED_Clear(void)
{
    uint8_t zeros[OLED_WIDTH] = {0U};
    uint8_t page;

    for (page = 0U; page < OLED_PAGE_NUM; page++) {
        OLED_SetCursor(page, 0U);
        OLED_WriteDataBlock(zeros, OLED_WIDTH);
    }
}

/**
 * @brief 显示一个 5x7 ASCII 字符。
 */
void OLED_ShowChar(uint8_t line, uint8_t column, char ch)
{
    if ((line < 1U) || (line > OLED_LINE_NUM) ||
        (column < 1U) || (column > OLED_LINE_CHARS)) {
        return;
    }

    OLED_WriteCharTop((uint8_t) (line - 1U), (uint8_t) (column - 1U), ch);
    OLED_WriteCharBottom((uint8_t) (line - 1U), (uint8_t) (column - 1U));
}

/**
 * @brief 显示字符串。
 */
void OLED_ShowString(uint8_t line, uint8_t column, const char *string)
{
    uint8_t offset = 0U;

    if (string == 0) {
        return;
    }

    while ((string[offset] != '\0') && ((column + offset) <= OLED_LINE_CHARS)) {
        OLED_ShowChar(line, (uint8_t) (column + offset), string[offset]);
        offset++;
    }
}

/**
 * @brief 设置某一整行的非阻塞显示内容。
 */
void OLED_PrintLine(uint8_t line, const char *string)
{
    uint8_t i;
    uint8_t index;

    if ((line < 1U) || (line > OLED_LINE_NUM)) {
        return;
    }

    index = (uint8_t) (line - 1U);
    for (i = 0U; i < OLED_LINE_CHARS; i++) {
        if ((string != 0) && (string[i] != '\0')) {
            g_oled_line_buf[index][i] = string[i];
        } else {
            g_oled_line_buf[index][i] = ' ';
        }
    }

    g_oled_line_dirty[index] = true;
}

/**
 * @brief OLED 非阻塞刷新任务。
 */
void OLED_Task(void)
{
    int8_t line = OLED_FindDirtyLine();

    if (line < 0) {
        g_oled_task_column = 0U;
        g_oled_task_half = 0U;
        return;
    }

    if (g_oled_task_half == 0U) {
        OLED_WriteCharTop((uint8_t) line,
                          g_oled_task_column,
                          g_oled_line_buf[(uint8_t) line][g_oled_task_column]);
        g_oled_task_half = 1U;
        return;
    }

    OLED_WriteCharBottom((uint8_t) line, g_oled_task_column);
    g_oled_task_half = 0U;
    g_oled_task_column++;

    if (g_oled_task_column >= OLED_LINE_CHARS) {
        g_oled_task_column = 0U;
        g_oled_line_dirty[(uint8_t) line] = false;
        g_oled_task_line = (uint8_t) (((uint8_t) line + 1U) % OLED_LINE_NUM);
    }
}

/**
 * @brief 显示无符号十进制数。
 */
void OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;

    for (i = 0U; i < length; i++) {
        OLED_ShowChar(line, (uint8_t) (column + i),
                      (char) (number / OLED_Pow(10U, (uint32_t) (length - i - 1U)) % 10U + '0'));
    }
}

/**
 * @brief 显示有符号十进制数。
 */
void OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length)
{
    uint32_t abs_number;
    uint8_t i;

    if (number >= 0) {
        OLED_ShowChar(line, column, '+');
        abs_number = (uint32_t) number;
    } else {
        OLED_ShowChar(line, column, '-');
        abs_number = (uint32_t) (-number);
    }

    for (i = 0U; i < length; i++) {
        OLED_ShowChar(line, (uint8_t) (column + i + 1U),
                      (char) (abs_number / OLED_Pow(10U, (uint32_t) (length - i - 1U)) % 10U + '0'));
    }
}

/**
 * @brief 显示十六进制数。
 */
void OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;

    for (i = 0U; i < length; i++) {
        uint8_t digit = (uint8_t) (number / OLED_Pow(16U, (uint32_t) (length - i - 1U)) % 16U);
        OLED_ShowChar(line, (uint8_t) (column + i), (char) ((digit < 10U) ? (digit + '0') : (digit - 10U + 'A')));
    }
}

/**
 * @brief 显示二进制数。
 */
void OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;

    for (i = 0U; i < length; i++) {
        OLED_ShowChar(line, (uint8_t) (column + i),
                      (char) (number / OLED_Pow(2U, (uint32_t) (length - i - 1U)) % 2U + '0'));
    }
}

static void OLED_ResetTaskState(void)
{
    uint8_t line;
    uint8_t column;

    for (line = 0U; line < OLED_LINE_NUM; line++) {
        for (column = 0U; column < OLED_LINE_CHARS; column++) {
            g_oled_line_buf[line][column] = ' ';
        }
        g_oled_line_dirty[line] = false;
    }

    g_oled_task_line = 0U;
    g_oled_task_column = 0U;
    g_oled_task_half = 0U;
}

static void OLED_WriteCommand(uint8_t command)
{
    (void) OLED_WriteByte(0x00U, command);
}

static bool OLED_WriteByte(uint8_t control, uint8_t value)
{
    uint8_t buffer[2] = {control, value};

    if (!OLED_WaitIdle()) {
        return false;
    }

    DL_I2C_flushControllerTXFIFO(I2C_OLED_INST);
    (void) DL_I2C_fillControllerTXFIFO(I2C_OLED_INST, buffer, 2U);
    DL_I2C_startControllerTransfer(I2C_OLED_INST, OLED_I2C_ADDR, DL_I2C_CONTROLLER_DIRECTION_TX, 2U);

    if (!OLED_WaitBusFree()) {
        DL_I2C_resetControllerTransfer(I2C_OLED_INST);
        return false;
    }

    return true;
}

static bool OLED_WriteBytes(uint8_t control, const uint8_t *data, uint8_t len)
{
    uint8_t buffer[OLED_DATA_CHUNK + 1U];
    uint8_t i;

    if ((data == 0) || (len == 0U) || (len > OLED_DATA_CHUNK)) {
        return false;
    }
    if (!OLED_WaitIdle()) {
        return false;
    }

    buffer[0] = control;
    for (i = 0U; i < len; i++) {
        buffer[i + 1U] = data[i];
    }

    DL_I2C_flushControllerTXFIFO(I2C_OLED_INST);
    (void) DL_I2C_fillControllerTXFIFO(I2C_OLED_INST, buffer, (uint16_t) (len + 1U));
    DL_I2C_startControllerTransfer(I2C_OLED_INST,
                                   OLED_I2C_ADDR,
                                   DL_I2C_CONTROLLER_DIRECTION_TX,
                                   (uint16_t) (len + 1U));

    if (!OLED_WaitBusFree()) {
        DL_I2C_resetControllerTransfer(I2C_OLED_INST);
        return false;
    }

    return true;
}

static void OLED_WriteDataBlock(const uint8_t *data, uint8_t len)
{
    uint8_t offset = 0U;
    uint8_t chunk;

    while (offset < len) {
        chunk = (uint8_t) (len - offset);
        if (chunk > OLED_DATA_CHUNK) {
            chunk = OLED_DATA_CHUNK;
        }

        (void) OLED_WriteBytes(0x40U, &data[offset], chunk);
        offset = (uint8_t) (offset + chunk);
    }
}

static void OLED_SetCursor(uint8_t page, uint8_t column)
{
    OLED_WriteCommand((uint8_t) (0xB0U | page));
    OLED_WriteCommand((uint8_t) (0x10U | ((column & 0xF0U) >> 4)));
    OLED_WriteCommand((uint8_t) (0x00U | (column & 0x0FU)));
}

static void OLED_BuildCharTop(char ch, uint8_t data[OLED_CHAR_WIDTH])
{
    const uint8_t *glyph = OLED_GetGlyph5x7(ch);
    uint8_t i;

    data[0] = 0x00U;
    for (i = 0U; i < 5U; i++) {
        data[i + 1U] = glyph[i];
    }
    data[6] = 0x00U;
    data[7] = 0x00U;
}

static void OLED_WriteCharTop(uint8_t line, uint8_t column, char ch)
{
    uint8_t data[OLED_CHAR_WIDTH];

    OLED_BuildCharTop(ch, data);
    OLED_SetCursor((uint8_t) (line * 2U), (uint8_t) (column * OLED_CHAR_WIDTH));
    OLED_WriteDataBlock(data, OLED_CHAR_WIDTH);
}

static void OLED_WriteCharBottom(uint8_t line, uint8_t column)
{
    uint8_t data[OLED_CHAR_WIDTH] = {0U};

    OLED_SetCursor((uint8_t) (line * 2U + 1U), (uint8_t) (column * OLED_CHAR_WIDTH));
    OLED_WriteDataBlock(data, OLED_CHAR_WIDTH);
}

static int8_t OLED_FindDirtyLine(void)
{
    uint8_t i;
    uint8_t line;

    for (i = 0U; i < OLED_LINE_NUM; i++) {
        line = (uint8_t) ((g_oled_task_line + i) % OLED_LINE_NUM);
        if (g_oled_line_dirty[line]) {
            return (int8_t) line;
        }
    }

    return -1;
}

static uint32_t OLED_Pow(uint32_t x, uint32_t y)
{
    uint32_t result = 1U;

    while (y-- != 0U) {
        result *= x;
    }

    return result;
}

static const uint8_t *OLED_GetGlyph5x7(char ch)
{
    static const uint8_t unknown[5] = {0x02U, 0x01U, 0x51U, 0x09U, 0x06U};

    if ((ch >= 'a') && (ch <= 'z')) {
        ch = (char) (ch - ('a' - 'A'));
    }

    switch (ch) {
        case ' ': { static const uint8_t g[5] = {0x00U, 0x00U, 0x00U, 0x00U, 0x00U}; return g; }
        case '!': { static const uint8_t g[5] = {0x00U, 0x00U, 0x5FU, 0x00U, 0x00U}; return g; }
        case '%': { static const uint8_t g[5] = {0x62U, 0x64U, 0x08U, 0x13U, 0x23U}; return g; }
        case '+': { static const uint8_t g[5] = {0x08U, 0x08U, 0x3EU, 0x08U, 0x08U}; return g; }
        case '-': { static const uint8_t g[5] = {0x08U, 0x08U, 0x08U, 0x08U, 0x08U}; return g; }
        case '.': { static const uint8_t g[5] = {0x00U, 0x60U, 0x60U, 0x00U, 0x00U}; return g; }
        case '/': { static const uint8_t g[5] = {0x20U, 0x10U, 0x08U, 0x04U, 0x02U}; return g; }
        case ':': { static const uint8_t g[5] = {0x00U, 0x36U, 0x36U, 0x00U, 0x00U}; return g; }
        case '0': { static const uint8_t g[5] = {0x3EU, 0x51U, 0x49U, 0x45U, 0x3EU}; return g; }
        case '1': { static const uint8_t g[5] = {0x00U, 0x42U, 0x7FU, 0x40U, 0x00U}; return g; }
        case '2': { static const uint8_t g[5] = {0x42U, 0x61U, 0x51U, 0x49U, 0x46U}; return g; }
        case '3': { static const uint8_t g[5] = {0x21U, 0x41U, 0x45U, 0x4BU, 0x31U}; return g; }
        case '4': { static const uint8_t g[5] = {0x18U, 0x14U, 0x12U, 0x7FU, 0x10U}; return g; }
        case '5': { static const uint8_t g[5] = {0x27U, 0x45U, 0x45U, 0x45U, 0x39U}; return g; }
        case '6': { static const uint8_t g[5] = {0x3CU, 0x4AU, 0x49U, 0x49U, 0x30U}; return g; }
        case '7': { static const uint8_t g[5] = {0x01U, 0x71U, 0x09U, 0x05U, 0x03U}; return g; }
        case '8': { static const uint8_t g[5] = {0x36U, 0x49U, 0x49U, 0x49U, 0x36U}; return g; }
        case '9': { static const uint8_t g[5] = {0x06U, 0x49U, 0x49U, 0x29U, 0x1EU}; return g; }
        case 'A': { static const uint8_t g[5] = {0x7EU, 0x11U, 0x11U, 0x11U, 0x7EU}; return g; }
        case 'B': { static const uint8_t g[5] = {0x7FU, 0x49U, 0x49U, 0x49U, 0x36U}; return g; }
        case 'C': { static const uint8_t g[5] = {0x3EU, 0x41U, 0x41U, 0x41U, 0x22U}; return g; }
        case 'D': { static const uint8_t g[5] = {0x7FU, 0x41U, 0x41U, 0x22U, 0x1CU}; return g; }
        case 'E': { static const uint8_t g[5] = {0x7FU, 0x49U, 0x49U, 0x49U, 0x41U}; return g; }
        case 'F': { static const uint8_t g[5] = {0x7FU, 0x09U, 0x09U, 0x09U, 0x01U}; return g; }
        case 'G': { static const uint8_t g[5] = {0x3EU, 0x41U, 0x49U, 0x49U, 0x7AU}; return g; }
        case 'H': { static const uint8_t g[5] = {0x7FU, 0x08U, 0x08U, 0x08U, 0x7FU}; return g; }
        case 'I': { static const uint8_t g[5] = {0x00U, 0x41U, 0x7FU, 0x41U, 0x00U}; return g; }
        case 'J': { static const uint8_t g[5] = {0x20U, 0x40U, 0x41U, 0x3FU, 0x01U}; return g; }
        case 'K': { static const uint8_t g[5] = {0x7FU, 0x08U, 0x14U, 0x22U, 0x41U}; return g; }
        case 'L': { static const uint8_t g[5] = {0x7FU, 0x40U, 0x40U, 0x40U, 0x40U}; return g; }
        case 'M': { static const uint8_t g[5] = {0x7FU, 0x02U, 0x0CU, 0x02U, 0x7FU}; return g; }
        case 'N': { static const uint8_t g[5] = {0x7FU, 0x04U, 0x08U, 0x10U, 0x7FU}; return g; }
        case 'O': { static const uint8_t g[5] = {0x3EU, 0x41U, 0x41U, 0x41U, 0x3EU}; return g; }
        case 'P': { static const uint8_t g[5] = {0x7FU, 0x09U, 0x09U, 0x09U, 0x06U}; return g; }
        case 'Q': { static const uint8_t g[5] = {0x3EU, 0x41U, 0x51U, 0x21U, 0x5EU}; return g; }
        case 'R': { static const uint8_t g[5] = {0x7FU, 0x09U, 0x19U, 0x29U, 0x46U}; return g; }
        case 'S': { static const uint8_t g[5] = {0x46U, 0x49U, 0x49U, 0x49U, 0x31U}; return g; }
        case 'T': { static const uint8_t g[5] = {0x01U, 0x01U, 0x7FU, 0x01U, 0x01U}; return g; }
        case 'U': { static const uint8_t g[5] = {0x3FU, 0x40U, 0x40U, 0x40U, 0x3FU}; return g; }
        case 'V': { static const uint8_t g[5] = {0x1FU, 0x20U, 0x40U, 0x20U, 0x1FU}; return g; }
        case 'W': { static const uint8_t g[5] = {0x3FU, 0x40U, 0x38U, 0x40U, 0x3FU}; return g; }
        case 'X': { static const uint8_t g[5] = {0x63U, 0x14U, 0x08U, 0x14U, 0x63U}; return g; }
        case 'Y': { static const uint8_t g[5] = {0x07U, 0x08U, 0x70U, 0x08U, 0x07U}; return g; }
        case 'Z': { static const uint8_t g[5] = {0x61U, 0x51U, 0x49U, 0x45U, 0x43U}; return g; }
        default:
            return unknown;
    }
}

static bool OLED_WaitIdle(void)
{
    uint32_t timeout = OLED_WAIT_TIMEOUT;

    while (((DL_I2C_getControllerStatus(I2C_OLED_INST) & DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) &&
           (timeout > 0U)) {
        timeout--;
    }

    return (timeout > 0U);
}

static bool OLED_WaitBusFree(void)
{
    uint32_t timeout = OLED_WAIT_TIMEOUT;

    while (((DL_I2C_getControllerStatus(I2C_OLED_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS) != 0U) &&
           (timeout > 0U)) {
        timeout--;
    }

    return (timeout > 0U);
}
