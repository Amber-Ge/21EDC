#ifndef MYCODE_HARDWARE_UART_K230_H_
#define MYCODE_HARDWARE_UART_K230_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    UART_K230_DIR_NONE = 0,
    UART_K230_DIR_LEFT = 1,
    UART_K230_DIR_RIGHT = 2,
    UART_K230_DIR_DASH = 3,
    UART_K230_DIR_STOP = 4
} UART_K230_Dir_t;

#define UART_K230_DIR_RETURN_ALIGN_OK  ((UART_K230_Dir_t) 5)

typedef struct {
    uint8_t room_id;
    UART_K230_Dir_t dir;
    bool target_found;
    uint32_t frame_count;
} UART_K230_Data_t;

void UART_K230_Init(void);
bool UART_K230_Read(UART_K230_Data_t *data);
bool UART_K230_GetLatest(UART_K230_Data_t *data);
bool UART_K230_IsTargetFound(void);
UART_K230_Dir_t UART_K230_GetDir(void);
uint8_t UART_K230_GetRoomId(void);

#endif
