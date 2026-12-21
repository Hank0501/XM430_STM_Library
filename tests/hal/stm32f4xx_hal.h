#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { GPIO_PinState state; } GPIO_TypeDef;
typedef struct { volatile uint32_t CR, NDTR; } DMA_Stream_TypeDef;
typedef struct {
    DMA_Stream_TypeDef *Instance;
    struct {
        uint32_t Mode, Direction, FIFOMode, PeriphInc, MemInc;
        uint32_t PeriphDataAlignment, MemDataAlignment;
    } Init;
    volatile uint32_t State;
} DMA_HandleTypeDef;
typedef struct {
    void *Instance;
    struct { uint32_t BaudRate, WordLength, Parity, StopBits; } Init;
    DMA_HandleTypeDef *hdmarx, *hdmatx;
    volatile uint32_t gState, RxState, ErrorCode;
} UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0
#define HAL_DMA_STATE_READY 0
#define HAL_UART_ERROR_DMA 16
#define DMA_SxCR_EN 1
#define DMA_NORMAL 0
#define DMA_MEMORY_TO_PERIPH 1
#define DMA_PERIPH_TO_MEMORY 0
#define DMA_FIFOMODE_DISABLE 0
#define DMA_PINC_DISABLE 0
#define DMA_MINC_ENABLE 1
#define DMA_PDATAALIGN_BYTE 0
#define DMA_MDATAALIGN_BYTE 0
#define UART_WORDLENGTH_8B 0
#define UART_PARITY_NONE 0
#define UART_STOPBITS_1 0
#define __HAL_UART_CLEAR_OREFLAG(u) ((void)(u))
#define __DMB() ((void)0)
#define __HAL_DMA_GET_COUNTER(d) ((d)->Instance->NDTR)
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *);
#endif
