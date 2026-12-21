#ifndef TEST_FAKE_H
#define TEST_FAKE_H
#include "dxl_port_stm32.h"
#include "dxl_internal.h"
#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
typedef struct {
    DXL_Bus bus;
    GPIO_TypeDef gpio;
    UART_HandleTypeDef uart;
    DMA_HandleTypeDef rx, tx;
    DMA_Stream_TypeDef rxStream, txStream;
    uint32_t now, rxCalls, txCalls, aborts;
    uint16_t size, step, stopDelay, tcDelay;
    uint8_t reply[DXL_RX_CAPACITY];
    HAL_StatusTypeDef rxResult, txResult;
    bool loseTC, uartFault, lateByte, orderingFault;
    void (*respond)(const uint8_t *, uint16_t);
} Fake;
extern Fake f;
void fake_init(void);
uint32_t fake_now(void);
void fake_status(uint8_t id, uint8_t error, const uint8_t *data, uint16_t length);
#endif
