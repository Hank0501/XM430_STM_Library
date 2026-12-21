#ifndef DXL_PORT_STM32_H
#define DXL_PORT_STM32_H

#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "dxl_protocol2.h"

#define SERVO_MAX_COUNT 15
#define SERVO_MAX_TX_BUFFER_SIZE 128
#define DXL_RX_CAPACITY (SERVO_MAX_COUNT * DXL_MAX_STATUS)

typedef uint32_t (*DXL_GetTimeUsFunc)(void);
typedef struct {
    uint8_t id;
    int16_t rawCurrent;
    int32_t rawVelocity, rawPosition;
    float current_mA, velocity_rpm, position_deg;
} DXL_AxisFeedback;

typedef struct {
    uint8_t count;
    DXL_AxisFeedback axis[SERVO_MAX_COUNT];
} DXL_FeedbackFrame;

typedef struct {
    DXL_Result result;
    uint16_t expectedMask, receivedMask;
    uint8_t deviceError[SERVO_MAX_COUNT];
    uint32_t uartError, elapsedUs, txUs;
    uint16_t txBytes, rxBytes, minRxBytes;
    uint32_t consecutiveFailures;
} DXL_Diag;

struct ServoXM4340;
/* One zero-initialized, persistent, DMA-accessible object per UART.
 * All foreground APIs are serialized by one owner. Only the On* hooks run in IRQs. */
typedef struct {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *port;
    uint16_t pin;
    DXL_GetTimeUsFunc nowUs;
    volatile struct ServoXM4340 *servos;
    uint8_t count;
    bool busy, recoveryRequired, fastSyncRead;
    volatile bool txPending, txComplete, stopping, rxStopped;
    volatile uint32_t uartError;
    DXL_Diag diag;
    DXL_Status staged[SERVO_MAX_COUNT];
    DXL_FeedbackFrame pendingFrame;
    uint8_t tx[SERVO_MAX_TX_BUFFER_SIZE];
    uint8_t rx[DXL_RX_CAPACITY];
} DXL_Bus;

void DXL_OnTxComplete(DXL_Bus *bus);
void DXL_OnUartError(DXL_Bus *bus, uint32_t error);
void DXL_OnRxStopped(DXL_Bus *bus);
/* Caller must first ensure the wire is quiet and late replies have drained. */
DXL_Result DXL_RecoverBus(DXL_Bus *bus);

/* Internal port API. Collector sees a growing, read-only prefix of rx. */
typedef DXL_Result (*DXL_Collector)(DXL_Bus *, uint16_t, void *);
bool dxl_port_valid(const DXL_Bus *bus);
bool dxl_expired(uint32_t now, uint32_t deadline);
DXL_Result dxl_transfer(DXL_Bus *bus, uint8_t id, uint8_t instruction,
                        const uint8_t *params, uint16_t size,
                        DXL_Collector collect, void *context, uint32_t deadline);
#endif
