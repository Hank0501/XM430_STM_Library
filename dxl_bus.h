#ifndef DXL_BUS_H
#define DXL_BUS_H

#include "stm32f4xx_hal.h"
#include "dxl_types.h"

typedef uint32_t (*DXL_GetTimeUsFunc)(void);
typedef struct {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *port;
    uint16_t pin;
    DXL_GetTimeUsFunc nowUs;
} DXL_BusConfig;

typedef struct DXL_Bus DXL_Bus;
typedef struct {
    DXL_Bus *bus;
    DXL_DeviceInfo info;
    bool identified;
    uint8_t returnLevel;
    uint16_t currentLimit;
    bool currentLimitKnown;
} DXL_Device;

typedef struct {
    DXL_Bus *bus;
    size_t count;
    DXL_Device *members[DXL_MAX_DEVICES];
} DXL_Group;

/* Persistent, zero-initialized DMA-accessible storage, one owner per UART.
 * Members are implementation state. Use the public operations to change them. */
struct DXL_Bus {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *port;
    uint16_t pin;
    DXL_GetTimeUsFunc nowUs;
    DXL_Device *devices[DXL_MAX_DEVICES];
    uint8_t deviceCount;
    bool busy, recoveryRequired;
    volatile bool txPending, txComplete, stopping, rxStopped;
    volatile uint32_t uartError;
    DXL_Diag diag;
    DXL_Status staged[DXL_MAX_DEVICES];
    uint8_t params[DXL_MAX_PARAMS];
    uint8_t tx[DXL_TX_CAPACITY];
    uint8_t rx[DXL_RX_CAPACITY];
};

DXL_Time DXL_TimeoutMs(uint32_t ms);
DXL_Time DXL_TimeoutUs(uint32_t us);
DXL_Time DXL_DeadlineUs(uint32_t endUs);
bool DXL_DeadlineReached(uint32_t nowUs, uint32_t endUs);

DXL_Result DXL_BusInit(DXL_Bus *bus, const DXL_BusConfig *config);
DXL_Result DXL_DeviceInit(DXL_Device *device, DXL_Bus *bus, uint8_t id);
/* Copies the pointer list in order. Devices must outlive the bus and groups. */
DXL_Result DXL_GroupInit(DXL_Group *group, DXL_Device *const members[], size_t n);

/* Live transport state is separate from the last completed transaction. */
typedef struct {
    uint32_t uartError;
    bool stopping, recoveryRequired;
} DXL_BusState;

DXL_BusState DXL_GetBusState(const DXL_Bus *bus);
uint32_t DXL_NowUs(const DXL_Bus *bus);

void DXL_OnTxComplete(DXL_Bus *bus);
void DXL_OnUartError(DXL_Bus *bus, uint32_t error);
void DXL_OnRxStopped(DXL_Bus *bus);
/* Caller must first ensure the wire is quiet and late replies have drained. */
DXL_Result DXL_RecoverBus(DXL_Bus *bus, DXL_Time time);
DXL_Result DXL_GetLastDiag(const DXL_Bus *bus, DXL_Diag *snapshot);

#endif
