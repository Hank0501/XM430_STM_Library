#include "fake.h"
#include <string.h>

Fake f;
void fake_init(void)
{
    f = (Fake){.step = 1};
    f.rx.Instance = &f.rxStream;
    f.tx.Instance = &f.txStream;
    f.tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    f.rx.Init.MemInc = f.tx.Init.MemInc = DMA_MINC_ENABLE;
    f.uart.Instance = &f;
    f.uart.Init.BaudRate = 4500000;
    f.uart.hdmarx = &f.rx;
    f.uart.hdmatx = &f.tx;
    DXL_BusConfig cfg = {&f.uart, &f.gpio, 1, fake_now};
    if (DXL_BusInit(&f.bus, &cfg) != DXL_OK)
        f.orderingFault = true;
}

void fake_status(uint8_t id, uint8_t error, const uint8_t *data, uint16_t length)
{
    uint8_t payload[1 + DXL_MAX_DATA] = {error};
    uint16_t n;
    if (length > DXL_MAX_DATA) {
        f.orderingFault = true;
        return;
    }
    if (length)
        memcpy(payload + 1, data, length);
    if (dxl_encode(f.reply + f.size, sizeof f.reply - f.size, &n,
                   id, DXL_STATUS, payload, 1 + length) == DXL_OK)
        f.size += n;
    else
        f.orderingFault = true;
}

static void stopped(void)
{
    f.rxStream.CR = 0;
    f.rx.State = f.uart.RxState = 0;
    DXL_OnRxStopped(&f.bus);
}

uint32_t fake_now(void)
{
    ++f.now;
    if (f.tx.State && f.tcDelay && !--f.tcDelay) {
        if (!f.gpio.state)
            f.orderingFault = true;
        f.txStream.CR = f.tx.State = f.uart.gState = 0;
        DXL_OnTxComplete(&f.bus);
    }
    if (f.bus.stopping && f.stopDelay && !--f.stopDelay)
        stopped();
    if (f.rx.State && f.bus.txComplete && !f.bus.stopping) {
        if (f.uartFault)
            DXL_OnUartError(&f.bus, 8);
        uint16_t pos = DXL_RX_CAPACITY - f.rxStream.NDTR;
        for (unsigned i = 0; i < f.step && pos < f.size; ++i) {
            f.bus.rx[pos] = f.reply[pos];
            ++pos;
            --f.rxStream.NDTR;
        }
        if (!f.rxStream.NDTR)
            f.rxStream.CR = f.rx.State = f.uart.RxState = 0;
    }
    return f.now;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState value)
{
    if (pin != 1)
        f.orderingFault = true;
    p->state = value;
}

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *u, uint8_t *buf, uint16_t n)
{
    ++f.rxCalls;
    if (f.rxResult)
        return f.rxResult;
    if (f.gpio.state || buf != f.bus.rx || n != DXL_RX_CAPACITY)
        f.orderingFault = true;
    f.rxStream.NDTR = n;
    f.rxStream.CR = f.rx.State = u->RxState = 1;
    u->ErrorCode = 0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, const uint8_t *buf, uint16_t n)
{
    ++f.txCalls;
    if (f.txResult)
        return f.txResult;
    if (!f.gpio.state || (buf[7] != 0x83 && !u->RxState && buf[7] != 3 && buf[7] != 6))
        f.orderingFault = true;
    if (f.respond)
        f.respond(buf, n);
    if (f.loseTC || f.tcDelay)
        f.txStream.CR = f.tx.State = u->gState = 1;
    else
        DXL_OnTxComplete(&f.bus);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *u)
{
    (void)u;
    ++f.aborts;
    if (f.lateByte && f.rxStream.NDTR)
        --f.rxStream.NDTR;
    if (!f.stopDelay)
        stopped();
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u)
{
    f.txStream.CR = f.tx.State = u->gState = 0;
    return HAL_OK;
}
