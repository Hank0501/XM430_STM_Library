#include "fake.h"

static DXL_Result single(DXL_Bus *bus, uint16_t n, void *unused)
{
    (void)unused;
    uint16_t size;
    DXL_Status s;
    return dxl_status(bus->rx, n, &s, &size);
}

static DXL_Result ping(void)
{
    return dxl_transfer(&f.bus, 2, 1, NULL, 0, single, NULL, f.now + 100);
}

int main(void)
{
    fake_init();
    f.now = UINT32_MAX - 5;
    fake_status(2, 0, (uint8_t[]){0xff, 0xff, 0xfd}, 3);
    f.stopDelay = 4;
    CHECK(ping() == DXL_OK && f.bus.diag.rxBytes == 15);
    CHECK(!f.orderingFault && !f.gpio.state && f.aborts == 1);
    CHECK(dxl_transfer(&f.bus, 254, 0x83, NULL, 0, NULL, NULL, f.now + 100) == DXL_OK);
    CHECK(f.rxCalls == 1 && f.txCalls == 2 && !f.gpio.state);
    CHECK(dxl_transfer(&f.bus, 2, 1, NULL, 0, single, NULL, f.now) == DXL_ERR_DEADLINE);
    CHECK(f.txCalls == 2 && f.rxCalls == 1);

    fake_init();
    f.tcDelay = 24;
    fake_status(2, 0, NULL, 0);
    CHECK(ping() == DXL_OK && f.bus.diag.txUs >= 24);
    CHECK(!f.orderingFault && !f.gpio.state && !f.tcDelay);
    f.bus.busy = true;
    CHECK(ping() == DXL_ERR_BUSY && f.txCalls == 1);
    f.bus.busy = false;
    f.rx.Init.FIFOMode = 1;
    CHECK(ping() == DXL_ERR_INVALID_PARAM && f.txCalls == 1);

    fake_init();
    f.rxResult = HAL_BUSY;
    CHECK(ping() == DXL_ERR_BUSY && !f.txCalls);
    fake_init();
    f.txResult = HAL_ERROR;
    CHECK(ping() == DXL_ERR_TX_START && !f.gpio.state && f.aborts == 1);
    fake_init();
    f.loseTC = true;
    CHECK(ping() == DXL_ERR_TX_TIMEOUT && !f.gpio.state);
    DXL_OnTxComplete(&f.bus);
    CHECK(!f.bus.txComplete && ping() == DXL_ERR_RECOVERY);
    fake_init();
    f.uartFault = true;
    CHECK(ping() == DXL_ERR_UART && f.bus.diag.uartError == 8);
    fake_init();
    f.step = f.size = DXL_RX_CAPACITY;
    CHECK(ping() == DXL_ERR_BUFFER_FULL && !f.aborts);
    fake_init();
    fake_status(2, 0, NULL, 0);
    f.lateByte = true;
    CHECK(ping() == DXL_ERR_LENGTH);
    fake_init();
    f.stopDelay = 5;
    CHECK(ping() == DXL_ERR_RX_TIMEOUT && f.bus.recoveryRequired);
    CHECK(f.bus.diag.rxStopResult == DXL_ERR_DMA_STOP);
    CHECK(ping() == DXL_ERR_RECOVERY && DXL_RecoverBus(&f.bus, DXL_TimeoutMs(1)) == DXL_ERR_BUSY);
    while (f.stopDelay)
        fake_now();
    CHECK(DXL_RecoverBus(&f.bus, DXL_TimeoutMs(1)) == DXL_OK);
    fake_status(2, 0, NULL, 0);
    CHECK(ping() == DXL_OK);
    f.stopDelay = 300;
    CHECK(ping() == DXL_ERR_DMA_STOP && f.bus.recoveryRequired);
    return 0;
}
