#include "fake.h"
#include "dxl_internal.h"

int main(void)
{
    uint32_t end;
    CHECK(dxl_deadline(UINT32_MAX - 99, DXL_TimeoutMs(1), &end) == DXL_OK && end == 900);
    CHECK(dxl_deadline(20, DXL_TimeoutUs(3), &end) == DXL_OK && end == 23);
    CHECK(dxl_deadline(20, DXL_DeadlineUs(20), &end) == DXL_ERR_DEADLINE);
    CHECK(dxl_deadline(20, DXL_TimeoutMs(UINT32_MAX), &end) == DXL_ERR_INVALID_PARAM);
    CHECK(dxl_deadline(20, DXL_TimeoutUs(0x80000000u), &end) == DXL_ERR_INVALID_PARAM);
    fake_init();
    static DXL_Bus bus;
    DXL_BusConfig cfg = {&f.uart, &f.gpio, 1, fake_now};
    CHECK(DXL_BusInit(&bus, &cfg) == DXL_OK);
    CHECK(DXL_BusInit(&bus, &cfg) == DXL_ERR_BUSY);
    uint32_t now = DXL_NowUs(&bus);
    CHECK(now == f.now);
    DXL_OnUartError(&bus, 8);
    CHECK(DXL_GetBusState(&bus).uartError == 8);
    CHECK(DXL_RecoverBus(&bus, DXL_TimeoutUs(100)) == DXL_OK);
    CHECK(!DXL_GetBusState(&bus).uartError);
    DXL_Device a, b, c;
    CHECK(DXL_DeviceInit(&a, &bus, 7) == DXL_OK);
    CHECK(DXL_DeviceInit(&b, &bus, 7) == DXL_ERR_DUPLICATE_ID);
    CHECK(DXL_DeviceInit(&b, &bus, 254) == DXL_ERR_ID);
    CHECK(DXL_DeviceInit(&b, &bus, 2) == DXL_OK);
    CHECK(DXL_DeviceInit(&c, &f.bus, 11) == DXL_OK);
    DXL_Device *list[] = {&b, &a};
    DXL_Group g;
    CHECK(DXL_GroupInit(&g, list, 0) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_GroupInit(&g, list, 2) == DXL_OK);
    list[0] = &a;
    CHECK(DXL_GroupInit(&g, list, 2) == DXL_ERR_DUPLICATE_ID);
    list[0] = &c;
    CHECK(DXL_GroupInit(&g, list, 2) == DXL_ERR_INVALID_PARAM);
    CHECK(g.members[0] == &b && g.members[1] == &a && g.count == 2 && !f.txCalls);
    return 0;
}
