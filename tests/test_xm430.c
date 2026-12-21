#include "my_dynamixel.h"
#include "fake.h"
#include <math.h>
#include <string.h>

static DXL_Device a, b, other;
static DXL_Group group;

static void response(uint8_t id, const uint8_t *bytes, uint8_t length)
{
    f.size = 0;
    fake_status(id, 0, bytes, length);
}

static DXL_Result identify(DXL_Device *d, uint8_t id, uint16_t model)
{
    DXL_DeviceInfo info;
    DXL_Result rc = DXL_DeviceInit(d, &f.bus, id);
    if (rc != DXL_OK)
        return rc;
    response(id, (uint8_t[]){(uint8_t)model, (uint8_t)(model >> 8), 45}, 3);
    return DXL_Ping(d, &info, DXL_TimeoutMs(1));
}

int main(void)
{
    fake_init();
    DXL_Time time = DXL_TimeoutMs(1);
    CHECK(identify(&a, 7, XM430_W210_MODEL) == DXL_OK);
    CHECK(identify(&b, 2, XM430_W350_MODEL) == DXL_OK);
    CHECK(identify(&other, 11, 9999) == DXL_OK);
    CHECK(XM430_SupportsFastSyncRead(&a) && !XM430_SupportsFastSyncRead(&other));
    DXL_Device *pair[] = {&b, &a};
    CHECK(DXL_GroupInit(&group, pair, DXL_ARRAY_SIZE(pair)) == DXL_OK);

    float values[4] = {10, 20, 30, 40};
    uint32_t calls = f.txCalls;
    CHECK(XM430_ReadPresentPosition(&other, values, time) == DXL_ERR_UNSUPPORTED);
    CHECK(XM430_SyncReadPresentPosition(&group, DXL_FAST, values, 1, time) == DXL_ERR_BUFFER_FULL);
    CHECK(XM430_SyncReadPresentCurrent(&group, DXL_STANDARD, NULL, 2, time) == DXL_ERR_INVALID_PARAM);
    CHECK(XM430_SyncWriteGoalVelocity(&group, values, 4, time) == DXL_ERR_INVALID_PARAM);
    CHECK(values[0] == 10 && f.txCalls == calls && f.rxCalls == calls);

    response(2, (uint8_t[]){0, 8, 0, 0}, 4);
    fake_status(7, 0, (uint8_t[]){0, 0xfc, 0xff, 0xff}, 4);
    CHECK(XM430_SyncReadPresentPosition(&group, DXL_STANDARD, values, DXL_ARRAY_SIZE(values),
                                        DXL_DeadlineUs(f.now + 500)) == DXL_OK);
    CHECK(values[0] == 180 && values[1] == -90 && values[2] == 30);
    CHECK(f.bus.tx[7] == 0x82 && f.bus.tx[8] == 132 && f.bus.tx[10] == 4);
    uint8_t fast[] = {255,255,253,0,254,17,0,85, 0,2,0,8,0,0,0,0, 0,7,0,252,255,255,0,0};
    uint16_t crc = updateCRC(0, fast, 14);
    fast[14] = (uint8_t)crc;
    fast[15] = (uint8_t)(crc >> 8);
    crc = updateCRC(0, fast, 22);
    fast[22] = (uint8_t)crc;
    fast[23] = (uint8_t)(crc >> 8);
    memcpy(f.reply, fast, sizeof fast);
    f.size = sizeof fast;
    values[0] = values[1] = 0;
    CHECK(XM430_SyncReadPresentPosition(&group, DXL_FAST, values, 2, time) == DXL_OK);
    CHECK(values[0] == 180 && values[1] == -90 && f.bus.tx[7] == 0x8a);
    bool bits[2] = {true, true};
    response(2, (uint8_t[]){0}, 1);
    fake_status(7, 0, (uint8_t[]){3}, 1);
    CHECK(XM430_SyncReadTorqueEnable(&group, DXL_STANDARD, bits, 2, time) == DXL_ERR_DEVICE);
    CHECK(bits[0] && bits[1]);

    uint8_t level;
    response(7, (uint8_t[]){2}, 1);
    CHECK(XM430_ReadStatusReturnLevel(&a, &level, time) == DXL_OK && level == 2);
    response(2, (uint8_t[]){1}, 1);
    CHECK(XM430_ReadStatusReturnLevel(&b, &level, time) == DXL_OK);
    uint32_t rx = f.rxCalls;
    CHECK(XM430_WriteTorqueEnable(&b, false, time) == DXL_OK && f.rxCalls == rx);
    response(7, NULL, 0);
    CHECK(XM430_WriteTorqueEnable(&a, true, time) == DXL_OK && f.rxCalls == rx + 1);
    CHECK(f.bus.tx[8] == 64 && f.bus.tx[10] == 1);
    CHECK(XM430_WriteID(&a, 2, time) == DXL_ERR_DUPLICATE_ID);
    CHECK(XM430_WriteBaudRate(&a, 123, time) == DXL_ERR_INVALID_PARAM);
    CHECK(XM430_WriteOperatingMode(&a, 8, time) == DXL_ERR_INVALID_PARAM);
    CHECK(XM430_WriteProfileVelocity(&a, 32768, time) == DXL_ERR_LIMIT);
    CHECK(XM430_WriteGoalPWM(&a, NAN, time) == DXL_ERR_LIMIT);
    CHECK(XM430_WriteGoalPWM(&a, -11.3f, time) == DXL_OK && DXL_DecodeInt16(f.bus.tx + 10) == -100);

    float limit;
    response(7, (uint8_t[]){20, 0}, 2);
    CHECK(XM430_ReadCurrentLimit(&a, &limit, time) == DXL_OK && limit == 20 * XM430_MA_PER_UNIT);
    float goals[] = {-5.38f, 2.69f};
    CHECK(XM430_SyncWriteGoalCurrent(&group, goals, 2, time) == DXL_ERR_LIMIT);
    response(2, (uint8_t[]){20, 0}, 2);
    CHECK(XM430_ReadCurrentLimit(&b, &limit, time) == DXL_OK);
    calls = f.txCalls;
    CHECK(XM430_WriteGoalCurrent(&a, 53.9f, time) == DXL_ERR_LIMIT);
    goals[1] = NAN;
    CHECK(XM430_SyncWriteGoalCurrent(&group, goals, 2, time) == DXL_ERR_LIMIT);
    CHECK(DXL_WriteBlock(&a, 101, (uint8_t[]){0,0}, 2, DXL_WAIT_STATUS, time) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_SyncWriteBlock(&group, 102, 2, (uint8_t[]){0,0,21,0}, 4, time) == DXL_ERR_LIMIT);
    CHECK(f.txCalls == calls);
    goals[1] = 2.69f;
    CHECK(XM430_SyncWriteGoalCurrent(&group, goals, 2, time) == DXL_OK);
    CHECK(f.bus.tx[12] == 2 && DXL_DecodeInt16(f.bus.tx + 13) == -2);
    CHECK(f.bus.tx[15] == 7 && DXL_DecodeInt16(f.bus.tx + 16) == 1);
    response(7, NULL, 0);
    CHECK(XM430_WriteCurrentLimit(&a, 26.9f, time) == DXL_OK && !a.currentLimitKnown);
    CHECK(XM430_WriteGoalCurrent(&a, 0, time) == DXL_ERR_LIMIT);

    response(2, (uint8_t[]){0, 0}, 2);
    fake_status(7, 0x80, (uint8_t[]){0, 0}, 2);
    CHECK(XM430_SyncReadPresentCurrent(&group, DXL_STANDARD, values, 2, time) == DXL_ERR_HW_ALERT);
    CHECK(f.bus.diag.deviceError[1] == 0x80 && DXL_RecoverBus(&f.bus, time) == DXL_OK);
    f.size = 0;
    fake_status(7, 0x80, (uint8_t[]){4}, 1);
    uint8_t error;
    CHECK(XM430_ReadHardwareErrorStatus(&a, &error, time) == DXL_OK && error == 4);
    /* A failed re-probe must not leave settings from the previous device. */
    DXL_DeviceInfo info = {.id = 99};
    f.size = 0;
    CHECK(DXL_Ping(&b, &info, time) == DXL_ERR_RX_TIMEOUT && info.id == 99);
    CHECK(!XM430_SupportsFastSyncRead(&b) && !b.currentLimitKnown);
    CHECK(DXL_RecoverBus(&f.bus, time) == DXL_OK);
    CHECK(XM430_WriteTorqueEnable(&b, false, time) == DXL_ERR_UNSUPPORTED);
    response(2, (uint8_t[]){0xfc,3,45}, 3);
    CHECK(DXL_Ping(&b, &info, time) == DXL_OK);
    CHECK(XM430_WriteGoalCurrent(&b, 0, time) == DXL_ERR_LIMIT);
    CHECK(XM430_WriteTorqueEnable(&b, false, time) == DXL_ERR_UNSUPPORTED);

    /* Successful ID changes keep group order and require a new Ping.
     * An ambiguous failure keeps the last confirmed ID, without write access. */
    response(7, NULL, 0);
    CHECK(XM430_WriteID(&a, 8, time) == DXL_OK && group.members[1]->info.id == 8);
    CHECK(!a.identified && f.bus.tx[4] == 7 && f.bus.tx[10] == 8);
    response(8, (uint8_t[]){0x06,4,45}, 3);
    CHECK(DXL_Ping(&a, &info, time) == DXL_OK && info.id == 8);
    response(8, (uint8_t[]){2}, 1);
    CHECK(XM430_ReadStatusReturnLevel(&a, &level, time) == DXL_OK);
    f.size = 0;
    CHECK(XM430_WriteID(&a, 9, time) == DXL_ERR_RX_TIMEOUT);
    CHECK(!a.identified && a.info.id == 8);
    CHECK(!f.orderingFault && !f.gpio.state);
    return 0;
}
