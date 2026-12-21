#include "fake.h"
#include "my_dynamixel.h"
#include <string.h>

static DXL_Device devices[3];
static DXL_Group group;
static const uint8_t ids[] = {7, 2, 11};

static void pair_data(void)
{
    f.size = 0;
    fake_status(11, 0, (uint8_t[]){0xfe, 0xff}, 2);
    fake_status(7, 0, (uint8_t[]){0x34, 0x12}, 2);
}

int main(void)
{
    fake_init();
    DXL_Bus *b = &f.bus;
    DXL_Time limit = DXL_TimeoutMs(1);
    DXL_DeviceInfo info;
    fake_status(7, 0, (uint8_t[]){0xfc, 3, 45}, 3);
    CHECK(DXL_FindSingle(b, &info, limit) == DXL_OK && info.id == 7 && info.modelNumber == 1020);
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(DXL_DeviceInit(&devices[i], b, ids[i]) == DXL_OK);
        f.size = 0;
        fake_status(ids[i], 0, (uint8_t[]){0x34, 0x12, 55}, 3);
        CHECK(DXL_Ping(&devices[i], &info, limit) == DXL_OK && info.modelNumber == 0x1234);
    }
    CHECK(DXL_FindSingle(b, &info, limit) == DXL_ERR_INVALID_PARAM);
    DXL_Device *members[] = {devices + 2, devices};
    CHECK(DXL_GroupInit(&group, members, 2) == DXL_OK);
    uint8_t out[8] = {0};
    uint32_t calls = f.txCalls;
    CHECK(DXL_SyncReadBlock(&group, DXL_FAST, 0, 2, out, 4, limit) == DXL_ERR_UNSUPPORTED);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 0, 2, out, 3, limit) == DXL_ERR_BUFFER_FULL);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 0, 0, out, 4, limit) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_ReadBlock(devices, 65535, out, 2, limit) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_ReadBlock(devices, 0, out, SIZE_MAX, limit) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_ReadBlock(devices, 0, out, 1, DXL_TimeoutUs(0)) == DXL_ERR_DEADLINE);
    CHECK(DXL_SyncWriteBlock(&group, 12, 2, out, 5, limit) == DXL_ERR_INVALID_PARAM);
    CHECK(f.txCalls == calls && f.rxCalls == calls);

    pair_data();
    f.now = UINT32_MAX - 10;
    out[4] = 77;
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 0x123, 2, out, sizeof out, limit) == DXL_OK);
    CHECK(f.bus.tx[7] == 0x82 && dxl_u16(b->tx + 8) == 0x123 && dxl_u16(b->tx + 10) == 2);
    CHECK(b->tx[12] == 11 && b->tx[13] == 7 && b->diag.txBytes == 16);
    CHECK(DXL_DecodeInt16(out) == -2 && DXL_DecodeInt16(out + 2) == 0x1234 && out[4] == 77);

    out[0] = 55;
    f.reply[f.size - 1] ^= 1;
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 4, 2, out, 4, limit) == DXL_ERR_CRC);
    DXL_Diag diag;
    CHECK(DXL_GetLastDiag(b, &diag) == DXL_OK && diag.receivedMask == 1 && diag.expectedMask == 3);
    CHECK(out[0] == 55 && b->recoveryRequired && diag.consecutiveFailures == 1);
    CHECK(DXL_ReadBlock(devices, 6, out, 1, limit) == DXL_ERR_RECOVERY && b->diag.result == DXL_ERR_CRC);
    CHECK(DXL_RecoverBus(b, limit) == DXL_OK);
    f.size = 0;
    fake_status(7, 0, (uint8_t[]){0xff, 0xff, 0xfd, 0xff}, 4);
    CHECK(DXL_ReadBlock(devices, 300, out, 4, limit) == DXL_OK && DXL_DecodeInt32(out) == -131073);
    CHECK(dxl_u16(b->tx + 8) == 300 && b->diag.consecutiveFailures == 1);
    f.size = 0;
    fake_status(11, 0, out, 2);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 4, 2, out, 4, limit) == DXL_ERR_RX_TIMEOUT);
    CHECK(b->diag.consecutiveFailures == 2 && DXL_RecoverBus(b, limit) == DXL_OK);
    fake_status(11, 0, out, 2);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 4, 2, out, 4, limit) == DXL_ERR_DUPLICATE_ID);
    CHECK(DXL_RecoverBus(b, limit) == DXL_OK);
    pair_data();
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 4, 2, out, 4, limit) == DXL_OK);
    CHECK(!b->diag.consecutiveFailures);
    calls = f.rxCalls;
    CHECK(DXL_SyncWriteBlock(&group, 0x223, 2, out, 4, limit) == DXL_OK);
    CHECK(f.rxCalls == calls && b->tx[7] == 0x83 && b->tx[12] == 11 && b->tx[15] == 7);
    CHECK(dxl_u16(b->tx + 8) == 0x223 && dxl_u16(b->tx + 16) == 0x1234);
    CHECK(DXL_WriteBlock(devices, 300, out, 4, DXL_TX_ONLY, limit) == DXL_OK && f.rxCalls == calls);
    f.size = 0;
    fake_status(7, 0, NULL, 0);
    CHECK(DXL_WriteBlock(devices, 300, out, 4, DXL_WAIT_STATUS, limit) == DXL_OK);
    CHECK(f.rxCalls == calls + 1 && !f.orderingFault && !f.gpio.state);
    return 0;
}
