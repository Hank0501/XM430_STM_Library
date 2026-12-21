#include "fake.h"
#include "my_dynamixel.h"
#include <string.h>

/* The runner builds all translation units at both maximum settings.
 * Every three data bytes require one stuffing byte in a standard packet. */
static uint8_t payload[DXL_MAX_DEVICES * DXL_MAX_DATA];
static uint8_t output[sizeof payload + 1];
static DXL_Device devices[DXL_MAX_DEVICES];

static void fast_reply(void)
{
    uint16_t length = 1 + DXL_MAX_DEVICES * (4 + DXL_MAX_DATA);
    memcpy(f.reply, (uint8_t[]){255,255,253,0,254,(uint8_t)length,length >> 8,85}, 8);
    f.size = 8;
    for (unsigned i = 0; i < DXL_MAX_DEVICES; ++i) {
        f.reply[f.size++] = 0;
        f.reply[f.size++] = devices[i].info.id;
        memcpy(f.reply + f.size, payload + i * DXL_MAX_DATA, DXL_MAX_DATA);
        f.size += DXL_MAX_DATA;
        uint16_t crc = updateCRC(0, f.reply, f.size);
        f.reply[f.size++] = (uint8_t)crc;
        f.reply[f.size++] = (uint8_t)(crc >> 8);
    }
}

int main(void)
{
    fake_init();
    DXL_Group group;
    DXL_Device *members[DXL_MAX_DEVICES];
    DXL_Time time = DXL_TimeoutMs(30);
    for (unsigned i = 0; i < DXL_MAX_DEVICES; ++i) {
        DXL_DeviceInfo info;
        members[i] = devices + i;
        CHECK(DXL_DeviceInit(members[i], &f.bus, i + 1) == DXL_OK);
        f.size = 0;
        fake_status(i + 1, 0, (uint8_t[]){0xfc,3,45}, 3);
        CHECK(DXL_Ping(members[i], &info, time) == DXL_OK);
    }
    CHECK(DXL_GroupInit(&group, members, DXL_ARRAY_SIZE(members)) == DXL_OK);
    for (unsigned i = 0; i < sizeof payload; ++i)
        payload[i] = i % 3 == 2 ? 0xfd : 0xff;
    memset(output, 0x5a, sizeof output);
    f.step = 19;
    f.size = 0;
    for (unsigned i = 0; i < DXL_MAX_DEVICES; ++i)
        fake_status(i + 1, 0, payload + i * DXL_MAX_DATA, DXL_MAX_DATA);
    CHECK(f.size == DXL_RX_CAPACITY - 1);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 512, DXL_MAX_DATA, output,
                            sizeof payload - 1, time) == DXL_ERR_BUFFER_FULL);
    CHECK(f.txCalls == DXL_MAX_DEVICES && output[0] == 0x5a);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 512, DXL_MAX_DATA, output,
                            sizeof payload, time) == DXL_OK);
    CHECK(!memcmp(output, payload, sizeof payload) && output[sizeof payload] == 0x5a);
    CHECK(f.bus.diag.receivedMask == UINT16_MAX);

    memset(output, 0x5a, sizeof output);
    fast_reply();
    CHECK(DXL_SyncReadBlock(&group, DXL_FAST, 512, DXL_MAX_DATA, output,
                            sizeof output, time) == DXL_OK);
    CHECK(!memcmp(output, payload, sizeof payload) && output[sizeof payload] == 0x5a);
    CHECK(f.bus.diag.receivedMask == UINT16_MAX);
    CHECK(DXL_SyncWriteBlock(&group, 512, DXL_MAX_DATA, payload, sizeof payload, time) == DXL_OK);
    const unsigned wire = 14 + DXL_MAX_DEVICES * (1 + DXL_MAX_DATA + DXL_MAX_DATA / 3);
    CHECK(f.bus.diag.txBytes == wire && dxl_u16(f.bus.tx + 5) == wire - 7);
    CHECK(updateCRC(0, f.bus.tx, wire - 2) == dxl_u16(f.bus.tx + wire - 2));
    CHECK(!f.orderingFault);
    return 0;
}
