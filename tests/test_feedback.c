#include "fake.h"
#include "my_dynamixel.h"
#include <string.h>

static DXL_Device axes[9];
static DXL_Group group;
static uint8_t out[9 * DXL_MAX_DATA];
static uint8_t alert, wrong, badCRC, truncate;

static void respond(const uint8_t *tx, uint16_t n)
{
    f.size = 0;
    bool fast = tx[7] == INSTRUCTION_FAST_SYNC_READ;
    uint8_t width = tx[10];
    unsigned count = n - 14;
    if (fast) {
        memcpy(f.reply, (uint8_t[]){255,255,253,0,254,0,0,85}, 8);
        f.size = 8;
        unsigned length = 1 + count * (width + 4);
        f.reply[5] = (uint8_t)length;
        f.reply[6] = (uint8_t)(length >> 8);
    }
    for (unsigned i = 0; i < count; ++i) {
        uint8_t id = tx[12 + i];
        uint8_t data[DXL_MAX_DATA] = {255,255,253,0};
        data[width - 1] = id;
        if (wrong == id)
            id = tx[12];
        uint8_t error = id == alert ? 0x80 : 0;
        if (fast) {
            f.reply[f.size++] = error;
            f.reply[f.size++] = id;
            memcpy(f.reply + f.size, data, width);
            f.size += width;
            uint16_t crc = updateCRC(0, f.reply, f.size);
            f.reply[f.size++] = (uint8_t)crc;
            f.reply[f.size++] = (uint8_t)(crc >> 8);
        } else {
            fake_status(id, error, data, width);
        }
    }
    if (badCRC)
        f.reply[f.size - 1] ^= 1;
    if (truncate)
        --f.size;
}

static DXL_Result read_fast(void)
{
    return DXL_SyncReadBlock(&group, DXL_FAST, 126, 10, out, sizeof out, DXL_TimeoutMs(1));
}

int main(void)
{
    fake_init();
    DXL_Bus *b = &f.bus;
    DXL_Time time = DXL_TimeoutMs(2);
    DXL_Device *members[9];
    DXL_DeviceInfo info;
    for (int i = 0; i < 9; ++i) {
        members[i] = axes + i;
        CHECK(DXL_DeviceInit(axes + i, b, i + 1) == DXL_OK);
        f.size = 0;
        fake_status(i + 1, 0, (uint8_t[]){0xfc, 3, i == 8 ? 44 : 45}, 3);
        CHECK(DXL_Ping(axes + i, &info, time) == DXL_OK);
    }
    CHECK(DXL_GroupInit(&group, members, 9) == DXL_OK);
    f.step = 3;
    f.respond = respond;
    CHECK(read_fast() == DXL_ERR_UNSUPPORTED && f.txCalls == 9);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 126, 10, out, sizeof out,
                            DXL_TimeoutUs(200)) == DXL_ERR_DEADLINE);
    CHECK(f.txCalls == 9 && b->diag.minRxBytes == 189 && !b->recoveryRequired);
    CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 126, 10, out, sizeof out, time) == DXL_OK);
    CHECK(b->diag.rxBytes == 198 && b->diag.receivedMask == 511 && out[89] == 9);
    DXL_Group pair;
    CHECK(DXL_GroupInit(&pair, (DXL_Device *[]){axes + 4, axes}, 2) == DXL_OK);
    CHECK(DXL_SyncReadBlock(&pair, DXL_FAST, 132, 4, out, sizeof out, time) == DXL_OK);
    CHECK(out[3] == 5 && out[7] == 1 && b->tx[7] == 0x8a && b->diag.rxBytes == 24);
    f.respond = NULL;
    f.size = 0;
    fake_status(9, 0, (uint8_t[]){0xfc, 3, 45}, 3);
    CHECK(DXL_Ping(axes + 8, &info, time) == DXL_OK);
    f.respond = respond;
    CHECK(read_fast() == DXL_OK && b->diag.mode == DXL_FAST && b->diag.rxBytes == 134);
    CHECK(b->diag.txBytes == 23 && out[89] == 9 && out[2] == 253);
    uint8_t saved[sizeof out];
    for (unsigned w = 12; w <= DXL_MAX_DATA; ++w) {
        CHECK(DXL_SyncReadBlock(&group, DXL_STANDARD, 124, w, saved, sizeof saved, time) == DXL_OK);
        CHECK(b->tx[7] == 0x82 && b->diag.rxBytes == 9 * (w + 12));
        CHECK(DXL_SyncReadBlock(&group, DXL_FAST, 124, w, out, sizeof out, time) == DXL_OK);
        CHECK(b->tx[7] == 0x8a && b->diag.rxBytes == 8 + 9 * (w + 4));
        CHECK(!memcmp(saved, out, 9 * w));
    }
    memset(out, 55, sizeof out);
    badCRC = 1;
    CHECK(read_fast() == DXL_ERR_CRC && !b->diag.receivedMask && out[0] == 55);
    CHECK(DXL_RecoverBus(b, time) == DXL_OK);
    badCRC = 0;
    truncate = 1;
    CHECK(read_fast() == DXL_ERR_RX_TIMEOUT && DXL_RecoverBus(b, time) == DXL_OK);
    truncate = 0;
    wrong = 4;
    CHECK(read_fast() == DXL_ERR_DUPLICATE_ID && DXL_RecoverBus(b, time) == DXL_OK);
    wrong = 0;
    alert = 7;
    CHECK(read_fast() == DXL_ERR_HW_ALERT && b->diag.deviceError[6] == 0x80);
    CHECK(!b->diag.receivedMask && b->diag.consecutiveFailures == 4 && out[0] == 55);
    CHECK(!f.orderingFault && !f.gpio.state);
    return 0;
}
