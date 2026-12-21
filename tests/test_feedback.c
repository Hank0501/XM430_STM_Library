#include "fake.h"
#include "my_dynamixel.h"
#include <string.h>

static ServoXM4340 axes[9];
static DXL_FeedbackFrame frame;
static uint8_t firmware, error, missing, wrong, badCRC, truncate, badModel;

static const uint8_t sample[10] = {
    0xfe, 0xff,                   /* -2 */
    0xff, 0xff, 0xfd, 0xff,       /* -131073, requires stuffing in standard mode */
    0x00, 0x08, 0x00, 0x00        /* 2048 */
};

static void respond(const uint8_t *tx, uint16_t n)
{
    f.size = 0;
    uint8_t id = tx[4];
    if (missing && id == missing)
        return;
    if (tx[7] == INSTRUCTION_PING) {
        uint8_t model[] = {badModel ? 0 : 0xfc, 3, id == 8 ? firmware : 45};
        fake_status(id, 0, model, 3);
    } else if (tx[7] == INSTRUCTION_READ) {
        switch (tx[8]) {
        case 68: fake_status(id, 0, (uint8_t[]){2}, 1); break;
        case 9:  fake_status(id, 0, (uint8_t[]){0, 4, 0}, 3); break;
        case 38: fake_status(id, 0, (uint8_t[]){0xa9, 4}, 2); break;
        default: f.orderingFault = true;
        }
    } else if (tx[7] == INSTRUCTION_SYNC_READ || tx[7] == INSTRUCTION_FAST_SYNC_READ) {
        if (n != 23 || id != 254 || dxl_u16(tx + 8) != 126 || dxl_u16(tx + 10) != 10)
            f.orderingFault = true;
        bool fast = tx[7] == INSTRUCTION_FAST_SYNC_READ;
        if (fast) {
            memcpy(f.reply, (uint8_t[]){255,255,253,0,254,127,0,85}, 8);
            f.size = 8;
        }
        for (int i = 1; i <= 9; ++i) {
            if (tx[11 + i] != i)
                f.orderingFault = true;
            uint8_t dev = wrong == i ? 1 : (uint8_t)i;
            uint8_t err = i == 4 ? error : 0;
            if (fast) {
                f.reply[f.size++] = err;
                f.reply[f.size++] = dev;
                memcpy(f.reply + f.size, sample, sizeof sample);
                f.size += sizeof sample;
                uint16_t crc = updateCRC(0, f.reply, f.size);
                f.reply[f.size++] = (uint8_t)crc;
                f.reply[f.size++] = (uint8_t)(crc >> 8);
            } else {
                fake_status(dev, err, sample, sizeof sample);
            }
        }
        if (badCRC)
            f.reply[f.size - 1] ^= 1;
        if (truncate)
            --f.size;
    } else if (tx[7] != INSTRUCTION_SYNC_WRITE) {
        f.orderingFault = true;
    }
}

static DXL_Result setup(uint8_t fw)
{
    fake_init();
    f.respond = respond;
    f.step = 3;
    error = missing = wrong = badCRC = truncate = badModel = 0;
    firmware = fw;
    for (int i = 0; i < 9; ++i)
        DXL_InitServo(axes + i, i + 1, &f.uart, &f.gpio, 1);
    return DXL_AttachBus(&f.bus, axes, 9, fake_now);
}

int main(void)
{
    DXL_Bus *b = &f.bus;
    CHECK(setup(44) == DXL_OK);
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 200) == DXL_ERR_DEADLINE);
    CHECK(!f.txCalls && !f.rxCalls && !b->recoveryRequired && b->diag.minRxBytes == 189);
    CHECK(DXL_ReadFeedbackUntil(b, &frame, 1000) == DXL_OK);
    CHECK(b->tx[7] == 0x82 && b->diag.rxBytes == 198 && b->diag.receivedMask == 511);
    CHECK(frame.count == 9 && frame.axis[8].id == 9);
    CHECK(frame.axis[8].rawCurrent == -2 && frame.axis[8].rawPosition == 2048);
    CHECK(frame.axis[8].rawVelocity == -131073 && axes[8].PresentVelocity == -131073);
    CHECK(axes[8].Response.RxBuffer[4] == 9 && !f.orderingFault);
    CHECK(DXL_ProbeFeedbackUntil(b, true, f.now + 5000) == DXL_OK);
    CHECK(!b->fastSyncRead && b->tx[7] == 0x82 && axes[7].FirmwareVersion == 44);
    CHECK(axes[8].CurrentLimitKnown && axes[8].CurrentLimit == 1193 && axes[8].DriveMode == 4);
    CHECK(setup(45) == DXL_OK);
    CHECK(DXL_ProbeFeedbackUntil(b, true, 5000) == DXL_OK && b->fastSyncRead);
    CHECK(f.txCalls == 37 && !f.orderingFault);
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 1000) == DXL_OK);
    CHECK(b->tx[7] == 0x8a && b->diag.rxBytes == 134 && b->diag.receivedMask == 511);
    CHECK(frame.axis[8].rawVelocity == -131073 && axes[8].Response.length == 0);
    CHECK(frame.axis[0].position_deg == 2048 * DXL_POS_RESOLUTION);
    CHECK(frame.axis[1].current_mA == -2 * DXL_CUR_RESOLUTION);
    CHECK(frame.axis[2].velocity_rpm == -131073 * DXL_VEL_RESOLUTION);
    CHECK(DXL_WriteGoalCurrentUntil(b, (float[9]){0}, 9, f.now + 200) == DXL_OK);
    CHECK(f.txCalls == 39 && f.rxCalls == 38 && !f.gpio.state);
    frame.axis[0].id = 55;
    axes[0].PresentVelocity = 29;
    badCRC = 1;
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 1000) == DXL_ERR_CRC);
    CHECK(!b->diag.receivedMask && frame.axis[0].id == 55 && axes[0].PresentVelocity == 29);
    CHECK(f.txCalls == 40 && b->fastSyncRead);
    CHECK(DXL_WriteGoalCurrentUntil(b, (float[9]){0}, 9, f.now + 200) == DXL_ERR_RECOVERY);
    CHECK(DXL_RecoverBus(b) == DXL_OK);
    badCRC = 0;
    truncate = 1;
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 500) == DXL_ERR_RX_TIMEOUT);
    CHECK(!b->diag.receivedMask && DXL_RecoverBus(b) == DXL_OK);
    truncate = 0;
    wrong = 4;
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 500) == DXL_ERR_DUPLICATE_ID);
    CHECK(!b->diag.receivedMask && DXL_RecoverBus(b) == DXL_OK);
    wrong = 0;
    error = 0x80;
    CHECK(DXL_ReadFeedbackUntil(b, &frame, f.now + 500) == DXL_ERR_HW_ALERT);
    CHECK(b->diag.deviceError[3] == 0x80 && b->diag.consecutiveFailures == 4);
    CHECK(frame.axis[0].id == 55 && axes[0].PresentVelocity == 29);
    CHECK(setup(45) == DXL_OK);
    badCRC = 1;
    CHECK(DXL_ProbeFeedbackUntil(b, true, 5000) == DXL_ERR_CRC);
    CHECK(!b->fastSyncRead && !axes[0].CurrentLimitKnown && f.txCalls == 37);
    CHECK(setup(45) == DXL_OK);
    missing = 8;
    CHECK(DXL_ProbeFeedbackUntil(b, true, 2000) == DXL_ERR_RX_TIMEOUT);
    CHECK(!b->fastSyncRead && !axes[0].CurrentLimitKnown);
    CHECK(setup(45) == DXL_OK);
    badModel = 1;
    CHECK(DXL_ProbeFeedbackUntil(b, true, 2000) == DXL_ERR_UNSUPPORTED && f.txCalls == 1);
    CHECK(setup(45) == DXL_OK);
    CHECK(DXL_ProbeFeedbackUntil(b, false, 2000) == DXL_OK && !b->fastSyncRead);
    return 0;
}
