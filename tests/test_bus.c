#include "fake.h"
#include "my_dynamixel.h"
#include <math.h>

static ServoXM4340 axes[9];
static const uint8_t ids[] = {0, 7, 4, 12, 34, 51, 100, 252, 9};

static void initialize(void)
{
    fake_init();
    for (int i = 0; i < 9; ++i)
        DXL_InitServo(&axes[i], ids[i], &f.uart, &f.gpio, 1);
}

static void measurements(int n)
{
    f.size = 0;
    for (int i = 0; i < n; ++i)
        fake_status(ids[i], 0, (uint8_t[]){(uint8_t)(-2 - i), 0xff}, 2);
}

int main(void)
{
    initialize();
    DXL_Bus *b = &f.bus;
    CHECK(DXL_AttachBus(b, axes, 9, NULL) == DXL_ERR_INVALID_PARAM);
    CHECK(DXL_AttachBus(b, axes, 16, fake_now) == DXL_ERR_INVALID_PARAM);
    axes[8].ID = 0;
    CHECK(DXL_AttachBus(b, axes, 9, fake_now) == DXL_ERR_DUPLICATE_ID);
    axes[8].ID = ids[8];
    axes[8].ctrlPin = 4;
    CHECK(DXL_AttachBus(b, axes, 9, fake_now) == DXL_ERR_INVALID_PARAM);
    axes[8].ctrlPin = 1;
    CHECK(DXL_AttachBus(b, axes, 9, fake_now) == DXL_OK);
    CHECK(!servo_BroadcastSinglePing(axes) && !f.txCalls);
    CHECK(DXL_SetIDUntil(axes, 7, 1000) == DXL_ERR_DUPLICATE_ID);
    fake_status(7, 0, (uint8_t[]){0xfc, 3, 45}, 3);
    CHECK(servo_SinglePing(&axes[1]) && axes[1].ModelNumber == 1020 && axes[1].FirmwareVersion == 45);
    CHECK(b->diag.expectedMask == 2 && b->diag.receivedMask == 2);
    f.size = 0;
    fake_status(0, 0, (uint8_t[]){1}, 1);
    CHECK(getServo_StatusReturnLevel(axes, 1));
    uint32_t rx = f.rxCalls;
    CHECK(setServo_TorqueENA(axes, 0, 1) && f.rxCalls == rx && b->tx[8] == 64);
    f.size = 0;
    fake_status(7, 0, NULL, 0);
    CHECK(setServo_TorqueENA(axes + 1, 0, 1) && f.rxCalls == rx + 1);

    float out[9] = {0};
    f.step = 17;
    measurements(9);
    CHECK(syncRead_PresentCurrent(axes, 9, out, 1));
    CHECK(DXL_GetLastDiag(b)->receivedMask == 0x1ff && b->diag.txBytes == 23);
    CHECK(axes[8].PresentCurrent == -10 && out[0] == -2 * DXL_CUR_RESOLUTION);
    CHECK(b->tx[7] == 0x82 && b->tx[8] == 126 && b->tx[19] == 252);
    out[0] = 27;
    axes[0].PresentCurrent = 33;
    axes[0].Response.params[0] = 99;
    f.reply[f.size - 1] ^= 1;
    CHECK(!syncRead_PresentCurrent(axes, 9, out, 1));
    CHECK(b->diag.result == DXL_ERR_CRC && b->diag.receivedMask == 0xff);
    CHECK(out[0] == 27 && axes[0].PresentCurrent == 33 && axes[0].Response.params[0] == 99);
    CHECK(b->diag.consecutiveFailures == 1 && DXL_RecoverBus(b) == DXL_OK);
    f.size = 0;
    fake_status(0, 0, (uint8_t[]){0x9c, 0}, 2);
    CHECK(getServo_CurrentLimit(axes, 1) && axes[0].CurrentLimit == 156);
    CHECK(b->diag.consecutiveFailures == 1);
    measurements(8);
    CHECK(!syncRead_PresentCurrent(axes, 9, out, 1) && b->diag.result == DXL_ERR_RX_TIMEOUT);
    CHECK(b->diag.consecutiveFailures == 2 && b->diag.elapsedUs < 1010);
    CHECK(DXL_RecoverBus(b) == DXL_OK);
    measurements(2);
    fake_status(7, 0, (uint8_t[]){0, 0}, 2);
    CHECK(!syncRead_PresentCurrent(axes, 9, out, 1) && b->diag.result == DXL_ERR_DUPLICATE_ID);
    CHECK(DXL_RecoverBus(b) == DXL_OK);
    measurements(2);
    fake_status(4, 0x80, (uint8_t[]){0, 0}, 2);
    CHECK(!syncRead_PresentCurrent(axes, 9, out, 1) && b->diag.result == DXL_ERR_HW_ALERT);
    CHECK(b->diag.deviceError[2] == 0x80 && axes[2].state == SERVO_SHUTDOWN);
    CHECK(DXL_RecoverBus(b) == DXL_OK);
    f.size = 0;
    fake_status(4, 0x80, (uint8_t[]){4}, 1);
    CHECK(getServo_HardwareErrorStatus(axes + 2, 1) && axes[2].HardwareErrorStatus == 4);
    CHECK(axes[2].state == SERVO_SHUTDOWN);
    measurements(9);
    CHECK(syncRead_PresentCurrent(axes, 9, out, 1) && b->diag.consecutiveFailures == 0);
    uint32_t calls = f.txCalls;
    float goals[9] = {-5.38f};
    CHECK(DXL_WriteGoalCurrentUntil(b, goals, 9, f.now + 200) == DXL_ERR_LIMIT);
    for (int i = 1; i < 9; ++i) {
        axes[i].CurrentLimitKnown = true;
        axes[i].CurrentLimit = 20;
    }
    goals[8] = NAN;
    CHECK(DXL_WriteGoalCurrentUntil(b, goals, 9, f.now + 200) == DXL_ERR_LIMIT);
    goals[8] = -53.9f;
    CHECK(DXL_WriteGoalCurrentUntil(b, goals, 9, f.now + 200) == DXL_ERR_LIMIT);
    CHECK(f.txCalls == calls);
    rx = f.rxCalls;
    goals[8] = 2.69f;
    CHECK(DXL_WriteGoalCurrentUntil(b, goals, 9, f.now + 200) == DXL_OK);
    CHECK(f.rxCalls == rx && b->diag.txBytes == 41 && b->tx[7] == 0x83);
    CHECK(b->tx[8] == 102 && b->tx[13] == 0xfe && b->tx[14] == 0xff && b->tx[37] == 1);
    CHECK(!f.orderingFault && !f.gpio.state);
    return 0;
}
