/**
 * @file my_dynamixel.c
 * @brief XM430 control-table access and compatibility entry points.
 */
#include "xm430_bus.h"
#include <limits.h>
#include <math.h>

void DXL_InitServo(volatile ServoXM4340 *s, uint8_t id, UART_HandleTypeDef *uart,
                   GPIO_TypeDef *port, uint16_t pin)
{
    if (s)
        *s = (ServoXM4340){.ID = id, .huart = uart, .ctrlPort = port, .ctrlPin = pin,
                           .StatusReturnLevel = 2, .state = SERVO_OFFLINE};
}

static uint32_t until(const volatile ServoXM4340 *s, uint32_t ms)
{
    if (!s || !s->bus || !s->bus->nowUs)
        return 0;
    uint32_t us = ms > INT32_MAX / 1000u ? INT32_MAX : ms * 1000u;
    return s->bus->nowUs() + us;
}

bool servo_SinglePing(volatile ServoXM4340 *s)
{
    return DXL_PingUntil(s, until(s, 10)) == DXL_OK;
}

void servo_FactoryReset(volatile ServoXM4340 *s, uint8_t id, uint8_t option)
{
    (void)DXL_FactoryResetUntil(s, id, option, until(s, 1000));
}

void setServo_BaudRate(volatile ServoXM4340 *s, uint8_t baud)
{
    (void)DXL_SetBaudRateUntil(s, baud, until(s, 10));
}

void setServo_ID(volatile ServoXM4340 *s, uint8_t id)
{
    (void)DXL_SetIDUntil(s, id, until(s, 10));
}

static bool read_register(volatile ServoXM4340 *s, uint16_t addr, uint8_t width,
                          uint32_t ms, uint32_t *value)
{
    if (dxl_read(s, 1, addr, width, false, until(s, ms)) != DXL_OK)
        return false;
    *value = dxl_value(s->Response.params, width);
    return true;
}

#define GET_REGISTER(name, reg, field, type)                                         \
    bool getServo_##name(volatile ServoXM4340 *s, uint32_t ms)                        \
    {                                                                                 \
        uint32_t v;                                                                   \
        if (!read_register(s, reg##_ADDR_LB, reg##_ByteSize, ms, &v))                 \
            return false;                                                             \
        s->field = (type)v;                                                           \
        return true;                                                                  \
    }

GET_REGISTER(Shutdown, Shutdown, Shutdown, uint8_t)
GET_REGISTER(OperatingMode, OperatingMode, OperatingMode, uint8_t)
GET_REGISTER(TorqueENA, TorqueEnable, TorqueENA, uint8_t)
GET_REGISTER(GoalCurrent, GoalCurrent, GoalCurrent, int16_t)
GET_REGISTER(GoalVelocity, GoalVelocity, GoalVelocity, int32_t)
GET_REGISTER(VelocityLimit, VelocityLimit, VelocityLimit, uint32_t)
GET_REGISTER(GoalPWM, GoalPWM, GoalPWM, int16_t)
GET_REGISTER(PWMLimit, PWMLimit, PWMLimit, uint16_t)
GET_REGISTER(ProfileAcceleration, ProfileAcceleration, ProfileAcceleration, uint32_t)
GET_REGISTER(ProfileVelocity, ProfileVelocity, ProfileVelocity, uint32_t)
GET_REGISTER(DriveMode, DriveMode, DriveMode, uint8_t)
GET_REGISTER(ReturnDelayTime, ReturnDelayTime, ReturnDelay, uint8_t)
GET_REGISTER(Position_PGain, PositionPGain, Position_PGain, uint16_t)
GET_REGISTER(Position_DGain, PositionDGain, Position_DGain, uint16_t)
GET_REGISTER(FirmwareVersion, FirmwareVersion, FirmwareVersion, uint8_t)
GET_REGISTER(HardwareErrorStatus, HardwareErrorStatus, HardwareErrorStatus, uint8_t)

bool getServo_StatusReturnLevel(volatile ServoXM4340 *s, uint32_t ms)
{
    uint32_t v;
    if (!read_register(s, StatusReturnLevel_ADDR_LB, 1, ms, &v) || v > 2)
        return false;
    s->StatusReturnLevel = (uint8_t)v;
    return true;
}

bool getServo_BaudRate(volatile ServoXM4340 *s, uint32_t ms)
{
    static const int rates[] = {9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000};
    uint32_t v;
    if (!read_register(s, BaudRate_ADDR_LB, 1, ms, &v) || v >= sizeof rates / sizeof rates[0])
        return false;
    s->BaudRate = rates[v];
    return true;
}

bool getServo_CurrentLimit(volatile ServoXM4340 *s, uint32_t ms)
{
    uint32_t v;
    if (!s)
        return false;
    s->CurrentLimitKnown = false;
    if (!read_register(s, CurrentLimit_ADDR_LB, 2, ms, &v) || v > XM430_CURRENT_MAX)
        return false;
    s->CurrentLimit = (uint16_t)v;
    s->CurrentLimitKnown = true;
    return true;
}

#define SET_REGISTER(name, reg, type)                                                 \
    bool setServo_##name(volatile ServoXM4340 *s, type v, uint32_t ms)                 \
    {                                                                                 \
        return dxl_write(s, reg##_ADDR_LB, reg##_ByteSize, v, until(s, ms)) == DXL_OK; \
    }

SET_REGISTER(OperatingMode, OperatingMode, uint8_t)
SET_REGISTER(TorqueENA, TorqueEnable, uint8_t)
SET_REGISTER(DriveMode, DriveMode, uint8_t)
SET_REGISTER(ReturnDelayTime, ReturnDelayTime, uint8_t)
SET_REGISTER(Position_PGain, PositionPGain, uint16_t)
SET_REGISTER(Position_DGain, PositionDGain, uint16_t)

static bool set_scaled(volatile ServoXM4340 *s, uint16_t address, uint8_t width,
                       float value, float resolution, int32_t min, int32_t max, uint32_t ms)
{
    uint32_t deadline = until(s, ms);
    int32_t raw;
    if ((min == 0 && value < 0) || !dxl_scale(value, resolution, min, max, &raw))
        return false;
    return dxl_write(s, address, width, (uint32_t)raw, deadline) == DXL_OK;
}

bool setServo_CurrentLimit(volatile ServoXM4340 *s, float mA, uint32_t ms)
{
    if (!s)
        return false;
    s->CurrentLimitKnown = false;  /* require readback before another goal */
    return set_scaled(s, CurrentLimit_ADDR_LB, 2, mA, DXL_CUR_RESOLUTION, 0, XM430_CURRENT_MAX, ms);
}

bool setServo_GoalCurrent(volatile ServoXM4340 *s, float mA, uint32_t ms)
{
    if (!s || !s->CurrentLimitKnown || fabsf(mA) > s->CurrentLimit * DXL_CUR_RESOLUTION)
        return false;
    return set_scaled(s, GoalCurrent_ADDR_LB, 2, mA, DXL_CUR_RESOLUTION,
                      -(int32_t)s->CurrentLimit, s->CurrentLimit, ms);
}

bool setServo_GoalPosition(volatile ServoXM4340 *s, float deg, uint32_t ms)
{
    return set_scaled(s, GoalPosition_ADDR_LB, 4, deg, DXL_POS_RESOLUTION, INT32_MIN, INT32_MAX, ms);
}

bool setServo_GoalVelocity(volatile ServoXM4340 *s, float rpm, uint32_t ms)
{
    return set_scaled(s, GoalVelocity_ADDR_LB, 4, rpm, DXL_VEL_RESOLUTION, INT32_MIN, INT32_MAX, ms);
}

bool setServo_VelocityLimit(volatile ServoXM4340 *s, float rpm, uint32_t ms)
{
    return set_scaled(s, VelocityLimit_ADDR_LB, 4, rpm, DXL_VEL_RESOLUTION, 0, 1023, ms);
}

bool setServo_GoalPWM(volatile ServoXM4340 *s, float percent, uint32_t ms)
{
    return set_scaled(s, GoalPWM_ADDR_LB, 2, percent, DXL_PWM_RESOLUTION, -885, 885, ms);
}

bool setServo_PWMLimit(volatile ServoXM4340 *s, float percent, uint32_t ms)
{
    return set_scaled(s, PWMLimit_ADDR_LB, 2, percent, DXL_PWM_RESOLUTION, 0, 885, ms);
}

bool setServo_ProfileAcceleration(volatile ServoXM4340 *s, uint16_t v, uint32_t ms)
{
    if (!s)
        return false;
    uint16_t max = (s->DriveMode & 4) ? ProfileAccelerationLimit_T_Based : ProfileAccelerationLimit_V_Based;
    return dxl_write(s, ProfileAcceleration_ADDR_LB, 4, v > max ? max : v, until(s, ms)) == DXL_OK;
}

bool setServo_ProfileVelocity(volatile ServoXM4340 *s, uint16_t v, uint32_t ms)
{
    if (!s)
        return false;
    uint16_t max = (s->DriveMode & 4) ? ProfileVelocityLimit_T_Based : ProfileVelocityLimit_V_Based;
    return dxl_write(s, ProfileVelocity_ADDR_LB, 4, v > max ? max : v, until(s, ms)) == DXL_OK;
}

static bool present(volatile ServoXM4340 *s, int n, float *out, uint32_t ms,
                    uint8_t addr, uint8_t width, bool group)
{
    if (!out || dxl_read(s, n, addr, width, group, until(s, ms)) != DXL_OK)
        return false;
    for (int i = 0; i < n; ++i) {
        uint32_t v = dxl_value(s[i].Response.params, width);
        switch (addr) {
        case PresentPosition_ADDR_LB:
            s[i].PresentPosition = (int32_t)v;
            out[i] = (int32_t)v * DXL_POS_RESOLUTION;
            break;
        case PresentVelocity_ADDR_LB:
            s[i].PresentVelocity = (int32_t)v;
            out[i] = (int32_t)v * DXL_VEL_RESOLUTION;
            break;
        case PresentCurrent_ADDR_LB:
            s[i].PresentCurrent = (int16_t)v;
            out[i] = (int16_t)v * DXL_CUR_RESOLUTION;
            break;
        case PresentPWM_ADDR_LB:
            s[i].PresentPWM = (int16_t)v;
            out[i] = (int16_t)v * DXL_PWM_RESOLUTION;
            break;
        }
    }
    return true;
}

bool getServo_PresentPosition(volatile ServoXM4340 *s, uint32_t ms, float *out)
{
    return present(s, 1, out, ms, PresentPosition_ADDR_LB, 4, false);
}

bool syncRead_PresentPosition(volatile ServoXM4340 *s, int n, float *out, uint32_t ms)
{
    return present(s, n, out, ms, PresentPosition_ADDR_LB, 4, true);
}

bool getServo_PresentVelocity(volatile ServoXM4340 *s, uint32_t ms, float *out)
{
    return present(s, 1, out, ms, PresentVelocity_ADDR_LB, 4, false);
}

bool syncRead_PresentVelocity(volatile ServoXM4340 *s, int n, float *out, uint32_t ms)
{
    return present(s, n, out, ms, PresentVelocity_ADDR_LB, 4, true);
}

bool getServo_PresentCurrent(volatile ServoXM4340 *s, uint32_t ms, float *out)
{
    return present(s, 1, out, ms, PresentCurrent_ADDR_LB, 2, false);
}

bool syncRead_PresentCurrent(volatile ServoXM4340 *s, int n, float *out, uint32_t ms)
{
    return present(s, n, out, ms, PresentCurrent_ADDR_LB, 2, true);
}

bool getServo_PresentPWM(volatile ServoXM4340 *s, uint32_t ms, float *out)
{
    return present(s, 1, out, ms, PresentPWM_ADDR_LB, 2, false);
}

bool syncRead_ID(volatile ServoXM4340 *s, int n, uint32_t ms)
{
    if (dxl_read(s, n, ID_ADDR_LB, 1, true, until(s, ms)) != DXL_OK)
        return false;
    for (int i = 0; i < n; ++i)
        if (s[i].ID != s[i].Response.params[0])
            return false;
    return true;
}

bool getServo_SyncRead(volatile ServoXM4340 *s, int n, uint8_t lo, uint8_t hi,
                       uint8_t width, uint32_t ms)
{
    return dxl_read(s, n, (uint16_t)(lo | (hi << 8)), width, true, until(s, ms)) == DXL_OK;
}

void setServo_SyncWrite(volatile ServoXM4340 *s, int n, uint8_t lo, uint8_t hi,
                        uint8_t width, uint32_t *values)
{
    (void)dxl_sync_write(s, n, (uint16_t)(lo | (hi << 8)), width, values, until(s, 10));
}

void syncWrite_GoalPosition(volatile ServoXM4340 *s, int n, const float *deg)
{
    (void)dxl_write_goals(s, n, deg, false, until(s, 10));
}

void syncWrite_GoalCurrent(volatile ServoXM4340 *s, int n, const float *mA)
{
    (void)dxl_write_goals(s, n, mA, true, until(s, 10));
}
