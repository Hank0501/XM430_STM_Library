#include "xm430.h"
#include "dxl_instruction.h"
#include "dxl_internal.h"
#include "xm430_policy.h"
#include <math.h>
#include <string.h>

static const uint32_t rates[] = {9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000};

float XM430_CurrentToMilliAmp(int16_t raw)
{
    return raw * XM430_MA_PER_UNIT;
}

float XM430_VelocityToRPM(int32_t raw)
{
    return raw * XM430_RPM_PER_UNIT;
}

float XM430_PositionToDegree(int32_t raw)
{
    return raw * XM430_DEG_PER_PULSE;
}

float XM430_PWMToPercent(int16_t raw)
{
    return raw * XM430_PERCENT_PER_UNIT;
}

bool XM430_SupportsFastSyncRead(const DXL_Device *device)
{
    return device && xm430_fast(device);
}

/* The public, typed functions below select a field. Both single and group
 * operations share these codecs and the same raw transaction implementation. */
typedef struct {
    uint16_t address;
    uint8_t width;
} Field;

static const Field regPresentPosition = {XM430_ADDR_PRESENT_POSITION, 4};
static const Field regPresentVelocity = {XM430_ADDR_PRESENT_VELOCITY, 4};
static const Field regPresentCurrent = {XM430_ADDR_PRESENT_CURRENT, 2};
static const Field regPresentPWM = {XM430_ADDR_PRESENT_PWM, 2};
static const Field regGoalPosition = {XM430_ADDR_GOAL_POSITION, 4};
static const Field regGoalVelocity = {XM430_ADDR_GOAL_VELOCITY, 4};
static const Field regGoalCurrent = {XM430_ADDR_GOAL_CURRENT, 2};
static const Field regGoalPWM = {XM430_ADDR_GOAL_PWM, 2};
static const Field regTorqueEnable = {XM430_ADDR_TORQUE_ENABLE, 1};
static const Field regOperatingMode = {XM430_ADDR_OPERATING_MODE, 1};
static const Field regDriveMode = {XM430_ADDR_DRIVE_MODE, 1};
static const Field regReturnDelayTime = {XM430_ADDR_RETURN_DELAY_TIME, 1};
static const Field regCurrentLimit = {XM430_ADDR_CURRENT_LIMIT, 2};
static const Field regVelocityLimit = {XM430_ADDR_VELOCITY_LIMIT, 4};
static const Field regPWMLimit = {XM430_ADDR_PWM_LIMIT, 2};
static const Field regProfileAcceleration = {XM430_ADDR_PROFILE_ACCELERATION, 4};
static const Field regProfileVelocity = {XM430_ADDR_PROFILE_VELOCITY, 4};
static const Field regPositionPGain = {XM430_ADDR_POSITION_P_GAIN, 2};
static const Field regPositionDGain = {XM430_ADDR_POSITION_D_GAIN, 2};
static const Field regID = {XM430_ADDR_ID, 1};
static const Field regBaudRate = {XM430_ADDR_BAUD_RATE, 1};
static const Field regFirmwareVersion = {XM430_ADDR_FIRMWARE_VERSION, 1};
static const Field regStatusReturnLevel = {XM430_ADDR_STATUS_RETURN_LEVEL, 1};
static const Field regShutdown = {XM430_ADDR_SHUTDOWN, 1};
static const Field regHardwareErrorStatus = {XM430_ADDR_HARDWARE_ERROR_STATUS, 1};
static const Field regPresentInputVoltage = {XM430_ADDR_PRESENT_INPUT_VOLTAGE, 2};
static const Field regPresentTemperature = {XM430_ADDR_PRESENT_TEMPERATURE, 1};

typedef union {
    uint8_t byte;
    uint16_t word;
    uint32_t dword;
    float physical;
    bool enabled;
} Value;

static DXL_Result decode(Field field, const uint8_t *bytes, Value *v)
{
    switch (field.address) {
    case XM430_ADDR_PRESENT_POSITION:
    case XM430_ADDR_GOAL_POSITION:
        v->physical = XM430_PositionToDegree(DXL_DecodeInt32(bytes));
        break;
    case XM430_ADDR_PRESENT_VELOCITY:
    case XM430_ADDR_GOAL_VELOCITY:
    case XM430_ADDR_VELOCITY_LIMIT:
        v->physical = XM430_VelocityToRPM(DXL_DecodeInt32(bytes));
        break;
    case XM430_ADDR_PRESENT_CURRENT:
    case XM430_ADDR_GOAL_CURRENT:
    case XM430_ADDR_CURRENT_LIMIT:
        if (field.address == XM430_ADDR_CURRENT_LIMIT && dxl_u16(bytes) > XM430_CURRENT_MAX)
            return DXL_ERR_LIMIT;
        v->physical = XM430_CurrentToMilliAmp(DXL_DecodeInt16(bytes));
        break;
    case XM430_ADDR_PRESENT_PWM:
    case XM430_ADDR_GOAL_PWM:
    case XM430_ADDR_PWM_LIMIT:
        v->physical = XM430_PWMToPercent(DXL_DecodeInt16(bytes));
        break;
    case XM430_ADDR_PRESENT_INPUT_VOLTAGE:
        v->physical = dxl_u16(bytes) * 0.1f;
        break;
    case XM430_ADDR_BAUD_RATE:
        if (bytes[0] >= DXL_ARRAY_SIZE(rates))
            return DXL_ERR_DEVICE;
        v->dword = rates[bytes[0]];
        break;
    case XM430_ADDR_TORQUE_ENABLE:
        if (bytes[0] > 1)
            return DXL_ERR_DEVICE;
        v->enabled = bytes[0] != 0;
        break;
    case XM430_ADDR_STATUS_RETURN_LEVEL:
        if (bytes[0] > 2)
            return DXL_ERR_DEVICE;
        v->byte = bytes[0];
        break;
    default:
        if (field.width == 1)
            v->byte = bytes[0];
        else if (field.width == 2)
            v->word = dxl_u16(bytes);
        else
            v->dword = (uint32_t)DXL_DecodeInt32(bytes);
        break;
    }
    return DXL_OK;
}

static DXL_Result read_values(const DXL_Group *g, bool sync, DXL_ReadMode mode,
                              Field field, void *out, size_t capacity, size_t stride, DXL_Time time)
{
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, g, time);
    if (rc != DXL_OK)
        return rc;
    if (!out)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);
    if (capacity < g->count)
        return dxl_finish(&t, DXL_ERR_BUFFER_FULL);
    for (size_t i = 0; i < g->count; ++i)
        if (!xm430_known(g->members[i]))
            return dxl_finish(&t, DXL_ERR_UNSUPPORTED);

    DXL_Device *d = g->members[0];
    if (field.address == XM430_ADDR_CURRENT_LIMIT)
        d->currentLimitKnown = false;
    if (field.address == XM430_ADDR_STATUS_RETURN_LEVEL)
        d->returnLevel = UINT8_MAX;

    Value decoded[DXL_MAX_DEVICES];
    rc = dxl_read_stage(&t, sync, mode, field.address, field.width);
    for (size_t i = 0; rc == DXL_OK && i < g->count; ++i)
        rc = decode(field, t.bus->staged[i].data, &decoded[i]);
    rc = dxl_finish(&t, rc);
    if (rc != DXL_OK)
        return rc;

    /* Only successful single-device configuration reads populate these caches. */
    if (field.address == XM430_ADDR_CURRENT_LIMIT) {
        d->currentLimit = dxl_u16(t.bus->staged[0].data);
        d->currentLimitKnown = true;
    } else if (field.address == XM430_ADDR_STATUS_RETURN_LEVEL) {
        d->returnLevel = decoded[0].byte;
    } else if (field.address == XM430_ADDR_FIRMWARE_VERSION) {
        d->info.firmwareVersion = decoded[0].byte;
    }
    for (size_t i = 0; i < g->count; ++i)
        memcpy((uint8_t *)out + i * stride, &decoded[i], stride);
    return DXL_OK;
}

static DXL_Result scaled(float value, float step, int32_t min, int32_t max, uint32_t *raw)
{
    if (!isfinite(value) || value < min * step || value > max * step)
        return DXL_ERR_LIMIT;
    float rounded = roundf(value / step);
    if (rounded < -2147483648.0f || rounded >= 2147483648.0f)
        return DXL_ERR_LIMIT;
    *raw = (uint32_t)(int32_t)rounded;
    return DXL_OK;
}

static DXL_Result encode(const DXL_Device *d, Field field, const Value *v, uint32_t *raw)
{
    switch (field.address) {
    case XM430_ADDR_GOAL_CURRENT:
        if (!d->currentLimitKnown)
            return DXL_ERR_LIMIT;
        return scaled(v->physical, XM430_MA_PER_UNIT, -(int32_t)d->currentLimit, d->currentLimit, raw);
    case XM430_ADDR_CURRENT_LIMIT:
        return scaled(v->physical, XM430_MA_PER_UNIT, 0, XM430_CURRENT_MAX, raw);
    case XM430_ADDR_GOAL_POSITION:
        return scaled(v->physical, XM430_DEG_PER_PULSE, -1048575, 1048575, raw);
    case XM430_ADDR_GOAL_VELOCITY:
        return scaled(v->physical, XM430_RPM_PER_UNIT, -XM430_VELOCITY_MAX, XM430_VELOCITY_MAX, raw);
    case XM430_ADDR_VELOCITY_LIMIT:
        return scaled(v->physical, XM430_RPM_PER_UNIT, 0, XM430_VELOCITY_MAX, raw);
    case XM430_ADDR_GOAL_PWM:
        return scaled(v->physical, XM430_PERCENT_PER_UNIT, -XM430_PWM_MAX, XM430_PWM_MAX, raw);
    case XM430_ADDR_PWM_LIMIT:
        return scaled(v->physical, XM430_PERCENT_PER_UNIT, 0, XM430_PWM_MAX, raw);
    case XM430_ADDR_BAUD_RATE:
        for (size_t i = 0; i < DXL_ARRAY_SIZE(rates); ++i)
            if (v->dword == rates[i]) {
                *raw = i;
                return DXL_OK;
            }
        return DXL_ERR_INVALID_PARAM;
    case XM430_ADDR_TORQUE_ENABLE:
        *raw = v->enabled ? 1u : 0u;
        return DXL_OK;
    case XM430_ADDR_PROFILE_ACCELERATION:
    case XM430_ADDR_PROFILE_VELOCITY:
        *raw = v->dword;
        return *raw <= 32767 ? DXL_OK : DXL_ERR_LIMIT;
    case XM430_ADDR_POSITION_P_GAIN:
    case XM430_ADDR_POSITION_D_GAIN:
        *raw = v->word;
        return *raw <= 16383 ? DXL_OK : DXL_ERR_LIMIT;
    case XM430_ADDR_OPERATING_MODE:
        if (v->byte != XM430_MODE_CURRENT && v->byte != XM430_MODE_VELOCITY &&
            v->byte != XM430_MODE_POSITION && v->byte != XM430_MODE_EXTENDED_POSITION &&
            v->byte != XM430_MODE_CURRENT_BASED_POSITION && v->byte != XM430_MODE_PWM)
            return DXL_ERR_INVALID_PARAM;
        break;
    case XM430_ADDR_DRIVE_MODE:
        if (v->byte & ~0x0du)
            return DXL_ERR_INVALID_PARAM;
        break;
    case XM430_ADDR_RETURN_DELAY_TIME:
        if (v->byte > 254)
            return DXL_ERR_LIMIT;
        break;
    default:
        break;
    }
    *raw = v->byte;
    return DXL_OK;
}

static DXL_Result write_values(const DXL_Group *g, bool sync, Field field, const void *values,
                               size_t count, size_t stride, DXL_Time time)
{
    DXL_Transaction t;
    DXL_Result rc = dxl_begin(&t, g, time);
    if (rc != DXL_OK)
        return rc;
    if (!values || count != g->count)
        return dxl_finish(&t, DXL_ERR_INVALID_PARAM);

    uint8_t bytes[DXL_MAX_DEVICES * 4];
    for (size_t i = 0; i < count; ++i) {
        const DXL_Device *d = g->members[i];
        if (!xm430_known(d))
            return dxl_finish(&t, DXL_ERR_UNSUPPORTED);
        Value value;
        memcpy(&value, (const uint8_t *)values + i * stride, stride);
        uint32_t raw;
        rc = encode(d, field, &value, &raw);
        if (rc != DXL_OK)
            return dxl_finish(&t, rc);
        for (size_t j = 0; j < field.width; ++j)
            bytes[i * field.width + j] = (uint8_t)(raw >> (8 * j));
    }
    uint8_t level = g->members[0]->returnLevel;
    if (!sync && level > 2)
        return dxl_finish(&t, DXL_ERR_UNSUPPORTED);
    rc = dxl_write_rows(&t, sync, field.address, field.width, bytes,
                        !sync && level == 2 ? DXL_WAIT_STATUS : DXL_TX_ONLY);
    return dxl_finish(&t, rc);
}

DXL_Result XM430_ReadPresentPosition(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentPosition, out, 1, sizeof *out, time);
}

DXL_Result XM430_SyncReadPresentPosition(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regPresentPosition, out, capacity, sizeof *out, time);
}

DXL_Result XM430_ReadPresentVelocity(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentVelocity, out, 1, sizeof *out, time);
}

DXL_Result XM430_SyncReadPresentVelocity(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regPresentVelocity, out, capacity, sizeof *out, time);
}

DXL_Result XM430_ReadPresentCurrent(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentCurrent, out, 1, sizeof *out, time);
}

DXL_Result XM430_SyncReadPresentCurrent(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regPresentCurrent, out, capacity, sizeof *out, time);
}

DXL_Result XM430_ReadPresentPWM(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentPWM, out, 1, sizeof *out, time);
}

DXL_Result XM430_SyncReadPresentPWM(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regPresentPWM, out, capacity, sizeof *out, time);
}

DXL_Result XM430_ReadGoalPosition(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regGoalPosition, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteGoalPosition(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regGoalPosition, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncWriteGoalPosition(DXL_Group *group, const float *values, size_t count, DXL_Time time)
{
    return write_values(group, true, regGoalPosition, values, count, sizeof *values, time);
}

DXL_Result XM430_ReadGoalVelocity(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regGoalVelocity, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteGoalVelocity(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regGoalVelocity, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncWriteGoalVelocity(DXL_Group *group, const float *values, size_t count, DXL_Time time)
{
    return write_values(group, true, regGoalVelocity, values, count, sizeof *values, time);
}

DXL_Result XM430_ReadGoalCurrent(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regGoalCurrent, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteGoalCurrent(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regGoalCurrent, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncWriteGoalCurrent(DXL_Group *group, const float *values, size_t count, DXL_Time time)
{
    return write_values(group, true, regGoalCurrent, values, count, sizeof *values, time);
}

DXL_Result XM430_ReadGoalPWM(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regGoalPWM, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteGoalPWM(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regGoalPWM, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncWriteGoalPWM(DXL_Group *group, const float *values, size_t count, DXL_Time time)
{
    return write_values(group, true, regGoalPWM, values, count, sizeof *values, time);
}

DXL_Result XM430_ReadTorqueEnable(DXL_Device *device, bool *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regTorqueEnable, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteTorqueEnable(DXL_Device *device, bool value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regTorqueEnable, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncReadTorqueEnable(DXL_Group *group, DXL_ReadMode mode, bool *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regTorqueEnable, out, capacity, sizeof *out, time);
}

DXL_Result XM430_SyncWriteTorqueEnable(DXL_Group *group, const bool *values, size_t count, DXL_Time time)
{
    return write_values(group, true, regTorqueEnable, values, count, sizeof *values, time);
}

DXL_Result XM430_ReadOperatingMode(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regOperatingMode, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteOperatingMode(DXL_Device *device, uint8_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regOperatingMode, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadDriveMode(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regDriveMode, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteDriveMode(DXL_Device *device, uint8_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regDriveMode, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadReturnDelayTime(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regReturnDelayTime, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteReturnDelayTime(DXL_Device *device, uint8_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regReturnDelayTime, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadCurrentLimit(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regCurrentLimit, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteCurrentLimit(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regCurrentLimit, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadVelocityLimit(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regVelocityLimit, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteVelocityLimit(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regVelocityLimit, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadPWMLimit(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPWMLimit, out, 1, sizeof *out, time);
}

DXL_Result XM430_WritePWMLimit(DXL_Device *device, float value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regPWMLimit, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadProfileAcceleration(DXL_Device *device, uint32_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regProfileAcceleration, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteProfileAcceleration(DXL_Device *device, uint32_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regProfileAcceleration, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadProfileVelocity(DXL_Device *device, uint32_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regProfileVelocity, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteProfileVelocity(DXL_Device *device, uint32_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regProfileVelocity, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadPositionPGain(DXL_Device *device, uint16_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPositionPGain, out, 1, sizeof *out, time);
}

DXL_Result XM430_WritePositionPGain(DXL_Device *device, uint16_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regPositionPGain, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadPositionDGain(DXL_Device *device, uint16_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPositionDGain, out, 1, sizeof *out, time);
}

DXL_Result XM430_WritePositionDGain(DXL_Device *device, uint16_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regPositionDGain, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadID(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regID, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteID(DXL_Device *device, uint8_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regID, &value, 1, sizeof value, time);
}

DXL_Result XM430_SyncReadID(DXL_Group *group, DXL_ReadMode mode, uint8_t *out, size_t capacity, DXL_Time time)
{
    return read_values(group, true, mode, regID, out, capacity, sizeof *out, time);
}

DXL_Result XM430_ReadBaudRate(DXL_Device *device, uint32_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regBaudRate, out, 1, sizeof *out, time);
}

DXL_Result XM430_WriteBaudRate(DXL_Device *device, uint32_t value, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return write_values(&g, false, regBaudRate, &value, 1, sizeof value, time);
}

DXL_Result XM430_ReadFirmwareVersion(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regFirmwareVersion, out, 1, sizeof *out, time);
}

DXL_Result XM430_ReadStatusReturnLevel(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regStatusReturnLevel, out, 1, sizeof *out, time);
}

DXL_Result XM430_ReadShutdown(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regShutdown, out, 1, sizeof *out, time);
}

DXL_Result XM430_ReadHardwareErrorStatus(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regHardwareErrorStatus, out, 1, sizeof *out, time);
}

DXL_Result XM430_ReadPresentInputVoltage(DXL_Device *device, float *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentInputVoltage, out, 1, sizeof *out, time);
}

DXL_Result XM430_ReadPresentTemperature(DXL_Device *device, uint8_t *out, DXL_Time time)
{
    DXL_Group g = dxl_single(device);
    return read_values(&g, false, DXL_STANDARD, regPresentTemperature, out, 1, sizeof *out, time);
}
