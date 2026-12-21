#include "xm430_bus.h"
#include <limits.h>
#include <math.h>
#include <string.h>

typedef struct {
    uint8_t first, count, next, width;
    uint16_t cursor;
    bool discover, allowAlert, fast, feedback;
} Replies;

DXL_Result DXL_AttachBus(DXL_Bus *b, volatile ServoXM4340 *s, int count, DXL_GetTimeUsFunc clock)
{
    if (!b || !s || !clock || count < 1 || count > SERVO_MAX_COUNT)
        return DXL_ERR_INVALID_PARAM;
    if (b->servos || b->busy || b->recoveryRequired || b->stopping)
        return DXL_ERR_BUSY;
    for (int i = 0; i < count; ++i) {
        if (s[i].bus || s[i].huart != s->huart || s[i].ctrlPort != s->ctrlPort ||
            s[i].ctrlPin != s->ctrlPin)
            return DXL_ERR_INVALID_PARAM;
        if (s[i].ID > DXL_MAX_ID)
            return DXL_ERR_ID;
        for (int j = 0; j < i; ++j)
            if (s[i].ID == s[j].ID)
                return DXL_ERR_DUPLICATE_ID;
    }
    b->uart = s->huart;
    b->port = s->ctrlPort;
    b->pin = s->ctrlPin;
    b->nowUs = clock;
    if (!dxl_port_valid(b))
        return DXL_ERR_INVALID_PARAM;
    b->servos = s;
    b->count = (uint8_t)count;
    for (int i = 0; i < count; ++i)
        s[i].bus = b;
    HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
    return DXL_OK;
}

const DXL_Diag *DXL_GetLastDiag(const DXL_Bus *b)
{
    return b ? &b->diag : NULL;
}

static DXL_Result rejected(DXL_Bus *b, DXL_Result rc)
{
    if (b && !b->busy && !b->recoveryRequired && !b->uartError)
        b->diag = (DXL_Diag){.result = rc, .consecutiveFailures = b->diag.consecutiveFailures};
    return rc;
}

static int index_of(const volatile ServoXM4340 *s, int count)
{
    if (!s || !s->bus || count < 1 || count > s->bus->count)
        return -1;
    DXL_Bus *b = s->bus;
    for (int i = 0; i <= b->count - count; ++i)
        if (s == &b->servos[i])
            return i;
    return -1;
}

static DXL_Result stage_status(DXL_Bus *b, Replies *r, const DXL_Status *status)
{
    unsigned i = r->first + r->next;
    if (!r->discover && status->id != b->servos[i].ID) {
        for (unsigned j = r->first; j < i; ++j)
            if (status->id == b->servos[j].ID)
                return DXL_ERR_DUPLICATE_ID;
        return DXL_ERR_ID;
    }
    b->diag.deviceError[i] = status->error;
    if (status->error & 0x7f)
        return DXL_ERR_DEVICE;
    if ((status->error & 0x80) && !r->allowAlert)
        return DXL_ERR_HW_ALERT;
    if (status->size != r->width)
        return DXL_ERR_LENGTH;
    b->staged[i] = *status;
    b->diag.receivedMask |= (uint16_t)(1u << i);
    ++r->next;
    return DXL_OK;
}

static DXL_Result collect_standard(DXL_Bus *b, uint16_t filled, void *context)
{
    Replies *r = context;
    while (r->next < r->count) {
        uint16_t wire;
        DXL_Status s;
        DXL_Result rc = dxl_status(b->rx + r->cursor, filled - r->cursor, &s, &wire);
        if (rc != DXL_OK)
            return rc;
        rc = stage_status(b, r, &s);
        if (rc != DXL_OK)
            return rc;
        r->cursor += wire;
    }
    return filled == r->cursor ? DXL_OK : DXL_ERR_LENGTH;
}

static DXL_Result collect_fast(DXL_Bus *b, uint16_t filled, void *context)
{
    Replies *r = context;
    DXL_Result rc = dxl_fast_frame(b->rx, filled, r->count, r->width);
    if (rc != DXL_OK)
        return rc;
    /* The final CRC covers all the preceding segments, including their CRCs.
     * No byte stuffing or per-axis packet headers in this response. */
    const uint8_t *p = b->rx + 8;
    while (r->next < r->count) {
        DXL_Status status = {.error = p[0], .id = p[1], .size = r->width};
        memcpy(status.data, p + 2, r->width);
        rc = stage_status(b, r, &status);
        if (rc != DXL_OK)
            return rc;
        p += r->width + 4;
    }
    return DXL_OK;
}

static void stage_feedback(DXL_Bus *b, const Replies *r)
{
    b->pendingFrame.count = r->count;
    for (int i = 0; i < r->count; ++i) {
        const DXL_Status *v = &b->staged[r->first + i];
        DXL_AxisFeedback *a = &b->pendingFrame.axis[i];
        a->id = v->id;
        a->rawCurrent = (int16_t)dxl_u16(v->data);
        a->rawVelocity = (int32_t)dxl_value(v->data + 2, 4);
        a->rawPosition = (int32_t)dxl_value(v->data + 6, 4);
        a->current_mA = a->rawCurrent * DXL_CUR_RESOLUTION;
        a->velocity_rpm = a->rawVelocity * DXL_VEL_RESOLUTION;
        a->position_deg = a->rawPosition * DXL_POS_RESOLUTION;
    }
}

/* Only publish complete, validated transactions, after DMA has stopped.
 * Keep raw wire bytes and decoded parameters separate for legacy readers. */
static void publish(DXL_Bus *b, const Replies *r)
{
    const uint8_t *raw = b->rx;
    for (int i = r->first; i < r->first + r->count; ++i) {
        volatile ServoXM4340 *s = &b->servos[i];
        const DXL_Status *v = &b->staged[i];
        ServoResponse response = {.id = v->id, .error = v->error};
        if (!r->fast) {
            uint16_t n = dxl_u16(raw + 5) + 7;
            response.length = raw[5];
            memcpy(response.RxBuffer, raw, n);
            memcpy(response.crc, raw + n - 2, 2);
            raw += n;
        }
        memcpy(response.params, v->data, v->size);
        s->Response = response;
        if (r->feedback) {
            const DXL_AxisFeedback *a = &b->pendingFrame.axis[i - r->first];
            s->PresentCurrent = a->rawCurrent;
            s->PresentVelocity = a->rawVelocity;
            s->PresentPosition = a->rawPosition;
        }
        s->RX_err_ctr = 0;
        s->RX_error = DXL_RX_ERROR_NONE;
        s->state = v->error ? SERVO_SHUTDOWN : SERVO_ONLINE;
    }
}

static void record_failure(volatile ServoXM4340 *s, DXL_Result rc, uint8_t error)
{
    if (s->RX_err_ctr < INT_MAX)
        ++s->RX_err_ctr;
    s->Response.error = error;
    s->state = (error & 0x80) ? SERVO_SHUTDOWN : SERVO_OFFLINE;
    switch (rc) {
    case DXL_ERR_CRC: s->RX_error = DXL_RX_ERROR_CRC_WRONG; break;
    case DXL_ERR_ID:
    case DXL_ERR_DUPLICATE_ID: s->RX_error = DXL_RX_ERROR_ID_WRONG; break;
    case DXL_ERR_HEADER: s->RX_error = DXL_RX_ERROR_HEADER_WRONG; break;
    case DXL_ERR_RX_TIMEOUT: s->RX_error = DXL_RX_ERROR_TIMEOUT; break;
    default: s->RX_error = DXL_RX_ERROR_INSTRUCTION_FAILED; break;
    }
}

static DXL_Result request(volatile ServoXM4340 *s, int count, uint8_t id, uint8_t op,
                          const uint8_t *params, uint16_t size, int width, uint32_t deadline)
{
    int first = index_of(s, count);
    if (first < 0 || width > (int)DXL_MAX_DATA)
        return DXL_ERR_INVALID_PARAM;
    DXL_Bus *b = s->bus;
    if (b->busy)
        return DXL_ERR_BUSY;
    if (b->recoveryRequired || b->uartError)
        return DXL_ERR_RECOVERY;  /* retain the initiating fault's diagnostics */
    bool fast = op == INSTRUCTION_FAST_SYNC_READ;
    bool group = op == INSTRUCTION_SYNC_READ || fast;
    Replies r = {.first = (uint8_t)first, .count = (uint8_t)count, .width = (uint8_t)width,
                 .fast = fast,
                 .feedback = group && dxl_u16(params) == PresentCurrent_ADDR_LB && width == 10,
                 .discover = op == INSTRUCTION_PING && id == DXL_BROADCAST_ID,
                 .allowAlert = op == INSTRUCTION_READ && dxl_u16(params) == HardwareErrorStatus_ADDR_LB};
    b->diag = (DXL_Diag){.consecutiveFailures = b->diag.consecutiveFailures};
    if (width >= 0) {
        b->diag.expectedMask = (uint16_t)(((1u << count) - 1u) << first);
        b->diag.minRxBytes = fast ? 8u + count * (4u + width) :
                                  count * (DXL_STATUS_OVERHEAD + width);
    }
    uint32_t start = b->nowUs();
    DXL_Collector collect = fast ? collect_fast : collect_standard;
    DXL_Result rc = dxl_transfer(b, id, op, params, size, width < 0 ? NULL : collect, &r, deadline);
    if (rc == DXL_OK && r.feedback)
        stage_feedback(b, &r);
    if (rc == DXL_OK && dxl_expired(b->nowUs(), deadline))
        rc = DXL_ERR_DEADLINE;
    if (fast && rc != DXL_OK)
        b->diag.receivedMask = 0;
    b->diag.result = rc;
    if (group) {
        if (rc == DXL_OK)
            b->diag.consecutiveFailures = 0;
        else if (b->diag.consecutiveFailures != UINT32_MAX)
            ++b->diag.consecutiveFailures;
    }
    if (rc == DXL_OK && width >= 0)
        publish(b, &r);
    else if (rc != DXL_OK && width >= 0 && r.next < count &&
             (!group || b->diag.deviceError[first + r.next]))
        record_failure(&s[r.next], rc, b->diag.deviceError[first + r.next]);
    b->diag.elapsedUs = b->nowUs() - start;
    return rc;
}

static void put_le(uint8_t *p, uint32_t value, uint8_t width)
{
    for (uint8_t i = 0; i < width; ++i)
        p[i] = (uint8_t)(value >> (8 * i));
}

uint32_t dxl_value(const volatile uint8_t *p, uint8_t width)
{
    uint32_t value = 0;
    for (uint8_t i = 0; i < width; ++i)
        value |= (uint32_t)p[i] << (8 * i);
    return value;
}

DXL_Result dxl_read(volatile ServoXM4340 *s, int count, uint16_t addr, uint8_t width,
                    bool group, uint32_t deadline)
{
    if (index_of(s, count) < 0 || (!group && count != 1) || !width || width > DXL_MAX_DATA)
        return DXL_ERR_INVALID_PARAM;
    uint8_t p[4 + SERVO_MAX_COUNT] = {(uint8_t)addr, (uint8_t)(addr >> 8), width, 0};
    for (int i = 0; i < count; ++i) {
        if (!s[i].StatusReturnLevel)
            return DXL_ERR_UNSUPPORTED;
        p[4 + i] = s[i].ID;
    }
    if (group)
        return request(s, count, DXL_BROADCAST_ID, INSTRUCTION_SYNC_READ, p, 4 + count, width, deadline);
    return request(s, 1, s->ID, INSTRUCTION_READ, p, 4, width, deadline);
}

DXL_Result dxl_write(volatile ServoXM4340 *s, uint16_t addr, uint8_t width,
                     uint32_t value, uint32_t deadline)
{
    if (!s || !width || width > SERVO_MAX_ADDR_SIZE)
        return DXL_ERR_INVALID_PARAM;
    uint8_t p[2 + SERVO_MAX_ADDR_SIZE] = {(uint8_t)addr, (uint8_t)(addr >> 8)};
    put_le(p + 2, value, width);
    return request(s, 1, s->ID, INSTRUCTION_WRITE, p, 2 + width,
                   s->StatusReturnLevel == 2 ? 0 : -1, deadline);
}

DXL_Result dxl_sync_write(volatile ServoXM4340 *s, int count, uint16_t addr,
                          uint8_t width, const uint32_t *values, uint32_t deadline)
{
    if (index_of(s, count) < 0 || !values || !width || width > SERVO_MAX_ADDR_SIZE)
        return DXL_ERR_INVALID_PARAM;
    if (addr == GoalCurrent_ADDR_LB) {
        if (width != GoalCurrent_ByteSize)
            return rejected(s->bus, DXL_ERR_INVALID_PARAM);
        for (int i = 0; i < count; ++i) {
            int32_t value = (int16_t)values[i];
            if ((values[i] > UINT16_MAX && values[i] != (uint32_t)value) ||
                !s[i].CurrentLimitKnown || value < -(int32_t)s[i].CurrentLimit ||
                value > s[i].CurrentLimit)
                return rejected(s->bus, DXL_ERR_LIMIT);
        }
    }
    uint8_t p[4 + (1 + SERVO_MAX_ADDR_SIZE) * SERVO_MAX_COUNT] = {
        (uint8_t)addr, (uint8_t)(addr >> 8), width, 0};
    uint16_t n = 4;
    for (int i = 0; i < count; ++i) {
        if (addr == CurrentLimit_ADDR_LB)
            s[i].CurrentLimitKnown = false;
        p[n++] = s[i].ID;
        put_le(p + n, values[i], width);
        n += width;
    }
    return request(s, count, DXL_BROADCAST_ID, INSTRUCTION_SYNC_WRITE, p, n, -1, deadline);
}

bool dxl_scale(float value, float resolution, int32_t min, int32_t max, int32_t *raw)
{
    float scaled = roundf(value / resolution);
    if (!isfinite(scaled) || scaled < -2147483648.0f || scaled >= 2147483648.0f)
        return false;
    *raw = (int32_t)scaled;
    return *raw >= min && *raw <= max;
}

DXL_Result dxl_write_goals(volatile ServoXM4340 *s, int count, const float *values,
                           bool current, uint32_t deadline)
{
    if (index_of(s, count) < 0)
        return DXL_ERR_INVALID_PARAM;
    if (!values)
        return rejected(s->bus, DXL_ERR_INVALID_PARAM);
    uint32_t raw[SERVO_MAX_COUNT];
    for (int i = 0; i < count; ++i) {
        int32_t v;
        if (current) {
            int32_t limit = s[i].CurrentLimit;
            if (!s[i].CurrentLimitKnown || limit > INT16_MAX ||
                fabsf(values[i]) > limit * DXL_CUR_RESOLUTION ||
                !dxl_scale(values[i], DXL_CUR_RESOLUTION, -limit, limit, &v))
                return rejected(s->bus, DXL_ERR_LIMIT);
        } else if (!dxl_scale(values[i], DXL_POS_RESOLUTION, INT32_MIN, INT32_MAX, &v)) {
            return rejected(s->bus, DXL_ERR_LIMIT);
        }
        raw[i] = (uint32_t)v;
    }
    return dxl_sync_write(s, count, current ? GoalCurrent_ADDR_LB : GoalPosition_ADDR_LB,
                          current ? GoalCurrent_ByteSize : GoalPosition_ByteSize, raw, deadline);
}

DXL_Result DXL_WriteGoalCurrentUntil(DXL_Bus *b, const float *mA, int n, uint32_t deadline)
{
    if (!b || b->count != n)
        return rejected(b, DXL_ERR_INVALID_PARAM);
    return dxl_write_goals(b->servos, n, mA, true, deadline);
}

DXL_Result DXL_WriteGoalPositionUntil(DXL_Bus *b, const float *deg, int n, uint32_t deadline)
{
    if (!b || b->count != n)
        return rejected(b, DXL_ERR_INVALID_PARAM);
    return dxl_write_goals(b->servos, n, deg, false, deadline);
}

static DXL_Result ping(volatile ServoXM4340 *s, uint8_t id, uint32_t deadline)
{
    DXL_Result rc = request(s, 1, id, INSTRUCTION_PING, NULL, 0, 3, deadline);
    if (rc == DXL_OK) {
        if (s->ModelNumber != dxl_value(s->Response.params, 2) ||
            s->FirmwareVersion != s->Response.params[2] || id == DXL_BROADCAST_ID) {
            s->bus->fastSyncRead = false;
            s->CurrentLimitKnown = false;
        }
        s->ModelNumber = (uint16_t)dxl_value(s->Response.params, 2);
        s->FirmwareVersion = s->Response.params[2];
        if (id == DXL_BROADCAST_ID)
            s->ID = s->Response.id;
    }
    return rc;
}

DXL_Result DXL_PingUntil(volatile ServoXM4340 *s, uint32_t deadline)
{
    return s ? ping(s, s->ID, deadline) : DXL_ERR_INVALID_PARAM;
}

bool servo_BroadcastSinglePing(volatile ServoXM4340 *s)
{
    return s && s->bus && s->bus->count == 1 &&
           ping(s, DXL_BROADCAST_ID, s->bus->nowUs() + 1000000u) == DXL_OK;
}

DXL_Result DXL_SetIDUntil(volatile ServoXM4340 *s, uint8_t id, uint32_t deadline)
{
    if (index_of(s, 1) < 0 || id > DXL_MAX_ID)
        return DXL_ERR_INVALID_PARAM;
    for (int i = 0; i < s->bus->count; ++i)
        if (&s->bus->servos[i] != s && s->bus->servos[i].ID == id)
            return DXL_ERR_DUPLICATE_ID;
    DXL_Result rc = dxl_write(s, ID_ADDR_LB, 1, id, deadline);
    if (rc == DXL_OK) {
        s->ID = id;  /* tentative until the next unicast ping */
        s->bus->fastSyncRead = false;
        s->CurrentLimitKnown = false;
    }
    return rc;
}

DXL_Result DXL_SetBaudRateUntil(volatile ServoXM4340 *s, uint8_t baud, uint32_t deadline)
{
    if (baud > BaudRate_4p5M)
        return DXL_ERR_INVALID_PARAM;
    return dxl_write(s, BaudRate_ADDR_LB, 1, baud, deadline);
}

DXL_Result DXL_FactoryResetUntil(volatile ServoXM4340 *s, uint8_t id, uint8_t option,
                                uint32_t deadline)
{
    if (index_of(s, 1) < 0 || (id != s->ID && !(id == DXL_BROADCAST_ID && s->bus->count == 1)) ||
        (option != FactoryResetAll && option != FactoryResetAll_exc_Id &&
         option != FactoryResetAll_exc_Id_Baud))
        return DXL_ERR_INVALID_PARAM;
    s->CurrentLimitKnown = false;
    s->bus->fastSyncRead = false;
    return request(s, 1, id, INSTRUCTION_FactoryReset, &option, 1,
                   id != DXL_BROADCAST_ID && s->StatusReturnLevel == 2 ? 0 : -1, deadline);
}

static DXL_Result read_feedback(DXL_Bus *b, bool fast, uint32_t deadline)
{
    uint8_t p[4 + SERVO_MAX_COUNT] = {PresentCurrent_ADDR_LB, 0, 10, 0};
    for (int i = 0; i < b->count; ++i) {
        if (!b->servos[i].StatusReturnLevel)
            return rejected(b, DXL_ERR_UNSUPPORTED);
        p[4 + i] = b->servos[i].ID;
    }
    uint8_t op = fast ? INSTRUCTION_FAST_SYNC_READ : INSTRUCTION_SYNC_READ;
    return request(b->servos, b->count, DXL_BROADCAST_ID, op, p, 4 + b->count, 10, deadline);
}

DXL_Result DXL_ReadFeedbackUntil(DXL_Bus *b, DXL_FeedbackFrame *out, uint32_t deadline)
{
    if (!b || !b->servos || !out)
        return rejected(b, DXL_ERR_INVALID_PARAM);
    DXL_Result rc = read_feedback(b, b->fastSyncRead, deadline);
    if (rc == DXL_OK)
        *out = b->pendingFrame;
    return rc;
}

DXL_Result DXL_ProbeFeedbackUntil(DXL_Bus *b, bool tryFast, uint32_t deadline)
{
    if (!b || !b->servos)
        return DXL_ERR_INVALID_PARAM;
    if (b->busy)
        return DXL_ERR_BUSY;
    if (b->recoveryRequired || b->uartError)
        return DXL_ERR_RECOVERY;

    b->fastSyncRead = false;
    for (int i = 0; i < b->count; ++i)
        b->servos[i].CurrentLimitKnown = false;
    for (int i = 0; i < b->count; ++i) {
        volatile ServoXM4340 *s = &b->servos[i];
        DXL_Result rc = DXL_PingUntil(s, deadline);
        if (rc != DXL_OK)
            return rc;
        if (s->ModelNumber != XM430_W350_MODEL && s->ModelNumber != XM430_W210_MODEL)
            return rejected(b, DXL_ERR_UNSUPPORTED);
        if (s->FirmwareVersion < XM430_FAST_MIN_FW)
            tryFast = false;
        rc = dxl_read(s, 1, StatusReturnLevel_ADDR_LB, 1, false, deadline);
        if (rc != DXL_OK)
            return rc;
        s->StatusReturnLevel = s->Response.params[0];
        if (s->StatusReturnLevel < 1 || s->StatusReturnLevel > 2)
            return rejected(b, DXL_ERR_UNSUPPORTED);
        /* Return Delay Time, Drive Mode, Operating Mode are adjacent (9..11). */
        rc = dxl_read(s, 1, ReturnDelayTime_ADDR_LB, 3, false, deadline);
        if (rc != DXL_OK)
            return rc;
        s->ReturnDelay = s->Response.params[0];
        s->DriveMode = s->Response.params[1];
        s->OperatingMode = s->Response.params[2];
        rc = dxl_read(s, 1, CurrentLimit_ADDR_LB, 2, false, deadline);
        if (rc != DXL_OK)
            return rc;
        uint16_t limit = (uint16_t)dxl_value(s->Response.params, 2);
        if (limit > XM430_CURRENT_MAX)
            return rejected(b, DXL_ERR_LIMIT);
        s->CurrentLimit = limit;
    }
    /* A failed trial is a failed initialization. Never retry inside a cycle. */
    DXL_Result rc = read_feedback(b, tryFast, deadline);
    if (rc == DXL_OK) {
        for (int i = 0; i < b->count; ++i)
            b->servos[i].CurrentLimitKnown = true;
        b->fastSyncRead = tryFast;
    }
    return rc;
}
