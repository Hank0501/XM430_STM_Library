#include "dxl_internal.h"
#include "dxl_port_stm32.h"

DXL_Time DXL_TimeoutMs(uint32_t ms)
{
    return (DXL_Time){DXL_TIME_MS, ms};
}

DXL_Time DXL_TimeoutUs(uint32_t us)
{
    return (DXL_Time){DXL_TIME_US, us};
}

DXL_Time DXL_DeadlineUs(uint32_t endUs)
{
    return (DXL_Time){DXL_TIME_ABSOLUTE, endUs};
}

bool DXL_DeadlineReached(uint32_t nowUs, uint32_t endUs)
{
    return nowUs - endUs < 0x80000000u;
}

/* Resolve once at the outer API boundary, before validation/encoding. */
DXL_Result dxl_deadline(uint32_t start, DXL_Time time, uint32_t *end)
{
    switch (time.kind) {
    case DXL_TIME_ABSOLUTE:
        *end = time.value;
        break;
    case DXL_TIME_MS:
        if (time.value > INT32_MAX / 1000u)
            return DXL_ERR_INVALID_PARAM;
        *end = start + time.value * 1000u;
        break;
    case DXL_TIME_US:
        if (time.value > INT32_MAX)
            return DXL_ERR_INVALID_PARAM;
        *end = start + time.value;
        break;
    default:
        return DXL_ERR_INVALID_PARAM;
    }
    return DXL_DeadlineReached(start, *end) ? DXL_ERR_DEADLINE : DXL_OK;
}

DXL_Result DXL_BusInit(DXL_Bus *b, const DXL_BusConfig *cfg)
{
    if (!b || !cfg)
        return DXL_ERR_INVALID_PARAM;
    if (b->uart || b->busy || b->stopping || b->recoveryRequired)
        return DXL_ERR_BUSY;
    b->uart = cfg->uart;
    b->port = cfg->port;
    b->pin = cfg->pin;
    b->nowUs = cfg->nowUs;
    if (!dxl_port_valid(b)) {
        b->uart = NULL;
        return DXL_ERR_INVALID_PARAM;
    }
    HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
    return DXL_OK;
}

bool dxl_registered(const DXL_Bus *b, const DXL_Device *d)
{
    if (!b || !d || b->deviceCount > DXL_MAX_DEVICES)
        return false;
    for (unsigned i = 0; i < b->deviceCount; ++i)
        if (b->devices[i] == d)
            return true;
    return false;
}

DXL_Result DXL_DeviceInit(DXL_Device *d, DXL_Bus *b, uint8_t id)
{
    if (!d || !dxl_port_valid(b))
        return DXL_ERR_INVALID_PARAM;
    if (id > DXL_MAX_ID)
        return DXL_ERR_ID;
    if (b->busy || b->stopping || b->recoveryRequired || dxl_registered(b, d))
        return DXL_ERR_BUSY;
    if (b->deviceCount >= DXL_MAX_DEVICES)
        return DXL_ERR_BUFFER_FULL;
    for (unsigned i = 0; i < b->deviceCount; ++i)
        if (b->devices[i]->info.id == id)
            return DXL_ERR_DUPLICATE_ID;
    *d = (DXL_Device){.bus = b, .info.id = id, .returnLevel = UINT8_MAX};
    b->devices[b->deviceCount++] = d;
    return DXL_OK;
}

DXL_Result dxl_validate_group(const DXL_Group *g)
{
    if (!g || !g->bus || !g->count || g->count > DXL_MAX_DEVICES)
        return DXL_ERR_INVALID_PARAM;
    for (size_t i = 0; i < g->count; ++i) {
        DXL_Device *d = g->members[i];
        if (!dxl_registered(g->bus, d) || d->bus != g->bus)
            return DXL_ERR_INVALID_PARAM;
        if (d->info.id > DXL_MAX_ID)
            return DXL_ERR_ID;
        for (size_t j = 0; j < i; ++j)
            if (g->members[j]->info.id == d->info.id)
                return DXL_ERR_DUPLICATE_ID;
    }
    return DXL_OK;
}

DXL_Result DXL_GroupInit(DXL_Group *group, DXL_Device *const members[], size_t n)
{
    if (!group || !members || !n || n > DXL_MAX_DEVICES || !members[0])
        return DXL_ERR_INVALID_PARAM;
    DXL_Group next = {.bus = members[0]->bus, .count = n};
    for (size_t i = 0; i < n; ++i)
        next.members[i] = members[i];
    DXL_Result rc = dxl_validate_group(&next);
    if (rc == DXL_OK)
        *group = next;
    return rc;
}

DXL_BusState DXL_GetBusState(const DXL_Bus *b)
{
    if (!b)
        return (DXL_BusState){.recoveryRequired = true};
    return (DXL_BusState){b->uartError, b->stopping, b->recoveryRequired};
}

uint32_t DXL_NowUs(const DXL_Bus *b)
{
    return b && b->nowUs ? b->nowUs() : 0;
}

DXL_Result DXL_GetLastDiag(const DXL_Bus *b, DXL_Diag *out)
{
    if (!b || !out)
        return DXL_ERR_INVALID_PARAM;
    *out = b->diag;
    return DXL_OK;
}

DXL_Result dxl_begin_bus(DXL_Transaction *t, DXL_Bus *b, DXL_Time time)
{
    if (!b || !b->nowUs)
        return DXL_ERR_INVALID_PARAM;
    if (b->busy)
        return DXL_ERR_BUSY;
    if (b->recoveryRequired || b->uartError)
        return DXL_ERR_RECOVERY;  /* preserve the initiating fault */
    *t = (DXL_Transaction){.bus = b, .start = b->nowUs()};
    b->diag = (DXL_Diag){.consecutiveFailures = b->diag.consecutiveFailures};
    DXL_Result rc = dxl_deadline(t->start, time, &t->deadline);
    b->diag.result = rc;
    return rc;
}

DXL_Result dxl_begin(DXL_Transaction *t, const DXL_Group *g, DXL_Time time)
{
    DXL_Result rc = dxl_begin_bus(t, g ? g->bus : NULL, time);
    if (rc != DXL_OK)
        return rc;
    t->group = g;
    rc = dxl_validate_group(g);
    return rc == DXL_OK ? rc : dxl_finish(t, rc);
}

DXL_Result dxl_finish(DXL_Transaction *t, DXL_Result rc)
{
    DXL_Bus *b = t->bus;
    uint32_t now = b->nowUs();
    if (rc == DXL_OK && b->uartError) {
        b->recoveryRequired = true;
        rc = DXL_ERR_UART;
    }
    if (rc == DXL_OK && DXL_DeadlineReached(now, t->deadline))
        rc = DXL_ERR_DEADLINE;
    if (t->groupRead) {
        if (rc == DXL_OK)
            b->diag.consecutiveFailures = 0;
        else if (b->diag.consecutiveFailures != UINT32_MAX)
            ++b->diag.consecutiveFailures;
        if (b->diag.mode == DXL_FAST && rc != DXL_OK)
            b->diag.receivedMask = 0;
    }
    b->diag.uartError |= b->uartError;
    b->diag.elapsedUs = now - t->start;
    b->diag.result = rc;
    return rc;
}
