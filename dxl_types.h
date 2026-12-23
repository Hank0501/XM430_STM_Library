#ifndef DXL_TYPES_H
#define DXL_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Use at the declaration site of an array, never on a pointer. */
#define DXL_ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

/* Override consistently in all translation units. Masks have 16 bits. */
#ifndef DXL_MAX_DEVICES
#define DXL_MAX_DEVICES 15
#endif
#ifndef DXL_MAX_DATA
#define DXL_MAX_DATA 16u
#endif
#if DXL_MAX_DEVICES < 1 || DXL_MAX_DEVICES > 16 || DXL_MAX_DATA < 4 || DXL_MAX_DATA > 255
#error Invalid DXL device count or per-device data capacity
#endif

/* Allow one stuffed byte per three bytes and one spare RX byte for NDTR. */
#define DXL_STATUS_OVERHEAD 11u
#define DXL_MAX_STATUS (DXL_STATUS_OVERHEAD + DXL_MAX_DATA + (DXL_MAX_DATA + 2u) / 3u)
#define DXL_RX_CAPACITY (DXL_MAX_DEVICES * DXL_MAX_STATUS + 1u)
#define DXL_MAX_PARAMS (4u + DXL_MAX_DEVICES * (1u + DXL_MAX_DATA))
#define DXL_TX_CAPACITY (10u + DXL_MAX_PARAMS + (DXL_MAX_PARAMS + 1u) / 3u)

typedef enum {
    DXL_OK = 0,
    DXL_MORE,                   /* incomplete packet */
    DXL_ERR_INVALID_PARAM,
    DXL_ERR_BUSY,
    DXL_ERR_TX_START,
    DXL_ERR_TX_TIMEOUT,
    DXL_ERR_RX_START,
    DXL_ERR_RX_TIMEOUT,
    DXL_ERR_UART,
    DXL_ERR_DMA,
    DXL_ERR_DMA_STOP,
    DXL_ERR_HEADER,
    DXL_ERR_LENGTH,
    DXL_ERR_CRC,
    DXL_ERR_ID,
    DXL_ERR_DUPLICATE_ID,
    DXL_ERR_BUFFER_FULL,
    DXL_ERR_INSTRUCTION,
    DXL_ERR_DEVICE,
    DXL_ERR_HW_ALERT,
    DXL_ERR_DEADLINE,
    DXL_ERR_RECOVERY,
    DXL_ERR_UNSUPPORTED,
    DXL_ERR_LIMIT
} DXL_Result;

typedef struct {
    uint8_t id, error, size;
    uint8_t data[DXL_MAX_DATA];
} DXL_Status;

typedef enum { DXL_STANDARD, DXL_FAST } DXL_ReadMode;
typedef enum { DXL_WAIT_STATUS, DXL_TX_ONLY } DXL_WriteReply;
typedef enum { DXL_TIME_US, DXL_TIME_MS, DXL_TIME_ABSOLUTE } DXL_TimeKind;
typedef struct {
    DXL_TimeKind kind;
    uint32_t value;
} DXL_Time;

typedef struct {
    uint8_t id;
    uint16_t modelNumber;
    uint8_t firmwareVersion;
} DXL_DeviceInfo;

typedef struct {
    DXL_Result result;
    DXL_ReadMode mode;
    uint16_t expectedMask, receivedMask;
    uint8_t deviceError[DXL_MAX_DEVICES];
    uint32_t uartError, elapsedUs, txUs;
    uint16_t txBytes, rxBytes, minRxBytes;
    uint32_t consecutiveFailures;
    /* Preserve the receive cleanup outcome even if parsing failed first. */
    DXL_Result rxStopResult;
} DXL_Diag;

#endif
