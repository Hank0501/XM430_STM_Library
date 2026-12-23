#include "dxl_port_stm32.h"
#include "dxl_internal.h"

static bool valid_stream(const DMA_HandleTypeDef *dma, uint32_t direction)
{
    return dma && dma->Instance && dma->Init.Mode == DMA_NORMAL &&
           dma->Init.Direction == direction && dma->Init.FIFOMode == DMA_FIFOMODE_DISABLE &&
           dma->Init.PeriphInc == DMA_PINC_DISABLE && dma->Init.MemInc == DMA_MINC_ENABLE &&
           dma->Init.PeriphDataAlignment == DMA_PDATAALIGN_BYTE &&
           dma->Init.MemDataAlignment == DMA_MDATAALIGN_BYTE;
}

bool dxl_port_valid(const DXL_Bus *b)
{
    return b && b->nowUs && b->port && b->pin && b->uart && b->uart->Instance &&
           b->uart->Init.BaudRate && b->uart->Init.WordLength == UART_WORDLENGTH_8B &&
           b->uart->Init.Parity == UART_PARITY_NONE && b->uart->Init.StopBits == UART_STOPBITS_1 &&
           valid_stream(b->uart->hdmarx, DMA_PERIPH_TO_MEMORY) &&
           valid_stream(b->uart->hdmatx, DMA_MEMORY_TO_PERIPH);
}

static bool idle(const DMA_HandleTypeDef *dma)
{
    return dma->State == HAL_DMA_STATE_READY && !(dma->Instance->CR & DMA_SxCR_EN);
}

static bool ready(const DXL_Bus *b)
{
    return !b->stopping && b->uart->RxState == HAL_UART_STATE_READY &&
           b->uart->gState == HAL_UART_STATE_READY &&
           idle(b->uart->hdmarx) && idle(b->uart->hdmatx);
}

void DXL_OnTxComplete(DXL_Bus *b)
{
    if (!b || !b->txPending)
        return;
    /* Normal DMA: HAL calls us on UART TC, after the last stop bit. */
    HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
    b->txPending = false;
    b->txComplete = true;
}

void DXL_OnRxStopped(DXL_Bus *b)
{
    if (b && b->stopping) {
        b->rxStopped = true;
        b->stopping = false;
    }
}

void DXL_OnUartError(DXL_Bus *b, uint32_t error)
{
    if (b)
        b->uartError |= error ? error : HAL_UART_ERROR_DMA;
}

DXL_Result DXL_RecoverBus(DXL_Bus *b, DXL_Time time)
{
    if (!dxl_port_valid(b))
        return DXL_ERR_INVALID_PARAM;
    uint32_t deadline;
    DXL_Result rc = dxl_deadline(b->nowUs(), time, &deadline);
    if (rc != DXL_OK)
        return rc;
    if (b->busy || !ready(b))
        return DXL_ERR_BUSY;
    HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
    __HAL_UART_CLEAR_OREFLAG(b->uart);
    if (DXL_DeadlineReached(b->nowUs(), deadline))
        return DXL_ERR_DEADLINE;
    b->uartError = 0;
    b->recoveryRequired = false;
    return DXL_OK;
}

static DXL_Result wait_response(DXL_Bus *b, DXL_Collector collect,
                                void *context, uint32_t deadline)
{
    for (;;) {
        if (b->uartError || b->uart->ErrorCode)
            return DXL_ERR_UART;
        if (DXL_DeadlineReached(b->nowUs(), deadline))
            return DXL_ERR_RX_TIMEOUT;
        uint32_t remaining = __HAL_DMA_GET_COUNTER(b->uart->hdmarx);
        if (remaining > DXL_RX_CAPACITY - b->diag.rxBytes)
            return DXL_ERR_DMA;
        uint16_t n = (uint16_t)(DXL_RX_CAPACITY - remaining);
        if (n != b->diag.rxBytes) {
            b->diag.rxBytes = n;
            if (!remaining)
                return DXL_ERR_BUFFER_FULL;
            __DMB();
            DXL_Result rc = collect(b, n, context);
            if (rc != DXL_MORE)
                return rc;
        }
    }
}

static DXL_Result stop_rx(DXL_Bus *b, uint32_t deadline)
{
    if (b->uart->RxState == HAL_UART_STATE_READY && idle(b->uart->hdmarx))
        return b->uartError || b->uart->ErrorCode ? DXL_ERR_UART : DXL_ERR_DMA;
    /* HAL may call the completion hook before AbortReceive_IT returns. */
    b->rxStopped = false;
    b->stopping = true;
    if (HAL_UART_AbortReceive_IT(b->uart) != HAL_OK) {
        b->stopping = false;
        return DXL_ERR_DMA_STOP;
    }
    while (!b->rxStopped || !ready(b)) {
        if (DXL_DeadlineReached(b->nowUs(), deadline))
            return DXL_ERR_DMA_STOP;
    }
    if (b->uartError || b->uart->ErrorCode)
        return DXL_ERR_UART;
    /* Reject trailing bytes that arrived between the final parse and DMA stop. */
    if (__HAL_DMA_GET_COUNTER(b->uart->hdmarx) != DXL_RX_CAPACITY - b->diag.rxBytes)
        return DXL_ERR_LENGTH;
    return DXL_OK;
}

static DXL_Result exchange(DXL_Bus *b, DXL_Collector collect, void *context,
                           uint32_t start, uint32_t deadline)
{
    HAL_StatusTypeDef hal;
    /* Reject a transaction that cannot fit even with zero gaps and no RX stuffing.
     * minRxBytes is only a timing lower bound. DMA always uses the full buffer. */
    uint32_t baud = b->uart->Init.BaudRate;
    uint32_t bytes = b->diag.txBytes + (collect ? b->diag.minRxBytes : 0);
    uint32_t wireUs = (uint32_t)(((uint64_t)bytes * 10000000u + baud - 1u) / baud);
    if (deadline - start <= wireUs)
        return DXL_ERR_DEADLINE;
    if (collect) {
        hal = HAL_UART_Receive_DMA(b->uart, b->rx, sizeof b->rx);
        if (hal != HAL_OK)
            return hal == HAL_BUSY ? DXL_ERR_BUSY : DXL_ERR_RX_START;
    }

    DXL_Result rc = DXL_OK;
    uint32_t now = b->nowUs();
    if (b->uartError || (collect && b->uart->ErrorCode)) {
        rc = DXL_ERR_UART;
    } else if (DXL_DeadlineReached(now, deadline) || deadline - now <= wireUs) {
        rc = DXL_ERR_DEADLINE;
    } else {
        HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_SET);
        b->txPending = true;
        hal = HAL_UART_Transmit_DMA(b->uart, b->tx, b->diag.txBytes);
        if (hal != HAL_OK) {
            b->txPending = false;
            HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
            rc = hal == HAL_BUSY ? DXL_ERR_BUSY : DXL_ERR_TX_START;
        } else {
            while (!b->txComplete) {
                if (b->uartError || b->uart->ErrorCode) {
                    rc = DXL_ERR_UART;
                    break;
                }
                if (DXL_DeadlineReached(b->nowUs(), deadline)) {
                    rc = DXL_ERR_TX_TIMEOUT;
                    break;
                }
            }
            b->diag.txUs = b->nowUs() - start;
            if (rc != DXL_OK) {
                b->txPending = false;
                HAL_GPIO_WritePin(b->port, b->pin, GPIO_PIN_RESET);
                if (HAL_UART_AbortTransmit_IT(b->uart) != HAL_OK)
                    rc = DXL_ERR_DMA_STOP;
            } else if (b->uartError || b->uart->ErrorCode) {
                rc = DXL_ERR_UART;
            } else if (collect) {
                rc = wait_response(b, collect, context, deadline);
            }
        }
    }
    if (collect) {
        DXL_Result stop = stop_rx(b, deadline);
        b->diag.rxStopResult = stop;
        if (rc == DXL_OK)
            rc = stop;
    }
    return rc;
}

DXL_Result dxl_transfer(DXL_Bus *b, uint8_t id, uint8_t instruction,
                        const uint8_t *params, uint16_t size,
                        DXL_Collector collect, void *context, uint32_t deadline)
{
    if (!dxl_port_valid(b))
        return DXL_ERR_INVALID_PARAM;
    if (b->busy)
        return DXL_ERR_BUSY;
    if (b->recoveryRequired || b->uartError)
        return DXL_ERR_RECOVERY;
    if (!ready(b))
        return DXL_ERR_BUSY;

    b->busy = true;
    uint32_t start = b->nowUs();
    b->txComplete = false;
    b->diag.rxStopResult = DXL_OK;
    b->diag.txBytes = b->diag.rxBytes = 0;
    b->diag.txUs = 0;
    DXL_Result rc = dxl_encode(b->tx, sizeof b->tx, &b->diag.txBytes,
                               id, instruction, params, size);
    if (rc == DXL_OK && DXL_DeadlineReached(start, deadline))
        rc = DXL_ERR_DEADLINE;
    if (rc == DXL_OK) {
        rc = exchange(b, collect, context, start, deadline);
        if (rc == DXL_OK && !ready(b))
            rc = DXL_ERR_DMA_STOP;
        if (rc != DXL_OK && (rc != DXL_ERR_DEADLINE || !ready(b)))
            b->recoveryRequired = true;
    }
    uint32_t end = b->nowUs();
    b->diag.uartError = b->uartError | b->uart->ErrorCode;
    if (rc == DXL_OK && b->diag.uartError) {
        rc = DXL_ERR_UART;
        b->recoveryRequired = true;
    }
    if (rc == DXL_OK && DXL_DeadlineReached(end, deadline))
        rc = DXL_ERR_DEADLINE;
    b->diag.elapsedUs = end - start;
    b->diag.result = rc;
    b->busy = false;
    return rc;
}
