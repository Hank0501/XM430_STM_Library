#ifndef DXL_PORT_STM32_H
#define DXL_PORT_STM32_H

#include "dxl_bus.h"

void DXL_OnTxComplete(DXL_Bus *bus);
void DXL_OnUartError(DXL_Bus *bus, uint32_t error);
void DXL_OnRxStopped(DXL_Bus *bus);
/* Caller must first ensure the wire is quiet and late replies have drained. */
DXL_Result DXL_RecoverBus(DXL_Bus *bus, DXL_Time time);

#endif
