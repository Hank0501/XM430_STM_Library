#ifndef XM430_H
#define XM430_H

#include "dxl_bus.h"
#include "control_table.h"

/* Ping before named operations. Read StatusReturnLevel before unicast writes
 * and CurrentLimit before requesting current (repeat after mode/limit changes).
 * Group capacities/counts are elements, never bytes. Read output is unchanged
 * on error. Group writes complete at UART TC without individual ACKs. */
bool XM430_SupportsFastSyncRead(const DXL_Device *device);
float XM430_CurrentToMilliAmp(int16_t raw);
float XM430_VelocityToRPM(int32_t raw);
float XM430_PositionToDegree(int32_t raw);
float XM430_PWMToPercent(int16_t raw);

/* PresentPosition (deg) */
DXL_Result XM430_ReadPresentPosition(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_SyncReadPresentPosition(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time);

/* PresentVelocity (rpm) */
DXL_Result XM430_ReadPresentVelocity(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_SyncReadPresentVelocity(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time);

/* PresentCurrent (mA) */
DXL_Result XM430_ReadPresentCurrent(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_SyncReadPresentCurrent(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time);

/* PresentPWM (%) */
DXL_Result XM430_ReadPresentPWM(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_SyncReadPresentPWM(DXL_Group *group, DXL_ReadMode mode, float *out, size_t capacity, DXL_Time time);

/* GoalPosition (deg) */
DXL_Result XM430_ReadGoalPosition(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteGoalPosition(DXL_Device *device, float value, DXL_Time time);
DXL_Result XM430_SyncWriteGoalPosition(DXL_Group *group, const float *values, size_t count, DXL_Time time);

/* GoalVelocity (rpm) */
DXL_Result XM430_ReadGoalVelocity(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteGoalVelocity(DXL_Device *device, float value, DXL_Time time);
DXL_Result XM430_SyncWriteGoalVelocity(DXL_Group *group, const float *values, size_t count, DXL_Time time);

/* GoalCurrent (mA) */
DXL_Result XM430_ReadGoalCurrent(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteGoalCurrent(DXL_Device *device, float value, DXL_Time time);
DXL_Result XM430_SyncWriteGoalCurrent(DXL_Group *group, const float *values, size_t count, DXL_Time time);

/* GoalPWM (%) */
DXL_Result XM430_ReadGoalPWM(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteGoalPWM(DXL_Device *device, float value, DXL_Time time);
DXL_Result XM430_SyncWriteGoalPWM(DXL_Group *group, const float *values, size_t count, DXL_Time time);

/* TorqueEnable (raw bool) */
DXL_Result XM430_ReadTorqueEnable(DXL_Device *device, bool *out, DXL_Time time);
DXL_Result XM430_WriteTorqueEnable(DXL_Device *device, bool value, DXL_Time time);
DXL_Result XM430_SyncReadTorqueEnable(DXL_Group *group, DXL_ReadMode mode, bool *out, size_t capacity, DXL_Time time);
DXL_Result XM430_SyncWriteTorqueEnable(DXL_Group *group, const bool *values, size_t count, DXL_Time time);

/* OperatingMode (raw uint8_t) */
DXL_Result XM430_ReadOperatingMode(DXL_Device *device, uint8_t *out, DXL_Time time);
DXL_Result XM430_WriteOperatingMode(DXL_Device *device, uint8_t value, DXL_Time time);

/* DriveMode (raw uint8_t) */
DXL_Result XM430_ReadDriveMode(DXL_Device *device, uint8_t *out, DXL_Time time);
DXL_Result XM430_WriteDriveMode(DXL_Device *device, uint8_t value, DXL_Time time);

/* ReturnDelayTime (raw uint8_t) */
DXL_Result XM430_ReadReturnDelayTime(DXL_Device *device, uint8_t *out, DXL_Time time);
DXL_Result XM430_WriteReturnDelayTime(DXL_Device *device, uint8_t value, DXL_Time time);

/* CurrentLimit (mA) */
DXL_Result XM430_ReadCurrentLimit(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteCurrentLimit(DXL_Device *device, float value, DXL_Time time);

/* VelocityLimit (rpm) */
DXL_Result XM430_ReadVelocityLimit(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WriteVelocityLimit(DXL_Device *device, float value, DXL_Time time);

/* PWMLimit (%) */
DXL_Result XM430_ReadPWMLimit(DXL_Device *device, float *out, DXL_Time time);
DXL_Result XM430_WritePWMLimit(DXL_Device *device, float value, DXL_Time time);

/* ProfileAcceleration (raw uint32_t) */
DXL_Result XM430_ReadProfileAcceleration(DXL_Device *device, uint32_t *out, DXL_Time time);
DXL_Result XM430_WriteProfileAcceleration(DXL_Device *device, uint32_t value, DXL_Time time);

/* ProfileVelocity (raw uint32_t) */
DXL_Result XM430_ReadProfileVelocity(DXL_Device *device, uint32_t *out, DXL_Time time);
DXL_Result XM430_WriteProfileVelocity(DXL_Device *device, uint32_t value, DXL_Time time);

/* PositionPGain (raw uint16_t) */
DXL_Result XM430_ReadPositionPGain(DXL_Device *device, uint16_t *out, DXL_Time time);
DXL_Result XM430_WritePositionPGain(DXL_Device *device, uint16_t value, DXL_Time time);

/* PositionDGain (raw uint16_t) */
DXL_Result XM430_ReadPositionDGain(DXL_Device *device, uint16_t *out, DXL_Time time);
DXL_Result XM430_WritePositionDGain(DXL_Device *device, uint16_t value, DXL_Time time);

/* ID (raw uint8_t) */
DXL_Result XM430_ReadID(DXL_Device *device, uint8_t *out, DXL_Time time);
DXL_Result XM430_WriteID(DXL_Device *device, uint8_t value, DXL_Time time);
DXL_Result XM430_SyncReadID(DXL_Group *group, DXL_ReadMode mode, uint8_t *out, size_t capacity, DXL_Time time);

/* BaudRate (bps，庫負責代碼對照) */
DXL_Result XM430_ReadBaudRate(DXL_Device *device, uint32_t *out, DXL_Time time);
DXL_Result XM430_WriteBaudRate(DXL_Device *device, uint32_t value, DXL_Time time);

/* FirmwareVersion (raw uint8_t) */
DXL_Result XM430_ReadFirmwareVersion(DXL_Device *device, uint8_t *out, DXL_Time time);

/* StatusReturnLevel (raw uint8_t) */
DXL_Result XM430_ReadStatusReturnLevel(DXL_Device *device, uint8_t *out, DXL_Time time);

/* Shutdown (raw uint8_t) */
DXL_Result XM430_ReadShutdown(DXL_Device *device, uint8_t *out, DXL_Time time);

/* HardwareErrorStatus (raw uint8_t) */
DXL_Result XM430_ReadHardwareErrorStatus(DXL_Device *device, uint8_t *out, DXL_Time time);

/* PresentInputVoltage (V) */
DXL_Result XM430_ReadPresentInputVoltage(DXL_Device *device, float *out, DXL_Time time);

/* PresentTemperature (°C) */
DXL_Result XM430_ReadPresentTemperature(DXL_Device *device, uint8_t *out, DXL_Time time);

#endif
