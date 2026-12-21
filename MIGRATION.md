# 從舊版移植到群組 API

本表對應庫的 `96eeeee`。請移除工程中的 `my_dynamixel.c` 與 `xm430_bus.c`，按 [建置與使用範例](readme.md) 加入五個來源檔。入口仍為 `my_dynamixel.h`。新版移除舊別名與固定回饋結構。

1. 每條 UART 建立一次 `DXL_Bus`，逐顆 `DXL_DeviceInit` 和 `DXL_Ping`。群組選用同一條線上的成員，依輸出順序傳入指標。
2. 將回傳值改為檢查 `DXL_Result`，成功後才讀取輸出參數。單顆與群組共用 `DXL_Time`。原本的絕對期限用 `DXL_DeadlineUs(endUs)`，相對毫秒用 `DXL_TimeoutMs(ms)`。
3. 具名操作的單位見 [xm430.h](xm430.h)。群組讀取傳入模式和實際容量。群組寫入傳入與成員數相符的數量。原始區塊的長度均以 bytes 計。
4. 使用應用自己的資料結構儲存回饋。每次交易後即時複製診斷，下一次交易可能覆寫它。

| 舊函式 | 新函式與注意事項 |
| --- | --- |
| `DXL_InitServo`、`DXL_AttachBus` | `DXL_BusInit`、`DXL_DeviceInit`。需要群組時再呼叫 `DXL_GroupInit` |
| `DXL_PingUntil`、`servo_SinglePing` | `DXL_Ping` |
| `servo_BroadcastSinglePing` | `DXL_FindSingle` |
| `servo_FactoryReset`、`DXL_FactoryResetUntil` | `DXL_FactoryReset` |
| `DXL_ProbeFeedbackUntil` | `DXL_Ping` 及選用的設定讀回。應用依本次資料範圍試讀，庫不預設讀取 126 起 10 bytes |
| `DXL_ReadFeedbackUntil` | `DXL_SyncReadBlock`，由應用程式解碼 |
| `getServo_SyncRead` | `DXL_SyncReadBlock` |
| `setServo_SyncWrite` | `DXL_SyncWriteBlock` |
| `DXL_GetLastDiag` | `DXL_GetLastDiag`，改為複製快照 |
| `DXL_RecoverBus` | `DXL_RecoverBus`，補上統一時間參數 |
| `DXL_OnTxComplete` | `DXL_OnTxComplete` |
| `DXL_OnUartError` | `DXL_OnUartError` |
| `DXL_OnRxStopped` | `DXL_OnRxStopped` |
| `DXL_SetIDUntil`、`setServo_ID` | `XM430_WriteID` |
| `DXL_SetBaudRateUntil`、`setServo_BaudRate` | `XM430_WriteBaudRate` |
| `DXL_WriteGoalCurrentUntil`、`syncWrite_GoalCurrent` | `XM430_SyncWriteGoalCurrent` |
| `DXL_WriteGoalPositionUntil`、`syncWrite_GoalPosition` | `XM430_SyncWriteGoalPosition` |
| `setServo_OperatingMode` | `XM430_WriteOperatingMode` |
| `setServo_TorqueENA` | `XM430_WriteTorqueEnable` |
| `setServo_GoalCurrent` | `XM430_WriteGoalCurrent` |
| `setServo_GoalPosition` | `XM430_WriteGoalPosition` |
| `setServo_GoalVelocity` | `XM430_WriteGoalVelocity` |
| `setServo_GoalPWM` | `XM430_WriteGoalPWM` |
| `setServo_CurrentLimit` | `XM430_WriteCurrentLimit` |
| `setServo_VelocityLimit` | `XM430_WriteVelocityLimit` |
| `setServo_PWMLimit` | `XM430_WritePWMLimit` |
| `setServo_ProfileAcceleration` | `XM430_WriteProfileAcceleration` |
| `setServo_ProfileVelocity` | `XM430_WriteProfileVelocity` |
| `setServo_DriveMode` | `XM430_WriteDriveMode` |
| `setServo_ReturnDelayTime` | `XM430_WriteReturnDelayTime` |
| `setServo_Position_PGain` | `XM430_WritePositionPGain` |
| `setServo_Position_DGain` | `XM430_WritePositionDGain` |
| `getServo_Shutdown` | `XM430_ReadShutdown` |
| `getServo_BaudRate` | `XM430_ReadBaudRate` |
| `getServo_OperatingMode` | `XM430_ReadOperatingMode` |
| `getServo_TorqueENA` | `XM430_ReadTorqueEnable` |
| `getServo_PresentCurrent` | `XM430_ReadPresentCurrent` |
| `getServo_GoalCurrent` | `XM430_ReadGoalCurrent` |
| `getServo_CurrentLimit` | `XM430_ReadCurrentLimit` |
| `getServo_PresentPosition` | `XM430_ReadPresentPosition` |
| `getServo_PresentVelocity` | `XM430_ReadPresentVelocity` |
| `getServo_GoalVelocity` | `XM430_ReadGoalVelocity` |
| `getServo_VelocityLimit` | `XM430_ReadVelocityLimit` |
| `getServo_PresentPWM` | `XM430_ReadPresentPWM` |
| `getServo_GoalPWM` | `XM430_ReadGoalPWM` |
| `getServo_PWMLimit` | `XM430_ReadPWMLimit` |
| `getServo_ProfileAcceleration` | `XM430_ReadProfileAcceleration` |
| `getServo_ProfileVelocity` | `XM430_ReadProfileVelocity` |
| `getServo_DriveMode` | `XM430_ReadDriveMode` |
| `getServo_ReturnDelayTime` | `XM430_ReadReturnDelayTime` |
| `getServo_Position_PGain` | `XM430_ReadPositionPGain` |
| `getServo_Position_DGain` | `XM430_ReadPositionDGain` |
| `syncRead_ID` | `XM430_SyncReadID` |
| `syncRead_PresentPosition` | `XM430_SyncReadPresentPosition` |
| `syncRead_PresentCurrent` | `XM430_SyncReadPresentCurrent` |
| `syncRead_PresentVelocity` | `XM430_SyncReadPresentVelocity` |
| `getServo_FirmwareVersion` | `XM430_ReadFirmwareVersion` |
| `getServo_StatusReturnLevel` | `XM430_ReadStatusReturnLevel` |
| `getServo_HardwareErrorStatus` | `XM430_ReadHardwareErrorStatus` |
