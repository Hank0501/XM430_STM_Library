# XM430_STM_Library

這個庫透過 STM32F4 HAL、UART 與 Normal DMA 控制一條半雙工 DYNAMIXEL Protocol 2.0 匯流排，支援 1～15 軸。呼叫端在前景同步等待，UART 和 DMA 中斷必須保持運作。程式沒有動態配置記憶體，也不需連結 ROBOTIS SDK。

**這一版需要同步移植使用端。** 舊的 `DXL_SetRxFinished`、`DXL_SetTxFinished`、全域旗標、緩衝區與內部拆包函式已移除。未移植的韌體請繼續使用原版本。

## 建置與硬體

應用程式只需 include `my_dynamixel.h`。將庫目錄加入 include path，編譯下列四個 C 檔，並啟用 C99 以上、標準數學函式與有限值檢查。請勿使用會省略 NaN 檢查的浮點最佳化選項。韌體專案不要加入 `tests/`。

| 原始檔 | 職責 |
| --- | --- |
| [my_dynamixel.c](my_dynamixel.c) | 舊 API、控制表與實體單位 |
| [xm430_bus.c](xm430_bus.c) | 軸清單、單軸與群組交易、回饋與診斷 |
| [dxl_protocol2.c](dxl_protocol2.c) | 純 C 組包、原始 CRC、填充與解碼 |
| [dxl_port_stm32.c](dxl_port_stm32.c) | 方向控制、DMA 進度、中止與復原 |

- 使用 8N1，TX 和 RX DMA 各一條，Normal、byte 對齊、記憶體自增、FIFO 關閉。開啟 UART、TX DMA、RX DMA 的 IRQ 並轉交 HAL。方向腳高電位發送、低電位接收。預先啟動 RX 時，收發器必須能抑制本機 TX 回音。
- 每條 UART 配置一個零初始化的長期有效 `DXL_Bus`，放在 DMA 可存取的 SRAM，避開 F407 的 CCM。軸陣列也須長期有效。避免把整組回饋放在小型 ISR 或主程式堆疊。
- 同一條匯流排只允許一個前景呼叫者。多工作業環境請在應用層序列化。ISR 只轉送事件，不發起交易。請勿在未完成的交易中重設 bus 或改動軸清單。
- 微秒時鐘須持續前進，可用已啟動、1 MHz、ARR 為 0xFFFFFFFF 的 32 位元 TIM2。由專案傳入函式指標，庫不引用專案的計時器符號。時鐘停走會讓期限失效。

## 從原版移植

以下以 USART6 為例。若專案已有 HAL callbacks，將對應分支合併進既有函式。

```c
#include "my_dynamixel.h"

static DXL_Bus dxl;
static DXL_FeedbackFrame frame;

static uint32_t Hand_NowUs(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DXL_OnTxComplete(&dxl);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DXL_OnUartError(&dxl, huart->ErrorCode);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DXL_OnRxStopped(&dxl);
}
```

移除 USART6 在 `HAL_UART_RxCpltCallback` 的舊通知。保留底層 DMA 中斷和 HAL 處理。TX 方向切換要等 UART TC，不能提前在 DMA TX 搬完時釋放匯流排。

先執行既有的各次 `DXL_InitServo`，接著綁定一次。ID 可不連號，每軸須使用相同 UART 和方向腳。以下示意使用一個獨立的啟動期限，值需依通訊設定驗證。

```c
DXL_Result Hand_Probe(void)
{
    DXL_Result rc = DXL_AttachBus(&dxl, myServoList, TOTAL_SERVO_NUM, Hand_NowUs);
    if (rc != DXL_OK) return rc;
    return DXL_ProbeFeedbackUntil(&dxl, true, Hand_NowUs() + 100000u);
}
```

`DXL_ProbeFeedbackUntil` 逐 ID Ping，辨認 [XM430-W350](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/) 或 [XM430-W210](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/)，讀回回覆等級、回覆延遲、Drive Mode、Operating Mode 與 Current Limit，再試讀整組回饋。它不寫 EEPROM、不啟用扭矩。應用端須核對實際數值是否符合控制需求，並處理部分啟動失敗。通訊或驗證失敗時停止啟動。復原後可單獨重做 probe，無需重新綁定。

預設使用標準 Sync Read。傳入 `tryFast = true` 且所有軸韌體至少 v45 時才試用 [Fast Sync Read](https://emanual.robotis.com/docs/en/dxl/protocol2/#fast-sync-read-0x8a)，整包驗證成功才設為 `dxl.fastSyncRead`。含舊版韌體時試讀標準模式。若 Fast 試讀本身失敗，呼叫端須處理錯誤，確認復原後可用 `tryFast = false` 重新驗證。執行中不在同一輪自動重送或切換。

## 一輪控制

新 API 使用同一個微秒時鐘的絕對截止時間，前後差須小於 2³¹ µs，可跨 uint32_t 回捲。`DXL_OK` 為 0，請明確比較結果。從本輪**預定**起點計算，先為控制運算、寫入和中斷預留實測時間。以下範例只說明呼叫順序，應用端負責控制律、漏拍與故障輸出。

```c
DXL_Result Hand_Step(uint32_t t0, uint32_t computeUs, uint32_t writeUs, uint32_t guardUs)
{
    if ((uint64_t)computeUs + writeUs + guardUs >= 1700u)
        return DXL_ERR_INVALID_PARAM;
    uint32_t txEnd = t0 + 1700u - guardUs;
    uint32_t writeStart = txEnd - writeUs;
    uint32_t readEnd = writeStart - computeUs;
    DXL_Result rc = DXL_ReadFeedbackUntil(&dxl, &frame, readEnd);
    if (rc != DXL_OK) return rc;
    if (Hand_NowUs() - readEnd < 0x80000000u) return DXL_ERR_DEADLINE;
    Hand_ComputeGoalCurrent(&frame, goal_current_list);
    if (Hand_NowUs() - writeStart < 0x80000000u) return DXL_ERR_DEADLINE;
    return DXL_WriteGoalCurrentUntil(&dxl, goal_current_list, TOTAL_SERVO_NUM, txEnd);
}
```

- 每軸從 126 連讀 10 bytes，依清單順序提供 `frame.axis[i]`，含 ID、帶符號的原始電流、速度與位置，以及 `current_mA`、`velocity_rpm`、`position_deg`。整組成功才交付，失敗時不可使用舊 frame 推進控制器或濾波歷史。
- 兩種讀法共用 375 bytes 的 RX DMA，輪詢容量減 NDTR。九軸請求為 23 bytes。標準回覆未填充時共 189 bytes，各包先按 16 位元 Length 驗 CRC 再去填充。Fast 回覆共 134 bytes，驗證整包最終 CRC 與各段 ID、Error，不去填充。Fast 沒有獨立單軸封包，`Response.params` 有解碼值，單軸原始封包、長度和 CRC 清零。
- `DXL_WriteGoalCurrentUntil` 接受 mA，要求每軸已由 probe 或 `getServo_CurrentLimit` 讀回限流值。修改限流後要再次讀回。非有限值、未知限流或任一軸超限會阻止整組傳送。應用端仍須施加更嚴格的機構與控制限制。九軸廣播寫入通常為 41 bytes，成功僅表示 UART 已完成發送並釋放匯流排，無逐軸 ACK。
- 庫會檢查最低線路時間，並在停收與回饋解碼後、交付前檢查期限。仍須預留資料交付、方向切換、中斷及排程延遲。在目標板量測完整一輪並保留餘裕，模擬器無法驗證 1,700 µs 保證。

## 診斷與復原

`DXL_GetLastDiag(&dxl)` 指向下一筆交易會覆寫的資料。先保存結果再做單軸診斷。遮罩以綁定清單的索引編號，九軸全有效為 `0x01FF`。標準模式可見已驗證的前段，Fast 失敗時整組遮罩歸零。另記錄每軸 Error、UART 錯誤、線路 bytes、交易時間與連續群組讀取失敗數。單軸成功不清除此計數。

逾時、封包錯誤或停止 DMA 失敗時，檢查 `dxl.recoveryRequired`。庫會拒絕未復原的交易。應用端需先在控制週期外等到先前回覆已全部結束、線路確定安靜，再呼叫 `DXL_RecoverBus`。此函式檢查 HAL、DMA stream 和中止狀態，無法替應用端辨認晚到的舊回覆。仍忙碌時不可覆寫 bus 或重用 DMA 記憶體。若中斷遺失，需在停止控制後處理硬體及驅動重設。停止更新命令時馬達仍可能維持上次輸出，故障策略與獨立停機由使用端負責。

舊的 `getServo_*`、`setServo_*` 和 `syncRead_Present*` 維持毫秒 timeout。舊 void 介面無法回報失敗，改用 `DXL_WriteGoalCurrentUntil`、`DXL_WriteGoalPositionUntil`、`DXL_SetIDUntil`、`DXL_SetBaudRateUntil` 或 `DXL_FactoryResetUntil`。單軸寫入預設等 ACK，讀回 Status Return Level 為 1 時只等 TX 完成，等級 0 僅能靠 Ping 確認連線。維護時才變更 ID、baud 或重置，操作後重新確認連線與設定。廣播 Ping 或廣播重置限實體單機。

## 離線測試

安裝帶 newlib 的 Arm GNU Toolchain，將 `arm-none-eabi-gcc` 放入 PATH，或透過 `--cc` 傳入完整路徑。在庫根目錄執行以下命令。

```sh
python -m pip install unicorn==2.1.4 pyelftools==0.32
python tests/run_arm.py
```

四組測試在 Cortex-M4 模擬器執行，使用模擬 HAL，涵蓋標準和 Fast 回覆、填充、CRC、遺漏及重複 ID、DMA 中止、逾時回捲、限流與啟動選模。實機仍需驗證 UART TC 到方向切換、停收中斷、晚到回覆、整體堆疊餘裕與最壞週期。
