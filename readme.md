# XM430_STM_Library

STM32F4 HAL 上的 DYNAMIXEL Protocol 2.0 通訊庫。每條 UART 有一個 `DXL_Bus`，單顆用 `DXL_Device`，多顆用 `DXL_Group`。每筆群組讀取可選 Standard 或 Fast。專案自行決定要讀的範圍、資料結構與控制週期。

| 需求 | 單顆 | 多顆，同位址同長度 |
| --- | --- | --- |
| 讀 XM430 位置，角度 | `XM430_ReadPresentPosition` | `XM430_SyncReadPresentPosition` |
| 寫 XM430 速度，rpm | `XM430_WriteGoalVelocity` | `XM430_SyncWriteGoalVelocity` |
| 讀任意連續區塊，bytes | `DXL_ReadBlock` | `DXL_SyncReadBlock` |
| 寫任意連續區塊，bytes | `DXL_WriteBlock` | `DXL_SyncWriteBlock` |

完整的 [XM430 函式與單位](xm430.h)、[通用指令](dxl_instruction.h)、[對象與時間](dxl_bus.h)、[錯誤碼與容量](dxl_types.h) 和 [舊介面移植對照](MIGRATION.md) 可直接查閱。具名操作各有獨立的 C 函式，內部共用編解碼與交易流程。其他 Protocol 2.0 型號可依其控制表使用原始單顆與 Standard 群組操作。

## 加入工程

把庫目錄加入 include path，應用程式引用 `my_dynamixel.h`。以下五個來源檔都要編譯，排除 `tests/`。使用 C99 以上並連結數學函式，保留 `isfinite` 的 NaN 和無窮值檢查。無動態配置，也無 SDK 相依性。

| 來源檔 | 職責 |
| --- | --- |
| [dxl_bus.c](dxl_bus.c) | 初始化、成員順序、期限、交易診斷 |
| [dxl_instruction.c](dxl_instruction.c) | Ping、維護、原始讀寫、群組檢查與資料交付 |
| [xm430.c](xm430.c) | [控制表](control_table.h)、具名讀寫、設定快取與單位換算 |
| [dxl_protocol2.c](dxl_protocol2.c) | 封包、CRC、byte stuffing、兩種回覆格式 |
| [dxl_port_stm32.c](dxl_port_stm32.c) | [HAL 事件與復原](dxl_port_stm32.h)、方向腳、DMA 進度與停收 |

- UART 使用 8N1，鮑率與馬達一致。TX、RX DMA 各一條，Normal 模式、byte 對齊、記憶體自增、周邊位址固定、FIFO 關閉。啟用 UART 及兩條 DMA 的 IRQ，交給 HAL 處理。收發器方向腳高發送、低接收。RX 會先啟動，硬體須抑制本機回音。
- `DXL_Bus` 須先清零並放在 DMA 可存取的 SRAM，避開 F407 的 CCM。Bus 和 Device 在使用期間保持原位。每條匯流排只允許一個前景呼叫者，RTOS 由應用層序列化。交易同步等待，ISR 只轉送事件。
- 計時器須持續以 1 MHz 運轉，範例使用已啟動的 TIM2，ARR 為 `0xFFFFFFFF`。時鐘停走會使逾時機制失效。若已有 HAL callbacks，請合併以下 USART6 分支。

## 單顆獨立測試

以下程式碼可依序放在同一個 C 檔。外設完成初始化後只呼叫一次 `BenchInit()`，成功時以 `ReadOne(&deg)` 讀 ID 7。單顆操作無須建立群組。

```c
#include "my_dynamixel.h"
#include "tim.h"
#include "usart.h"

static DXL_Bus bus;
static DXL_Device a;

static uint32_t NowUs(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u)
{
    if (u == &huart6) DXL_OnTxComplete(&bus);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
    if (u == &huart6) DXL_OnUartError(&bus, u->ErrorCode);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *u)
{
    if (u == &huart6) DXL_OnRxStopped(&bus);
}

static DXL_Result Attach(DXL_Device *d, uint8_t id)
{
    DXL_DeviceInfo info;
    DXL_Result rc = DXL_DeviceInit(d, &bus, id);
    if (rc != DXL_OK) return rc;
    return DXL_Ping(d, &info, DXL_TimeoutMs(10));
}

DXL_Result BenchInit(void)
{
    DXL_BusConfig cfg = {&huart6, GPIOD, GPIO_PIN_15, NowUs};
    DXL_Result rc = DXL_BusInit(&bus, &cfg);
    if (rc != DXL_OK) return rc;
    return Attach(&a, 7);
}

DXL_Result ReadOne(float *deg)
{
    return XM430_ReadPresentPosition(&a, deg, DXL_TimeoutMs(10));
}
```

`DXL_Ping` 取得 ID、型號及韌體版本。具名操作支援 XM430-W350 和 W210。型號不符時回傳 `DXL_ERR_UNSUPPORTED`。只想找出一顆未知 ID 時，先將該馬達**實體單獨接線**，再呼叫 `DXL_FindSingle`。它使用廣播 Ping，無法藉由軟體註冊數判斷線上只有一顆。

## 指定部分馬達與輸出容量

接著新增 ID 2 和 11。群組只選 11、7，ID 2 不參與這筆讀寫。`DXL_GroupInit` 複製成員指標清單，拒絕跨 bus、重複 ID 及空群組。同一顆可在多個群組中重用。

```c
static DXL_Device b, c;
static DXL_Group pair;
static float positions[4];

DXL_Result AddPair(void)
{
    DXL_Result rc = Attach(&b, 2);
    if (rc != DXL_OK) return rc;
    rc = Attach(&c, 11);
    if (rc != DXL_OK) return rc;
    DXL_Device *members[] = {&c, &a};
    return DXL_GroupInit(&pair, members, DXL_ARRAY_SIZE(members));
}

DXL_Result ReadPair(DXL_ReadMode mode)
{
    return XM430_SyncReadPresentPosition(&pair, mode, positions,
                                         DXL_ARRAY_SIZE(positions), DXL_TimeoutMs(10));
}
```

`ReadPair(DXL_STANDARD)` 與 `ReadPair(DXL_FAST)` 都只讀位置。`pair.count` 決定讀兩顆。`DXL_ARRAY_SIZE(positions)` 告訴庫輸出陣列可容納四個元素。成功時 `positions[0]` 對應 ID 11、`positions[1]` 對應 ID 7，後兩格保持原值。巨集只用在真正的陣列，函式收到指標時須另外傳入實際容量。

| API | 長度參數的單位 | 規則 |
| --- | --- | --- |
| `XM430_SyncRead…` | 元素數 | `capacity >= group.count` |
| `XM430_SyncWrite…` | 元素數 | `count == group.count` |
| `DXL_SyncReadBlock` | bytes | `capacityBytes >= group.count × bytesPerDevice` |
| `DXL_SyncWriteBlock` | bytes | `totalBytes == group.count × bytesPerDevice` |
| `DXL_ReadBlock`、`DXL_WriteBlock` | bytes | `bytes` 即本次單顆傳輸長度，緩衝區須至少有此大小 |

群組讀取容量不足回傳 `DXL_ERR_BUFFER_FULL`，群組寫入數量不符回傳 `DXL_ERR_INVALID_PARAM`，兩者都在發送前拒絕。讀取只在整筆成功後更新輸出。呼叫端提供的容量必須可信，C 指標本身沒有長度資訊。

## 連續讀取多個暫存器

Standard 和 Fast 都指定**起始位址、每顆的 byte 數、成員順序**。位址和長度對所有成員相同，長度包含中間經過的每個 byte。資料不連續時可分次讀，或依型號設定 Indirect Address。單一欄位已有具名函式時可直接使用。

- `DXL_STANDARD` 發 `0x82`，每顆回傳獨立 Status Packet。逐包檢查 CRC、移除填充，再驗證 ID、Error 和長度。
- `DXL_FAST` 發 `0x8A`，多顆共同回一個 Status Packet。整包驗證最終 CRC，按順序檢查各段 ID 和 Error。這個回覆不移除填充。庫只對已 Ping 且韌體版本至少 45 的 XM430-W350／W210 開放 Fast，可用 `XM430_SupportsFastSyncRead` 逐顆查詢。不支援時回傳 `DXL_ERR_UNSUPPORTED`，不會自行重試或切換模式。詳見 [ROBOTIS Protocol 2.0](https://emanual.robotis.com/docs/en/dxl/protocol2/#fast-sync-read-0x8a)。

以下依 [XM430 控制表](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#control-table-of-ram-area) 一次讀取 124 至 135，每顆 12 bytes。範例將 PWM、電流、速度和位置解碼到應用程式自己的結構。更換欄位只需調整讀取範圍和解碼方式。

```c
typedef struct {
    float pwm_percent, current_mA, velocity_rpm, position_deg;
} Sample;

static Sample samples[2];

DXL_Result ReadSamples(DXL_ReadMode mode)
{
    enum { width = 12 };
    uint8_t raw[DXL_ARRAY_SIZE(samples) * width];
    DXL_Result rc = DXL_SyncReadBlock(&pair, mode, XM430_ADDR_PRESENT_PWM,
                                      width, raw, sizeof raw, DXL_TimeoutMs(10));
    if (rc != DXL_OK) return rc;
    for (size_t i = 0; i < pair.count; ++i) {
        const uint8_t *p = raw + i * width;
        samples[i].pwm_percent  = XM430_PWMToPercent(DXL_DecodeInt16(p));
        samples[i].current_mA   = XM430_CurrentToMilliAmp(DXL_DecodeInt16(p + 2));
        samples[i].velocity_rpm = XM430_VelocityToRPM(DXL_DecodeInt32(p + 4));
        samples[i].position_deg = XM430_PositionToDegree(DXL_DecodeInt32(p + 8));
    }
    return DXL_OK;
}
```

## 寫入與讀回

請先確認實際型號、運轉模式、負載與設定限制。以下函式只示範介面，寫入前須由應用確定允許變更目標。具名單顆寫入先讀一次 `XM430_ReadStatusReturnLevel`。Level 2 等待回覆，Level 1 只等待 TX 完成。裝置若設定為 Level 0，一般 Read 無法取得設定值。原始單顆寫入 `DXL_WriteBlock` 可依已知回覆規則指定 `DXL_WAIT_STATUS` 或 `DXL_TX_ONLY`。

```c
DXL_Result WriteOneVelocity(float rpm)
{
    DXL_Time time = DXL_TimeoutMs(10);
    uint8_t level;
    DXL_Result rc = XM430_ReadStatusReturnLevel(&a, &level, time);
    if (rc != DXL_OK) return rc;
    return XM430_WriteGoalVelocity(&a, rpm, time);
}

DXL_Result WritePairVelocity(float rpm11, float rpm7)
{
    const float rpm[] = {rpm11, rpm7};
    return XM430_SyncWriteGoalVelocity(&pair, rpm, DXL_ARRAY_SIZE(rpm), DXL_TimeoutMs(10));
}
```

- 原始寫入也須先 Ping。群組寫入固定使用 Sync Write，`DXL_OK` 只確認 UART 發送完成。要確認各顆接受命令，請逐顆或以區塊讀回。寫入逾時可能已經送出，請先檢查裝置狀態。
- 寫入 XM430 Goal Current 前需逐顆以 `XM430_ReadCurrentLimit` 建立限流快取。原始與具名操作共用限流檢查。修改 Drive Mode、Operating Mode 或 Current Limit 後重讀限流。原始寫入若跨越 ID、Current Limit 或 Goal Current 等受保護欄位，請拆開單獨寫入。
- 變更 ID、鮑率、重設或重新 Ping 失敗後，確認接線與目前的 UART 設定，再重新 Ping 和讀回設定。庫不會自動修改 MCU 的鮑率。ID 寫入成功後 Device 改用新 ID，未收到預期回覆時須先確認實際 ID。使用 `DXL_FactoryReset` 前先把目標馬達獨立接線，確認要保留的 ID 和鮑率。

## 時限與診斷

所有通訊函式的最後一個參數都是 `DXL_Time`。`DXL_TimeoutMs(10)` 和 `DXL_TimeoutUs(500)` 從每次呼叫起算。多筆操作要共用同一截止點，可先建立 `DXL_Time end = DXL_DeadlineUs(DXL_NowUs(&bus) + 10000u)`，依序傳入同一個 `end`。請把時間差限制在 `INT32_MAX` µs 以內，使用 `DXL_DeadlineReached` 處理計時器回捲。

先檢查回傳值，再以 `DXL_GetLastDiag(&bus, &diag)` 複製最近一筆交易。`expectedMask`、`receivedMask` 與 `deviceError[i]` 依群組順序編號，單顆用第 0 格。Standard 失敗可能保留先前通過的遮罩，Fast 整包失敗時接收遮罩歸零。兩種模式失敗都保留原輸出。`txBytes`、`rxBytes`、`txUs` 與 `elapsedUs` 可協助查明逾時位置。

進入 RX 停收的交易另可查 `DXL_Diag.rxStopResult`。若解析已先回報 CRC 等錯誤，`result` 仍保留原始原因，停收逾時或尾端多出資料會記在 `rxStopResult`。未執行停收時此欄位預設為零，不能單獨證明通訊線可用。診斷結構已擴充，應用程式與庫須一併重建。

`DXL_GetBusState` 提供即時狀態。需要復原時，先保存診斷，等 UART、DMA 停止，確認線上已無延遲回覆，再呼叫 `DXL_RecoverBus(&bus, DXL_TimeoutMs(10))`。復原只處理通訊狀態，不會重送命令。是否繼續控制由應用決定。

## 容量與離線測試

預設 `DXL_MAX_DEVICES=15`、`DXL_MAX_DATA=16`。前者限制每條 bus 的註冊數，範圍為 1 至 16。後者限制每顆單筆資料長度，範圍為 4 至 255 bytes。請在工程層級統一設定巨集並完整重建所有來源檔，因為這會改變結構大小與 DMA 緩衝區。放大容量後請重新檢查 SRAM 與堆疊。

安裝含 newlib 的 Arm GNU Toolchain 與 Python，從庫根目錄執行以下命令。若編譯器未在 PATH 中，請使用 `--cc` 指定 `arm-none-eabi-gcc` 的完整路徑。

```sh
python -m pip install unicorn==2.1.4 pyelftools==0.32
python tests/run_arm.py
```

測試以 Unicorn 執行 Cortex-M4 程式，模擬 HAL、UART 和 DMA。涵蓋單顆與群組、兩種讀取格式、不同型號、容量不足、CRC、逾時與復原。`capacity` 額外以 16 顆、每顆 255 bytes 測試最壞填充。實體接線、IRQ 延遲、實際韌體支援與週期上限仍需上板驗證。
