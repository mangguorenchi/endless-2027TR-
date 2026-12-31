# AGENTS.md — Remote（自制遥控器发射端固件）

> 本文档面向所有在此工程中阅读、修改或审查代码的开发者与 AI 编程助手。改动任何源码前，请先通读本规范并严格遵守。

## 1. 工程定位与工具链

- **工程角色**：ROBOCON 2027 自制手持遥控器发射端固件，通过 E34 无线串口向车端（`2027rc_project（自制遥控）重构版` / 原版）发送控制帧，并与淘晶驰（TJC）串口屏交互。
- **主控与架构**：`STM32F103C8T6`（64 KB Flash / 20 KB RAM），**裸机非阻塞协作式主循环**（无 RTOS，`HAL_GetTick()` 1 ms 时基）。
- **编译环境**：Keil MDK-ARM，工程文件 `MDK-ARM/yaokon.uvprojx`，编译器 **ARM Compiler 6（`ARMCLANG V6`，`<uAC6>1</uAC6>`）**，纯 C99/C11。

---

## 2. 两层解耦与依赖注入架构

```text
Remote/
├── Core/                      # CubeMX 外设初始化与 main.c 装配层（通过 k_remote_hal 注入 Bsp 到 App）
├── MDK-ARM/
│   ├── App/                   # [L2 纯 C 业务逻辑层 — 严禁任何 STM32 HAL 依赖，100% PC 可单测]
│   │   ├── remote_config.h    #   全机唯一参数真源（ADC 映射/极性、滤波、周期、协议常量、Flash 地址）
│   │   ├── remote_crc.h       #   CRC-8（poly 0x07，无线帧）+ CRC-32（Flash 校准记录）
│   │   ├── joystick.{c,h}     #   16 点去极值均 + 3 点中值 + Q4 EMA、±12 线性死区、纯定点、两步校准
│   │   ├── screen_proto.{c,h} #   10 B 串口屏流式解析（0xAE 重同步 + 50 ms 超时）与脏标记 TJC 组帧
│   │   ├── remote_proto.{c,h} #   深 8 FIFO 一次性按键队列 + 18 B 无线帧打包
│   │   ├── remote_store.{c,h} #   40 B 校准结构体序列化 + Magic "RMT2" + CRC-32 校验
│   │   └── remote_app.{c,h}   #   协作式调度主状态机、急停 0x0E 高优通道、Keil Watch 在线校准入口
│   ├── Bsp/                   # [L1 STM32F1 硬件适配层] 实现 remote_hal_t 函数指针接口
│   │   ├── bsp_adc.{c,h}      #   ADC1 + DMA1_Ch1 Circular 16x4 过采样（关闭 HT/TC，0 Hz ADC 中断）
│   │   ├── bsp_uart.{c,h}     #   USART1_TX(DMA1_Ch4)、USART2_RX(DMA1_Ch6 128 B 环形)、USART2_TX(DMA1_Ch7) + 错误自愈
│   │   ├── bsp_flash.{c,h}    #   HAL_FLASHEx_Erase 页擦写与回读校验（0x0800E000）
│   │   └── bsp_watchdog.{c,h} #   CMSIS IWDG（~500 ms，调试暂停冻结）
│   └── HARDWARE/              # 保留未用驱动（E34_config.* / nrf24l01.*），禁止直接调用 E34_set()
└── tests/test_remote.c        # PC 主机端到端单元测试（Mock remote_hal_t，9 套件）
```

### 2.1 分层依赖红线
1. **`MDK-ARM/App/` 零硬件依赖（最高优先级规则）**：
   - **严禁**在 `MDK-ARM/App/` 任意文件中 `#include "stm32f1xx_hal.h"`、`main.h` 或 `MDK-ARM/Bsp/*.h`。
   - 所有新增外设能力必须先在 `remote_app.h` 的 `remote_hal_t` 中定义回调接口，再由 `MDK-ARM/Bsp/` 实现并在 `Core/Src/main.c` 的 `k_remote_hal` 注入。
2. **`Core/`**：外设初始化保留在 CubeMX 生成区；`main.c` 仅在 `USER CODE` 内完成装配、`g_keil_cal_cmd` 轮询与 `remote_app_step(&g_remote_app, HAL_GetTick())`。
3. **`MDK-ARM/HARDWARE/`**：`E34_config.c` 的 `E34_set()` 未初始化且从未启用，E34-2G4D20D 模块参数（地址/信道/115200 8N1；空中速率出厂固定自适应不可配）一律由 EBYTE 上位机离线配置，勿在固件中贸然写模块配置帧。

---

## 3. 协作式调度周期与外设配置

| 任务 / 通道 | 周期 / 参数 | 硬件通道 | 说明 |
|---|---|---|---|
| 摇杆采样与滤波 | `5 ms` | `ADC1` + `DMA1_Ch1` Circular（16×4） | `Rank1..4 = RX(PB1), LX(PA7), LY(PA6), RY(PB0)`；关闭 DMA HT/TC 中断（0 Hz ISR） |
| 无线帧发射 | `20 ms`（50 Hz） | `USART1_TX`（115200 8N1，DMA1_Ch4） | 非阻塞 DMA 发送，发前必判忙 |
| 串口屏收发 | 实时收 / `50 ms` 刷（`200 ms` 保活） | `USART2_RX`（DMA1_Ch6 128 B 环形）/ `TX`（DMA1_Ch7） | 仅数据变化或保活到期时组帧刷新，发前必判忙 |
| 状态灯与看门狗 | LED `500 ms`（校准 `125 ms`） | `PA8` / CMSIS IWDG（~500 ms） | Fault 点亮 `PA8` 后自复位 |
| Flash 校准存储 | 按需异步保存 | `0x0800E000`（1 KB 页） | 40 B 结构，Magic `0x524D5432`（`"RMT2"`）+ CRC32 |

---

## 4. 双端协议红线（与车端 `dm_demo` 强对齐）

修改任何字节定义必须同步修改车端 `2027rc_project（自制遥控）重构版` 与原版：

1. **无线发射帧（固定 18 字节，`USART1` 115200 8N1）**：
   - `[0] = 0xAE` 帧头
   - `[1..8]` 四路摇杆（每轴 2 字节大端无符号，`值 = 摇杆百分比 × 100`，范围 `0..10000`，中位 `5000`）
   - `[9] = 0x80 | chassis_speed_pct`（上电默认 `50%`，不掉电保存）
   - `[10]` 按键字节（低 4 位为一次性按键脉冲，高 4 位为保持按键含气泵位；急停为 `0x0E`）
   - `[11..13]` 附加字段 `other_data`
   - `[14] = 0x80 | lift_jog_pct`（上电默认 `50%` 中位锁止）
   - `[15]` `CRC-8`（poly `0x07`，覆盖 `[0..14]`）
   - `[16] = 0xFF`，`[17] = 0xFE` 帧尾
2. **串口屏输入帧（固定 10 字节，`USART2` 115200 8N1）**：
   - `[0]=0xAE, [1]=0xAA, [2]=指令类型(0xB0按键/0xB1抬升滑块/0xB2车速滑块/...), [3..7]=载荷, [8]=0xFF, [9]=0xFE`。
3. **急停 `0x0E` 高优先级安全通道**：
   - 串口屏 `AE AA B0 0E 00 00 00 00 FF FE` **全页面放行**（含校准页 `page == 2`）。
   - 触发后必须清空普通事件队列、立即插队发射并按 20 ms 节拍连发 **5 帧**；连发帧内强制四摇杆中位 `5000`、`frame[10] = 0x0E`（清高 4 位含气泵位）、`other_data` 清 0。
4. **校准安全锁中位**：
   - 进入校准页（`page == 2`）或通过 Keil Watch 触发 `g_keil_cal_cmd = 1` 期间，无线帧必须锁定四摇杆中位 `5000` 且清空按键，防止画圈校准时车体暴走。

---

## 5. 代码规范与资源约束（AI 改代码必守）

1. **严禁阻塞与中断膨胀**：
   - 所有业务逻辑只在 `main()` 主循环非阻塞执行，**严禁**放回 `TIM2` 或 UART 中断。
   - **严禁**写无超时的 `while (__HAL_UART_GET_FLAG(..., UART_FLAG_TC) != SET)` 等死等循环。
   - DMA 发送前必须检查 `ready()`，禁止在传输未完成时覆写发送缓冲区。
2. **STM32F103C8 资源红线（20 KB RAM / 2 KB 栈 `0x800`）**：
   - 严禁 `malloc/free`、严禁 C++、严禁在函数栈上定义大数组（如数百字节字符串缓冲或 1 KB Flash 页缓冲须用静态成员或直接流式处理）。
   - 摇杆滤波与线性死区映射保持**纯定点整数运算**，禁止引入 `float/double` 软浮点拖慢主循环。
3. **编码与工程维护**：
   - 所有文件统一 **UTF-8 无 BOM**（严禁 GBK 混编导致注释/屏协议乱码）。
   - 未经明确要求，勿改动 `remote_config.h` 中的 ADC 通道映射、轴反向标志（`REMOTE_AXIS_*_INVERT`）与默认校准回退值（`25 / 290 / 556`）。
   - 新增 `.c` 文件必须同步加入 `MDK-ARM/yaokon.uvprojx`。

---

## 6. 修改后的必做验证

1. **PC 主机单元测试（必须 9/9 套件全通过）**：新增逻辑须在 `tests/test_remote.c` 补单测，在 `Remote/` 根目录执行：
   ```bash
   gcc -std=c11 -Wall -Wextra -Werror -IMDK-ARM/App \
     tests/test_remote.c \
     MDK-ARM/App/joystick.c MDK-ARM/App/remote_proto.c \
     MDK-ARM/App/screen_proto.c MDK-ARM/App/remote_store.c \
     MDK-ARM/App/remote_app.c \
     -o test_remote.exe && ./test_remote.exe
   ```
   （运行完请删除临时 `test_remote.exe`。）
2. **Keil MDK-ARM 编译（必须 `0 Error(s), 0 Warning(s)`）**：
   - 编译 `MDK-ARM/yaokon.uvprojx`，确认 `0 Error(s), 0 Warning(s)`，且 `g_remote_app`、`g_keil_cal_cmd` 符号可见。
3. **进度记录**：完成后同步更新本目录的 `progress.md`。
