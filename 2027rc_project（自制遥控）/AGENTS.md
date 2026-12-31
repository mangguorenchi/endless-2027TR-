# AGENTS.md — 2027rc_project（自制遥控）（车端原版固件 v1）

> 本文档面向所有在此工程中阅读、修改或审查代码的开发者与 AI 编程助手。动手前请先确认是否确实需要在原版工程上修改。

## 1. 工程定位（重要）

- **工程角色**：ROBOCON 2027 车端 **v1 原版固件（历史稳定对照 / 紧急回退基线）**。
- **开发流向约定**：**所有新功能与架构演进一律优先在同仓库的 `2027rc_project（自制遥控）重构版` 进行**。除非用户明确要求修复或回溯原版，否则不要主动改动本目录，也**禁止**把重构版（v2）的 `robot_bus` / `robot_init` / `modules/*` API 直接粘贴到本工程。
- **主控与工具链**：`STM32H723VGTx`（达妙 DM-MC-Board02）+ FreeRTOS（CMSIS-RTOS v2），Keil MDK-ARM（`dm_demo/MDK-ARM/R1.uvprojx`），**ARM Compiler 5（`ARMCC V5.06`，`<uAC6>0</uAC6>`）**，纯 C99。

---

## 2. 目录分层与文件职责

```text
dm_demo/
├── Core/                     # CubeMX 生成区：外设初始化与 freertos.c（创建 4 个任务与队列）
├── bsp/                      # [L1 底层驱动与控制算法层] 不反向依赖 app/
│   ├── chassis/              #   chassis.{c,h}（麦轮运动学/斜坡）、pid.{c,h}、gyro_HI14.{c,h}、gyro_MINS500.h、ZifoLib.{c,h}
│   └── uper/                 #   DJI_C620.{c,h}、DM4310.{c,h}，以及保留备用驱动（drv_can/Unitree_GO/handle_rev/DJI_Transform_master）
├── app/                      # [L2 应用与外设调度层]
│   ├── config.h              #   全车唯一参数真源（吸盘/夹爪/抬升/底盘/遥控/IMU 参数）
│   ├── my_main.h             #   共享队列句柄 Chassis_To_CanHandle 声明
│   ├── fdcan_it.{c,h}        #   FDCAN1/2/3 收发回调、App_FDCAN(电流环)、Chassis_Task(底盘解算)
│   ├── usart_it.{c,h}        #   USART10 Circular DMA(128 B) 接收、断线恢复、滑块点动服务
│   ├── remote_Rx.{c,h}       #   18 B 无线帧解析、滑动 0xAE 重同步、±3% 死区、急停 0x0E 锁存
│   ├── remote_crc.h          #   CRC-8（poly 0x07）
│   ├── chassis_control.{c,h} #   底盘模式与速度控制封装
│   ├── gripper.{c,h}         #   夹爪(ID5) + 抬升(ID6) 状态机与滑块点动
│   ├── suction.{c,h}         #   3 台达妙 DM4310 吸盘任务与标定/遥控逻辑
│   └── imu_modbus.{c,h}, hipnuc.{c,h} # 485 Modbus 陀螺仪轮询与协议解析
├── tests/                    # PC 主机分模块单测（remote_rx/、lift/、dm4310/、chassis_guard/）
└── _archive/                 # 工程瘦身归档的未编译旧代码，只读，严禁重新引入
```

### 2.1 分层守则
1. **`Core/`**：只改 `USER CODE BEGIN / END` 块内代码，禁止在生成区写业务逻辑。
2. **`bsp/`**：只放硬件协议封装与纯算法（运动学、PID、电调/达妙编解码），**禁止反向 `#include` `app/` 中的业务状态机**。
3. **`app/`**：所有参数集中放 `app/config.h`；业务状态机与 RTOS 任务放在 `app/`；不要把大段驱动编解码直接塞进中断回调。

---

## 3. RTOS 任务与硬件资源约定

### 3.1 FreeRTOS 4 任务结构（定义于 `Core/Src/freertos.c`）

| 任务名 | 优先级 | 栈大小 | 职责说明 |
|---|---|---|---|
| `FDCAN`（`App_FDCAN`） | `AboveNormal1` | 2048 B | 2 ms `vTaskDelayUntil`：消费 `Chassis_To_CanHandle`（单槽覆盖）并下发四轮 `0x200` 电流 |
| `Gripper`（`Gripper_Task`） | `AboveNormal1` | 2048 B | 1 ms 周期：夹爪(ID5)与抬升(ID6)闭环控制并合发 `0x1FF` |
| `Chassis`（`Chassis_Task`） | `AboveNormal` | 2048 B | 2 ms `vTaskDelayUntil`：读取遥控/IMU、速度斜坡与麦轮解算，投递至队列 |
| `Suction`（`Suction_Task`） | `Normal` | 2048 B | 10 ms 周期：3 台达妙 DM4310 吸盘控制（`FDCAN2`） |

### 3.2 硬件总线与内存约束
- **`FDCAN1`（1 Mbps）**：底盘 C620 ID1~4（`0x200`）、夹爪 ID5 + 抬升 ID6（`0x1FF`）。
- **`FDCAN2`（1 Mbps）**：3 台达妙 DM4310（ID 1/2/3）。
- **`FDCAN3`（500 kbps，0 TX FIFO）**：仅保留只读监听，禁止挂需要发送的电机。
- **`USART10`（PE2/PE3，115200 8N1）**：Circular DMA 128 B 缓冲必须在 **AXI SRAM**；DTCM 固定地址诊断计数器 `0x20000000..0x20000014`（`remote_last_rx_size` 等）禁止移动。
- **`R1.uvprojx`**：已开启 `<umfTarg>1</umfTarg>`，**勿手改 `R1.sct`**；新增 `.c` 文件必须同步加入 `dm_demo/MDK-ARM/R1.uvprojx`。

---

## 4. 代码规范与硬约束

1. **编译器与编码**：严格遵守 **C99 + ARMCC V5.06 兼容**，禁止 C++、禁止 `malloc/free`、禁止 VLA；统一 **UTF-8 无 BOM** 编码。
2. **中断与阻塞红线**：
   - `CHASSIS_HEADING_ENABLE == 0u` 时，严禁在 `App_FDCAN` 内调用阻塞的 `imu_modbus_init()` / `imu_modbus_poll()`（否则会造成 5 Hz 电流环顿挫）。
   - `HAL_UART_ErrorCallback` 中不得清 `received_valid`（在线判定仅走 `CHASSIS_REMOTE_TIMEOUT_MS` 超时），防止单个线噪字节造成底盘抽搐。
   - 恢复 RS485 默认串口配置时，若此前扫描开启过 TX/RX 反相位，必须显式设置 `TXINVERT_INIT | RXINVERT_INIT` 为 `DISABLE` 再调用 `HAL_UART_Init`。
3. **安全底线**：
   - 急停键值 `0x0E` 经 CRC8 校验后永久锁存，必须同时切断底盘 `0x200`、夹爪/抬升 `0x1FF`、3 台 DM4310、滑块点动与气泵，重启车端方可解除。
   - 未经明确要求，**严禁修改** `app/config.h` 中已实车验证的方向极性（`REMOTE_SIGN_*`、`CHASSIS_DIR_*`、`GRIP_DIRECTION`）、PID 参数、回零限流与机械行程。
   - 无线帧 18 字节协议（`0xAE ... CRC8 0xFF 0xFE`）必须与 `Remote` 工程保持逐字节一致。

---

## 5. 修改后的必做验证

1. **PC 主机单测**：修改遥控接收、抬升或达妙逻辑后，必须用 GCC（`-Wall -Wextra -Werror`）跑通 `dm_demo/tests/` 下对应子目录的单测（`remote_rx/`、`lift/`、`dm4310/`、`chassis_guard/`），完成后清理临时 `.exe`。
2. **Keil 编译检查**：编译 `dm_demo/MDK-ARM/R1.uvprojx`，必须达到 **`0 Error(s), 0 Warning(s)`**。
3. **文档同步**：本目录的 `progress.md` 同步记录变更与验证结论。
