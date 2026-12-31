# AGENTS.md — 2027rc_project（自制遥控）重构版（车端主力固件 v2）

> 本文档面向所有在此工程中阅读、修改或审查代码的开发者与 AI 编程助手。改动任何源码前，请先通读本规范并严格遵守。

## 1. 工程定位与工具链

- **工程角色**：ROBOCON 2027 车端**主力开发工程**（v2 纯 C99 三层架构）。新功能、结构改造、新电机/传感器接入一律优先在此工程开发。
- **主控与系统**：`STM32H723VGTx`（达妙 DM-MC-Board02）+ FreeRTOS（CMSIS-RTOS v2）。
- **编译环境**：Keil MDK-ARM，工程文件 `dm_demo/MDK-ARM/R1.uvprojx`，编译器 **ARM Compiler 5（`ARMCC V5.06`，`<uAC6>0</uAC6>`）**。
- **协作分支**：统一使用 `main` 分支，禁止私自创建零散临时分支推送到远端。

---

## 2. 三层架构与依赖规则（严格单向）

```text
dm_demo/
├── Core/                      # CubeMX 生成区：外设初始化、中断向量、RTOS 入口
├── bsp/                       # [L1 板级外设层] 仅封装 HAL/CMSIS，零业务逻辑
│   ├── bsp_can.{c,h}          #   FDCAN1/2/3 回调注册表、FIFO0 排空、Bus-Off 恢复
│   ├── bsp_uart.{c,h}         #   USART10 Circular DMA(AXI SRAM) + 停滞三态自愈 + DTCM 诊断计数
│   ├── bsp_gpio.{c,h}         #   气泵继电器与 PA15 板载按键抽象
│   ├── bsp_wdt.{c,h}          #   四关键任务签到门控 IWDG1
│   ├── chassis/               #   [bsp_reserved] 保留备用驱动（gyro_HI14/ZifoLib/gyro_MINS500.h）
│   └── uper/                  #   [bsp_reserved] 保留备用驱动（drv_can/Unitree_GO/handle_rev/DJI_Transform_master）
├── modules/                   # [L2 设备/协议/算法/总线层] 无跨子系统业务决策
│   ├── algorithm/             #   pid.{c,h}, ramp.{c,h}（纯数学，零 HAL/RTOS 依赖）
│   ├── bus/                   #   robot_bus.{c,h} 静态消息总线；robot_crit.h 临界区与 robot_elapsed_ms()
│   ├── daemon/                #   daemon.{c,h} 统一设备软看门狗与 g_daemon_online_mask
│   ├── motor/                 #   dji_motor / dm_motor / odrive_motor（协议编解码 + 发送口急停硬拦截）
│   ├── remote/                #   remote_proto.{c,h}, remote_crc.h（18 B 无线帧解析 + 深 8 按键队列）
│   └── imu/                   #   imu_service / imu_modbus / hipnuc（485 轮询 + CAN3 监听）
├── app/                       # [L3 业务与任务调度层] 状态机、仲裁与装配
│   ├── robot_config.h         #   全车唯一参数真源（app/config.h 仅转发包含本文件）
│   ├── robot_def.h            #   跨层数据结构与枚举（纯 C99，无 HAL 依赖）
│   ├── robot_init.{c,h}       #   唯一装配点：注册回调/守护 + 创建 5 个 RTOS 任务 + 全局 Watch 句柄
│   ├── robot_cmd.{c,h}        #   唯一遥控仲裁层：模式/急停/离线气泵保护/按键序号去重与分发
│   ├── chassis_app.{c,h}      #   四麦轮运动学、斜坡、速度 PID、车体系/场地系与柔顺直行锁头
│   ├── gripper_lift_app.{c,h} #   夹爪 + 抬升联动状态机（软停抢占、双速回零、防重力反拽）
│   └── suction_app.{c,h}      #   3 台达妙 DM4310 吸盘状态机
├── tests/v2/test_v2_robot.c   # PC 主机单元测试（-DROBOT_HOST_TEST，14 套件）
└── _archive/                  # 历史归档源码，只读参考，严禁重新加入编译
```

### 2.1 分层依赖红线
1. **`Core/`**：只允许在 `/* USER CODE BEGIN ... */` 与 `/* USER CODE END ... */` 之间做最小改动（调用 `Robot_Init()`、`Robot_CreateTasks()`、转发外设回调），**严禁写业务逻辑**。
2. **`bsp/`**：只能依赖 HAL / CMSIS 与 `robot_crit.h`，**严禁** `#include` `modules/` 或 `app/` 的业务头；向上一律通过回调函数（`bsp_can_register`、`bsp_uart_remote_init`）解耦。
3. **`modules/`**：可依赖 `bsp/`、`app/robot_def.h`、`app/robot_config.h`；**严禁**在 `modules/` 内写跨子系统决策状态机，且纯逻辑模块必须通过 `#if defined(ROBOT_HOST_TEST)` 保持 PC 可编译可单测。
4. **`app/`**：
   - `chassis_app`、`gripper_lift_app`、`suction_app` **彼此禁止直接互调**，也**禁止直接调用 HAL 外设函数**。
   - 子系统间通信一律通过 `modules/bus/robot_bus.h` 发布/订阅；电机控制一律通过 `modules/motor/*`；新增全局参数一律写入 `app/robot_config.h`。
5. **`bsp_reserved`（`bsp/chassis/`、`bsp/uper/`）**：保留并参与编译以兼容备用硬件，勿随意删除，也不要在其中混入新业务代码。

---

## 3. RTOS 任务与硬件资源约定

### 3.1 FreeRTOS 5 任务表（定义于 `app/robot_init.c`）

| 任务名 | 周期 | 优先级 | 栈大小 | 核心职责 | 看门狗签到 |
|---|---|---|---|---|---|
| `GripperLift` | 1 ms | `AboveNormal1` | 2048 B | 夹爪(ID5)/抬升(ID6) 控制与 `0x1FF` 下发 | 是 |
| `Chassis` | 2 ms | `AboveNormal1` | 2048 B | 底盘四轮 `0x200`（或 `ODRIVE_TEST_ENABLE=1` 时接管 ODrive 单轮） | 是 |
| `RobotCmd` | 5 ms | `AboveNormal` | 1536 B | `daemon_tick`、串口自恢复、遥控仲裁、气泵与 IWDG 喂狗 | 是 + 喂狗 |
| `Suction` | 10 ms | `Normal` | 2048 B | 3 台达妙 DM4310 状态机与 `FDCAN2` 下发 | 是 |
| `Imu` | 15 ms | `BelowNormal` | 1536 B | 独立低优 RS485 IMU 轮询（绝不阻塞高优底盘/夹爪） | 否 |

- 栈高水位实时监控数组：`g_robot_stack_free_words[0..4]`。
- 控制任务一律使用精确周期 `vTaskDelayUntil`，禁止改回 `osDelay` 导致周期漂移。

### 3.2 硬件总线与内存硬约束

| 外设 / 内存 | 配置与用途 | 禁止事项 |
|---|---|---|
| `FDCAN1` | 1 Mbps，8 TX FIFO：底盘 ID1~4（`0x200`）、夹爪 ID5 + 抬升 ID6（`0x1FF`）、可选 ODrive（`node_id=1`，`0x020~0x03F`） | 勿引入 ID 冲突；单轴 ODrive Mini 配 CAN 时必须把 `axis1.can_node_id=63` 且关 `axis1` 心跳，否则双轴重号静默丢帧 |
| `FDCAN2` | 1 Mbps：3 台达妙 DM4310 吸盘电机（ID 1/2/3） | 不可与 CAN1 3508 混插 |
| `FDCAN3` | 500 kbps，**0 TX FIFO**：仅保留 IMU 只读监听 | **严禁**往 `FDCAN3` 挂载需要发送控制帧的电机 |
| `USART10` | PE2/PE3，115200 8N1：自制遥控 Circular DMA（128 B） | DMA 缓冲必须位于 **AXI SRAM**（DTCM 无法被 DMA 访问）；DTCM 诊断计数器固定地址 `0x20000000..0x20000014` 严禁挪动 |
| 链接脚本 | `R1.uvprojx` 启用 `<umfTarg>1</umfTarg>` | **勿手改 `R1.sct`**（每次编译都会被 Keil 覆盖）；新增 `.c` 必须同步加入 `dm_demo/MDK-ARM/R1.uvprojx` |

---

## 4. 代码规范与安全红线（AI 改代码必守）

1. **语言与编译器兼容（ARMCC V5.06 + 纯 C99）**
   - 严禁引入 C++ 语法、`malloc/calloc/free` 动态内存分配、VLA 变长数组、无保护的 GCC 专属扩展。
   - 所有源文件统一 **UTF-8 无 BOM** 编码；`robot_config.h` 新增宏必须附带中文注释与物理单位。
   - 命名遵循当前模块风格：结构体类型 `xxx_t`、全局句柄 `g_xxx`、文件静态变量 `s_xxx`、常量表 `k_xxx`、宏全大写带模块前缀。
2. **中断与并发安全**
   - ISR 内只允许做收数入缓冲、更新原子/临界区状态、触发急停立即关气泵；**严禁**在中断中延时、打印或直接驱动复杂状态机。
   - **时基竞态防护**：凡涉及跨中断/跨任务时间戳求差，**必须使用 `robot_elapsed_ms(now_ms, since_ms)`**（定义于 `modules/bus/robot_crit.h`），禁止直接写 `(uint32_t)(now_ms - since_ms)` 以防跨 1 ms 边沿下溢为 `0xFFFFFFFF`。任务循环内须先读反馈快照，再调用 `HAL_GetTick()`。
   - 禁止在 `Chassis`、`GripperLift`、`RobotCmd` 等高优任务中执行阻塞 UART/RS485 收发。
3. **整车安全红线**
   - **急停硬拦截**：串口屏键值 `0x0E` 触发 `robot_estop_latch()` 永久锁存直至重启。任何新增电机/执行器驱动的发送入口，**必须**在最底层检查 `robot_estop_is_latched()`，锁存后强制输出 0 电流/失能/IDLE。
   - **参数保护**：未经明确要求，**严禁私自修改** `app/robot_config.h` 中已实车标定的物理尺寸、方向符号（`REMOTE_SIGN_*`、`CHASSIS_DIR_*`、`GRIP_DIRECTION`、`CHASSIS_YAW_*`）、PID 增益、限流与目标位姿。
   - **机构安全底线**：不可削弱以下三条保护——① `lift_home_valid == 0` 时拒绝夹球/夹块；② 故障锁存（`fault != 0`）期间拒绝新动作；③ `LIFT_HOMING` 归零过程不允许被普通命令中途取消。
   - **通信协议一致**：无线帧 18 字节格式（`0xAE` 帧头、CRC8 poly `0x07`、`0xFF 0xFE` 帧尾）与遥控端 `Remote` 强绑定，修改任何字段必须同步修改 `Remote` 工程。

---

## 5. 修改后的必做验证

1. **PC 主机单元测试（必须 100% 通过）**：新增功能或修 Bug 须在 `dm_demo/tests/v2/test_v2_robot.c` 补对应测试，在 `dm_demo/` 目录下执行：
   ```bash
   gcc -std=c11 -Wall -Wextra -Werror -DROBOT_HOST_TEST \
     -Iapp -Ibsp -Imodules/algorithm -Imodules/bus -Imodules/daemon -Imodules/motor -Imodules/remote \
     tests/v2/test_v2_robot.c \
     bsp/bsp_wdt.c \
     modules/algorithm/pid.c modules/algorithm/ramp.c \
     modules/bus/robot_bus.c modules/daemon/daemon.c \
     modules/motor/dji_motor.c modules/motor/dm_motor.c modules/motor/odrive_motor.c \
     modules/remote/remote_proto.c \
     app/robot_cmd.c app/chassis_app.c app/gripper_lift_app.c app/suction_app.c \
     -lm -o test_v2_robot.exe && ./test_v2_robot.exe
   ```
   （运行完请删除生成的临时 `.exe`，不要提交构建产物。）
2. **Keil MDK-ARM 编译（必须 `0 Error(s), 0 Warning(s)`）**：
   - 使用 Keil 打开或命令行编译 `dm_demo/MDK-ARM/R1.uvprojx`，核验无任何 Error/Warning，且改动未破坏 `R1.map` 中的 DTCM 计数地址与 AXI SRAM DMA 缓冲。
3. **进度记录**：完成阶段性改动后，同步更新本目录的 `progress.md`（记录改了什么、验证结果、踩坑经验与待上板项）。
