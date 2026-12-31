# progress

- 最后更新：2026-12-31 09:46

## 当前进度
- 2026-11-21：遥控链路由 SBUS 换成自制遥控（USART5/huart5，115200 8N1）。代码已改完，**未编译、未上板**。详见 `dm_demo/docs/调车日志.md`。
- 2026-11-22：接收迁到 PE2/PE3（USART10），仍是 `remote_error_count` 持续增长、`remote_last_error=4 或 12`、接收回调与有效帧均为 0。
- 2026-11-24：同一套发射端 + E34 模块在 A 板（R2_Code，STM32F427，UART7/PE7）上**能收能控**（用户实测），故接收解析代码已排除嫌疑，焦点在 H7 侧 USART10/PE2 物理层。
- 已按用户决定回退全部试验性改动：H7 的 PE2 上拉（`usart.c:427` 回 GPIO_NOPULL + `R1.ioc` 两行删除），A 板的 UART8 移植（9 个文件手工还原，UV4 编译 0 错 0 警，Code=20372）。
- 2026-11-24（晚）：找到"收不到"的真正原因 —— 接收代码实际被改到 **UART7/PB3**（`app/usart_it.h` 用 `huart7`、`Remote_UART7_Init()` 手写在 `Core/Src/usart.c`，而 `R1.ioc` 根本没有 UART7 配置），USART10/PE2 只被 `MX_USART10_UART_Init()` 初始化了外设，全工程再无 `ReceiveToIdle_DMA` 调用 → `remote_rx_event_count` 恒 0。已按用户要求切回 USART10/PE2（删 UART7 相关 61+13 行、改 `app/usart_it.h` 宏），UV4 编译 0 错 0 警。
- 2026-11-28（晚）：实车低速观察摇杆方向——左杆右推车向左、右杆右推反向转，前后正常 → 取反 `REMOTE_SIGN_LATERAL`(+1→-1) 与 `REMOTE_SIGN_ROTATION`(-1→+1)，UV4 编译 0 错 0 警，Code=51384，待悬空复测。
- 2026-11-28：遥控已能收到，但用户反馈**偶发失联**。查出两处软件缺陷并已修（见踩坑与变更记录）；UV4 编译 0 错 0 警，Code=51384。
- 2026-11-28（晚）：串口屏新增 `B0 0F` 键，车端映射为夹爪夹紧（`app/remote_Rx.c:155-158` 与 `0x0C` 共用 `Gripper_RequestClose()`），发射端无需改动；UV4 编译 0 错 0 警，Code=53264，未上板。
- 2026-11-24（晚）：调试计数器改用 `__attribute__((at(addr)))` 固定在 DTCM：`remote_last_rx_size`=0x20000000、`remote_rx_start_status`=0x20000004、`remote_rx_event_count`=0x20000008、`remote_error_count`=0x2000000C、`remote_last_error`=0x20000010；`Remote_Rx` 含 DMA 缓冲仍留在 AXI SRAM（0x2400013C）。
- 2026-11-28：串口屏调速滑块（`B1`）接通为**抬升点动**：发射端 `remote_hhx.c` 新增 `case 0xb1:` 与 [14] 字节填充（默认 `0x80|50`），车端 `remote_Rx.c` 解析成 `lift_jog_percent`，`usart_it.c` 的 `Remote_LiftJogService()` → `Lift_JogSet()` → `gripper.c` 的 `Lift_JogAdvance()` 每 1 ms 推进位置保持目标（`LIFT_JOG_RPM`=150），中间值原地锁位；主机测试通过，两侧 UV4 各 0 错 0 警（车端 Code=53424，发射端 Code=20054），**未上板**。底盘速度比例不做。
- 2026-12-05：485 陀螺仪航向接入底盘锁头：`app/imu_modbus.c` 的 `imu_modbus_poll()` 解析成功分支补调 `imu_mb_apply_yaw(&g_imu)`，让 Modbus 路径喂 `MINS500_data`（与 CAN 路径共用累计逻辑）；用户确认 CAN3 已无陀螺仪。UV4 编译 0 错 0 警（Code=53924），日志 `MDK-ARM/build_imu_modbus.log`，未上板。
- 2026-12-05（晚）：排查"g_imu_mb_ok 不涨"，找到扫描残留反相位的软件 bug：`imu_modbus_init()` 的 6 波特率×3 ID×2 inv 扫描最后一轮固定停在 inv=1，HAL 只在 `AdvFeatureInit` 带 TXINVERT_INIT/RXINVERT_INIT 时才改 CR2 反相位，`NO_INIT` 不清位；恢复 115200 时只改 BaudRate，`AdvancedInit` 仍带反相 → 之后每 200 ms 的 poll 全程反相收发，必然收不到。修复：扫描失败时显式写 TXINVERT_INIT|RXINVERT_INIT + DISABLE 再 Init；扫描探针寄存器 0x70 改 0x34（与 poll 一致）；USART3 回退成功同步 `s_imu_baud`。UV4 编译 0 错 0 警，Code=53912。待上板。
- 2026-12-05（晚）：用户上板确认修复生效，`g_imu_mb_ok` 正常增长，485 航向已接入底盘锁头；锁头方向与 300 ms 超时退出仍待随车复测。

- 2026-12-05（晚）：仓库分层整理完成。工程根由 `D:\stm32\doc\stm32` 搬为 `D:\stm32\doc\ROBOCON`：去掉 `stm32\` 与 `2027rc_project （自制遥控）\` 两层重复包装，四个 git 仓库（根 / 2027rc_project（自制遥控）/ Remote / R2_Code(a板)）各自保留历史与分支；顶层工程目录沿用主人改的 `2027rc_project（自制遥控）` 名，杂物归入 `_archive\{build_logs,screens,dumps,legacy}`，根仓库新增 `README.md` 与新 `.gitignore`；搬迁后 UV4 编译 `dm_demo\MDK-ARM\R1.uvprojx` 0 错 0 警（`_archive\build_logs\verify_after_move.log`）。

- 2026-12-06：工程瘦身 A+B+C 档。删构建产物（`dm_demo/MDK-ARM/R1` 171MB、`*.log` 56 个、`startup_stm32h723xx.lst`、`R1.uvguix.*`）；删未编译的 CMSIS 树（`Drivers/CMSIS/{DSP,NN,DAP,docs,Core_A,RTOS,Core}`、`Device/ST/STM32H7xx/Include` 里 21 个非 H723 头、`Middlewares/ST`）；把 12 个未编译模块用 `git mv` 归档到 `dm_demo/_archive/legacy_src/`（`app_lib/` 全部 4 个、`bsp/chassis/{chassis_T_Planning,DT35,QT.c+qt.h,radar,STP_23L}`、`bsp/uper/{MG5010E,HT3505_8,RS00,RS05,VESC,WS2811,motor_T_Planning}`、`bsp/chassis/gyro_MINS500.c`，共 29 文件；**`gyro_MINS500.h` 保留**，`app/chassis_control.h:4` 与 `bsp/chassis/gyro_HI14.h:5` 都依赖它）；`R1.uvprojx` 的 IncludePath 删掉 `../app_lib` 与 `../Middlewares/ST/ARM/DSP/Inc`。工作树文件 2633 → 1022，UV4 编译 **0 Error(s), 0 Warning(s)**，Program Size `Code=53924 RO-data=1248 RW-data=536 ZI-data=105280`（与瘦身前完全一致）。
- 2026-12-07：`dm_demo/docs/TR使用手册.md` 定稿 v1.2（72 行）：沿用主人大纲六节与行序，加三十秒速查表、⚠ 高危提示、电调与分压板的分步接线清单、抬升三步骤+三条禁忌、机械臂无反应三步处置；补上主人确认的「点复位，夹爪张开并下降」。仍不写代码引用。
- 2026-12-13：合并前先恢复 `app/fdcan_it.c:354` 误删笔误并做 Git 快照（`21c4035`），随后合入队友车端急停代码（`remote_Rx.h/.c`、`fdcan_it.c`、`suction.c`、`usart_it.c` 及 `test_estop.c` 等 4 个测试文件）。键值 `0x0E` 与主人已改好的遥控端（连发 10 帧 / 200 ms）对齐；车端 CRC 校验通过后永久锁存急停，切断气泵、底盘 `0x200`、夹爪/抬升 `0x1FF`、滑块点动与 3 个 DM4310 吸盘电机（需重启车端解除）。UV4 编译 0 错 0 警（`Code=54124 RO-data=1248 RW-data=540 ZI-data=105284`），10 项主机测试全过，**未上板**。
- 2026-12-18（v2 路线 A 纯 C 三层全量重构完成，分支 `refactor/v2-arch`，基线标签 `pre-v2-refactor-20261218`）：
  - **三层架构落地（零 `malloc`、纯 C99、保持 ARMCC V5.06）**：
    - `dm_demo/bsp/`：`bsp_can`（FDCAN1/2/3 注册回调表、一次回调排空 RX FIFO0、Bus-Off 自动恢复、线程安全发送）、`bsp_uart`（USART10 Circular DMA 128 B 位于 AXI SRAM `0x240054bc`、原 DTCM 调试计数器固定在 `0x20000000..0x20000014` 不变、300 ms 停滞自恢复）、`bsp_gpio`（气泵与 PA15 抽象）、`bsp_wdt`（四关键任务签到门控 IWDG1）。
    - `dm_demo/bsp_reserved`（原封装未使用硬件驱动全部保留并参与编译 0 错 0 警）：`bsp/uper/{drv_can,Unitree_GO,handle_rev,DJI_Transform_master}.c/.h`、`bsp/chassis/{gyro_HI14,ZifoLib}.c/.h`、`gyro_MINS500.h`；原旧胶水源码完整归档至 `dm_demo/_archive/pre_v2_src/`。
    - `dm_demo/modules/`：`algorithm/{pid,ramp}`、`daemon`（11 路设备统一软看门狗 + `g_daemon_online_mask` 位图）、`bus/robot_bus`（静态类型化消息总线 `g_robot_bus` + 原子 `robot_estop_latch`）、`motor/{dji_motor,dm_motor}`（6 台 3508 统一 8192 跨圈解算与 `0x200`/`0x1FF` 组包 + 3 台 DM4310 驱动 + 底层发送口急停硬拦截）、`remote/remote_proto`（18 B + CRC8 + 滑动 `0xAE` 重同步 + `±3%` 线性死区 + 深 8 按键事件队列，彻底解除中断里直控执行器的耦合）、`imu/{imu_service,imu_modbus,hipnuc}`。
    - `dm_demo/app/`：`robot_config.h`（原样继承全部实测物理参数，拆分抬升双速：`LIFT_BOOT_HOME_RPM = 375.0f` 上电慢速回零、`LIFT_RESET_DOWN_RPM = 937.5f` 按键 `0x0D` 2.5 倍速复位下降、`LIFT_MOVE_RPM = 1500.0f` 上升减半）、`robot_def.h`、`robot_init.c/.h`（5 个 FreeRTOS 任务：`GripperLift` 1 ms / `Chassis` 2 ms / `RobotCmd` 5 ms / `Suction` 10 ms / `Imu` 50 ms 独立低优不阻塞底盘，附 `g_robot_stack_free_words[5]` 栈高水位监控）、`robot_cmd.c/.h`（唯一仲裁层与序号去重）、`chassis_app.c/.h`（合并原底盘双任务消除单槽队列抖动）、`gripper_lift_app.c/.h`（完整落地 §6 机构动作软停抢占：抬升中按 `0x0F` 原地保持+夹紧、闭合中按 `0x0B/0x0C` 斜坡过零平滑张开后自动排队抬升、滑块双向抢占、保留未归零/归零中/故障锁存三条安全底线）、`suction_app.c/.h`（三轴达妙状态机 + 连续插队重置超时计时）。
  - **验证结果**：
    - PC 主机单测 `dm_demo/tests/v2/test_v2_robot.c`（GCC `-std=c11 -Wall -Wextra -Werror -DROBOT_HOST_TEST`）：**10/10 测试套件全部通过**（`ALL 10 V2 ROBOT UNIT TEST SUITES PASSED!`）。
    - Keil MDK-ARM 全量重编 `R1.uvprojx`（ARMCC V5.06，日志 `dm_demo/MDK-ARM/build_v2_refactor.log`）：**`0 Error(s), 0 Warning(s)`**（`Code=51938 RO-data=1354 RW-data=280 ZI-data=105928`）。
    - `R1.map` 核验：`RW_IRAM1 0x20000000..0x20000014` 仍为 6 个 DTCM 固定调试计数器；`s_remote_rx_dma_buf` 位于 AXI SRAM `0x240054bc`；`g_robot_bus`/`g_chassis_app`/`g_gl_app`/`g_suction_app`/`g_daemon_online_mask`/`g_bsp_wdt_stale_mask`/`g_robot_stack_free_words` 全部全局可见。待上板悬空实测。
- 2026-12-27（ODrive 0.5.1 舵轮轮向单轮驱动与左摇杆测试接入）：
  - 硬件端：新到的 MKS ODrive Mini V1.0（`SN=3677385B3333`）已完成电机校准（`R=0.0461 Ω`、`L=19.87 µH`、`pre_calibrated=True`）、无感速度模式（`sensorless_ramp` 10A / 100 / 200，`pm_flux_linkage=0.0020`）及 CAN 1 Mbps / `can_node_id=1` 固化并实测无感 3.5 s 试转零报错（板载及外置 AS5047P 走 SPI3 MISO 均读回 `0x0000`，外置模块 `ABI` 5P 口实测有脉冲，待机械固定后再切回有感闭环）。
  - 软件端（按 v2 三层架构）：新增 `dm_demo/modules/motor/odrive_motor.h/.c`（CANSimple 11 位标准帧 `0x01` 心跳 / `0x07` 切状态 / `0x09` 编码器反馈 / `0x0D` 转速 / `0x18` 清错、急停硬拦截、无感/有感双模式左摇杆状态机 `odrive_single_ctrl_*`）；`dm_demo/app/robot_config.h` 新增 `ODRIVE_TEST_ENABLE=1u`（改 `0u` 一键恢复原四麦轮 3508 底盘）及 `ODRIVE_*` 参数；`dm_demo/app/robot_init.h/.c` 注册 `FDCAN1` 掩码 `0x7E0` 监听 `0x020~0x03F` + `daemon("odrive_1", 500ms)`，开启测试时由 `Chassis_Task` 接管左摇杆控速；已加入 `dm_demo/MDK-ARM/R1.uvprojx`。
  - 验证结果：`tests/v2/test_v2_robot.c` 新增 `test_14_odrive_cansimple_and_single_ctrl`，GCC `-std=c11 -Wall -Wextra -Werror` **14/14 全通过**；Keil UV4（ARMCC V5.06）编译 **0 Error(s), 0 Warning(s)**（`Code=53782 RO-data=1350 RW-data=284 ZI-data=106796`），待上板联调。
- 2026-12-19（气泵带载干扰软件兜底——选项 1 已落地）：主人实测「断开气泵空切继电器完全正常」，实锤偶发失联并气泵长开源于气泵有刷电机 EMI / 电源冲击。软件新增两道防死锁兜底：(1) `robot_config.h` 新增 `ROBOT_OFFLINE_PUMP_OFF_MS = 2500u`，`robot_cmd.h/.c` 区分短丢包（< 2.5 s 保持气泵防掉件）与连续长失联（≥ 2.5 s 自动关气泵断干扰源脱困）；(2) `bsp_uart.h/.c` 将 `s_recovering` 升级为三态（`IDLE/ASYNC/FORCE`），新增 `REMOTE_RX_ABORT_TIMEOUT_MS = 200u` 异步 Abort 超时同步强复位（含 `HAL_DMA_DeInit/Init` 自愈）、`HAL_UART_ErrorCallback` 异步恢复态接管与 `remote_rx_force_recover_count`（`0x240000a4`）计数器。GCC 12/12 单测全过（新增 `test_12_offline_pump_auto_shutoff`），Keil ARMCC V5.06 编译 0 Error 0 Warning（`Code=53282 RO-data=1354 RW-data=284 ZI-data=105940`），`R1.map` 核验 DTCM `0x20000000..0x20000014` 与 AXI SRAM `s_remote_rx_dma_buf` (`0x240054c0`) 无误。硬件侧仍需同步补续流二极管 + `0.1 µF` 灭弧电容与独立强电走线治本。
- 2026-12-15（车端流畅度与遥控接收三项加固，分支 `codex/dm4310-suction`，改前基线已打标签 `pre-car-smooth-20261215` 与备份分支 `backup/pre-car-smooth-20261215` 指向 `56574f9`）：
  1. **消除 5 Hz 电流环阻塞与任务调度抖动**：`app/fdcan_it.c` 在 `CHASSIS_HEADING_ENABLE==0` 时跳过阻塞的 `imu_modbus_init()`/`imu_modbus_poll()`；`App_FDCAN` 与 `Chassis_Task` 统一改用精确 2 ms `vTaskDelayUntil`，队列满时覆盖旧目标；`Core/Src/freertos.c` 为 `Chassis_Task` 独立配置属性并拉开优先级（`FDCAN`/`Gripper` = `AboveNormal1` > `Chassis` = `AboveNormal` > `Suction` = `Normal`）。
  2. **加固遥控接收链路**：`Core/Src/usart.c` & `R1.ioc` 将 `USART10_RX` 改为 `DMA_CIRCULAR`，`app/remote_Rx.h` 接收缓冲由 20 B 扩至 **128 B**（`R1.map` 确认仍在 AXI SRAM `0x240001b8`，DTCM 计数器地址 `0x20000000..0x20000014` 不变）；`app/usart_it.c` 改为环形读指针推进消费（保留 HT/TC/IDLE，TC 后同位置 IDLE 不重复消费，无 DMA 重启盲窗）；`app/remote_Rx.c` 帧尾/CRC 失配时在缓冲内滑动重同步到下一个 `0xAE`；`app/config.h` 放宽 `CHASSIS_REMOTE_TIMEOUT_MS` 100→**250 ms**、`CHASSIS_COMMAND_TIMEOUT_MS` 20→**40 ms**，`REMOTE_RX_RECOVER_MS` 同步调至 **300 ms**。
  3. **平滑慢推与旋转手感**：`app/remote_Rx.c` 将死区改为 `±3%` 连续线性重映射（消除原 `±10%` 硬阶跃）；`bsp/chassis/chassis.c` 在 `Velocity_Planning` 中为旋转轴 `Vw` 增加独立斜坡（加速 `1.5`/2ms、减速 `4.0`/2ms），`Chassis_Control` 改用 `planning_velocity.Vw`。
  4. **验证结果**：`tests/remote_rx/` 全部 5 项主机单测（`test_pump`、`test_estop`、`test_speed`、`test_recovery`、新增 `test_resync_smooth`）GCC `-Wall -Wextra -Werror` 全通过；Keil UV4 重建 `R1.uvprojx` **0 Error(s), 0 Warning(s)**（`Code=51328 RO-data=1244 RW-data=644 ZI-data=104540`，日志 `dm_demo/MDK-ARM/build_car_smooth.log`），待上板联调。
- 2026-12-13（发射端）：遥控卡顿/连按卡死的四项修复落地（**只改发射端，车端一行没动**）。`Remote\MDK-ARM\HARDWARE\TimeSharing_Task.c` 的 20/30 ms 时隙改成只置 `Remote_TxPending`/`Screen_TxPending`（新增两个 `volatile uint8_t`，`TimeSharing_Task.h` 里 extern），组帧与发送搬到 `Remote\Core\Src\main.c:116` 原本空的 `while(1)`；`main.c` 新增 `HAL_UART_ErrorCallback`（huart2 清 ORE/FE/NE/PE + `ErrorCode=HAL_UART_ERROR_NONE` 后重挂 `HAL_UART_Receive_IT`）；`remote_hhx.c` 删掉无超时的 `while(__HAL_UART_GET_FLAG(...,UART_FLAG_TC)!=SET);`、删 `button_Flag` 单帧清零改 `ResButton_hold_left` 保持（普通键 3 帧=60 ms，急停 10 帧=200 ms），新增 `REMOTE_BUTTON_HOLD_FRAMES`/`REMOTE_ESTOP_HOLD_FRAMES`/`REMOTE_ESTOP_BUTTON 0x0Eu`；`startup_stm32f103xb.s:32` `Stack_Size 0x400→0x800`，`TJC_joyShow[4][60]`/`TJC_buttonShow[200]` 从 440 字节局部数组改文件级 static。UV4 编译 **0 Error(s), 0 Warning(s)**，`Program Size: Code=20214 RO-data=514 RW-data=200 ZI-data=4912`，日志 `Remote\MDK-ARM\build.log`；未上板。

## 踩过的坑
- 自制遥控接收有两份实现：`接收库/remote_Rx.c` 用累加和校验（对不上发射端的 CRC-8），`R2_Code` 那份才是实测能跑的。移植必须用后者。
- 发射端曾因 `HSE_VALUE` 写成 12 MHz（实际 8 MHz 晶振）导致波特率变成 76800、CRC 永不过——硬件配置问题，不是协议问题。
- `remote_last_error=4` 不是 ORE：`HAL_UART_ERROR_ORE=0x08`，`0x04` 是 FE（帧错误），12 = FE|ORE。FE 表示"线上有电平活动但帧结构不对"，波特率/校验/停止位不匹配或边沿被弄歪。
- PE2 配置的是 `GPIO_NOPULL`，模块 TX 没接时该脚悬空，悬空噪声同样能造出 FE/ORE —— 所以 `error_count` 增长**不能**证明接线是通的。
- 点动步长不能只在某个方向算：`Lift_JogAdvance()` 第一版把步长写在 `if (lift_jog_dir > 0)` 分支里，向下分支拿不到值、被兜底成 1 计数/周期（慢 20 倍），是主机测试里"下行程 379 ms 只走了 21 计数"暴露的。上下共用同一个步长。
- `E34_config.c` 的 `E34_set()` 全仓从未被调用（结构体指针全是 NULL），E34 模块的信道/地址/空中速率/UART 波特率必须用 EBYTE 上位机离线配置，不能指望代码里配。
- 两侧 CRC 与帧格式（`0xAE ... 0xFF 0xFE`、CRC8 前 15 字节、`[9]==[10]`）已逐字对比一致，不存在"校验永远不过"的代码原因。
- 收到的变量地址可能是假值：AXI SRAM（0x24000000）里 SWD 偶发 `Cannot access Memory`，Watch 显示 0 不代表真是 0；调试计数器已改到 DTCM（0x20000000）规避。
- 遥控偶发失联的两处软件原因：(1) `HAL_UART_ErrorCallback` 里清 `received_valid`，线上一个坏字节（FE/ORE）就让 `Remote_IsOnline()` 立刻返回 0，车在下一帧到达前（最长 20 ms）被判失联并零电流，体感"抽一下"；(2) `Remote_RxService` 的停滞判据只看"200 ms 没有字节"，漏掉"字节一直在来但拼不出有效帧"（空中丢字节造成错位）的情况，那种会一直卡住不恢复。
- 方向符号不能拿 DC 校验包注入值定：上次按 `Right_X=+20` 的轮向把 `REMOTE_SIGN_ROTATION` 改成 -1，真实摇杆右推仍是反的；注入通道值不代表摇杆实际极性，必须以摇杆实测为准。
- HAL_UART_Init 只在 `AdvancedInit.AdvFeatureInit` 带 TXINVERT_INIT/RXINVERT_INIT 时才 `MODIFY_REG` CR2 反相位（`Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c:3296-3307`），`UART_ADVFEATURE_NO_INIT` 不清除已置的位。所以"扫描反相后恢复默认"必须显式写 DISABLE 值再 Init，只改 BaudRate 会把反相带到正式收发。
- uVision 勾了"Use Memory Layout from Target Dialog"（`R1.uvprojx` 里 `<umfTarg>1</umfTarg>`），每次编译都会用 Target 对话框重写 `R1.sct`，**手改 sct 会被覆盖**；要改内存布局得用 `at()` 绝对定位或先关掉该选项。

- **时基竞态下溢大坑（2026-12-18 重构版首测暴露并根治）**：FreeRTOS `SysTick` 与 HAL `TIM6` 异步运行；若任务先取 `now_ms = HAL_GetTick()` 再读中断/高优任务写入的 `last_rx_ms` / `s_task_tick`，跨 1 ms 边沿时 `last_rx_ms == now_ms + 1`，无符号相减 `(uint32_t)(now_ms - last_rx_ms)` 直接下溢成 `0xFFFFFFFF`，会瞬间把夹爪/抬升锁死在 `fault=2`（`GRAB_FAULT`）、反复误 Abort 遥控串口、并让看门狗误停喂。**规范**：所有跨中断/跨任务时间差必须用 `robot_elapsed_ms(now_ms, since_ms)`（有符号差 ≤0 归 0），且任务中先读反馈快照再读 `HAL_GetTick()`。
- **低速回零止挡门限与比例电流不匹配大坑（2026-12-18 实测暴露并根治）**：`LIFT_BOOT_HOME_RPM = 375` rpm 在底止挡堵转时，$P = 60 \times (375\pi/30) \approx 2356$ counts，积分每秒仅涨 `39.3`，爬到旧门限 `0.75×6000 = 4500` 需 54.6 秒（远超 30 s 超时）→ 导致物理已回底但软件永卡 `LIFT_HOMING` 拒收所有夹取/抬升键。**改法**：`gripper_lift_app.c` 改为按当前回零转速理论堵转比例电流自适应计算门限 `0.75 × min(home_cur_limit, Kp·ω)`（下限 `LIFT_STOP_CURRENT_MIN=1200` 防空载误判），并将上电回零电流上限设为 `LIFT_BOOT_HOME_CURRENT=3500`；单测改为真实闭环电流回喂。
- **低速回零防重力反拽**：`LIFT_BOOT_HOME_RPM = 375` 低于重物自由下落转速，手动抬高上电时速度环反向输出正向大电流制动，叠加 `20/ms` 电流斜坡滞后会把机构反拽向上。已在 `gripper_lift_app.c` 回零分支加防反拽钳位：仅下坠超速时允许制动，速度降回目标以内立刻钳掉向上残留电流。
- **MKS ODrive Mini 单轴板 CAN `node_id = 1` 撞车大坑（2026-12-27 实锤并修复）**：MKS ODrive Mini 硬件为单轴，但运行双轴 ODrive 0.5.1 固件，出厂默认 `axis0.can_node_id=0`、**`axis1.can_node_id=1`**。若把 `axis0` 设为 `1` 而未改 `axis1`，`can_simple.cpp` 检测到双轴重号会置 `can.error=0x1`（`ERROR_DUPLICATE_CAN_IDS`）并静默丢弃所有发给 `node_id=1` 的指令（且 `axis0.error` 仍为 0，极隐蔽）。**规范**：以后每块单轴 ODrive Mini 配 CAN 时必须顺手设 `axis1.config.can_node_id=63`（或 `60..63` 错开）且 `axis1.config.can_heartbeat_rate_ms=0` 再保存重启。
- **EMI 下 `HAL_UART_AbortReceive_IT` 与 `HAL_UART_ErrorCallback` 竞态卡死（2026-12-19 排查气泵干扰时发现并根治）**：若气泵干扰在 `bsp_uart_remote_service()` 置 `s_recovering=1` 调 `HAL_UART_AbortReceive_IT()` 期间触发 UART `FE/NE/ORE` 错误中断，HAL 会把 DMA `XferAbortCallback` 改写为 `UART_DMAAbortOnError` → 走 `HAL_UART_ErrorCallback` 而不再进 `HAL_UART_AbortReceiveCpltCallback`；旧版 `ErrorCallback` 见 `s_recovering!=0` 直接 `return` 会导致 `s_recovering` 永久停在 1、串口永不恢复。且 `HAL_DMA_Abort()` 在 `State==ABORT/ERROR` 时直接返回错误不复位句柄。**改法**：`s_recovering` 改为 `IDLE/ASYNC/FORCE` 三态，`ErrorCallback` 在 `ASYNC` 且 `RxState==READY` 时直接重挂并清态，`bsp_uart_remote_service` 增加 200 ms 超时同步强复位（`HAL_UART_AbortReceive` + DMA 异常态 `DeInit/Init` 重建）。
- 快照凭空消失先问主人：2026-12-05 / 2026-12-06 两份 `D:\_backup_stm32_*` 事后从 D:\ 根目录不见，是**主人自己移了位置**，`robocopy /MIR` 本身完全正常（当时读回 2750 文件）。以后发现备份不在原位，先确认是不是人挪的，别急着下"备份不可靠"的结论。另：`git archive --format=zip -o D:/stm32/doc/ROBOCON/xxx.zip HEAD` 可随时出一份不带构建产物的归档（76.5MB）。
## 需求约定
- 底盘 PID、增益、符号、超时等已调好的数据不动，只换遥控接口层。
- 自制遥控没有 16 通道拨杆；吸盘改串口屏控制，夹爪用板载 PA15 按键。

## 待办
- [ ] 用 USB-TTL + 串口助手确认 E34 模块 UART 波特率（接收模块 TX → USB-TTL RX，共地，HEX 试 115200/9600/57600/38400/19200）
- [ ] A 板接 E34 复核：模块 TX → PE7、GND 共地、VCC 3.3V，Watch `Remote_Rx.received_valid` / `Rx_Arr`
- [ ] H7 侧查 PE2：空闲对地电压应约 3.3V；确认 PE2 是否引到排针、有无虚焊/被板上器件占用
- [ ] 重烧后看 `0x20000008`（`remote_rx_event_count`）是否增长、`0x20000004` 是否 0、`Remote_Rx.received_valid` 是否 1
- [ ] Keil 编译通过（0 error）并下载
- [ ] 上板验证 received_valid=1、CH[] 随摇杆变化
- [ ] 重烧后确认偶发失联是否消失：Watch `remote_rx_recover_count`、`0x2000000C`（`remote_error_count`）、`0x20000008`（`remote_rx_event_count`）三个数的相对增长，区分软件抖动 / 线噪 / 空中丢包
- [ ] 重烧后低速复测横移/旋转方向是否已纠正（`config.h:120-122` 的 `REMOTE_SIGN_*`）；若启用锁头后打摆，先查 Vw 与实际角速度符号，别再动遥控符号
- [ ] 夹爪拨杆、快慢档的物理来源（可用按键字节或扩展帧 other_data）
- [ ] 上板验证串口屏滑块 → 抬升点动：先归零（`lift_home_valid`=1），再拉满滑块看抬升向上慢转、拉到底向下、回中间停住不下滑；夹取流程中滑块应无效（`grab_state != GRAB_IDLE` 时忽略点动）。软限位是归零位到夹球行程，若方向反了改 `LIFT_JOG_RPM` 符号之前先核对 `LIFT_HOME_DIRECTION`。
- [ ] 上板确认屏键 `B0 0F`（以及旧 `B0 0C`）能触发夹紧：Watch `grab_request`（`app/gripper.c`，0→1 后应被清回 0）与 `grab_state`（`Grab_State_t`，应进入 `GRAB_CLAMPING`）
- [ ] 上板验证 485 航向锁头：断动力确认 `g_imu_mb_ok` 递增、`MINS500_data.first_flag=1` 且 `real_yaw_1`/`hi14_yaw_tick_ms` 刷新；逆时针转车航向增加，反了改 `IMU_MB_YAW_SIGN`；断 485 线确认约 300 ms 退出锁头、重连重建基准
- [ ] 上板验证：`CHASSIS_HEADING_ENABLE 0u` 下摇杆前推即车头方向、原地转 90° 后不再变前后走；`g_imu_mb_ok` 停止增长属预期；陀螺仪修好后把 `app/config.h` 的宏改回 1u 恢复锁头。
- [ ] 若关陀螺仪后仍觉得卡：再放宽 `app/config.h:132-133` 的 `CHASSIS_REMOTE_TIMEOUT_MS` 100→200~250 与 `CHASSIS_COMMAND_TIMEOUT_MS` 20→40（发射端 20 ms 一帧，20 ms 门限等于零容错）。
- [ ] 上板悬空实测 ODrive 单轮 CAN 控制（`FDCAN1`，1 Mbps，`node_id=1`）：观察 Keil Watch `g_odrive_motor.fb`（`hb_cnt` 递增、`axis_error=0`、`current_state` 随左摇杆前推由 `1→5`、松手回 `1`）与 `g_odrive_ctrl`（`online=1`、`active`、`target_vel_turns_s`）；验证急停后立即切 `IDLE`；测完若需恢复原四麦轮底盘，将 `app/robot_config.h` 的 `ODRIVE_TEST_ENABLE` 改回 `0u`；后续机械固定 ABI 编码器完成校准后，将 `ODRIVE_RUN_STATE` 由 `5u` 改为 `8u` 即可无缝切换有感正反转。
- [ ] 上板悬空验证急停（`B0 0E`）：按急停后确认四轮、抬升/夹爪、3 个达妙全部卸力且气泵立即关闭，再推摇杆/按键/滑块均不恢复；重启车端后恢复正常控制（注意抬升/吸盘卸力防掉落）
- 2026-11-28 串口屏滑块接通为抬升点动：发射端 `remote_hhx.c` 加 `case 0xb1:`、[14] 填 `0x80|percent`、`Other_Flag` 收为 [11]~[13]；车端 `config.h` 加 `LIFT_JOG_RPM/LIFT_JOG_PERCENT_UP/LIFT_JOG_PERCENT_DOWN/REMOTE_LIFT_JOG_MID`、`remote_Rx.h/.c` 加 `lift_jog_percent`、`gripper.h/.c` 加 `Lift_JogSet()/Lift_JogAdvance()/Lift_OutputTurnsToCounts()`、`usart_it.c` 加 `Remote_LiftJogService()`；两侧 UV4 0 错 0 警（Code 53424 / 20054）。

## 5. 诊断结论：遥控卡顿与连续按键卡死（2026-12-08，本轮未改代码）

现象：遥控操作“卡卡的”；连续快按按钮时遥控会卡住/无响应。排查范围：
发射端 `D:\stm32\doc\ROBOCON\Remote`（F103，裸机全中断）、车端 `dm_demo`（H7，FreeRTOS）。

### 造成“卡顿/堵塞”的根因（按证据强弱排序）
1. **发射端在 1 ms 定时器中断里做阻塞串口发送**：`Remote\Core\Src\tim.c:44-46` 的 TIM2 是 1 kHz，
   `TimeSharing_Task.c:81` 每 20 个 tick 调 `Remote_SendArr_Make()` → `remote_hhx.c:500` → `remote_hhx_SendGoGo()`，
   其中 `remote_hhx.c:524` 用 `HAL_UART_Transmit(...,18,100)` 阻塞发 18 字节（115200 下 ≈1.56 ms），
   后面 `remote_hhx.c:525` 还有一句无超时的 `while(TC!=SET);`。中断执行时间 > 1 ms 周期 → 丢 tick、
   20/30 ms 时隙被拉长、ADC/串口响应被推迟，这是“卡卡的”最直接来源。
2. **按键是单帧脉冲**：`remote_hhx.c:526-527` 发完就把 `ResButton` 清零，一次按键只存在于 1 帧（20 ms）里；
   连续快按时后一次按键会覆盖前一字节（`Remote_DateArr[10]` 低 4 位只有一个值），且丢一帧就等于整次按键丢失。
   这是“连续按按钮没反应/卡住”的主因（车端 `app/remote_Rx.c` 只对收到的帧做 flag 置位）。
3. **发射端栈只有 1024 字节**：`Remote\MDK-ARM\startup_stm32f103xb.s:32` `Stack_Size EQU 0x400`；
   而 `remote_hhx.c:338` 在中断调用链上开 `TJC_joyShow[4][60]` + `TJC_buttonShow[200]` = 440 字节局部数组，
   叠加 ISR 现场与串口抢占，存在溢出→跑飞/死机的风险（表现为突然整机卡死，需复位）。
4. **无线链路参数（2026-12-14 主人纠正，推翻 2026-12-13 的「19.2k」结论）**：E34-2G4D20D **空中速率不可配置，出厂即「自适应波特率」**。依据手册 v6.2 §7.1 出厂默认表（`C0 00 00 18 00 40`，空中速率栏写「自适应波特率」）与 §7.5 序号 3 的 SPED 字节定义：bit7-6 = 串口校验、bit5-3 = 串口波特率、**bit2-0 = 0 即「空中速率自适应」，没有任何可选档位**。⇒ 不存在「把空中速率拉到 19.2k/38.4k」这个操作；`MDK-ARM/HARDWARE/E34_config.c` 的 `E34_set_typedef` 也只有地址/串口校验/串口波特率/信道/IO/功率六项，同样没有空速字段（且 `E34_set()` 全仓从未调用，参数只能用 EBYTE 上位机离线读写）。**已废弃：2026-12-13 记录的「主人设的是 19.2k（工具显示 20K）→ 9.4 ms 占 47%」——该数值不成立。**
   模块实际参数（读回值 `A5 5A 38 0B 40`，按 §7.5 解码）：地址 **0xA55A = 42330**、SPED `0x38` = **8N1 + 115200 + 空中速率自适应**、CHAN `0x0B` = **信道 11**、OPTION `0x40` = **推挽 + 20dBm(100mW)**。信道换算公式是 **2400MHz + CHAN×7MHz**（§7.5 序号 4），故 CH11 = **2477 MHz**，与上位机显示完全一致；此前「CH11 应算成 2411MHz」的推断是错的（当时误用了 2400+CHAN）。
5. **链路抖动被放大成顿挫**：车端 `app/config.h:132` `CHASSIS_REMOTE_TIMEOUT_MS=100`、`:133` `CHASSIS_COMMAND_TIMEOUT_MS=20`，
   连续丢 5 帧即清零停车并 `pid_reset`，恢复后猛加速 → 观感就是一顿一顿。
6. **车端 485 轮询阻塞电流环**：`app/fdcan_it.c:234-238` 在 FDCAN 任务里每 200 ms 调 `imu_modbus_poll()`（注释称 ≤6 ms），
   期间 `osMessageQueueGet` 取不到新指令；队列长度 1 且 `osMessageQueuePut(...,0,0)` 不等待 → 新指令被丢弃，
   电机最多保持旧电流 6 ms。
7. **发射端串口屏链路无错误处理**：`Remote\Core\Src\main.c` 无 `HAL_UART_ErrorCallback`，1 字节 `HAL_UART_Receive_IT` 一旦 ORE，
   HAL 会终止 RX 传输且无人重启 → 屏（按键/滑块）永久失联，只有本地 ADC 摇杆还能发（正好是“按键全没反应但摇杆还动”）。
8. **屏刷新忽略 DMA 返回值**：`remote_hhx.c:351/360/391` 直接调 `HAL_UART_Transmit_DMA(&huart2, ...)` 不看返回；
   BUSY 时整帧静默丢弃（正常页约 84 字节 ≈7.3 ms，尚在 30 ms 周期内，风险中低）。

### 不改代码可做的验证（下一步优先做 1、2）
- [ ] EBYTE 上位机读回 E34 三项即可（**空中速率无需确认，固定自适应**）：地址 0xA55A、信道 0x0B、串口 115200 8N1，**两只模块必须完全一致**；顺手测发射端 UART 波特率是否 115200。
- [ ] Keil watch 车端 DTCM 计数器：`remote_rx_event_count(0x20000008)` 增长速率应 ≈46/s、`remote_error_count(0x2000000C)`、`remote_last_error(0x20000010)`、`remote_last_rx_size(0x20000000)` 是否 ≥18。取 1 s 窗口算丢帧率。
- [ ] 发射端 watch `TimeSharing_Task.TimeTick`（1 s 内应 ≈1000，明显偏小即证实中断被拖慢）、`huart2.RxState`/`ErrorCode`、`ResButton`。
- [ ] 单键快按 10 次的对照：车端动作响应次数 vs 发射端每次 `ResButton` 是否都被置位 → 区分“按键被覆盖”与“空中丢帧”。
- [ ] 逻辑分析仪夹车端 PE2（USART10 RX）量帧间隔与丢帧；同时夹发射端 E34 的 TX/RX 看模块是否在“攒包”。

### 修复方向（改代码时按此顺序）
- [ ] 发射端把发送搬出中断：TIM2 只置标志，`main.c:116` 现在空的 `while(1){}` 里做 `Remote_SendArr_Make()`+发送；发送改非阻塞（DMA）或带超时；删掉 `remote_hhx.c:525` 的死等 TC。
- [ ] 按键改成“保持 2~3 帧”的脉冲（≥60 ms）或 4 bit 位图/按下-松开两态，避免连续按互相覆盖。
- [ ] 发射端 `Stack_Size 0x400` → `0x800`，`TJC_joyShow`/`TJC_buttonShow` 改 static 或全局。
- [ ] 发射端补 `HAL_UART_ErrorCallback`（huart2 清 ORE/FE 并重挂 `HAL_UART_Receive_IT`）。
- [ ] 空中速率不可调（固定自适应）→ 想给链路留余量只能：缩短帧长（18 字节已接近最小）、提高发射端 UART 波特率、或把发送周期 20 ms 放宽到 25 ms。
- [ ] 车端超时放宽到 200~250 ms，失联时斜坡降到零而不是瞬清 PID；`imu_modbus_poll` 拆到独立任务。
- [ ] 检查 E34 供电/共地/天线，避开 2.4G WiFi 信道干扰。

## 6. 方案：机构动作抢占（新输入立刻取消旧动作）—— 已定案，未实施

目标：做动作时有新输入就能马上停下、执行新指令、取消原动作。已确认四项决策：
① 全局单动作抢占（任意机构新命令立刻接管，不分轴并行）；
② 打断时旧动作「停住并保持当前位置」再执行新命令（不回安全位、不硬反相）；
③ 夹爪允许运动中反相，但插入约 50 ms 电流斜坡过渡；
④ 抬升滑块点动同样能取消「抬升到目标」（与现有夹取取消点动对称）。

### 6.1 现状为什么不能被打断（根因，行号为准）
- `app/gripper.c:603` `GripperLift_Update()` 是唯一仲裁点，`grab_state` 单状态机，每 1 ms 跑一次（`config.h:97` `GRIP_CONTROL_PERIOD_MS=1`），末尾 `C620_GripperLift_Send(grip_current, lift_current)` 把夹爪/抬升两轴合成一帧 0x1FF。
- 请求在 `:607-611` 短临界区取走并清零；但有三个「前置状态必须满足」的门限，不满足就**静默丢弃**请求——这就是「要等它做完」的手感来源：
  - `:641-642` 夹紧（request 4）只在 `gripper_state==GRIP_OPENING||GRIP_OPENED` 时接受 → 抬升/夹取过程中按 0x0F 无反应；
  - `:647-648` 夹球/夹块（request 1/3）要求 `lift_home_valid` + `lift_state∈{LIFT_HOMED,LIFT_HOLDING}` + `gripper_state==GRIP_OPENED` → 抬升运动中断按 0x0B/0x0C 无反应；
  - `:626-640` 张开下降（request 2）是**唯一已经抢占式**的命令：立刻 `GRAB_RETURNING` + 重开 `Gripper_BeginMove(GRIP_OPENING)` + 抬升回零 + 本周期清零电流。
- 抬升滑块其实已具备抢占能力：`:208-210` 允许在 `LIFT_HOMED/RAISING/HOLDING` 期间点动，`Lift_JogAdvance()`（`:177-190`）把目标钳到「实际位置 ± lead」并转 `LIFT_HOLDING`。**这就是现成的抢占模板，照抄即可。**
- 吸盘已经是「最新指令覆盖」：`app/suction.c:562-586` 新请求直接改 `target_rad[index]` 并重置 `remote_move_tick[index]`，无需改。
- 底盘完全无需改：`app/fdcan_it.c:444` `Chassis_Task` 每 2 ms 无条件取最新摇杆。
- **坑**：`gripper_fault`/`lift_fault` 锁存到 `Gripper_Init()` 才清；`GRIP_OPENING` 有 `GRIP_OPEN_TIMEOUT_MS=10 s`（`gripper.c:543`）、`LIFT_HOMING` 有 `LIFT_HOME_TIMEOUT_MS=20 s`（`:252`）、吸盘有 `SUCTION_SINGLE_TIMEOUT_MS=15 s`。**硬切状态而不重置计时器，超时后就把故障锁死**——所以取消必须是「显式软停」，不是丢下不管。

### 6.2 改动设计
**(1) 命令通道加序号（解决同一键连按与重复执行）**
- `app/remote_Rx.c` 中断侧只写 `volatile uint8_t grab_request` + 新增 `volatile uint8_t grab_request_seq`（每写一次 ++）；
- `GripperLift_Update` 顶部临界区读 `{op, seq}`，`seq != s_last_seq` 才当新命令，相等则忽略；8 位回绕用「不等即新」判据即可，安全。
- 1 ms 窗口内连按两个不同键仍会覆盖掉一个（单槽固有限制）。**不加队列**，靠发射端「按键保持 3 帧（60 ms）」兜住——正好是上一轮第 5 节 P1 要做的事。

**(2) 统一的软停 Cancel()（三个执行器各一步，全部非阻塞）**
- 抬升：`lift_target_encoder = f->encoder; lift_state = LIFT_HOLDING; lift_settling=0; lift_integral=0; lift_pre_error = -f->rpm*PI/30;`（写法照抄 `:211-218`）→ 目标=当前位置，位置环零误差，**有保持电流、不掉件**；不动 `lift_home_valid`/`lift_home_encoder`。`LIFT_RAISING` 本身无超时，安全。
- 夹爪：置 `grip_abort=1`，在 `Gripper_Update` 的 OPENING/CLOSING 分支前检查；命中时按 `GRIP_CURRENT_RAMP_STEP=20`/ms（`config.h:107`）把 `gripper_output` 斜坡降到 0（≈50 ms，正好是主人要的过渡时间），再 `move_tick=now; contact_tick=now;` 重置，状态置新增的 `GRIP_HOLDING=5`（追加在枚举末尾，不破坏 Keil Watch 里已有的 0~4）；**`GRIP_HOLDING` 不参与任何超时判定**，从根上杜绝 `gripper_fault=3`。
- 吸盘：`remote_moving[index]=0; remote_move_tick[index]=now; target_rad[index]=feedback.pos_rad;`（现有 `:569-573` 只改目标，要补「停住 + 重置计时」，否则 15 s 后锁 `suction_fault`）。

**(3) 命令落地路径（把门限改成「先取消再执行」）**
| 命令 | 现状 | 改法 |
|---|---|---|
| 0x0D 张开下降（req 2） | 已抢占 | 保留；它本身就是最完整的抢占范例 |
| 0x0F 夹紧（req 4） | 需 OPENING/OPENED | 去掉门限：先软停抬升到当前位置保持，再 `Gripper_BeginMove(GRIP_CLOSING)`，`grab_state=GRAB_CLAMPING` |
| 0x0B 夹球 / 0x0C 夹块（req 1/3） | 需 home+HOMED/HOLDING+OPENED | 只保留 `gripper_state==GRIP_OPENED` 这一**物理前提**（没张开就夹球=夹空气）；若夹爪正在闭合则先软停夹爪→张开到 OPENED→再抬升，用 pending 槽异步排队 |
| 滑块点动 0xB1 | 夹取会取消点动；点动可打断 RAISING | 双向对称：点动 `dir!=0` 时也退出 `GRAB_LIFTING`→`GRAB_HOLDING`，直接走 `Lift_JogAdvance`（`:189` 已有一半逻辑） |

**(4) 异步排队**：新增 `grab_pending_op`，状态机每周期开头看 pending，只在「可切换点」切换。夹球需要「先张开→再抬升」两段，用 `lift_state=LIFT_WAITING` 表示还没开始抬升，等 `gripper_state==GRIP_OPENED` 的那个周期再设 `lift_target_encoder`。全程不阻塞、不等待。

### 6.3 必须保留的安全门限（不是手感问题）
- `lift_home_valid==0`（从未归零）→ 夹球/夹块**必须拒绝**，否则高度基准错、会砸到底。
- `gripper_fault`/`lift_fault`/`suction_fault` 锁存期间拒绝一切新命令（`gripper.c:617-623` 保留）。
- `LIFT_HOMING` 归零过程中**不允许**被取消（`:208` 已排除 `GRAB_RETURNING`，同理会排除 HOMING）——归零是安全基准，中途取消等于不知道自己在哪。

### 6.4 手感配套（不做这些，抢占再快也没用）
- 发射端按键单帧脉冲 → 保持 3 帧（第 5 节 P1），否则按键事件在遥控器里就丢了。
- `config.h:132` `CHASSIS_REMOTE_TIMEOUT_MS` 100 → 200~250 ms，失联斜坡降速而不是瞬清 PID。
- 真正决定「停多快」的是 `LIFT_POSITION_KP_RPM=300`（`config.h:76`）与 `GRIP_CURRENT_RAMP_STEP=20`：软停 = 位置环零误差 + 电流斜坡，实测停稳在 50 ms 量级。

### 6.5 验证清单（实施后逐条过）
- [ ] 抬升到目标中（`grab_state==GRAB_LIFTING`）按 0x0F：抬升停在当前位置并夹紧、不掉件；Watch `lift_state` 立刻 HOLDING、`grab_state` 转 CLAMPING。
- [ ] 抬升中按 0x0B：先软停 → 等夹爪张开到 OPENED → 再抬升 5 圈，顺序正确且不丢命令。
- [ ] 滑块快拉 10 次：抬升跟随不噎，`lift_fault` 保持 0。
- [ ] 连续插队 100 次：`lift_fault`/`gripper_fault` 始终 0（证明没撞 `GRIP_OPEN_TIMEOUT_MS`/`LIFT_HOME_TIMEOUT_MS`）。
- [ ] 吸盘动作中连按 04/07：只执行最后一次，`suction_fault` 保持 0、不撞 15 s 超时。
- [ ] 张开/闭合中反相：Watch `gripper_output` 斜坡到 0 再反向，无过流报警。

## 7. 变更记录
- 2026-11-28 接串口屏新键 `B0 0F`：`app/remote_Rx.c:155-158` 让 `case 0x0fu:` 与 `case 0x0cu:` 共用 `Gripper_RequestClose()`；发射端 `remote_hhx.c` 的 `0xB0` 分支本来就直通，未改；UV4 编译 0 错 0 警，Code=53264，日志 `MDK-ARM/build_0f.log`。
- 2026-11-28 修摇杆方向反：`app/config.h:120-122` 取反 `REMOTE_SIGN_LATERAL` 与 `REMOTE_SIGN_ROTATION`（前后不动）；`fdcan_it.c:350-352` 与四轮解算未改；UV4 编译 0 错 0 警，Code=51384，日志 `MDK-ARM/build_sign.log`。
- 2026-11-28 修遥控偶发失联：`app/usart_it.c` 错误回调不再清 `received_valid`（在线只由 `CHASSIS_REMOTE_TIMEOUT_MS`=100 ms 判定）；`Remote_RxService` 增加"有字节但 200 ms 无有效帧"的停滞判据；`tests/remote_rx/test_recovery.c` 同步更新并通过主机 GCC 测试。
- 2026-11-24 把接收链从 UART7/PB3 切回 USART10/PE2（`Core/Src/usart.c`、`Core/Src/stm32h7xx_it.c`、`Core/Inc/usart.h`、`app/usart_it.c`、`app/usart_it.h`），调试计数器固定到 DTCM 绝对地址；UV4 编译 0 错 0 警，Code=49528。
- 2026-11-24 为 `D:\stm32\doc\stm32\stm32\R2_Code(a板)` 建立独立 git 仓库（`git init -b main`，首次提交 213 个文件，忽略 Keil 构建产物与 IDE 本地配置）；H7 的 PE2 上拉与 A 板的 UART8 移植均已回退。
- 2026-11-21 新增 `app/remote_Rx.c`、`app/remote_Rx.h`、`app/remote_crc.h`；改 `app/usart_it.c`、`app/usart_it.h`、`app/config.h`、`MDK-ARM/R1.uvprojx`。原文件备份后缀 `.bak_20261121`。
- 2026-12-05 485 航向接入底盘锁头：`app/imu_modbus.c` 成功分支补 `imu_mb_apply_yaw(&g_imu);`（现 382-384 行），UV4 编译 0 错 0 警，日志 `MDK-ARM/build_imu_modbus.log`；未上板。
- 2026-12-05 修 485 扫描残留反相：`app/imu_modbus.c` 扫描失败时显式关闭 TX/RX 反相再恢复 `s_imu_baud`；扫描探针寄存器 0x70→0x34（`q[3]` 两处）；USART3 回退成功补 `s_imu_baud`；UV4 编译 0 错 0 警，Code=53912，日志 `MDK-ARM/build_imu_modbus.log`，未上板。
- 2026-12-05 目录扁平化：`D:\stm32\doc\stm32` → `D:\stm32\doc\ROBOCON`，结构 `[.git .gitignore AGENTS.md README.md 2027rc_project R1 R2_Code(a板) Remote _archive]`；根仓库提交 `d509173` 扁平化、`f7a5331` 补 README；全量快照 `D:\_backup_stm32_20261205`（11459 文件 / 2384.1 MB）。
- 2026-12-05 注意：旧空壳 `D:\stm32\doc\stm32\stm32\2027rc_project （自制遥控）` 已重建为空目录——它曾是 DSH 会话启动目录，删掉会让会话所有工具调用被 CC Safety Net 拦下；下个会话换到 `D:\stm32\doc\ROBOCON` 启动后再清理。
- 2026-12-07 TR 使用手册按主人大纲重写，再精简为 v1.1（38 行、纯操作、去代码引用、行序不动）；v1.0 版（86 行，带 `config.h` 行号与 DTCM 调试量）已被替换，需要时从会话记录里取。原交叉印证：大纲里的电调 1234 逆时针与 `config.h:121-124` 的 RB=1/RF=2/LF=3/LB=4 互相印证，达妙在 FDCAN2（`suction.h:44`）而 3508 在 CAN1，已在手册里写明别插错。
- 2026-12-07 新增 TR 使用手册草稿 `dm_demo/docs/TR使用手册.md`；顺手发现 `progress.md` 里 `LIFT_JOG_RPM=150` 已过期，实际是 `app/config.h:81` 的 1000（手册里改为只引用行号）。
- 2026-12-06 工程瘦身（A+B+C）：删 `MDK-ARM/R1`、56 个 `*.log`、`startup_stm32h723xx.lst`、`R1.uvguix.*`；删 `Drivers/CMSIS/{DSP,NN,DAP,docs,Core_A,RTOS,Core}`、Device 里 21 个非 H723 头、`Middlewares/ST`；`git mv` 12 个未编译模块到 `dm_demo/_archive/legacy_src/`（29 文件，保留 `gyro_MINS500.h`）；IncludePath 去掉 `../app_lib`、`../Middlewares/ST/ARM/DSP/Inc`；UV4 0 错 0 警 Code=53924；瘦身前快照 `D:\stm32\doc\ROBOCON\_backup_2027rc_pre_slim_20261206.zip`（commit a8b92fe，2239 文件 / 76.5MB）。


- 2026-12-08 诊断遥控卡顿/连续按键卡死（未改代码）：定位发射端 1 ms TIM2 中断里 18 字节阻塞发送（`remote_hhx.c:524-525`，≈1.56 ms）、按键单帧脉冲清零（`:526-527`）、栈仅 0x400 而中断链有 440 字节局部数组（`remote_hhx.c:338`）、`main.c` 无串口错误回调；车端 `config.h:132-133` 超时 100/20 ms 偏紧、`fdcan_it.c:234-238` 每 200 ms 阻塞 ≤6 ms。验证与修复清单见第 5 节。

- 2026-12-08 出方案（未改代码）：机构动作抢占设计写入第 6 节。结论：`app/gripper.c:641-648` 的三个前置状态门限是「要等它做完」的根因；`request==2`（:626-640）与 `Lift_JogAdvance`（:177-190）是现成抢占模板；取消必须做「软停 + 重置计时器」，否则撞 `GRIP_OPEN_TIMEOUT_MS`/`LIFT_HOME_TIMEOUT_MS` 锁死故障。
- 2026-12-13 合入队友车端急停：先提交合并前快照 `21c4035`（含恢复 `fdcan_it.c:354` `MINS500_data` 拼写），再合入 `app/{fdcan_it.c,remote_Rx.c,remote_Rx.h,suction.c,usart_it.c}` 与 `tests/{dm4310/test_dm4310.c,remote_rx/{test_estop.c,test_pump.c,test_recovery.c}}`；UV4 编译 0 错 0 警（Code=54124），10 项主机测试通过，未上板。

- 2026-12-13 发射端修遥控卡顿+加急停发送：`TimeSharing_Task.c/.h`（标志）、`main.c`（主循环发送 + huart2 错误回调）、`remote_hhx.c`（去 `while(TC)`、按键保持 3/10 帧、`0x0E` 急停常量）、`startup_stm32f103xb.s`（栈 0x800）；UV4 0 错 0 警，Code=20214。屏幕侧需主人自己加键发 `AE AA B0 0E 00 00 00 00 FF FE`；车端 `app/remote_Rx.c` 尚未识别 `0x0E`（车端急停 diff 未上），此刻按急停键车端无动作。

- 2026-12-13 按主人要求关掉陀螺仪（可一键回退）：`app/config.h:157-160` 新增 `CHASSIS_HEADING_ENABLE 0u` 总开关；`bsp/chassis/chassis.c:106-111` 坐标变换在关闭时传 `0.0f`（摇杆变车体系，前推=车头方向，不再受航向漂移影响）；`app/fdcan_it.c:479-486` `heading_hold` 恒 0、`Chassis_HeadingUpdate` 整函数 `#if` 掉、`imu_modbus_init()/imu_modbus_poll()` 与 `static s_imu_poll_tick` 一并停用（顺带省掉每 200 ms ≤6 ms 的阻塞，这也是卡顿来源之一）；`MINS500_data`/`current_yaw` 保留但不再参与控制。改回 1 即恢复世界系摇杆 + 锁头。UV4 编译 0 错 0 警，Code=51700，日志 `MDK-ARM/build_nogyro.log`，未上板。

- 2026-12-13 第 186 行那句「车端 `app/remote_Rx.c` 尚未识别 0x0E」已作废：`7e9b83a` 已合入车端急停锁存（`Rx_Arr_Cache[10]&0x0f==0x0e`），发射端按键可直接用。

- 2026-12-13 按主人要求把车端 git 退回「接入车速滑动条之前」：新建分支 `stable/pre-slider` 指向 `2dcc6ca`（2026-12-05 chore(snapshot): save receiver before speed slider integration）并切过去；原 HEAD `7e9b83a`（急停合入）仍由 `codex/dm4310-suction` 与 `wip/gyro-off-20261213`（`77048fb`，含未提交的关陀螺仪开关）保存，未丢任何提交。UV4 编译 0 错 0 警，Code=53628，日志 `dm_demo/MDK-ARM/build_preslider.log`。

- 2026-12-13 退回后**功能回退清单**（与 7e9b83a 相比）：车速滑块百分比缩放（701c72e/e750ae4）没了、12-06 陀螺仪导航调整（a8b92fe）没了、工程瘦身（1253766）没了（`bsp/uper/*`、`bsp/chassis/{DT35,QT,STP_23L,radar,chassis_T_Planning,gyro_MINS500}` 等死代码模块回到工作区）、**车端急停（7e9b83a）没了**、我的 `CHASSIS_HEADING_ENABLE` 关陀螺仪开关也没了。

- 2026-12-13 退回后陀螺仪锁头**重新是开启状态**：`app/fdcan_it.c:330` `Chassis_HeadingUpdate`、`:416` `heading_hold = Chassis_HeadingUpdate(&chassis, online)`、`:235` 每 200 ms `imu_modbus_poll()`、`app/config.h:155` `CHASSIS_YAW_TIMEOUT_MS 300u`；世界系摇杆坐标变换在 `bsp/chassis/chassis.c` 未变（此文件两个版本一致）。故「摇杆方向跟车头转」「5 Hz 锁头一顿一顿」会复现。上板前务必准备物理急停/断电（车端无软急停）。

- 2026-12-13 在退回版上实现「陀螺仪只读不接控制」（主人要的形态，commit `a32e011`，分支 `stable/pre-slider`）：`app/config.h:156-159` 新增 `CHASSIS_HEADING_ENABLE 0u`；`app/fdcan_it.c:330-369` 把 `static Chassis_HeadingUpdate()` 整个 `#if` 掉、`:418-424` `heading_hold` 恒 0 并 `(void)online`。**`bsp/chassis/chassis.c` 一行未动**，`current_yaw` 保持 `Chassis_Init` 的 180°（`chassis.c:34`）→ 坐标变换结果等于上电瞬间，手感与陀螺仪无关且不引入新符号翻转。485 侧 `imu_modbus_init()`/`imu_modbus_poll()`（`fdcan_it.c:228`/`:232-236`）**照旧运行**，`g_imu_mb_ok`、`MINS500_data.real_yaw_1` 仍可 Watch，只是不进控制。UV4 0 错 0 警，日志 `MDK-ARM/build_readonly_gyro.log`，未上板。

- 说明（2026-12-13 查证）：git 历史里**不存在**「接了陀螺仪数据但未接控制」的现成提交 —— `c5ac024`(11-25) 首次纳入 `imu_modbus.c` 时同一提交就带着 `Chassis_HeadingUpdate`；再往前的 `6e09750`(11-13) 虽无锁头，但也没有自制遥控接收（`remote_Rx.c` 不存在，SBUS 时代）。所以该形态只能现做，即上一条。

- 2026-12-13 主人决定放弃退回：`git checkout codex/dm4310-suction` 回到最新版 `7e9b83a`（含车端急停 + 车速滑块），并在其上把「陀螺仪只读不接控制」重打一遍：`app/config.h:156-160` `CHASSIS_HEADING_ENABLE 0u`；`app/fdcan_it.c:355-418` `Chassis_HeadingUpdate()` 整函数 `#if` 掉；`:473-480` `heading_hold` 恒 0 + `(void)online`。`bsp/chassis/chassis.c:106` 变换与 `imu_modbus_poll()` 均未动（`current_yaw` 停在 `Chassis_Init` 的 180°，映射与上电瞬间一致；485 数据照读）。UV4 0 错 0 警（Code 见 `MDK-ARM/build_latest_readonly.log`），已在 `codex/dm4310-suction` 提交，未上板。

- 2026-12-13 现存分支：`codex/dm4310-suction`（当前，最新版+只读陀螺仪）、`stable/pre-slider`（`2dcc6ca` 回退版 + `a32e011` 只读陀螺仪）、`wip/gyro-off-20261213`（`77048fb` 旧变体：坐标变换传 0 且停 485 轮询，符号行为与现在不同，**勿再使用**）、`main`、`codex/e34-link-test`。

- 【已作废：主人复查后确认原方向正确，见下一条】2026-12-13 主人初报：左杆 Y 推到 100 实车后退 → `dm_demo/app/config.h:152` `REMOTE_SIGN_FORWARD` 由 `(1.0f)` 改为 `(-1.0f)`（只动前进轴，`REMOTE_SIGN_LATERAL -1.0f`、`REMOTE_SIGN_ROTATION 1.0f` 未动）。UV4 0 错 0 警（`MDK-ARM/build_fwd_sign.log`），已提交，待上板复验。注：`dm_demo/docs/调车日志.md:252` 记录过 2026-11 悬空实测「前后方向正确」，与今日实测冲突——差异来自 `chassis.c:106` 里 `-current_yaw`（冻结在 180°）把 Vx/Vy 同时取反，历史那次应当是在不同 yaw 基准下判的，故以实车为准。

- 2026-12-13 主人复查后「原本的好像没有反」→ `dm_demo/app/config.h:152` `REMOTE_SIGN_FORWARD` 已恢复 `(1.0f)`，提交 `4c81a9a`（回滚 `c28b4ba`）。UV4 0 错 0 警（`MDK-ARM/build_fwd_revert.log`）。教训：单次肉眼判定方向易误判（车头朝向、上电姿态、观察角度都会影响），方向类改动应悬空低速、明确车头基准后一次定论，不要连改两次符号。

- 2026-12-13 主人报「负责抬升的电机会疯转」→ 定位为**上电自动回零**（`dm_demo/app/gripper.c:248-275`：`LIFT_WAITING`→`Lift_BeginHome`→`LIFT_HOMING`，以 `LIFT_HOME_DIRECTION*LIFT_HOME_RPM` 全电流顶到底，`gripper.c:265-274` 连续 150 ms 判定受阻）。已按要求把回零转速降到 1/4：`dm_demo/app/config.h:60` `LIFT_HOME_RPM` 1500.0f→**375.0f**；同时把 `config.h:62` `LIFT_HOME_TIMEOUT_MS` 20000u→**30000u**（满行程 5 输出圈=96 转子圈，375 rpm 约 15 s，原 20 s 余量不够会误判 `fault 3` 且锁死到复位）。UV4 0 错 0 警（`MDK-ARM/build_home_slow.log`），已提交。
- 未改但已识别：`gripper.c:257-264` 止挡判定四个条件 OR 重置（电流<75%、|rpm|>10、编码器窗口位移>16 counts 任一成立就清零 150 ms 计时），堵转时 rpm/编码器抖动会让触底判不出来 → 顶满超时后 `fault 3` 锁存。另外 `LIFT_HOME_CURRENT` 仍为 6000，未随转速下调。待主人实测后再定是否动判据。
- 2026-12-14 主人要求「退回遥控器的改动，回到之前的 git」→ 发射端仓库 `D:\stm32\doc\ROBOCON\Remote` 的改造**从未提交**（一直挂在工作区），故用 `git stash push -u -m "发射端改造（堵塞修复+急停发送）2026-12-13"` 收起 → 工作区回到 `06dadea`（2026-12-05）且干净；改动保留在 `stash@{0}`，`git stash pop` 可取回。随后重新编译 `yaokon.uvprojx`：0 错 0 警，Code=20102（改造版是 20214），日志 `Remote\MDK-ARM\build_reverted.log`。
- 退回后发射端**没有**的东西（都被一起退掉了）：`while(__HAL_UART_GET_FLAG(TC)!=SET)` 死等、按钮只活 1 帧 20 ms、`Remote_TxPending/Screen_TxPending` 主循环发送、`HAL_UART_ErrorCallback` 清 ORE、**急停按钮 0x0E 发送**（`remote_hhx.c` 无 ESTOP 相关代码）。**保留**：抬升滑块 `lift_jog_field`→byte14（`remote_hhx.c:17/316/494`）、车速滑块 `chassis_speed_field`→byte9（`:19/310/489`）。→ 车端急停 `7e9b83a` 的接收逻辑仍在，但发射端不再发，链路断在发射端。
- 2026-12-14 主人指出「空中速率是默认配置」→ 核对手册 v6.2 §7.1/§7.5：E34-2G4D20D **空速不可配置、固定自适应**（SPED bit2-0 恒 0）。据此改写本文件第 4 条链路参数结论（废弃 19.2k 说法），并把读回值解码为 地址0xA55A / 8N1+115200 / 信道0x0B(=2477MHz) / 20dBm推挽；同步修正两条待办中「拉到 19.2k」的表述。
- 2026-12-15 车端三项优化落地（改前基线 tag `pre-car-smooth-20261215`）：`CHASSIS_HEADING_ENABLE==0` 跳过阻塞 IMU 轮询 + 2 ms `vTaskDelayUntil` + RTOS 任务优先级分级；`USART10_RX` 升 `DMA_CIRCULAR` 128 B 环形缓冲 + 滑动 `0xAE` 自重同步 + 250/300/40 ms 超时对齐；`±3%` 线性死区重映射 + 旋转轴 `Vw` 斜坡。5 项 `remote_rx` 单测全过，Keil `R1.uvprojx` 0 Error 0 Warning（Code=51328），未上板。
- 2026-12-15 20:13 调整 6 号抬升电机（`LIFT_MOTOR_ID=6u`）速度：`dm_demo/app/config.h:60` `LIFT_HOME_RPM` `375.0f`→`937.5f`（复位/回零下降 2.5 倍）；`dm_demo/app/config.h:77` `LIFT_MOVE_RPM` `3000.0f`→`1500.0f`（夹球/夹块上升位置环速度上限减半）；`LIFT_JOG_RPM` 保持 `1000.0f` 未动。`tests/lift/{test_lift,test_sequence}` GCC 通过，Keil `R1.uvprojx` 重建 0 Error 0 Warning（`Code=51328`，日志 `dm_demo/MDK-ARM/build_lift_speed.log`），待上板实测。
- 2026-12-18 16:52 路线 A 纯 C 三层全量重构完成（分支 `refactor/v2-arch`，基线 tag `pre-v2-refactor-20261218`）：拆清 `bsp` / `modules` / `app` 三层、合并底盘双任务并独立低优 `Imu_Task`、落地 §6 机构软停抢占与抬升双速（`375` 开机回零 / `937.5` 按键复位 / `1500` 上升）、保留全部 6 个未使用硬件驱动于 `bsp_reserved`；GCC 10/10 单测通过，Keil ARMCC V5.06 全量重编 0 Error 0 Warning（`Code=51938`），`R1.map` DTCM/AXI SRAM 核验通过。
- 2026-12-18 17:10 根治实机首测暴露的时基无符号下溢竞态 + 回零反拽：`modules/bus/robot_crit.h` 新增 `robot_elapsed_ms()` 并全仓替换跨中断/跨任务时间差比较；`app/robot_init.c` 各任务改为先快照再取 `HAL_GetTick()`；`app/gripper_lift_app.c` 回零分支增加防向上反拽钳位。GCC 11/11 单测通过（新增 `test_11_timestamp_race_and_homing_no_rebound`），Keil 重编 0 Error 0 Warning（`Code=52258`）。
- 2026-12-18 17:18 修复低速回零（375 rpm）止挡门限过高（4500 > 比例堵转 2356）导致永卡 `LIFT_HOMING` 拒收夹取/抬升的问题：`robot_config.h` 新增 `LIFT_BOOT_HOME_CURRENT=3500`、`LIFT_STOP_CURRENT_MIN=1200`；`gripper_lift_app.c` 止挡门限改为按当前回零转速自适应；`test_v2_robot.c` 改真实闭环电流回喂。GCC 11/11 全过，Keil 重编 0 Error 0 Warning（`Code=52342`）。
- 2026-12-19 15:11 落地气泵长失联软件兜底（选项 1）：`robot_config.h`/`robot_cmd.h/.c` 增加 `ROBOT_OFFLINE_PUMP_OFF_MS=2500u` 连续失联自动关气泵；`bsp_uart.h/.c` 加固 `IDLE/ASYNC/FORCE` 三态 DMA 恢复（200 ms 异步 Abort 超时同步强复位 + DMA `DeInit/Init` 自愈 + `ErrorCallback` 接管），新增 `test_12_offline_pump_auto_shutoff`。GCC 12/12 全过，Keil ARMCC V5.06 编译 0 Error 0 Warning（`Code=53282`），`R1.map` 核验通过。
- 2026-12-19 15:39 补齐总参数表 `dm_demo/app/robot_config.h` 全部 153 个参数的中文注释（迁回原 `config.h` 全部备注并补齐新增参数说明，未改任何参数值，完整保留主人实调的 `LIFT_BOOT_HOME_RPM=1100.0f` 与 `LIFT_MOVE_RPM=2500.0f`）；Keil ARMCC V5.06 重编 0 Error 0 Warning，Program Size 与改前逐字节一致（`Code=53282 RO-data=1354 RW-data=284 ZI-data=105940`）。
- 2026-12-19 15:53 **v2.0 稳定重要版本 Git 固化**：同步适配 `test_v2_robot.c` 的 `test_08`/`test_11` 速度断言跟随 `LIFT_BOOT_HOME_RPM`/`LIFT_RESET_DOWN_RPM` 宏（保留主人实调 `1100/1100/2500 rpm`）；车端 GCC 12/12 + Keil 0 Error 0 Warning、遥控端 GCC 9/9 全绿后双仓提交并打成对带注标签 `v2.0-stable-20261219`——车端重构版分支 `refactor/v2-arch` 提交 `17e7685`，遥控端 `Remote` 分支 `main` 提交 `f32b458`，双仓工作区均干净。
- 2026-12-19 16:36 落地**陀螺仪方案 A（车体系 + 柔顺直行锁头）**：(1) `robot_config.h` 拆分 `CHASSIS_FIELD_ORIENTED_ENABLE=0u`（车体系固定 180°、前推永远=车头）与 `CHASSIS_HEADING_ENABLE=1u`（开启柔顺锁头），新增 `CHASSIS_YAW_KP=2.8f` / `CHASSIS_YAW_KD_GYRO=0.12f` / `CHASSIS_YAW_DEADBAND_DEG=0.5f` / `CHASSIS_YAW_MAX_VW=3.5f` / `CHASSIS_YAW_VW_SLEW_PER_STEP=0.12f` / `CHASSIS_YAW_LOCK_DELAY_MS=150u` / `CHASSIS_YAW_LOCK_MAX_WAIT_MS=400u` / `CHASSIS_YAW_STILL_DPS=8.0f` / `CHASSIS_YAW_GYRO_SIGN=1.0f`，485 `IMU_TASK_PERIOD_MS` 50→15 ms（≈66 Hz），全部 163 个宏均带中文备注；(2) `imu_modbus.c` 发帧前清 UART 错误与冲 RX FIFO 并放宽接收超时至 8 ms，`robot_def.h`/`imu_service.c` 发布 `gyro_z_dps`；(3) `chassis_app.h/.c` 实现直行起步即锁、松旋转杆后等旋转斜坡归零 + 150 ms 且 `|gyro_z|<=8 deg/s` 惯性停稳再锁角防回弹、连续软死区 + 真角速度阻尼 + 2 ms 斜坡限幅 + 车速滑块增益补偿，并修复 `imu->valid==0` 时 `current_yaw_deg` 跳 0° 翻转方向的 bug；(4) `test_v2_robot.c` 新增 `test_13_chassis_plan_a_heading_hold`。GCC 13/13 全过，Keil ARMCC V5.06 编译 0 Error 0 Warning（`Code=55730 RO-data=1402 RW-data=284 ZI-data=106692`），待上板实测手感。
- 2026-12-27 16:00 接入 ODrive 0.5.1 CANSimple 舵轮轮向驱动与左摇杆单轮测试：新增 `modules/motor/odrive_motor.h/.c`，`app/robot_config.h` 增 `ODRIVE_TEST_ENABLE=1u` 等参数，`app/robot_init.h/.c` 挂 `FDCAN1`（掩码 `0x7E0` 收 `0x020~0x03F`）+ `daemon("odrive_1")` 并在测试模式下由 `Chassis_Task` 接管左摇杆控速，加入 `MDK-ARM/R1.uvprojx`；`tests/v2/test_v2_robot.c` 新增 `test_14` 并 GCC 14/14 全过，Keil ARMCC V5.06 编译 0 Error 0 Warning（`Code=53782 RO-data=1350 RW-data=284 ZI-data=106796`），待上板悬空实测。
- 2026-12-29 19:04 分支归一化到单分支 `main`（代码零改动）：GitHub 新仓 `https://github.com/mangguorenchi/endless-2027TR-` 清理全部 `history/*` 分支与标签，仅保留 `main`（`2c408fe`）；本仓本地 `main` 指向原 `refactor/v2-arch` HEAD（`05896ca`）并删除其余 6 个本地分支，仅保留 `main`（原有 3 个历史标签保留）。
- 2026-12-31 09:46 新增 `AGENTS.md`（写明三层架构、5 任务表、硬件约束、ARMCC V5.06 与安全红线、GCC 14/14 主机单测与 Keil 验证门禁），`.gitignore` 放开 `!AGENTS.md`，并连同原版车端、遥控端及仓库根 `AGENTS.md` 一并推送至 GitHub `endless-2027TR-` `main`。
