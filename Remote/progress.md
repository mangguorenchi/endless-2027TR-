# 遥控器（yaokon / Remote）进度笔记

- 最后更新：2026-12-31 09:46
- 当前阶段：遥控器固件全量重构 + 急停 `0x0E` + Keil Watch 在线校准入口完成（Keil 0 Error 0 Warning + GCC 9/9 单测通过，待上板校准实测）
- 项目根：D:\stm32\doc\ROBOCON\Remote

## 1. 当前进度

- **2026-12-14 遥控器固件全量重构完成**（重构前基线已保存至 Git 标签 `pre-refactor-20261214` 与备份分支 `backup/pre-refactor-20261214`，指向 `06dadea`）：
  - **协议 100% 兼容主控（`dm_demo`）与串口屏**：保持 `USART1` / `USART2` 均为 `115200 8N1`，18 字节无线帧 50 Hz 发送，10 字节屏幕指令与 TJC 刷新协议不变，上电车速默认 50%（不掉电保存），一次性按键保持单帧脉冲。
  - **底层外设与调度重构**（同步更新 `yaokon.ioc`、`Core/Src/*`、`MDK-ARM/startup_stm32f103xb.s`）：
    - 所有业务逻辑移出中断，统一由 `main()` 非阻塞协作式调度（`HAL_GetTick()` 1 ms 时基）。
    - `ADC1` 改 `239.5` 采样周期 + `DMA1_Channel1` Circular（`16×4` 过采样缓冲），关闭 HT/TC 中断实现 **0 Hz ADC 中断**（原 17.8 kHz 风暴）。
    - `USART2_RX` 改 `DMA1_Channel6` Circular 128 B 环形缓冲 + `HAL_UART_ErrorCallback` & 主循环状态自检重启，根治串口屏接收永久卡死。
    - `USART1_TX` 改 `DMA1_Channel4` 非阻塞 DMA 发送（原 TIM2 中断里阻塞 1.56 ms）；`USART2_TX` 保持 `DMA1_Channel7` 并在发送前严格判忙防踩缓冲。
    - 修正 NVIC 优先级：`SysTick=1`、`USART2/DMA6=2`、`USART1/DMA4=3`、`DMA7=4`、`TIM2=5`、`DMA1=6`、`USART3=7`；栈扩大至 `0x800`（2 KB）；加入 CMSIS 版 IWDG（~500 ms，调试冻结）与 Fault 点亮 `PA8` 自复位。
  - **模块分层**（全部统一 UTF-8 无 BOM，移除旧 `remote_hhx.*` / `TimeSharing_Task.*` / `F103flash.*` / `.bak`；未用驱动 `nrf24l01.*` / `E34_config.*` 保留未动）：
    - 纯 C 逻辑层 `MDK-ARM/App/`：`remote_config.h`、`remote_crc.h`（CRC8+CRC32）、`joystick.c/.h`（16 点去极值均 + 3 点中值 + Q4 EMA、连续线性死区 `±12`、纯定点无软浮点、隔离式两步校准）、`screen_proto.c/.h`（`0xAE` 自重同步 + 50 ms 字节超时 + 脏标记/200 ms 保活 TJC 组帧）、`remote_proto.c/.h`（深 8 FIFO 一次性事件队列 + 18 字节组包）、`remote_store.c/.h`（40 字节 Magic `RMT2` + Ver + CRC32 编解码）、`remote_app.c/.h`（校准页锁中位 `5000` & 清按键 + 异步 Flash 保存）。
    - STM32 硬件适配层 `MDK-ARM/Bsp/`：`bsp_adc.c/.h`、`bsp_uart.c/.h`、`bsp_flash.c/.h`（官方 `HAL_FLASHEx_Erase` + 回读校验，砍掉 1 KB `STMFLASH_BUF`）、`bsp_watchdog.c/.h`。
  - **2026-12-15 新增急停按键 `0x0E` 高优先级安全通道（方案 A1，对齐车端 `dm_demo/app/remote_Rx.c` 的 `REMOTE_ESTOP_BUTTON = 0x0E` 永久锁停机制）**：
    - 串口屏帧 `AE AA B0 0E 00 00 00 00 FF FE` 全页面放行（含校准页 `page == 2`），清空普通事件队列并立即插队发送（DMA 忙时下一轮立刻重试），随后按 20 ms 节拍连续补发共 **5 帧**（~80–100 ms）抗无线丢包。
    - 急停连发帧内强制四摇杆中位 `5000`、`frame[10] = 0x0E`（高 4 位含气泵保持位清 0）、`other_data` 清 0，本地车速档保持不变。
  - **2026-12-15 新增 Keil Debug Watch 在线校准入口（适配无校准页的串口屏）**：
    - `Core/Src/main.c` 暴露全局变量 `g_remote_app` 与 `volatile uint8_t g_keil_cal_cmd`（主循环轮询并自动清 0）。
    - `MDK-ARM/App/remote_app.c/.h` 新增 `remote_app_debug_cal_cmd(app, cmd)`：`1` 记录当前页、切入校准态锁定无线中位 `5000` 并采集 4 轴中位 + 实时记录 `min/max`（期间跳过 `jzym.*` 串口屏无效刷新）；`2` 校验四轴合法性后写入 Flash `0x0800E000` 并恢复原页面（校验失败则累加 `flash_save_err_cnt` 且不覆写旧参数）；`3` 取消并恢复原页面。
  - **构建与验证结果**：
    - PC 主机单测 `tests/test_remote.c`（MinGW `gcc -std=c11 -Wall -Wextra -Werror`）：**9/9 测试套件全部通过**（新增 `test_keil_debug_calibration`，覆盖 `1` 采样锁中位、`2` 保存落盘恢复页、`3` 取消、未动摇杆保存拦截）。
    - Keil MDK-ARM 全量重建（ARMCLANG V6.23，日志 `MDK-ARM/build_refactor.log`）：`Code=26308 RO-data=640 RW-data=12 ZI-data=4508`，**`0 Error(s), 0 Warning(s)`**；`.map` 确认全局符号 `g_keil_cal_cmd`（`0x20000078`）与 `g_remote_app`（`0x2000007c`）可见。
- 历史记录：车速滑动条版本此前已完成并提交：
- 遥控器仓库 `Remote` 提交链：
  - `f237257` 基线 → `c5f85ed`/`7b43426` 旧方案（读 Arr[4]）→ `69ab70f` 文档 → `aada4d9` 滑动条之前快照
  - `1193be6` feat(remote)：新增 `case 0xb2` 车速解析、`[9]` 改发车速、`[10]` 保留按键
  - `f0b4cd5` Revert：**当前 HEAD**，内容与 `aada4d9` 完全一致（`git diff aada4d9 HEAD` 为空）
- 主控仓库 `dm_demo`（分支 `codex/dm4310-suction`）提交链：
  - `2dcc6ca` 滑动条之前快照 → `701c72e` feat(chassis)：`Chassis_RemoteUpdate` 按百分比缩放四轮
  - `98413aa` Revert：**当前 HEAD**，内容与 `2dcc6ca` 完全一致
- 回退后双方重建均通过：遥控 `"yaokon\yaokon.axf" - 0 Error(s), 0 Warning(s)`；主控 `"R1\R1.axf" - 0 Error(s), 0 Warning(s)`（UV4 `-r`，日志 `MDK-ARM/build_rollback.log`，已被 `.gitignore` 排除）。

## 2. 版本切换记录（回退 / 恢复）

- 遥控器：`f0b4cd5` 回退到 `aada4d9` → `d435691` Reapply 恢复到 `1193be6` 的代码（`git diff 1193be6 HEAD -- MDK-ARM dual_slider_setup.md` 为空）。
- 主控：`98413aa` 回退到 `2dcc6ca` → `e750ae4` Reapply 恢复到 `701c72e` 的代码（`git diff 701c72e HEAD` 为空）。
- 恢复后双方重建均通过：遥控 `0 Error(s), 0 Warning(s)`；主控 `0 Error(s), 0 Warning(s)`（日志 `MDK-ARM/build_restore.log`）。
- 再想切回"未改滑动条"版本：

```bash
cd D:\stm32\doc\stm32\stm32\Remote && git revert --no-edit d435691
cd "D:\stm32\doc\stm32\stm32\2027rc_project （自制遥控）\2027rc_project\dm_demo" && git revert --no-edit e750ae4
```

- `git revert d435691` 会在 `progress.md` 产生冲突（文档被后续提交改过），解决方式：保留当前 `progress.md`，只撤代码文件。

## 3. 踩坑与经验

- 串口屏事件必须发 **10 字节**：`printh AE AA B2` + `prints h1.val,1` + `printh 00 00 00 00 FF FE`（3+1+6），滑块值落在 `[3]`；末尾少一个 `00` 会变 9 字节，在 `[8]` 处期待 `FF` 收到 `FE` 而整帧被丢弃，现象是"拖了没反应"。
- 状态机 `UART_RX_screen` 逐位校验 `[0]=0xAE`、`[1]=0xAA`、`[8]=0xFF`、`[9]=0xFE`，失配即 Position=0，靠帧头重同步，不会污染其他命令。
- `remote_hhx.c` 历史 GBK/UTF-8 混编乱码问题已随 2026-12-14 重构彻底解决（新模块全部 UTF-8 无 BOM）。
- **E34-2G4D20D 远距失联 / 延迟突动根因（待后续联调优化）**：模块 `AUX` 悬空无法做硬件流控，信号变差触发重发时 1024 B 内部缓存易积包；且串口波特率 `115200` 触发模块最高空速（2 Mbps）显著拉低接收灵敏度，信道 `11`（2477 MHz）落入 Wi-Fi 13 信道。后续若同步改车端与模块参数，建议两端降波特率至 `38400` 或 `19200`、信道改 `14`（2498 MHz）或 `15`（2505 MHz），并在车端补查 `HAL_UART_ErrorCallback`。
- **新 Flash 格式（Magic `RMT2` + CRC32）**：仍存 `0x0800E000`，首次烧录新版固件会自动回退到默认校准 `25 / 290 / 556`，需用 Keil Watch（`g_keil_cal_cmd`：`1` 采样 → 摇杆推满 → `2` 保存）重新校准并保存一次。
- 取消 `[9]==[10]` 冗余比对后只剩 CRC-8 单层（漏检概率约 1/256），完整性由 `Remote_CRC8`（poly 0x07，覆盖 `[0..14]`）保证。
- 车速语义是**整车速度百分比**，平移/旋转/锁头统一缩放；0% 四轮目标为 0；遥控离线时 `speed_scale` 强制 0；上电默认 50%。

## 4. 需求与约定

- 无线帧 18 字节：`[0]=0xAE` 帧头，`[1..8]` 四摇杆（各 2 字节，值 = 摇杆% × 100），`[9]=0x80|车速`，`[10]` 按键，`[11..13]` 附加信息，`[14]=0x80|抬升`，`[15]=CRC8`，`[16]=0xFF`、`[17]=0xFE`。
- 屏幕工程 `D:\stm32\doc\各种工具\display\display.HMI` 的两根滑动条事件需在屏上存盘后再下载，否则重烧屏会丢失。

## 5. 待办

- [x] 确认本次重构变更无误后提交 Git commit（基线已保存在 tag `pre-refactor-20261214`）
- [ ] 上板烧录实测（架空车轮、备好硬件急停）：
  - [ ] 首次烧录后通过 Keil Watch `g_keil_cal_cmd` 完成四路摇杆校准并保存，断电重启确认校准生效
  - [ ] 验证校准页（`page == 2`）画圈期间车轮保持静止（锁中位 5000）
  - [ ] 验证慢推摇杆手感平滑无疯转、连续快速点击串口屏按钮不吞键不卡死
  - [ ] 验证双滑动条 `B1`（抬升）与 `B2`（车速）独立生效
  - [ ] 验证串口屏点击急停 `0x0E`（含在校准页内）立刻触发车端永久锁停与关气泵
- [ ] 屏上 B1 抬升滑块事件同步改成 10 字节新格式并存盘
- [ ] 后续联动优化：评估两端 E34 降波特率（38400/19200）+ 换信道（14/15）提升遥控距离（已核对车端 `dm_demo/app/usart_it.c` 已有 `HAL_UART_ErrorCallback` 与 200 ms `Remote_RxService` 恢复机制）

## 6. 变更记录

- 2026-12-05 11:05 滑动条车速档先回退、方案待定（7b43426）
- 2026-12-05 16:20 车速滑动条实现并提交（1193be6 / 701c72e），随后按主人要求回退到未改滑动条版本（f0b4cd5 / 98413aa），回退后双方重建 0 Error 0 Warning
- 2026-12-05 16:37 按主人要求恢复滑动条版本（d435691 / e750ae4），代码与 1193be6 / 701c72e 一致，双方重建 0 Error 0 Warning
- 2026-12-14 10:18 遥控器固件全量重构完成（App/Bsp 分层、DMA 化、三级窄量程摇杆滤波、事件队列、校准安全锁中位、Magic+CRC32 Flash、IWDG），GCC 7/7 单测通过，Keil 重建 0 Error 0 Warning（基线 tag `pre-refactor-20261214`）
- 2026-12-15 19:02 按方案 A1 接入急停键 `0x0E` 高优通道（全页放行、清队列立即插队 + 5 帧连发、锁中位与清气泵位），GCC 8/8 单测通过，Keil 重建 0 Error 0 Warning
- 2026-12-15 19:37 新增 Keil Watch 在线校准入口（`g_keil_cal_cmd` / `g_remote_app` / `remote_app_debug_cal_cmd`），GCC 9/9 单测通过，Keil 重建 0 Error 0 Warning（`Code=26308`）
- 2026-12-31 09:46 新增 `AGENTS.md`（写明 `App/Bsp` 依赖注入分层、零 HAL 约束、18 B/10 B 双端协议与急停/校准安全红线、GCC 9/9 单测与 ARMCLANG V6 验证门禁），同步推送至 GitHub `endless-2027TR-` `main`。
