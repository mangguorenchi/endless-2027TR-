# DM4310 主机测试

2026-11-28：固件保持标定关闭，启用独立双轴上电流程（SUCTION_PAIR_AUTO_MODE=1）。等待 3 秒后，1 号去 1.6 rad、2 号去 1.59 rad，稳定 200 ms 后停留 1 秒；1 号回零，2 号持续位置闭环保持 1.59 rad，3 号失能。等待使能反馈超时 10 秒，运动段超时 15 秒，运行反馈超时仍为 300 ms。底盘与夹爪任务不变，未绑定遥控按键。

在 dm_demo 目录运行以下 PowerShell 命令，四项均须成功：

```powershell
foreach ($name in @('dm4310', 'single', 'pair', 'calibration')) {
    gcc -std=c99 -Wall -Wextra -Werror -I tests/dm4310 -I bsp/uper -I app "tests/dm4310/test_$name.c" -lm -o "$env:TEMP/rc_suction_$name.exe"
    if ($LASTEXITCODE -ne 0) { throw "编译失败：$name" }
    & "$env:TEMP/rc_suction_$name.exe"
    if ($LASTEXITCODE -ne 0) { throw "测试失败：$name" }
}
```

基础测试覆盖协议、上电自举、使能及运动超时锁定、未绑定输入不触发动作。单轴和标定入口仅在测试翻译单元内覆盖模式开关，验证手动零力矩标定、单轴动作和双轴动作，不改变固件默认配置。

测试使用 HAL / RTOS 桩，不验证物理 CAN、机械运动、实际失联效果或任务栈水位。已知限制：未绑定伸出/收回输入；本轮不涉及气泵和电磁阀。完整固件编译记录为 `MDK-ARM/suction_pair_boot.log`，编译产物不提交。

2026-11-28：双轴测试新增 Remote 04/05/07/08 动作映射、每轴独立请求、未知编号忽略、启动中拒绝和过期丢弃。上电双轴完成后可遥控切换位置；详见调车日志。

2026-11-28 最新：所有自动模式关闭，正常主机入口验证上电失能待命及四条遥控单轴动作，旧双轴和单轴流程仅由各自测试入口显式覆盖模式进行验证。固件构建日志 suction_manual_final.log。

2026-11-28 最新：上电 1、2 号捕获当前位置并使能保持，之后响应动作；不执行自动取块/回零。主机测试新增启动捕获和受扰目标不变断言。
