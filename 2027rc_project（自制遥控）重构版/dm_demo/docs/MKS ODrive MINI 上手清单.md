# MKS ODrive MINI 上手清单（24V + 内置 AS5047P 磁编）

> 板子：MKS ODRIVE MINI V1.0 / STM32F405RGT6 / 固件 0.5.1 / 8~56V / 60A 连续 120A 峰值
> 资料：`D:\stm32\doc\各种工具资料\ODrive-MKS\`（docs 目录可直接读；**02_... 里的 v3.6 .bin/.hex 是 S 板固件，禁止烧进 MINI**）

## 0. 已知 / 待定
- 电池：24V 系统（欠压 19V、过压 27.5V，若为开关电源则 max_regen_current 必须为 0）
- 编码器：板上 SPI 磁编 AS5047P，片选 **GPIO7**，cpr=16384
- 极对数：**待测**（第 6 步反算，不要猜）
- 总线：先 USB 调通；后续 CAN（`odrv0.axis0.can_node_id`，默认 250k）

## 1. 接线（上电前）
| 端子 | 接什么 |
|---|---|
| A B C（上排绿端子） | 电机三相，顺序任意 |
| DC+ / DC- | 电池，**极性反接直接报废** |
| AUX（橙色） | 50W 2Ω 刹车电阻 |
| 1.CAN (2P) | CANH / CANL（本轮不用） |
| 6.USB (Type-C) | 只做调试，**不能给电机供电** |

铁律：先接电机与编码器再上电；不带电插拔三相；上电火花是电容充电；编码器线远离动力线。

## 2. USB 联机
```powershell
pip install odrive==0.5.1
```
> 2026-12-13 实测：本机 Python 3.14.7 + IPython 9.19.1 + odrive 0.5.1，`odrivetool --help` 通过，pip 这步已完成。
> 只剩 zadig 装 USB 驱动（需先插板子通电）。注意 `odrivetool.bat` 是 `ipython odrivetool -- %*` 启动的，**依赖 IPython**。
zadig-2.5.exe → List All Devices → `ODrive 3.x Native Interface (Interface 2)` → 驱动选 libusb-win32 → Install Driver。

判据：`odrv0.vbus_voltage` ≈ 24V，`dump_errors(odrv0)` 全 0。

## 3. 电源与电机参数
```python
odrv0.erase_configuration()
odrv0.config.brake_resistance = 2.0
odrv0.config.dc_bus_undervoltage_trip_level = 19.0
odrv0.config.dc_bus_overvoltage_trip_level = 27.5
odrv0.config.dc_max_positive_current = 30.0
odrv0.config.dc_max_negative_current = -3.0
odrv0.config.max_regen_current = 0.0
odrv0.save_configuration()

odrv0.axis0.motor.config.pole_pairs = 7          # 占位，第 6 步反算后改真值
odrv0.axis0.motor.config.motor_type = MOTOR_TYPE_HIGH_CURRENT
odrv0.axis0.motor.config.current_lim = 15
odrv0.axis0.motor.config.calibration_current = 5
odrv0.axis0.motor.config.resistance_calib_max_voltage = 2
odrv0.axis0.motor.config.requested_current_range = 20   # 改了要重启才写进运放
odrv0.save_configuration()
```

## 4. 编码器（板上磁编）
```python
odrv0.axis0.encoder.config.mode = ENCODER_MODE_SPI_ABS_AMS
odrv0.axis0.encoder.config.abs_spi_cs_gpio_pin = 7
odrv0.axis0.encoder.config.cpr = 16384
odrv0.axis0.encoder.config.bandwidth = 3000
odrv0.save_configuration()
odrv0.reboot()
```
自检：手转轴一圈 → `odrv0.axis0.encoder.pos_estimate` 平滑从 0 走到 1.0。
不动 / 跳变 / 报 `ERROR_ABS_SPI_COM_FAIL` → 磁环没装正、气隙过大、CS 不是 7。

## 5. 电机参数校准（轴不转）
```python
odrv0.axis0.requested_state = AXIS_STATE_MOTOR_CALIBRATION
odrv0.axis0.motor.is_calibrated      # True 才继续
odrv0.axis0.motor.config.pre_calibrated = True
odrv0.save_configuration()
```

## 6. 电角度校准 + 极对数反算（轴会转 8/pole_pairs 圈，约 1.1 圈）
```python
odrv0.axis0.requested_state = AXIS_STATE_ENCODER_OFFSET_CALIBRATION
odrv0.axis0.encoder.calib_scan_response    # 本次扫描实际转过的计数
odrv0.axis0.encoder.error                  # 0 = 通过
```
原理：扫描 16π 电弧度，cpr=16384 →
`期望计数 = 16π × 16384 / (pole_pairs × 2π) = 131072 / pole_pairs`

报 `ERROR_CPR_POLEPAIRS_MISMATCH` 时用实测值反算：

```python
odrv0.axis0.motor.config.pole_pairs = round(131072 / odrv0.axis0.encoder.calib_scan_response)
odrv0.axis0.encoder.error = 0
odrv0.save_configuration()
```
参考：7 对极≈18725 计数，11 对极≈11916，14 对极≈9362（容差 2%）。

## 7. 闭环
```python
odrv0.axis0.config.startup_encoder_offset_calibration = True
odrv0.axis0.config.startup_closed_loop_control = True
odrv0.axis0.controller.config.control_mode = CONTROL_MODE_POSITION_CONTROL
odrv0.axis0.controller.config.vel_limit = 30
odrv0.axis0.controller.config.pos_gain = 20
odrv0.axis0.controller.config.vel_gain = 0.02
odrv0.axis0.controller.config.vel_integrator_gain = 0.2
odrv0.save_configuration()
odrv0.axis0.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
odrv0.axis0.controller.input_pos = 2
odrv0.axis0.controller.input_pos = 0
```
发抖 → 降 pos_gain；异响/过流 → 降 current_lim；不回位 → 加 vel_integrator_gain。
退出：`odrv0.axis0.requested_state = AXIS_STATE_IDLE`。

## 8. 待办
- [ ] 接线并上电，`vbus_voltage` 读 24V
- [ ] 磁编自检：手转一圈 pos_estimate 0→1
- [ ] 电机参数校准通过
- [ ] 极对数实测确定并写回
- [ ] 闭环小幅位置运动正常
- [ ] CAN 节点号与车上总线对齐（node_id、250k）
