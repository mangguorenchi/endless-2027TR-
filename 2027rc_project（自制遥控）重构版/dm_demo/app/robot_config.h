#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ============================================================================
 * 全车参数总表（严格继承原车实测已调参数，新增抬升上电回零与按键复位双速拆分）
 * 说明：本文件为全车唯一参数真源，app/config.h 会直接转发包含本文件。
 * ============================================================================ */

/* ================= 1. 达妙 DM4310 吸盘机构（FDCAN2，ID 1/2/3） ================= */
/* 吸盘标定开关：当前关闭；仅作用于吸盘任务，不改变底盘或夹爪任务。 */
#define SUCTION_CALIBRATION_MODE 0u   /* 1 = 单轴 MIT 零力矩标定模式；0 = 关闭 */
#define SUCTION_ANGLE_OBSERVE_MODE 0u /* 1 = 三轴持续失能，仅观察角度反馈；0 = 正常使能控制 */
#define SUCTION_CAL_MOTOR_INDEX 0u    /* 标定/单轴自动模式选中的电机下标：0 = CAN_ID 1，1 = ID 2，2 = ID 3 */
/* 下列是沿用值，开启零力矩前必须与当前电机上位机 PMAX/VMAX/TMAX 核对。 */
#define SUCTION_CAL_PMAX_RAD 12.5f   /* 标定 MIT 协议位置量程 PMAX，rad */
#define SUCTION_CAL_VMAX_RADPS 30.0f /* 标定 MIT 协议速度量程 VMAX，rad/s */
#define SUCTION_CAL_TMAX_NM 10.0f    /* 标定 MIT 协议力矩量程 TMAX，N·m */

/* 上电由所选单电机执行一次自动往返，其他达妙电机失能。 */
#define SUCTION_SINGLE_AUTO_MODE 0u /* 1 = 上电单轴自动往返测试；0 = 正常遥控模式 */
/* 独立于标定且优先执行：1 = 上电执行电机 1、2 取块/回收一次，电机 3 失能。
 * 等待、速度、到位、停留及超时沿用下方 SUCTION_SINGLE_* 参数。 */
#define SUCTION_PAIR_AUTO_MODE 0u                         /* 1 = 上电 1/2 号双轴自动取放测试；0 = 正常遥控模式 */
#define SUCTION_SINGLE_WAIT_MS 3000u                      /* 1 号上电从任务首次运行开始稳定等待时间，ms */
#define SUCTION_MOTOR2_BOOT_WAIT_MS 6000u                 /* 遥控模式 2 号从任务首次运行起等待时间，ms */
#define SUCTION_SINGLE_TARGET_RAD SUCTION_PICK_MOTOR1_RAD /* 单轴自动模式选中电机 1 的实测目标，rad */
#define SUCTION_SINGLE_HOME_RAD 0.0f                      /* 已保存机械零位，rad */
#define SUCTION_SINGLE_SPEED_RADPS 2.4f                   /* 归零和遥控动作共用速度，rad/s（原 0.3 rad/s 的多倍实调值） */
#define SUCTION_SINGLE_HOLD_MS 1000u                      /* 自动往返模式到位后停留时间，ms */
#define SUCTION_SINGLE_SETTLE_MS 200u                     /* 判定到位前的连续稳定窗口，ms */
#define SUCTION_SINGLE_TOL_RAD 0.03f                      /* 到位判定角度容差，rad */
#define SUCTION_SINGLE_TIMEOUT_MS 15000u                  /* 单次吸盘动作超时时间，ms */

/* 取块/回收目标位姿，三条电机各自一个值，rad，以电机已保存零点为基准。 */
#define SUCTION_PICK_MOTOR1_RAD 1.44726646f /* 1 号取块目标角，rad（原 1.36 rad 增加 5 度） */
#define SUCTION_PICK_MOTOR2_RAD 1.30453293f /* 2 号取块目标角，rad（原 1.13 rad 增加 10 度） */
#define SUCTION_TRANSFER_MOTOR3_RAD (-1.5f) /* 3 号与 1 号联动转移目标角，rad */
#define SUCTION_MOTOR3_STEP_RAD 1.5f        /* 3 号遥控按键（0x09/0x0A）每次加/减步进角，rad */

/* 达妙独立吸盘机构：FDCAN2，数组顺序固定为电机 1、2、3。 */
#define DM_MOTOR_NUM 3u                 /* 达妙电机总数量（1/2/3 号） */
#define DM_ID_1 1u                      /* 达妙 1 号 CAN ID */
#define DM_ID_2 2u                      /* 达妙 2 号 CAN ID */
#define DM_ID_3 3u                      /* 达妙 3 号 CAN ID */
#define DM_ANGLE_MAX_RAD 12.5f          /* 达妙反馈解码位置量程，rad（须与上位机设置一致） */
#define DM_OMEGA_MAX_RADPS 30.0f        /* 达妙反馈解码速度量程，rad/s */
#define DM_TORQUE_MAX_NM 10.0f          /* 达妙反馈解码力矩量程，N·m */
#define DM_CURRENT_MAX_A 20.0f          /* 达妙额定/解码电流上限，A */
#define DM_RX_TIMEOUT_MS 300u           /* 达妙单轴反馈断线超时，ms */
#define DM_ENABLE_TIMEOUT_MS 10000u     /* 每台开始使能后等待有效反馈的超时，ms */
#define SUCTION_PERIOD_MS 10u           /* 吸盘任务与位置速度命令下发周期，ms */
#define SUCTION_SWITCH_DEBOUNCE_MS 50u  /* 遥控档位切换消抖时间，ms */
#define SUCTION_BOOT_MOTOR 1u           /* 预留：上电自举电机数组下标（1 = 2 号） */
#define SUCTION_BOOT_WAIT_MS 3000u      /* 预留：上电稳定等待时间，ms */
#define SUCTION_BOOT_TIMEOUT_MS 10000u  /* 预留：使能确认后到位期限，ms；按最大行程/速度加余量实测 */
#define SUCTION_BOOT_TOLERANCE_RAD 0.1f /* 预留：自举到位判定容差，rad */
#define SUCTION_TASK_STACK_BYTES 2048u  /* 吸盘任务 FreeRTOS 栈大小，字节（栈余量 > 30% 实机可查 g_robot_stack_free_words[3]） */
/* 沿用源工程两组预留目标；伸出/收回的机械含义须悬空固定后确认。
 * 位置单位 rad，以电机已保存零点为基准；速度单位 rad/s。
 * 标定时用 MIT 零力矩读取反馈，确认无干涉后修改对应目标。 */
#define SUCTION_EXTEND_RAD {-3.4f, -4.0f, 0.0f}                     /* 预留：三轴伸出位姿组，rad */
#define SUCTION_RETRACT_RAD {-2.0f, -4.0f, 0.0f}                    /* 预留：三轴收回位姿组，rad */
#define SUCTION_SPEED_RADPS {1.57079633f, 1.04719755f, 1.04719755f} /* 预留：三轴动作速度组，rad/s */

/* ================= 2. 夹爪（ID5）与抬升（ID6）（FDCAN1，0x1FF） ================= */
#define GRIP_MOTOR_ID 5u                   /* CAN1 夹爪 C620 电机编号（底盘占用 1~4，报文 0x1FF 槽位 0） */
#define LIFT_MOTOR_ID 6u                   /* CAN1 抬升 C620 电机编号（报文 0x1FF 槽位 1） */
#define LIFT_HOME_DIRECTION GRIP_DIRECTION /* 抬升回零下降方向符号（与夹爪夹紧方向一致，取 -1） */
/* 双速度拆分：上电首次自动回零与按键 0x0D 复位下降分别独立可调 */
#define LIFT_BOOT_HOME_RPM 1100.0f        /* 上电首次自动回零下降转子转速，rpm（当前已按实车调至 1100） */
#define LIFT_BOOT_HOME_CURRENT 3500       /* 上电首次自动回零电流上限，C620 原始计数，避免顶底冲击 */
#define LIFT_RESET_DOWN_RPM 1100.0f       /* 按键 0x0D 复位下降转子转速，rpm（原 375 的 2.5 倍） */
#define LIFT_HOME_RPM LIFT_RESET_DOWN_RPM /* 兼容旧宏名，等价于 LIFT_RESET_DOWN_RPM */
#define LIFT_HOME_CURRENT 6000            /* 按键复位回零电流上限，C620 原始计数 */
#define LIFT_STOP_CURRENT_MIN 1200.0f     /* 止挡判定电流绝对下限，C620 原始计数，防断电/空载误判触底 */
#define LIFT_HOME_TIMEOUT_MS 30000u       /* 回零总超时，ms（慢速满行程约 15 s，留余量到 30 s） */
#define LIFT_WAIT_RX_MS 3000u             /* 上电等待抬升电机首次 CAN 反馈超时，ms */
#define LIFT_RX_TIMEOUT_MS 100u           /* 抬升电机运行中反馈断线超时，ms */
#define LIFT_START_IGNORE_MS 300u         /* 回零启动后屏蔽止挡判定的时间，ms（避开启动瞬间电流尖峰） */
#define LIFT_CONTACT_MS 150u              /* 连续受阻达到该时长即判定触底到位，ms */
#define LIFT_STILL_RPM 10                 /* 止挡检测转速阈值，|rpm| <= 该值视为静止 */
#define LIFT_STILL_COUNTS 16              /* 止挡检测窗口允许的最大编码器变化量，counts */
#define LIFT_STOP_CURRENT_RATIO 0.75f     /* 止挡电流门限系数：占当前回零理论堵转/上限电流的比例 */
#define LIFT_BALL_TURNS 5                 /* 按键 0x0B 夹球抬升输出轴目标圈数 */
#define LIFT_BALL_LOWER_ROTOR_TURNS 4     /* 夹球下降到下限时输出轴回转圈数（4 圈） */
#define LIFT_BLOCK_TURNS 2                /* 按键 0x0C 夹块抬升输出轴目标圈数 */
#define LIFT_COUNTS_PER_TURN 8192         /* M3508 转子每圈机械角度编码器计数 */
#define LIFT_GEAR_RATIO_NUM 3591          /* M3508 原装减速箱减速比分子（3591/187 ≈ 19.2032:1） */
#define LIFT_GEAR_RATIO_DEN 187           /* M3508 原装减速箱减速比分母 */
#define LIFT_POSITION_KP_RPM 300.0f       /* 抬升位置环比例增益：每转子圈/计数换算误差输出的目标 rpm */
#define LIFT_MOVE_RPM 2500.0f             /* 抬升位置动作转子转速上限，rpm（当前已按实车调至 2500） */
#define LIFT_POSITION_CURRENT 10000       /* 抬升位置保持/运动电流上限，C620 原始计数 */
#define LIFT_POSITION_TOL_COUNTS 128      /* 抬升位置到位判定容差，编码器计数 */
#define LIFT_POSITION_SETTLE_MS 200u      /* 抬升到位后判定稳定的保持时间，ms */
#define LIFT_JOG_RPM 1000.0f              /* 串口屏滑块点动目标转子转速，rpm */
#define LIFT_JOG_CURRENT 16000            /* 点动电流上限，C620 原始计数（不得超过 16384） */
#define LIFT_JOG_PID_KP 300.0f            /* 点动位置环比例增益，rpm */
#define LIFT_JOG_PID_KI 20.0f             /* 点动位置环积分增益，误差按秒累计 */
#define LIFT_JOG_PERCENT_UP 70u           /* 抬升滑块不低于该百分比（>=90）时向上点动 */
#define LIFT_JOG_PERCENT_DOWN 30u         /* 抬升滑块不高于该百分比（<=10）时向下点动 */

/* 夹爪实调参数：沿用队友当前源码，禁止用旧说明文档中的示例值覆盖。 */
#define GRIP_DIRECTION (-1)             /* 夹紧方向符号（-1）；张开自动取反方向 */
#define GRIP_CURRENT 7000               /* 夹紧及夹持电流上限，C620 原始计数（原 5000 提高 40%） */
#define GRIP_OPEN_CURRENT 2500          /* 张开电流上限，C620 原始计数 */
#define GRIP_OPEN_RPM 800.0f            /* 张开时电机转子目标转速，rpm */
#define GRIP_CLOSE_RPM 1500.0f          /* 夹紧时电机转子目标转速，rpm（原 1000 提高后的实调值） */
#define GRIP_PID_KP 60.0f               /* 夹爪/抬升速度环比例 Kp：输入 rad/s，输出电流计数 */
#define GRIP_PID_KI 1.0f                /* 夹爪/抬升速度环积分 Ki：按秒累计 */
#define GRIP_PID_KD 0.1f                /* 夹爪/抬升速度环微分 Kd：误差微分按秒计算 */
#define GRIP_CONTROL_PERIOD_MS 1u       /* 夹爪与抬升任务控制周期，ms */
#define GRIP_CONTROL_PERIOD_S 0.001f    /* 控制周期秒值，s（须与 GRIP_CONTROL_PERIOD_MS 严格对应） */
#define GRIP_START_IGNORE_MS 300u       /* 夹爪启动张开/闭合后暂不判定止挡的时间，ms */
#define GRIP_CONTACT_MS 150u            /* 夹爪连续受阻判定到位时间，ms */
#define GRIP_RX_TIMEOUT_MS 100u         /* 夹爪电机反馈断线超时，ms */
#define GRIP_WAIT_RX_MS 3000u           /* 上电等待夹爪电机首次反馈超时，ms */
#define GRIP_OPEN_TIMEOUT_MS 10000u     /* 夹爪张开动作总超时，ms */
#define GRIP_KEY_DEBOUNCE_MS 20u        /* 板载 PA15 高电平按键消抖时间（按下/松开均消抖），ms */
#define GRIP_STILL_COUNTS 16            /* 夹爪止挡检测窗口允许的编码器变化量，counts */
#define GRIP_STILL_RPM 10               /* 夹爪止挡检测转速阈值，rpm */
#define GRIP_CURRENT_RAMP_STEP 20       /* 每 1 ms 周期最大电流变化步长，原始计数（兼顾 50 ms 软停过零斜坡） */
#define GRIP_CURRENT_FILTER_ALPHA 0.15f /* 止挡判定电流一阶低通滤波系数（0~1，越小越平滑） */
#define GRIP_STOP_CURRENT_RATIO 0.75f   /* 止挡电流阈值占张开电流上限的比例 */
#define GRIP_INTEGRAL_LIMIT_RATIO 0.5f  /* 速度环积分项上限占输出上限的比例 */
#define GRIP_PI 3.14159265f             /* 圆周率常量，rpm * PI / 30 换算为 rad/s */
#define GRIP_TASK_STACK_BYTES 2048u     /* 夹爪/抬升任务 FreeRTOS 栈大小，字节（512 * 4） */

/* ================= 3. 底盘全向/麦轮四轮（FDCAN1，0x200，ID 1~4） ================= */
/* 轮序固定为 [LF, RF, RB, LB]；改机械尺寸或极性后须悬空低速复核。 */
#define CHASSIS_WHEEL_RADIUS_M 0.075f  /* 轮子半径，m（测量直径后除以 2） */
#define CHASSIS_RADIUS_M 0.15f         /* 车体中心到轮组距离，m（须按实车测量） */
#define CHASSIS_THETA_DEG 45.0f        /* X 型轮组安装夹角，度（用于 lx = R*sin(theta), ly = R*cos(theta)） */
#define CHASSIS_MID_SPEED_GAIN 1.8f    /* 平移速度增益：100% 摇杆对应的基准平移线速度，m/s */
#define CHASSIS_MID_ROTATION_GAIN 4.5f /* 旋转速度增益：100% 摇杆对应的基准角速度，rad/s */
#define CHASSIS_ROTATION_GAIN 2.0f     /* 旋转分量补偿系数，无量纲 */
#define CHASSIS_RAMP_XY_INC 0.6f       /* 平移轴 Vx/Vy 加速斜坡步长，百分比/2ms 周期（越大起步越猛） */
#define CHASSIS_RAMP_XY_DEC 2.3f       /* 平移轴 Vx/Vy 减速斜坡步长，百分比/2ms 周期（越大刹车越快） */
#define CHASSIS_RAMP_W_INC 1.5f        /* 旋转轴 Vw 加速斜坡步长，百分比/2ms 周期（平滑原地旋转起步） */
#define CHASSIS_RAMP_W_DEC 4.0f        /* 旋转轴 Vw 减速斜坡步长，百分比/2ms 周期（松杆快速刹停） */

/* 四轮电机 CAN ID 映射，数组顺序固定 [LF, RF, RB, LB] */
#define CHASSIS_MOTOR_ID_LF 3u /* 左前轮（LF）C620 CAN ID */
#define CHASSIS_MOTOR_ID_RF 2u /* 右前轮（RF）C620 CAN ID */
#define CHASSIS_MOTOR_ID_RB 1u /* 右后轮（RB）C620 CAN ID */
#define CHASSIS_MOTOR_ID_LB 4u /* 左后轮（LB）C620 CAN ID */
/* 四轮安装转向修正：上电实测方向，正负按同一约定取号 */
#define CHASSIS_DIR_LF (+1.0f) /* 左前轮正转方向符号 */
#define CHASSIS_DIR_RF (-1.0f) /* 右前轮正转方向符号 */
#define CHASSIS_DIR_RB (+1.0f) /* 右后轮正转方向符号 */
#define CHASSIS_DIR_LB (-1.0f) /* 左后轮正转方向符号 */

/* 轮速比例保留既有固定快档数值，调速由串口屏车速滑块（speed_scale）统一缩放。 */
#define CHASSIS_WHEEL_SPEED_SCALE 12.0f    /* 轮速倍率，无量纲（对应 3508 减速比与实调手感） */
#define CHASSIS_REMOTE_TIMEOUT_MS 250u     /* 遥控在线超时，ms（放宽至 250 ms，抗 E34 偶发 2~3 帧丢包不急顿） */
#define CHASSIS_COMMAND_TIMEOUT_MS 40u     /* 预留：底盘指令断更保护阈值，ms（容忍任务调度抖动） */
#define CHASSIS_FEEDBACK_TIMEOUT_MS 100u   /* 单轮电调 CAN 反馈超时，ms（超时轮清零电流） */
#define CHASSIS_REQUIRE_ALL_FEEDBACK 0u    /* 0 = 单轮掉线仅清零该轮，其余轮继续控；1 = 任一轮掉线即全车四轮清零 */
#define CHASSIS_CONTROL_PERIOD_MS 2u       /* 底盘控制任务周期，ms（PID 按 2 ms 离散周期整定，勿随意改） */
#define CHASSIS_CURRENT_LIMIT 16384.0f     /* 单轮电流输出上限，C620 协议原始计数（满量程 ±16384） */
#define CHASSIS_PID_KP 8.0f                /* 底盘 LF/RF/LB 速度环 Kp：输入转子 rpm，输出电流计数 */
#define CHASSIS_PID_KI 0.20f               /* 底盘四轮速度环 Ki：每 2 ms 累计一次，改周期须重整定 */
#define CHASSIS_PID_KD 0.0f                /* 底盘四轮速度环 Kd（当前关闭） */
#define CHASSIS_RB_PID_KP 4.0f             /* 右后轮（RB）单独沿用的实调 Kp（略低于其余三轮） */
#define CHASSIS_PID_INTEGRAL_LIMIT 3000.0f /* 速度环积分限幅，C620 原始电流计数 */
#define CHASSIS_PID_SEPARATE_RPM 100.0f    /* 积分分离阈值，rpm（转速误差超过该值时清零/停止积分） */

/* ================= 4. 遥控协议、IMU 与 RTOS 任务配置 ================= */
#define REMOTE_RX_DMA_BUF_SIZE 128u     /* USART10 Circular DMA 环形接收缓冲字节数（位于 AXI SRAM） */
#define REMOTE_RX_RECOVER_MS 300u       /* 遥控串口无字节或有字节无合法帧超过该时长触发停滞自恢复，ms */
#define REMOTE_RX_ABORT_TIMEOUT_MS 200u /* 异步 AbortReceive 超时强制同步恢复保护，ms，防 EMI 卡死 */
#define ROBOT_OFFLINE_PUMP_OFF_MS 2500u /* 遥控连续离线超 2.5 s 自动关气泵（短丢包保持防掉件、长失联脱困），ms */
#define REMOTE_DEADZONE_PCT 3.0f        /* 摇杆中位死区百分比（±3% 内归零，死区外连续线性重映射至 0~100%） */
#define REMOTE_ESTOP_BUTTON 0x0Eu       /* 急停按键键值（串口屏发 AE AA B0 0E ...，车端永久锁存急停） */
#define REMOTE_ACTION_QUEUE_CAP 8u      /* 遥控按键事件环形队列容量（防快速连按吞键） */
/* 自制遥控解析值为 -100~100，中位 0；左杆上下 Left_Y -> x 前后；左杆左右 Left_X -> y 横移；右杆左右 Right_X -> 旋转。
 * 正方向要求 x 向前、y 向左、俯视逆时针旋转。
 * 2026-11-28 实车低速观察：横移与旋转反、前后正确 -> 仅取反横移符号并匹配右杆极性。 */
#define REMOTE_CHASSIS_SPEED_DEFAULT 50u /* 上电未收到有效车速滑块时的默认底盘速度百分比（50%，100% 为原全速） */
#define REMOTE_LIFT_JOG_MID 50u          /* 串口屏未设置抬升滑块时的默认中位百分比（原地锁位不动） */
#define REMOTE_SIGN_FORWARD (1.0f)       /* 前后轴（Left_Y）遥控方向极性（+1.0 正向，-1.0 反向） */
#define REMOTE_SIGN_LATERAL (-1.0f)      /* 横移轴（Left_X）遥控方向极性（实车已取反为 -1.0） */
#define REMOTE_SIGN_ROTATION (1.0f)      /* 旋转轴（Right_X）遥控方向极性（实车已定为 +1.0） */

#define CHASSIS_YAW_SIGN (1.0f)      /* IMU 累计航向角方向符号，沿用实车值（若锁头越转越偏可取反） */
#define CHASSIS_YAW_GYRO_SIGN (1.0f) /* IMU Z 轴角速度阻尼方向符号（须与 yaw_deg 变化率同号） */
#define CHASSIS_YAW_TIMEOUT_MS 300u  /* IMU 有效航向数据超时阈值，ms（超时平滑退出锁头，退化纯车体系） */
/* 坐标系与直行锁头解耦（方案 A）：
 * - CHASSIS_FIELD_ORIENTED_ENABLE = 0（推荐）：纯车体系（前推永远 = 车头方向），操作手不会转向迷路；
 * - CHASSIS_FIELD_ORIENTED_ENABLE = 1：场地系（无头模式，按上电基准方向平移）。
 * - CHASSIS_HEADING_ENABLE = 1：开启柔顺直行锁头（直行/横移且旋转停稳后锁住车头防跑偏）；
 * - CHASSIS_HEADING_ENABLE = 0：彻底关闭锁头且 Imu_Task 低功耗休眠。 */
#define CHASSIS_HEADING_ENABLE 1u          /* 底盘直行锁头总开关：1 = 开启（方案 A），0 = 关闭 */
#define CHASSIS_FIELD_ORIENTED_ENABLE 0u   /* 平移坐标系开关：0 = 车体系（前推=车头，推荐），1 = 场地系（无头模式） */
#define CHASSIS_YAW_KP 2.8f                /* 锁头角度比例 Kp（输入 rad，输出 rad/s；由原 4.0 调柔防发硬） */
#define CHASSIS_YAW_KD_GYRO 0.12f          /* 锁头 Z 轴角速度阻尼 Kd（输入 rad/s，抑制过冲与摆头，0=关闭） */
#define CHASSIS_YAW_DEADBAND_DEG 0.5f      /* 锁头连续软死区角度，度（死区内平滑归零，过界无阶跃咯噔感） */
#define CHASSIS_YAW_MAX_VW 3.5f            /* 锁头最大修正角速度上限，rad/s（防突发大角误差猛甩车头） */
#define CHASSIS_YAW_VW_SLEW_PER_STEP 0.12f /* 锁头角速度每 2 ms 周期最大变化量，rad/s（平滑切入/切出） */
#define CHASSIS_YAW_LOCK_DELAY_MS 150u     /* 松开旋转杆后等待车身惯性刹停的最短延时，ms（防松杆回弹） */
#define CHASSIS_YAW_LOCK_MAX_WAIT_MS 400u  /* 松杆等待角速度停稳的最长等待时间，ms（超时兜底重新锁角） */
#define CHASSIS_YAW_STILL_DPS 8.0f         /* 判定车身旋转停稳的 Z 轴角速度阈值，deg/s */
#define IMU_TASK_PERIOD_MS 15u             /* 独立低优 IMU 任务轮询周期，ms（≈66 Hz，不阻塞底盘且锁头顺滑） */

#define ROBOT_CMD_PERIOD_MS 5u           /* 全局仲裁任务（RobotCmd_Task）执行周期，ms */
#define ROBOT_CMD_TASK_STACK_BYTES 1536u /* RobotCmd_Task FreeRTOS 栈大小，字节 */
#define CHASSIS_TASK_STACK_BYTES 2048u   /* Chassis_Task FreeRTOS 栈大小，字节 */
#define IMU_TASK_STACK_BYTES 1536u       /* Imu_Task FreeRTOS 栈大小，字节 */
#define ROBOT_WDT_TASK_TIMEOUT_MS 250u   /* 软看门狗判定关键任务卡死的签到超时，ms（任一任务超期即停喂 IWDG1） */
#define ROBOT_WDT_FEED_PERIOD_MS 100u    /* 硬件 IWDG1 喂狗节拍周期，ms（IWDG1 硬件溢出约 512 ms） */
#define ROBOT_WDT_BOOT_GRACE_MS 500u     /* 上电启动宽限期，ms（期间允许各任务就绪前正常喂狗） */

/* ========================= ODrive 舵轮轮向单轮测试配置 =========================
 * 1 = 启用 ODrive 单轮左摇杆测试（Chassis_Task 临时接管为 ODrive 控制，不发原 3508 底盘 0x200）；
 * 0 = 关闭测试，完全恢复原四麦轮 3508 底盘控制。 */
#define ODRIVE_TEST_ENABLE 0u           /* ODrive 单轮测试总开关：1 启用，0 恢复原车底盘 */
#define ODRIVE_CAN_BUS BSP_CAN_BUS_1    /* ODrive 所挂 CAN 总线：FDCAN1（1 Mbps，与 C620 零冲突） */
#define ODRIVE_NODE_ID 1u               /* ODrive CAN 节点号（与 odrivetool 的 can_node_id 一致，占用 0x020~0x03F） */
#define ODRIVE_RUN_STATE 5u             /* 目标运行状态：5=无感速度模式(SENSORLESS)，装好编码器后改 8(CLOSED_LOOP) */
#define ODRIVE_MIN_VEL_TURNS 5.0f       /* 无感模式最低运行转速，turns/s（低于该值无感易失步） */
#define ODRIVE_MAX_VEL_TURNS 12.0f      /* 单轮测试最大目标转速，turns/s（保守限速，实测稳定后再调高） */
#define ODRIVE_STICK_DEADBAND_PCT 10.0f /* 左摇杆启停门限，%（前推超 10% 启动，回中自动切 IDLE 停机） */
#define ODRIVE_HB_TIMEOUT_MS 500u       /* ODrive 心跳（100 ms 周期）离线判定超时，ms */

#endif /* ROBOT_CONFIG_H */
