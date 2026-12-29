#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 吸盘标定开关：当前关闭；仅作用于吸盘任务，不改变底盘或夹爪任务。 */
#define SUCTION_CALIBRATION_MODE     0u
#define SUCTION_CAL_MOTOR_INDEX      0u /* 数组下标 0 = CAN_ID 1，本次单独调试电机 1 */
/* 下列是沿用值，开启零力矩前必须与当前电机上位机 PMAX/VMAX/TMAX 核对。 */
#define SUCTION_CAL_PMAX_RAD         12.5f
#define SUCTION_CAL_VMAX_RADPS       30.0f
#define SUCTION_CAL_TMAX_NM          10.0f
/* 上电由所选单电机执行一次自动往返，其他达妙电机失能。 */
#define SUCTION_SINGLE_AUTO_MODE     0u
/* 独立于标定且优先执行：1 = 上电执行电机 1、2 取块/回收一次，电机 3 失能。
 * 等待、速度、到位、停留及超时沿用下方 SUCTION_SINGLE_* 参数。 */
#define SUCTION_PAIR_AUTO_MODE       0u
#define SUCTION_SINGLE_WAIT_MS       3000u /* 从任务首次运行开始等待，ms */
#define SUCTION_MOTOR2_BOOT_WAIT_MS  6000u /* 遥控模式 2 号从任务首次运行起等待，ms */
#define SUCTION_SINGLE_TARGET_RAD    SUCTION_PICK_MOTOR1_RAD /* 当前选中电机 1 的实测目标，rad */
#define SUCTION_SINGLE_HOME_RAD      0.0f /* 已保存机械零位，rad */
#define SUCTION_SINGLE_SPEED_RADPS   2.4f /* 原 0.3 rad/s 的两倍；归零和遥控动作共用 */
#define SUCTION_SINGLE_HOLD_MS       1000u /* 到位后停留时间，ms */
#define SUCTION_SINGLE_SETTLE_MS     200u /* 判定到位前的稳定窗口，ms */
#define SUCTION_SINGLE_TOL_RAD       0.03f /* 到位判定容差，rad */
#define SUCTION_SINGLE_TIMEOUT_MS    15000u /* 单次动作超时，ms */

/* 取块/回收目标位姿，三条电机各自一个值，rad，以电机已保存零点为基准。 */
#define SUCTION_PICK_MOTOR1_RAD      1.44726646f /* 原 1.36 rad 增加 5 度 */
#define SUCTION_PICK_MOTOR2_RAD      1.30453293f /* 原 1.13 rad 增加 10 度 */
#define SUCTION_TRANSFER_MOTOR3_RAD  (-1.5f) /* 电机 3 与电机 1 联动转移角，rad */
#define SUCTION_MOTOR3_STEP_RAD      1.5f /* 电机 3 每次加/减 1.5 rad */

/* 达妙独立吸盘机构：CAN2，数组顺序固定为电机 1、2、3。 */
#define DM_MOTOR_NUM                 3u
#define DM_ID_1                      1u
#define DM_ID_2                      2u
#define DM_ID_3                      3u
#define DM_ANGLE_MAX_RAD             12.5f /* 与已调好的电机协议量程一致，rad */
#define DM_OMEGA_MAX_RADPS           30.0f /* rad/s */
#define DM_TORQUE_MAX_NM             10.0f /* N·m */
#define DM_CURRENT_MAX_A             20.0f /* A */
#define DM_RX_TIMEOUT_MS             300u /* 电机反馈超时，ms */
#define DM_ENABLE_TIMEOUT_MS         10000u /* 每台开始使能后等待反馈，ms */
#define SUCTION_PERIOD_MS            10u /* 位置速度命令周期，ms */
#define SUCTION_SWITCH_DEBOUNCE_MS   50u   /* 遥控档位切换消抖，ms */
#define SUCTION_BOOT_MOTOR           1u    /* 上电自举电机下标：2 号 */
#define SUCTION_BOOT_WAIT_MS         3000u /* 上电稳定等待时间，ms */
#define SUCTION_BOOT_TIMEOUT_MS      10000u /* 使能确认后到位期限，ms；按最大行程/速度加余量实测 */
#define SUCTION_BOOT_TOLERANCE_RAD   0.1f  /* 自举到位判定容差，rad */
#define SUCTION_TASK_STACK_BYTES     2048u /* 栈余量大于 30% 待实测 */
/* 沿用源工程两组目标；伸出/收回的机械含义须悬空固定后确认。
 * 位置单位 rad，以电机已保存零点为基准；速度单位 rad/s。
 * 标定时用 MIT 零力矩读取反馈，确认无干涉后修改对应目标。 */
#define SUCTION_EXTEND_RAD           {-3.4f, -4.0f, 0.0f}
#define SUCTION_RETRACT_RAD          {-2.0f, -4.0f, 0.0f}
#define SUCTION_SPEED_RADPS          {1.57079633f, 1.04719755f, 1.04719755f}

#define GRIP_MOTOR_ID               5u        /* CAN1 夹爪 C620 编号；底盘占用 1～4 */
#define LIFT_MOTOR_ID               6u        /* CAN1 抬升 C620 编号，报文 0x1FF */
#define LIFT_HOME_DIRECTION         GRIP_DIRECTION /* 回零方向与夹紧方向一致 */
#define LIFT_HOME_RPM               937.5f     /* 回零/复位下降转子转速，rpm；2026-12-15 由 375 调至 2.5 倍 */
#define LIFT_HOME_CURRENT           6000      /* 回零电流上限，C620 原始计数 */
#define LIFT_HOME_TIMEOUT_MS        30000u    /* 回零总超时，ms；转速降到 1/4 后满行程约 15 s，留余量到 30 s */
#define LIFT_WAIT_RX_MS             3000u     /* 上电等待首次反馈，ms */
#define LIFT_RX_TIMEOUT_MS          100u      /* 反馈断线超时，ms */
#define LIFT_START_IGNORE_MS        300u      /* 启动后暂不判定止挡，ms */
#define LIFT_CONTACT_MS             150u      /* 连续受阻判定时间，ms */
#define LIFT_STILL_RPM              10        /* 止挡检测转速阈值，rpm */
#define LIFT_STILL_COUNTS           16        /* 止挡检测窗口允许的编码器变化量 */
#define LIFT_STOP_CURRENT_RATIO     0.75f     /* 止挡电流阈值占回零电流上限的比例 */
#define LIFT_BALL_TURNS             5         /* 夹球抬升输出轴圈数 */
#define LIFT_BALL_LOWER_ROTOR_TURNS 4        /* 夹球下降到下限时输出轴回转圈数 4 圈 */
#define LIFT_BLOCK_TURNS            2         /* 夹块抬升输出轴圈数 */
#define LIFT_COUNTS_PER_TURN        8192      /* 电机转子每圈编码器计数 */
#define LIFT_GEAR_RATIO_NUM         3591      /* 与 3508 减速箱齿数比对应 */
#define LIFT_GEAR_RATIO_DEN         187      /* 3591/187 = 19.2032:1 */
#define LIFT_POSITION_KP_RPM        300.0f   /* 位置环比例：每计数误差输出的 rpm */
#define LIFT_MOVE_RPM               1500.0f  /* 抬升位置动作转速上限，rpm；2026-12-15 由 3000 降至一半 */
#define LIFT_POSITION_CURRENT       10000    /* 位置环电流上限，C620 原始计数 */
#define LIFT_POSITION_TOL_COUNTS    128      /* 位置到位判定容差，编码器计数 */
#define LIFT_POSITION_SETTLE_MS     200u     /* 到位后保持判定的稳定时间，ms */
#define LIFT_JOG_RPM                1000.0f   /* 滑块点动目标转速，rpm；约 7.8 转/分 */
#define LIFT_JOG_CURRENT            16000    /* 点动电流上限，C620 原始计数；不得超过 16384 */
#define LIFT_JOG_PID_KP             300.0f   /* 点动位置环比例：每计数误差输出的 rpm */
#define LIFT_JOG_PID_KI             20.0f    /* 点动位置环积分：误差按秒累计 */
#define LIFT_JOG_PERCENT_UP         90u      /* 滑块不低于该百分比时向上点动 */
#define LIFT_JOG_PERCENT_DOWN       10u      /* 滑块不高于该百分比时向下点动 */

/* 夹爪实调参数：沿用队友当前源码，禁止用旧说明文档中的示例值覆盖。 */
#define GRIP_DIRECTION              (-1)       /* 夹紧方向，张开使用反向 */
#define GRIP_CURRENT                7000       /* 夹紧及夹持电流上限，原 5000 提高 40% */
#define GRIP_OPEN_CURRENT           2500       /* 张开电流上限，C620 原始计数 */
#define GRIP_OPEN_RPM               800.0f     /* 张开时电机转子转速，rpm */
#define GRIP_CLOSE_RPM              1500.0f    /* 夹紧转子转速，原 1000 rpm 再提高 25% */
#define GRIP_PID_KP                 60.0f      /* 输入 rad/s，输出电流计数 */
#define GRIP_PID_KI                 1.0f       /* 积分按秒累计 */
#define GRIP_PID_KD                 0.1f       /* 误差微分按秒计算 */
#define GRIP_CONTROL_PERIOD_MS      1u        /* 控制周期，ms */
#define GRIP_CONTROL_PERIOD_S       0.001f    /* 与控制周期严格对应，s */
#define GRIP_START_IGNORE_MS        300u      /* 张开启动后暂不判定止挡，ms */
#define GRIP_CONTACT_MS             150u      /* 连续受阻判定时间，ms */
#define GRIP_RX_TIMEOUT_MS          100u      /* 反馈断线超时，ms */
#define GRIP_WAIT_RX_MS             3000u     /* 上电等待首次反馈，ms */
#define GRIP_OPEN_TIMEOUT_MS        10000u    /* 张开动作超时，ms */
#define GRIP_KEY_DEBOUNCE_MS        20u       /* PA15 高电平按键，按下与松开均消抖，ms */
#define GRIP_STILL_COUNTS           16        /* 止挡检测窗口允许的编码器变化量 */
#define GRIP_STILL_RPM              10        /* 止挡检测转速阈值，rpm */
#define GRIP_CURRENT_RAMP_STEP      20        /* 每周期最大电流变化，原始计数 */
#define GRIP_CURRENT_FILTER_ALPHA   0.15f     /* 止挡电流一阶滤波系数 */
#define GRIP_STOP_CURRENT_RATIO     0.75f     /* 止挡电流阈值占张开上限的比例 */
#define GRIP_INTEGRAL_LIMIT_RATIO   0.5f      /* 积分项上限占输出上限的比例 */
#define GRIP_PI                     3.14159265f /* 圆周率，rpm 乘 PI 再除 30 得 rad/s */
#define GRIP_TASK_STACK_BYTES       (512u * 4u) /* 栈水位须实机验证 */

/* 底盘合并参数：轮序 [LF, RF, RB, LB]；来源参数须悬空低速复核。 */
#define CHASSIS_WHEEL_RADIUS_M       0.075f /* 轮子半径，m；测量直径后除以 2 */
#define CHASSIS_RADIUS_M             0.15f  /* 中心到轮组距离，m；须按实车测量 */
#define CHASSIS_MID_SPEED_GAIN       1.8f   /* 来源平移增益，输入百分数换算为 m/s */
#define CHASSIS_MID_ROTATION_GAIN    4.5f   /* 来源旋转增益，输入百分数换算为 rad/s */
#define CHASSIS_ROTATION_GAIN        2.0f   /* 来源旋转补偿系数，无量纲；待实测 */
/* 四轮电机 ID 顺序 [LF, RF, RB, LB] */
#define CHASSIS_MOTOR_ID_LF          3u /* 左前 */
#define CHASSIS_MOTOR_ID_RF          2u /* 右前 */
#define CHASSIS_MOTOR_ID_RB          1u /* 右后 */
#define CHASSIS_MOTOR_ID_LB          4u /* 左后 */
/* 四轮转向修正：上电实测方向，正负按同一约定取号 */
#define CHASSIS_DIR_LF               (+1.0f)
#define CHASSIS_DIR_RF               (-1.0f)
#define CHASSIS_DIR_RB               (+1.0f)
#define CHASSIS_DIR_LB               (-1.0f)
/* 轮速比例保留既有固定快档数值，不再通过遥控通道切档。 */
#define CHASSIS_WHEEL_SPEED_SCALE 12.0f /* 轮速倍率，无量纲，待悬空低速复核 */
#define CHASSIS_REMOTE_TIMEOUT_MS   250u /* 放宽至 250 ms，抗 E34 偶发 2~3 帧重发不急顿 */
#define CHASSIS_COMMAND_TIMEOUT_MS  40u  /* 速度队列断更即零电流（40 ms 容忍调度抖动） */
#define CHASSIS_FEEDBACK_TIMEOUT_MS 100u /* 任一轮无反馈即四轮零电流 */
#define CHASSIS_REQUIRE_ALL_FEEDBACK 0u /* 缺一台反馈也继续输出，1 则要求四轮齐全 */
#define CHASSIS_CONTROL_PERIOD_MS   2u  /* 保留来源控制周期，PID 按离散周期调参 */
#define CHASSIS_CURRENT_LIMIT        16384.0f /* 与来源一致，C620 协议电流计数上限 */
#define CHASSIS_PID_KP               8.0f  /* 来源参数，输入转子 rpm，输出电流计数 */
#define CHASSIS_PID_KI               0.20f /* 每次计算累计，改变周期需重新整定 */
#define CHASSIS_PID_KD               0.0f
#define CHASSIS_RB_PID_KP            4.0f  /* 沿用来源 RB 单轮参数，待实测 */
#define CHASSIS_PID_INTEGRAL_LIMIT   3000.0f /* 与来源一致，电流计数 */
#define CHASSIS_PID_SEPARATE_RPM     100.0f  /* 误差超过门限时清积分 */

/* 自制遥控解析值为 -100～100，中位 0；保留接收库 10% 死区，不再叠加死区。
 * 左杆上下 Left_Y → x 前后；左杆左右 Left_X → y 横移；右杆左右 Right_X → 旋转。
 * 正方向要求 x 向前、y 向左、俯视逆时针旋转。
 * 2026-11-28 实车低速观察：左杆右推车向左（横移反）、右杆右推车反向转（旋转反），
 * 前后方向正确 → 仅取反横移与旋转；发射端右杆 X 轴的极性由这两个符号吸收。 */
#define REMOTE_CHASSIS_SPEED_DEFAULT 50u      /* 新车速滑块未设置或越界时使用 50%，100% 为原速度 */
#define REMOTE_LIFT_JOG_MID          50u      /* 屏未设置滑块时的默认百分比，按中位处理 */
#define REMOTE_SIGN_FORWARD          (1.0f)
#define REMOTE_SIGN_LATERAL          (-1.0f)
#define REMOTE_SIGN_ROTATION         (1.0f)
#define CHASSIS_YAW_SIGN             (1.0f) /* 累计航向方向，沿用既有值 */
#define CHASSIS_YAW_TIMEOUT_MS       300u /* 有效航向超时后停止锁头，ms；按实际频率复核 */
/* 陀螺仪是否参与底盘控制：0 = 只读数据不接控制（锁头与航向变换都不参与，current_yaw 停在
 *     Chassis_Init 的 180°，摇杆映射与上电瞬间一致；485 轮询照跑，real_yaw_1 可 Watch）。
 * 1 = 世界系摇杆 + 航向 PID 锁头（原始行为）。硬件修好后改回 1。 */
#define CHASSIS_HEADING_ENABLE       0u
#endif
