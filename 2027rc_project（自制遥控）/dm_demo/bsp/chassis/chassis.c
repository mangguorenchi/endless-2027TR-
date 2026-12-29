#include "chassis.h"
#include "config.h"



// 静态函数
static void Chassis_Contrary_Calculte(Chassis_Data *chassis_data);
static void Chassis_Pid_Init(void);
static float Angle_To_Rad(float angle);
static float Speed_Transform(float speed);

DJI_C620_HandleTypeDef wheelLF;
DJI_C620_HandleTypeDef wheelLB;
DJI_C620_HandleTypeDef wheelRF;
DJI_C620_HandleTypeDef wheelRB;
// pid结构体
PID_T pid_w = {0};


float a = 0.001f;

/**
 *  @brief 底盘初始化
 *  @param 轮半径
 *  @retval 无
 */
void Chassis_Init(Chassis_Data *chassis, float wheel_radius, float chassis_radius)
{
    chassis->wheel_radius = wheel_radius;     // 轮半径  单位：m
    chassis->chassis_radius = chassis_radius; // 底盘半径  单位：m

    /**  下面这两句是迫不得已  **/
    chassis->target_yaw = 180.0f; //
    chassis->current_yaw = 180.0f;

    Chassis_Pid_Init();
}

/**
 *  @brief 底盘控制
 *  @param 底盘结构体
 *  @param 速度枚举
 *  @param 全场坐标
 *  @param 目标点结构体
 *  @param 是否使用pid
 *  @param 是否自动
 *  @retval 无
 */
void Chassis_Control(Chassis_Data *chassis_data, Chassis_Mode_e chassis_mode,
                     uint8_t pid_flag)
{
    float speed_k = 0.0f;
    float w_k = 0.0f;

    chassis_data->chassis_mode = chassis_mode;

    switch (chassis_data->chassis_mode)
    {
    case stop:
        speed_k = 0.0f;
        w_k = 0.0f;
        break;
    case fine_adjustment:
        speed_k = 0.1f;
        w_k = 0.785f;
        break;
    case low_speed:
        speed_k = 0.3f;
        chassis_data->increase_speed_temp = 2.0f; // 加速度
        chassis_data->reduce_speed_temp = 2.0f;
        w_k = 1.5708f;
        break;
    case mid_speed:
        speed_k = CHASSIS_MID_SPEED_GAIN;
        chassis_data->increase_speed_temp = 0.6f; // 加速度（原 0.3：满舵要 1s，现在约 0.5s）
        chassis_data->reduce_speed_temp = 2.3f;
        w_k = CHASSIS_MID_ROTATION_GAIN;
        break;
    default:
        break;
    }

    chassis_data->target_world_velocity.Vx = chassis_data->planning_velocity.Vx * speed_k * 0.01f;
    chassis_data->target_world_velocity.Vy = chassis_data->planning_velocity.Vy * speed_k * 0.01f;


    // 是否开启pid  这里一定要注意一下旋转方向的问题
    if (pid_flag)
    {
        // 计算yaw角误差(这里面的target_yaw 以及 current_yaw 都是角度制  注意！！！)
        chassis_data->err_yaw = (chassis_data->target_yaw - chassis_data->current_yaw) * ANGLE_PI; // 将误差转化为弧度制
        // yaw角误差归一化
        chassis_data->err_yaw = Limit_Max_Min(chassis_data->err_yaw);

        chassis_data->target_world_velocity.Vw = pid_calc_by_error(&pid_w, chassis_data->err_yaw);
    }
    else
    {
        chassis_data->target_world_velocity.Vw = chassis_data->planning_velocity.Vw * w_k * 0.01f;
    }

    // 坐标系转换
    // 注意：本工程 hold 的航向（current_yaw / MINS500_data.real_yaw_1）是"顺时针为正"，
    //       而世界系->车体系的旋转矩阵要求"逆时针为正"，故这里传 -current_yaw。
    //       （不取反的话车身每转 θ，摇杆方向会偏 2θ：朝南北看似正常、朝东西正好相反。）
    Coordinate_Transform_World_To_Robot(&chassis_data->target_world_velocity, &chassis_data->target_robot_velocity, -chassis_data->current_yaw);
    // 逆解算轮速
    Chassis_Contrary_Calculte(chassis_data);
}

void Chassis_Control_Auto(Chassis_Data *chassis_data)
{

    // 坐标系转换（同上：航向取反，保证摇杆/路径的世界系方向与车身朝向无关）
    Coordinate_Transform_World_To_Robot(&chassis_data->target_world_velocity, &chassis_data->target_robot_velocity, -chassis_data->current_yaw);
    // 逆解算轮速
    Chassis_Contrary_Calculte(chassis_data);
}

/**
 *  @brief 底盘pid初始化
 *  @param 无
 *  @retval 无
 */
static void Chassis_Pid_Init(void)
{
    // pid参数初始化
    // 换用 HI14（CAN）陀螺仪后重调（依据 2026-09-25 实测阶跃日志）：
    //   - kd=4.0 会自激"快速左右摆动"（航向 100Hz 更新 vs 本环 500Hz，误差差分每 10ms 打尖峰）→ 保持 0；
    //   - kp=4.0：实测量得对象增益 ≈10.4 °/s 每单位 Vw，40° 阶跃约 1.5s 收到 ±6°、无过冲；
    //   - ki=0.002：纯 P 有 ±2° 静差，加很小的积分在到位后慢慢补掉
    //     （积分分离门限 0.2rad≈11.5°，打阶跃时积分被清零，不会卷绕）。
    pid_param_init(&pid_w,
                   PID_Position,
                   6.0f,          // 最大输出 角速度
                   1,             // 积分限制
                   0.2,           // 积分分离（rad≈11.5°）
                   0.003491f, // 死区（0.2度）
                   10.0f,         // 最大误差
                   4.0f,          // kp   （原 3.0；实测 4.0 收敛干净）
                   0.002f,        // ki   （原 0；用于消 ±2° 静差）
                   0.0f);         // kd   （原 4.0；会自激，保持 0）
}

/**
 *  @brief 全向轮（麦克纳姆轮）底盘逆解算
 *  @param 底盘结构体
 *  @retval 无
 */
static void Chassis_Contrary_Calculte(Chassis_Data *chassis_data)
{
    // 底盘几何参数：全向在底盘坐标系中的半轮距
    // 沿用原舵轮底盘的底盘半径与THETA角换算轮距  前x左y
    float lx = chassis_data->chassis_radius * sinf(Angle_To_Rad(THETA)); // 纵向半轮距 x
    float ly = chassis_data->chassis_radius * cosf(Angle_To_Rad(THETA)); // 横向半轮距 y
    float Vx = chassis_data->target_robot_velocity.Vx;
    float Vy = chassis_data->target_robot_velocity.Vy;
    float Vw = chassis_data->target_robot_velocity.Vw;

    /* X 型麦轮：轮序 [LF, RF, RB, LB]，x 向前、y 向左、逆时针为正。
     * 先求各轮向前滚动为正的轮速，再由 CHASSIS_DIR_* 映射实际电机方向。
     * 横移由对角轮同向实现；旋转由左右侧反向实现，不能按前后轴分配。 */
    chassis_data->wheel_cal_Speed[0] = Vx - Vy - CHASSIS_ROTATION_GAIN * Vw * (lx + ly); // LF
    chassis_data->wheel_cal_Speed[1] = Vx + Vy + CHASSIS_ROTATION_GAIN * Vw * (lx + ly); // RF
    chassis_data->wheel_cal_Speed[2] = Vx - Vy + CHASSIS_ROTATION_GAIN * Vw * (lx + ly); // RB
    chassis_data->wheel_cal_Speed[3] = Vx + Vy - CHASSIS_ROTATION_GAIN * Vw * (lx + ly); // LB

    // 刹车/雷达错误时急停
    if (chassis_data->stop_flag == 1 || chassis_data->ladar_err_flag == 1)
    {
        chassis_data->wheel_cal_Speed[0] = 0.0f;
        chassis_data->wheel_cal_Speed[1] = 0.0f;
        chassis_data->wheel_cal_Speed[2] = 0.0f;
        chassis_data->wheel_cal_Speed[3] = 0.0f;
    }

    // 底盘无舵向电机，舵向角固定为0
    for (int i = 0; i < 4; i++)
    {
        chassis_data->steer_cal_angle[i] = 0.0f;
        chassis_data->steer_angle[i] = 0.0f;
    }

    // 给电机赋值
    for (int i = 0; i < 4; i++)
    {
        chassis_data->wheel_speed[i] = Speed_Transform(chassis_data->wheel_cal_Speed[i] / chassis_data->wheel_radius); // m/s -> rad/s -> rpm
    }
}

static float Chassis_RampAxis(float cur, float last, float inc_step, float dec_step)
{
    if (cur * last >= 0.0f && fabsf(cur) >= fabsf(last))
    {
        /* 同向加速 */
        if (cur >= 0.0f)
        {
            last += inc_step;
            if (last > cur) { last = cur; }
        }
        else
        {
            last -= inc_step;
            if (last < cur) { last = cur; }
        }
    }
    else
    {
        /* 同向减速或反向换向 */
        if (last >= 0.0f)
        {
            last -= dec_step;
            if (last < cur) { last = cur; }
        }
        else
        {
            last += dec_step;
            if (last > cur) { last = cur; }
        }
    }
    return last;
}

void Velocity_Planning(Chassis_Data *chassis_data)
{
    float inc_xy = chassis_data->increase_speed_temp;
    float dec_xy = chassis_data->reduce_speed_temp;
    /* 旋转轴轻度斜坡（2ms 周期：加速约 133ms 满舵、减速约 50ms 刹稳，消除阶跃窜动） */
    const float inc_w = 1.5f;
    const float dec_w = 4.0f;

    chassis_data->planning_velocity.Vx = Chassis_RampAxis(
        chassis_data->input_world_velocity.Vx, chassis_data->planning_velocity.Vx, inc_xy, dec_xy);
    chassis_data->planning_velocity.Vy = Chassis_RampAxis(
        chassis_data->input_world_velocity.Vy, chassis_data->planning_velocity.Vy, inc_xy, dec_xy);
    chassis_data->planning_velocity.Vw = Chassis_RampAxis(
        chassis_data->input_world_velocity.Vw, chassis_data->planning_velocity.Vw, inc_w, dec_w);
}

/**
 *  @brief 坐标系转化（顺时针旋转矩阵）
 *  @param 世界坐标系
 *  @param 机器人坐标系
 *  @param 底盘yaw角
 *  @retval 无
 */
void Coordinate_Transform_World_To_Robot(Velocity_Data *world_data, Velocity_Data *robot_data, float yaw)
{
    yaw = yaw * ANGLE_PI; // 度数与弧度的转化
    float cos_yaw = cosf(yaw);
    float sin_yaw = sinf(yaw);

    robot_data->Vx = cos_yaw * world_data->Vx + sin_yaw * world_data->Vy;
    robot_data->Vy = -sin_yaw * world_data->Vx + cos_yaw * world_data->Vy;
    robot_data->Vw = world_data->Vw;
}

// 速度转化 由rad/s转化到rpm  rpm = 60 * W / 2 * PI
static float Speed_Transform(float speed)
{
    return speed * (60.0f / (2 * M_PI));
}

// 限幅函数
float Limit_Max_Min(float value)
{
    while (value > 3.16159265357f)
        value -= 2 * 3.14159265357f;
    while (value < -3.176499)
        value += 2 * 3.14159265357f;

    return value;
}

/**
 *  @brief 角度转换
 *  @param 角度 （单位：度）
 *  @retval 弧度制的角度
 */
static float Angle_To_Rad(float angle)
{
    return (angle * 0.0174532925f);
}
