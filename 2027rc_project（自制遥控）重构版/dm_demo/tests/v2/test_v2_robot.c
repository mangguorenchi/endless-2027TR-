#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bsp_can.h"
#include "bsp_wdt.h"
#include "chassis_app.h"
#include "daemon.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "gripper_lift_app.h"
#include "odrive_motor.h"
#include "pid.h"
#include "ramp.h"
#include "remote_crc.h"
#include "remote_proto.h"
#include "robot_bus.h"
#include "robot_cmd.h"
#include "robot_config.h"
#include "suction_app.h"

/* ========================= 辅助桩与帧构造器 ========================= */

static uint32_t g_offline_cb_cnt = 0u;
static void on_daemon_offline_stub(void *ctx)
{
    (void)ctx;
    g_offline_cb_cnt++;
}

static uint32_t g_estop_isr_cnt = 0u;
static void on_estop_isr_stub(void *ctx)
{
    (void)ctx;
    g_estop_isr_cnt++;
}

typedef struct
{
    uint32_t tx_cnt;
    uint16_t last_id;
    uint8_t last_len;
    uint8_t last_data[8];
    uint32_t disable_cnt;
    uint32_t enable_cnt;
} mock_dm_tx_t;

static uint8_t mock_dm_tx_fn(bsp_can_bus_t bus,
                             uint16_t std_id,
                             const uint8_t *data,
                             uint8_t len,
                             void *tx_ctx)
{
    mock_dm_tx_t *m = (mock_dm_tx_t *)tx_ctx;
    (void)bus;
    m->tx_cnt++;
    m->last_id = std_id;
    m->last_len = len;
    memset(m->last_data, 0, sizeof(m->last_data));
    if (len <= 8u)
    {
        memcpy(m->last_data, data, len);
    }
    if (len == 8u && data[0] == 0xFFu && data[1] == 0xFFu && data[6] == 0xFFu)
    {
        if (data[7] == 0xFDu) { m->disable_cnt++; }
        if (data[7] == 0xFCu) { m->enable_cnt++; }
    }
    return 1u;
}

static void build_remote_frame(uint8_t out[18],
                               uint16_t lx_x100,
                               uint16_t ly_x100,
                               uint16_t rx_x100,
                               uint16_t ry_x100,
                               uint8_t speed_pct,
                               uint8_t pump_on,
                               uint8_t res_btn,
                               uint8_t jog_pct)
{
    memset(out, 0, 18u);
    out[0] = 0xAEu;
    out[1] = (uint8_t)(lx_x100 >> 8);
    out[2] = (uint8_t)(lx_x100 & 0xFFu);
    out[3] = (uint8_t)(ly_x100 >> 8);
    out[4] = (uint8_t)(ly_x100 & 0xFFu);
    out[5] = (uint8_t)(rx_x100 >> 8);
    out[6] = (uint8_t)(rx_x100 & 0xFFu);
    out[7] = (uint8_t)(ry_x100 >> 8);
    out[8] = (uint8_t)(ry_x100 & 0xFFu);
    out[9] = (uint8_t)(0x80u | (speed_pct & 0x7Fu));
    out[10] = (uint8_t)(((pump_on != 0u) ? 0x10u : 0x00u) | (res_btn & 0x0Fu));
    out[14] = (uint8_t)(0x80u | (jog_pct & 0x7Fu));
    out[15] = Remote_CRC8(out, 15u);
    out[16] = 0xFFu;
    out[17] = 0xFEu;
}

static uint8_t feed_remote_frame(remote_proto_t *p, const uint8_t frame[18], uint32_t now_ms)
{
    uint8_t got = 0u;
    uint8_t i;
    for (i = 0u; i < 18u; i++)
    {
        if (remote_proto_feed_byte(p, frame[i], now_ms) != 0u)
        {
            got = 1u;
        }
    }
    return got;
}

static void make_dm_fb_frame(bsp_can_rx_frame_t *fr,
                             uint8_t can_id,
                             uint8_t status,
                             float pos_rad,
                             uint32_t tick_ms)
{
    float norm = (pos_rad / (DM_ANGLE_MAX_RAD * 2.0f)) * 65535.0f + 32767.0f;
    uint16_t raw = (uint16_t)((norm < 0.0f) ? 0.0f : ((norm > 65535.0f) ? 65535.0f : norm));
    memset(fr, 0, sizeof(*fr));
    fr->id = 0u; /* Master ID 0 */
    fr->is_ext = 0u;
    fr->dlc = 8u;
    fr->tick_ms = tick_ms;
    fr->data[0] = (uint8_t)((status << 4) | (can_id & 0x0Fu));
    fr->data[1] = (uint8_t)(raw >> 8);
    fr->data[2] = (uint8_t)(raw & 0xFFu);
    fr->data[3] = 0x80u;
    fr->data[4] = 0x08u;
    fr->data[5] = 0x00u;
    fr->data[6] = 30u;
    fr->data[7] = 32u;
}

/* ========================= 10 组单元测试 ========================= */

static void test_01_daemon_and_mask(void)
{
    daemon_t *d0;
    daemon_t *d1;
    g_offline_cb_cnt = 0u;

    daemon_init_all();
    d0 = daemon_register("remote", 250u, on_daemon_offline_stub, NULL);
    d1 = daemon_register("motor1", 100u, on_daemon_offline_stub, NULL);
    assert(d0 != NULL && d1 != NULL && daemon_get_count() == 2u);
    assert(daemon_is_online(d0, 10u) == 0u);

    daemon_reload(d0, 100u);
    daemon_reload(d1, 100u);
    daemon_tick(150u);
    assert(g_daemon_online_mask == 0x03u);
    assert(g_offline_cb_cnt == 0u);

    /* t=210ms: d1 超时离线，d0 仍在线 */
    daemon_tick(210u);
    assert(g_daemon_online_mask == 0x01u);
    assert(daemon_is_online(d1, 210u) == 0u);
    assert(g_offline_cb_cnt == 1u);

    /* 重复 tick 不重复触发离线回调 */
    daemon_tick(220u);
    assert(g_offline_cb_cnt == 1u);

    /* d0 在 t=360ms 离线 */
    daemon_tick(360u);
    assert(g_daemon_online_mask == 0x00u);
    assert(g_offline_cb_cnt == 2u);
}

static void test_02_wdt_multitask_health(void)
{
    bsp_wdt_init(0u);
    /* 启动宽限期内允许喂狗 */
    assert(bsp_wdt_service(100u) == 1u);
    assert(g_bsp_wdt_feed_cnt == 1u);

    /* 过宽限期但未全部签到 -> 拒绝喂狗并记录 stale_mask */
    bsp_wdt_checkin(BSP_WDT_TASK_CHASSIS, 600u);
    bsp_wdt_checkin(BSP_WDT_TASK_GRIPPER_LIFT, 600u);
    bsp_wdt_checkin(BSP_WDT_TASK_ROBOT_CMD, 600u);
    /* 故意漏掉 SUCTION */
    assert(bsp_wdt_service(600u) == 0u);
    assert(g_bsp_wdt_stale_mask == (1u << BSP_WDT_TASK_SUCTION));

    /* 补齐签到后恢复喂狗 */
    bsp_wdt_checkin(BSP_WDT_TASK_SUCTION, 610u);
    assert(bsp_wdt_service(610u) == 1u);
    assert(g_bsp_wdt_stale_mask == 0u);
    assert(g_bsp_wdt_feed_cnt == 2u);

    /* 仅 Chassis 卡死超过 250ms -> 停止喂狗 */
    bsp_wdt_checkin(BSP_WDT_TASK_GRIPPER_LIFT, 900u);
    bsp_wdt_checkin(BSP_WDT_TASK_ROBOT_CMD, 900u);
    bsp_wdt_checkin(BSP_WDT_TASK_SUCTION, 900u);
    assert(bsp_wdt_service(900u) == 0u);
    assert(g_bsp_wdt_stale_mask == (1u << BSP_WDT_TASK_CHASSIS));
}

static void test_03_dji_motor_unwrap_and_estop(void)
{
    dji_motor_t m;
    dji_motor_fb_t fb;
    bsp_can_rx_frame_t rx;
    int16_t slots[4] = {1200, -3400, 500, -100};
    uint8_t packed[8];

    daemon_init_all();
    dji_motor_init(&m, BSP_CAN_BUS_1, 6u, daemon_register("lift", 100u, NULL, NULL));

    /* 正向跨零：8190 -> 2 => +4 */
    memset(&rx, 0, sizeof(rx));
    rx.id = 0x206u; rx.dlc = 8u; rx.tick_ms = 10u;
    rx.data[0] = (uint8_t)(8190u >> 8); rx.data[1] = (uint8_t)(8190u & 0xFFu);
    rx.data[2] = 0x01u; rx.data[3] = 0x00u; /* 256 rpm */
    dji_motor_on_rx(&rx, &m);

    rx.tick_ms = 11u;
    rx.data[0] = 0u; rx.data[1] = 2u;
    dji_motor_on_rx(&rx, &m);
    dji_motor_read_fb(&m, &fb);
    assert(fb.total_encoder == 4 && fb.speed_rpm == 256 && fb.rx_frames == 2u);

    /* 反向跨零：2 -> 8190 => 回到 0 */
    rx.tick_ms = 12u;
    rx.data[0] = (uint8_t)(8190u >> 8); rx.data[1] = (uint8_t)(8190u & 0xFFu);
    dji_motor_on_rx(&rx, &m);
    dji_motor_read_fb(&m, &fb);
    assert(fb.total_encoder == 0);

    /* 正常组包与急停硬清零 */
    dji_motor_pack_group(slots, 0u, packed);
    assert((int16_t)(((uint16_t)packed[0] << 8) | packed[1]) == 1200);
    assert((int16_t)(((uint16_t)packed[2] << 8) | packed[3]) == -3400);

    dji_motor_pack_group(slots, 1u, packed);
    assert(packed[0] == 0u && packed[1] == 0u && packed[2] == 0u && packed[3] == 0u &&
           packed[4] == 0u && packed[5] == 0u && packed[6] == 0u && packed[7] == 0u);
}

static void test_04_dm_motor_and_estop_interlock(void)
{
    dm_motor_t dm;
    dm_motor_fb_t fb;
    mock_dm_tx_t tx;
    bsp_can_rx_frame_t rx;

    robot_bus_init();
    daemon_init_all();
    memset(&tx, 0, sizeof(tx));
    dm_motor_init(&dm, BSP_CAN_BUS_2, 1u, mock_dm_tx_fn, &tx, daemon_register("dm1", 300u, NULL, NULL));
    dm.angle_max_rad = DM_ANGLE_MAX_RAD;
    dm.omega_max_radps = DM_OMEGA_MAX_RADPS;
    dm.torque_max_nm = DM_TORQUE_MAX_NM;

    make_dm_fb_frame(&rx, 1u, 1u, 1.5f, 50u);
    dm_motor_on_rx(&rx, &dm);
    dm_motor_read_fb(&dm, &fb);
    assert(fb.initialized == 1u && fb.status == 1u);
    assert(fabsf(fb.pos_rad - 1.5f) < 0.01f);

    assert(dm_motor_send_angle_omega(&dm, 1.0f, 2.4f) == 1u);
    assert(tx.last_id == 0x101u && tx.last_len == 8u);

    /* 锁存急停后：底层 DM 发送口硬拦截使能和运动，强发 0xFD Disable */
    robot_estop_latch();
    assert(dm_motor_enable(&dm) == 0u);
    assert(dm_motor_send_angle_omega(&dm, 1.0f, 2.4f) == 0u);
    assert(tx.disable_cnt == 2u && tx.enable_cnt == 0u);
}

static void test_05_remote_proto_resync_deadzone_and_estop(void)
{
    remote_proto_t p;
    remote_data_t d;
    uint8_t frame[18];
    uint8_t btn;
    uint32_t tick;

    robot_bus_init();
    daemon_init_all();
    g_estop_isr_cnt = 0u;
    remote_proto_init(&p, daemon_register("rem", 250u, NULL, NULL), on_estop_isr_stub, NULL);

    /* 噪声 + 伪 0xAE 紧接真实帧，滑动重同步必须一次解出 */
    remote_proto_feed_byte(&p, 0x55u, 10u);
    remote_proto_feed_byte(&p, 0xAEu, 10u); /* 伪帧头 */
    remote_proto_feed_byte(&p, 0x11u, 10u);
    build_remote_frame(frame, 5000u, 5200u, 5100u, 5000u, 75u, 1u, 0x0Bu, 95u);
    /* lx=0%, ly=+4% (超过 3% 死区), rx=+2% (在 3% 死区内归 0) */
    assert(feed_remote_frame(&p, frame, 20u) == 1u);

    remote_proto_get_data(&p, &d);
    assert(d.valid == 1u && d.chassis_speed_pct == 75u && d.no_res_btn[0] == 1u && d.lift_jog_pct == 95u);
    assert(fabsf(d.left_x) < 1e-4f);
    assert(fabsf(d.right_x) < 1e-4f); /* +2% 在 3% 死区内归零 */
    assert(d.left_y > 0.5f && d.left_y < 1.5f); /* (4-3)/97*100 ≈ 1.03% */

    /* 连续两键入队不吞键 */
    build_remote_frame(frame, 5000u, 5000u, 5000u, 5000u, 75u, 1u, 0x0Cu, 50u);
    assert(feed_remote_frame(&p, frame, 40u) == 1u);
    assert(remote_proto_pop_action(&p, &btn, &tick) == 1u && btn == 0x0Bu && tick == 20u);
    assert(remote_proto_pop_action(&p, &btn, &tick) == 1u && btn == 0x0Cu && tick == 40u);
    assert(remote_proto_pop_action(&p, &btn, &tick) == 0u);

    /* 急停 0x0E：立刻锁存、触发 ISR 钩子、清保持位并丢弃后续非急停帧 */
    build_remote_frame(frame, 10000u, 10000u, 10000u, 5000u, 100u, 1u, 0x0Eu, 95u);
    assert(feed_remote_frame(&p, frame, 60u) == 1u);
    assert(robot_estop_is_latched() == 1u && g_estop_isr_cnt == 1u);
    remote_proto_get_data(&p, &d);
    assert(d.no_res_btn[0] == 0u && d.left_y == 0.0f && d.lift_jog_pct == REMOTE_LIFT_JOG_MID);
}

static void test_06_robot_cmd_arbitration(void)
{
    remote_proto_t rem;
    robot_cmd_t cmd;
    uint8_t frame[18];
    uint8_t pump = 0u;

    robot_bus_init();
    daemon_init_all();
    remote_proto_init(&rem, NULL, NULL, NULL);
    robot_cmd_init(&cmd);

    /* 正常在线：左杆推满(前+右)、车速 80%、气泵开、滑块 95、按夹球 0x0B + 吸盘 0x09 */
    build_remote_frame(frame, 10000u, 10000u, 7500u, 5000u, 80u, 1u, 0x0Bu, 95u);
    feed_remote_frame(&rem, frame, 100u);
    build_remote_frame(frame, 10000u, 10000u, 7500u, 5000u, 80u, 1u, 0x09u, 95u);
    feed_remote_frame(&rem, frame, 120u);

    robot_cmd_step(&cmd, &rem, 125u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_RUNNING && pump == 1u);
    assert(cmd.chassis_cmd.enable == 1u && fabsf(cmd.chassis_cmd.speed_scale - 0.8f) < 1e-4f);
    assert(cmd.chassis_cmd.vx_pct > 99.0f && cmd.chassis_cmd.vy_pct < -99.0f); /* LAT 取反 */
    assert(cmd.gl_cmd.op == GL_OP_BALL && cmd.gl_cmd.cmd_seq == 1u && cmd.gl_cmd.jog_dir == 1);
    assert(cmd.suction_cmd.motor3_step_total == 1);

    /* 离线超过 250ms：底盘和点动停，气泵暂保持 */
    robot_cmd_step(&cmd, &rem, 400u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && cmd.chassis_cmd.enable == 0u && cmd.gl_cmd.jog_dir == 0);
    assert(pump == 1u);

    /* 急停：立即关气泵且永久锁死 */
    robot_estop_latch();
    robot_cmd_step(&cmd, &rem, 405u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_ESTOP && pump == 0u && cmd.chassis_cmd.enable == 0u);
}

static void test_07_chassis_kinematics_ramp_and_slots(void)
{
    chassis_app_t ch;
    chassis_cmd_t cmd;
    imu_data_t imu;
    dji_motor_fb_t fb[4];
    int16_t slots[4];
    uint8_t i;

    chassis_app_init(&ch);
    memset(&cmd, 0, sizeof(cmd));
    memset(&imu, 0, sizeof(imu));
    memset(fb, 0, sizeof(fb));
    for (i = 0u; i < 4u; i++)
    {
        fb[i].rx_frames = 10u;
        fb[i].last_rx_ms = 100u;
    }

    /* 纯旋转阶跃：检查 Vw 斜坡逐步递增而非首拍满舵 */
    cmd.enable = 1u;
    cmd.speed_scale = 0.5f;
    cmd.vw_pct = 100.0f;
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, 102u, slots);
    assert(fabsf(ch.plan_vw_pct - CHASSIS_RAMP_W_INC) < 1e-4f);
    assert(slots[0] != 0 && slots[1] != 0 && slots[2] != 0 && slots[3] != 0);
    /* 验证 0x200 槽位映射：RB(ID1) 对应 slot0，LF(ID3) 对应 slot2 */
    assert(slots[0] == ch.fb.wheel_current[2]);
    assert(slots[1] == ch.fb.wheel_current[1]);
    assert(slots[2] == ch.fb.wheel_current[0]);
    assert(slots[3] == ch.fb.wheel_current[3]);

    /* 单轮失联隔离（CHASSIS_REQUIRE_ALL_FEEDBACK=0）：仅掉线轮清零，其余三轮继续工作 */
    fb[2].last_rx_ms = 0u; /* RB(ID1) 超时 */
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, 150u, slots);
    assert(slots[0] == 0 && slots[1] != 0 && slots[2] != 0 && slots[3] != 0);

    /* 急停：四槽位立即归零 */
    chassis_app_step(&ch, &cmd, &imu, fb, 1u, 152u, slots);
    assert(slots[0] == 0 && slots[1] == 0 && slots[2] == 0 && slots[3] == 0);
}

static void gl_home_helper(gripper_lift_app_t *gl, dji_motor_fb_t *gfb, dji_motor_fb_t *lfb, uint32_t *t)
{
    gripper_lift_cmd_t cmd;
    int16_t gc, lc;
    uint32_t i;
    memset(&cmd, 0, sizeof(cmd));
    gfb->current_raw = (int16_t)(-GRIP_DIRECTION * GRIP_OPEN_CURRENT);
    lfb->current_raw = (int16_t)(LIFT_HOME_DIRECTION * LIFT_HOME_CURRENT);
    lfb->total_encoder = 300;
    for (i = 0u; i <= 600u; i++)
    {
        gfb->rx_frames++; gfb->last_rx_ms = *t;
        lfb->rx_frames++; lfb->last_rx_ms = *t;
        gripper_lift_app_step(gl, *t, &cmd, gfb, lfb, 0u, &gc, &lc);
        (*t)++;
    }
    assert(gl->grip_state == GRIP_OPENED && gl->lift_state == LIFT_HOMED && gl->lift_home_valid == 1u);
    gfb->current_raw = 0;
    lfb->current_raw = 0;
}

static void test_08_gl_dual_home_speeds_and_safety(void)
{
    gripper_lift_app_t gl;
    gripper_lift_cmd_t cmd;
    dji_motor_fb_t gfb, lfb;
    int16_t gc, lc;
    uint32_t t = 0u;

    memset(&cmd, 0, sizeof(cmd));
    memset(&gfb, 0, sizeof(gfb));
    memset(&lfb, 0, sizeof(lfb));
    gripper_lift_app_init(&gl, 0u);

    /* 1. 未归零前拒绝夹球指令（安全底线） */
    cmd.op = GL_OP_BALL; cmd.cmd_seq = 1u;
    gfb.rx_frames = 1u; gfb.last_rx_ms = 1u;
    lfb.rx_frames = 1u; lfb.last_rx_ms = 1u;
    /* 上电首次回零：按 LIFT_BOOT_HOME_RPM 控速，给高于目标的转速应输出反向制动 */
    lfb.speed_rpm = (int16_t)(LIFT_HOME_DIRECTION * (int)(LIFT_BOOT_HOME_RPM + 200.0f));
    gripper_lift_app_step(&gl, 1u, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.lift_state == LIFT_HOMING && gl.lift_is_boot_homing == 1u);
    assert(lc * LIFT_HOME_DIRECTION < 0); /* 实测速度 > LIFT_BOOT_HOME_RPM，证明按上电回零目标控速 */
    assert(gl.grab_state == GRAB_IDLE);  /* 归零中未响应夹球 */

    /* 2. 完成上电回零 */
    t = 2u;
    lfb.speed_rpm = 0;
    gl_home_helper(&gl, &gfb, &lfb, &t);

    /* 3. 按 0x0D 复位下降：使用 LIFT_RESET_DOWN_RPM（半速时仍应继续正向加速） */
    cmd.op = GL_OP_OPEN_RESET; cmd.cmd_seq = 2u;
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.lift_state == LIFT_HOMING && gl.lift_is_boot_homing == 0u);

    lfb.speed_rpm = (int16_t)(LIFT_HOME_DIRECTION * (int)(LIFT_RESET_DOWN_RPM * 0.5f));
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(lc * LIFT_HOME_DIRECTION > 0); /* 实测速度 < LIFT_RESET_DOWN_RPM，证明按键复位正常加速 */
}

static void test_09_gl_soft_stop_preemption_matrix(void)
{
    gripper_lift_app_t gl;
    gripper_lift_cmd_t cmd;
    dji_motor_fb_t gfb, lfb;
    int16_t gc, lc;
    uint32_t t = 0u;
    uint32_t k;

    memset(&cmd, 0, sizeof(cmd));
    memset(&gfb, 0, sizeof(gfb));
    memset(&lfb, 0, sizeof(lfb));
    gripper_lift_app_init(&gl, 0u);
    gl_home_helper(&gl, &gfb, &lfb, &t);

    /* A. 抬升途中（GRAB_LIFTING）按 0x0F 夹紧 -> 抬升立刻原地软停保持，夹爪平滑进入闭合 */
    cmd.op = GL_OP_BALL; cmd.cmd_seq = 1u;
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.grab_state == GRAB_LIFTING && gl.lift_state == LIFT_RAISING);

    lfb.total_encoder = 12345; /* 模拟升到半途 */
    cmd.op = GL_OP_CLAMP; cmd.cmd_seq = 2u;
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.lift_state == LIFT_HOLDING && gl.lift_target_encoder == 12345);
    assert(gl.grab_state == GRAB_CLAMPING && gl.grip_state == GRIP_CLOSING);

    /* 跑 60 ms 让夹爪电流拉起来 */
    for (k = 0u; k < 60u; k++)
    {
        gfb.rx_frames++; gfb.last_rx_ms = t;
        lfb.rx_frames++; lfb.last_rx_ms = t;
        gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    }
    assert(gl.grip_output != 0);

    /* B. 夹爪闭合中按 0x0B 夹球 -> 先软停斜坡降电流到 0 再张开，张开到位后自动启动抬升 */
    cmd.op = GL_OP_BALL; cmd.cmd_seq = 3u;
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.pending_op == GL_OP_BALL && gl.grip_abort_active == 1u);

    /* 逐步验证斜坡过零且无跳变 */
    {
        int16_t prev_gc = gl.grip_output;
        for (k = 0u; k < 100u && gl.grip_abort_active != 0u; k++)
        {
            gfb.rx_frames++; gfb.last_rx_ms = t;
            lfb.rx_frames++; lfb.last_rx_ms = t;
            gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
            assert(abs((int)gc - (int)prev_gc) <= GRIP_CURRENT_RAMP_STEP);
            prev_gc = gc;
        }
        assert(gl.grip_abort_active == 0u && gl.grip_state == GRIP_OPENING);
    }

    /* 模拟夹爪张开触底 -> 自动触发排队中的 GL_OP_BALL 抬升 */
    gfb.current_raw = (int16_t)(-GRIP_DIRECTION * GRIP_OPEN_CURRENT);
    for (k = 0u; k < 500u; k++)
    {
        gfb.rx_frames++; gfb.last_rx_ms = t;
        lfb.rx_frames++; lfb.last_rx_ms = t;
        gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    }
    assert(gl.grip_state == GRIP_OPENED && gl.pending_op == GL_OP_NONE);
    assert(gl.lift_state == LIFT_RAISING);
    assert(gl.lift_target_encoder == 300 - LIFT_HOME_DIRECTION * 753795);

    /* C. 抬升中滑块点动双向抢占 -> 切回 GRAB_HOLDING / LIFT_HOLDING */
    cmd.jog_dir = 1;
    gfb.rx_frames++; gfb.last_rx_ms = t;
    lfb.rx_frames++; lfb.last_rx_ms = t;
    gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.lift_state == LIFT_HOLDING && gl.grab_state == GRAB_HOLDING && gl.lift_jog_active == 1u);
    cmd.jog_dir = 0;

    /* D. 连续高频插队 40 次（夹紧 <-> 夹块），严禁撞超时锁死故障 */
    gfb.current_raw = 0;
    for (k = 0u; k < 40u; k++)
    {
        uint32_t j;
        cmd.op = ((k & 1u) == 0u) ? GL_OP_CLAMP : GL_OP_BLOCK;
        cmd.cmd_seq++;
        for (j = 0u; j < 20u; j++)
        {
            gfb.rx_frames++; gfb.last_rx_ms = t;
            lfb.rx_frames++; lfb.last_rx_ms = t;
            gripper_lift_app_step(&gl, t++, &cmd, &gfb, &lfb, 0u, &gc, &lc);
        }
    }
    assert(gl.grip_fault == 0u && gl.lift_fault == 0u && gl.grab_state != GRAB_FAULT);
}

static void test_10_suction_boot_preemption_and_estop(void)
{
    suction_app_t suc;
    suction_cmd_t cmd;
    mock_dm_tx_t tx;
    bsp_can_rx_frame_t rx;
    uint32_t t;

    robot_bus_init();
    daemon_init_all();
    memset(&tx, 0, sizeof(tx));
    memset(&cmd, 0, sizeof(cmd));
    suction_app_init(&suc, mock_dm_tx_fn, &tx, NULL);

    /* 上电 0..7000ms：1 号 3s 启动回零、2 号 6s 启动回零，期间误按 0x09 不得残留 */
    cmd.motor3_step_total = 3;
    for (t = 0u; t <= 6500u; t += 10u)
    {
        uint8_t st0 = (t >= 3020u) ? 1u : 0u;
        uint8_t st1 = (t >= 6020u) ? 1u : 0u;
        make_dm_fb_frame(&rx, 1u, st0, 0.0f, t); dm_motor_on_rx(&rx, &suc.motors[0]);
        make_dm_fb_frame(&rx, 2u, st1, 0.0f, t); dm_motor_on_rx(&rx, &suc.motors[1]);
        make_dm_fb_frame(&rx, 3u, (suc.armed != 0u) ? 1u : 0u, 0.5f, t); dm_motor_on_rx(&rx, &suc.motors[2]);
        suction_app_step(&suc, t, &cmd, 0u);
    }
    assert(suc.armed == 1u && suc.boot_phase == SUCTION_BOOT_DONE);
    /* 再跑两拍让 3 号捕获并使能 */
    for (t = 6510u; t <= 6540u; t += 10u)
    {
        make_dm_fb_frame(&rx, 1u, 1u, 0.0f, t); dm_motor_on_rx(&rx, &suc.motors[0]);
        make_dm_fb_frame(&rx, 2u, 1u, 0.0f, t); dm_motor_on_rx(&rx, &suc.motors[1]);
        make_dm_fb_frame(&rx, 3u, 1u, 0.5f, t); dm_motor_on_rx(&rx, &suc.motors[2]);
        suction_app_step(&suc, t, &cmd, 0u);
    }
    assert(fabsf(suc.target_rad[2] - 0.5f) < 0.02f); /* 上电期间的 3 步被干净忽略 */

    /* 正常遥控：1 号去取块 + 3 号相对 +1.5 rad */
    cmd.axis_op[0] = SUCTION_OP_PICK;
    cmd.axis_seq[0] = 1u;
    cmd.axis_stamp_ms[0] = 6550u;
    cmd.motor3_step_total = 4; /* 差值 +1 */
    cmd.motor3_stamp_ms = 6550u;
    make_dm_fb_frame(&rx, 1u, 1u, 0.0f, 6550u); dm_motor_on_rx(&rx, &suc.motors[0]);
    make_dm_fb_frame(&rx, 2u, 1u, 0.0f, 6550u); dm_motor_on_rx(&rx, &suc.motors[1]);
    make_dm_fb_frame(&rx, 3u, 1u, 0.5f, 6550u); dm_motor_on_rx(&rx, &suc.motors[2]);
    suction_app_step(&suc, 6550u, &cmd, 0u);
    assert(fabsf(suc.target_rad[0] - SUCTION_PICK_MOTOR1_RAD) < 1e-4f);
    assert(fabsf(suc.target_rad[2] - (0.5f + SUCTION_MOTOR3_STEP_RAD)) < 0.02f);

    /* 急停：解除 armed 并向三轴发 Disable */
    {
        uint32_t before_dis = tx.disable_cnt;
        robot_estop_latch();
        suction_app_step(&suc, 6560u, &cmd, 1u);
        assert(suc.armed == 0u && (tx.disable_cnt - before_dis) == 3u);
    }
}

static void test_11_timestamp_race_and_homing_no_rebound(void)
{
    gripper_lift_app_t gl;
    gripper_lift_cmd_t cmd;
    dji_motor_fb_t gfb, lfb;
    remote_proto_t rem;
    daemon_t *d;
    uint8_t frame[18];
    int16_t gc, lc;
    uint32_t k;

    robot_bus_init();
    daemon_init_all();
    d = daemon_register("race_rem", 250u, NULL, NULL);
    remote_proto_init(&rem, d, NULL, NULL);

    /* 1. 模拟 ISR 在 now_ms 取完之后写入 now_ms+1：所有模块必须不误判超时、不锁故障、不停喂狗 */
    build_remote_frame(frame, 5000u, 5000u, 5000u, 5000u, 50u, 0u, 0u, 50u);
    assert(feed_remote_frame(&rem, frame, 501u) == 1u);
    assert(remote_proto_is_online(&rem, 500u, CHASSIS_REMOTE_TIMEOUT_MS) == 1u);
    assert(daemon_is_online(d, 500u) == 1u);

    bsp_wdt_init(0u);
    bsp_wdt_checkin(BSP_WDT_TASK_CHASSIS, 601u);
    bsp_wdt_checkin(BSP_WDT_TASK_GRIPPER_LIFT, 601u);
    bsp_wdt_checkin(BSP_WDT_TASK_ROBOT_CMD, 600u);
    bsp_wdt_checkin(BSP_WDT_TASK_SUCTION, 601u);
    assert(bsp_wdt_service(600u) == 1u);
    assert(g_bsp_wdt_stale_mask == 0u);

    memset(&cmd, 0, sizeof(cmd));
    memset(&gfb, 0, sizeof(gfb));
    memset(&lfb, 0, sizeof(lfb));
    gripper_lift_app_init(&gl, 0u);
    gfb.rx_frames = 10u; gfb.last_rx_ms = 501u; /* 比 now_ms=500 更新 1ms */
    lfb.rx_frames = 10u; lfb.last_rx_ms = 501u;
    gripper_lift_app_step(&gl, 500u, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(gl.grip_fault == 0u && gl.lift_fault == 0u && gl.grab_state != GRAB_FAULT);

    /* 2. 真实闭环电流回喂（不伪造 6000 电流）：模拟真实 3508 在 375 rpm 堵转时输出 ~2356，必须在 600ms 内判底并立刻响应夹取/抬升 */
    {
        gripper_lift_app_t gl2;
        dji_motor_fb_t g2, l2;
        gripper_lift_cmd_t c2;
        int16_t gc2 = 0, lc2 = 0;
        uint32_t t2;
        memset(&g2, 0, sizeof(g2));
        memset(&l2, 0, sizeof(l2));
        memset(&c2, 0, sizeof(c2));
        gripper_lift_app_init(&gl2, 0u);
        for (t2 = 0u; t2 <= 600u; t2++)
        {
            g2.rx_frames++; g2.last_rx_ms = t2; g2.current_raw = gc2; /* 真实反馈电流 = 指令电流 */
            l2.rx_frames++; l2.last_rx_ms = t2; l2.current_raw = lc2;
            gripper_lift_app_step(&gl2, t2, &c2, &g2, &l2, 0u, &gc2, &lc2);
        }
        assert(gl2.grip_state == GRIP_OPENED && gl2.lift_state == LIFT_HOMED && gl2.lift_home_valid == 1u);
        assert(gl2.grip_fault == 0u && gl2.lift_fault == 0u);

        /* 归零完成后立刻按 0x0B 夹球应立即抬升 */
        c2.op = GL_OP_BALL; c2.cmd_seq = 1u;
        g2.rx_frames++; g2.last_rx_ms = 601u;
        l2.rx_frames++; l2.last_rx_ms = 601u;
        gripper_lift_app_step(&gl2, 601u, &c2, &g2, &l2, 0u, &gc2, &lc2);
        assert(gl2.lift_state == LIFT_RAISING && gl2.grab_state == GRAB_LIFTING);

        /* 按 0x0D 复位下降（937.5 rpm）也以真实闭环电流回喂，600ms 内完成判底 */
        c2.op = GL_OP_OPEN_RESET; c2.cmd_seq = 2u;
        for (t2 = 602u; t2 <= 1250u; t2++)
        {
            g2.rx_frames++; g2.last_rx_ms = t2; g2.current_raw = gc2;
            l2.rx_frames++; l2.last_rx_ms = t2; l2.current_raw = lc2;
            gripper_lift_app_step(&gl2, t2, &c2, &g2, &l2, 0u, &gc2, &lc2);
        }
        assert(gl2.lift_state == LIFT_HOMED && gl2.lift_home_valid == 1u && gl2.grab_state == GRAB_IDLE);
    }

    /* 3. 模拟手动抬高上电重力超速下坠(高于 LIFT_BOOT_HOME_RPM)后减速到半速：不得残留向上反拽电流 */
    lfb.speed_rpm = (int16_t)(LIFT_HOME_DIRECTION * (int)(LIFT_BOOT_HOME_RPM + 400.0f));
    for (k = 0u; k < 120u; k++)
    {
        gfb.rx_frames++; gfb.last_rx_ms = 501u + k;
        lfb.rx_frames++; lfb.last_rx_ms = 501u + k;
        gripper_lift_app_step(&gl, 501u + k, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    }
    /* 下坠超速期间允许反向制动 */
    assert(lc * LIFT_HOME_DIRECTION < 0);
    /* 一旦速度降到 <= LIFT_BOOT_HOME_RPM，立刻钳掉向上残留电流，绝不反拽向上 */
    lfb.speed_rpm = (int16_t)(LIFT_HOME_DIRECTION * (int)(LIFT_BOOT_HOME_RPM * 0.5f));
    gfb.rx_frames++; gfb.last_rx_ms = 621u;
    lfb.rx_frames++; lfb.last_rx_ms = 621u;
    gripper_lift_app_step(&gl, 621u, &cmd, &gfb, &lfb, 0u, &gc, &lc);
    assert(lc * LIFT_HOME_DIRECTION >= 0);
}

static void test_12_offline_pump_auto_shutoff(void)
{
    remote_proto_t rem;
    robot_cmd_t cmd;
    uint8_t frame[18];
    uint8_t pump = 0u;

    robot_bus_init();
    daemon_init_all();
    remote_proto_init(&rem, NULL, NULL, NULL);
    robot_cmd_init(&cmd);

    /* 1. 正常在线打开气泵 */
    build_remote_frame(frame, 5000u, 5000u, 5000u, 5000u, 50u, 1u, 0u, 50u);
    assert(feed_remote_frame(&rem, frame, 100u) == 1u);
    robot_cmd_step(&cmd, &rem, 105u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_RUNNING && pump == 1u);
    assert(cmd.offline_timer_valid == 0u);

    /* 2. 短暂失联（进入离线后未满 ROBOT_OFFLINE_PUMP_OFF_MS）：气泵保持开启防掉件 */
    robot_cmd_step(&cmd, &rem, 400u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 1u);
    assert(cmd.offline_timer_valid == 1u && cmd.offline_since_ms == 400u);

    /* 模拟时钟倒退 1ms 竞态也不得误关气泵 */
    robot_cmd_step(&cmd, &rem, 399u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 1u);

    robot_cmd_step(&cmd, &rem, 400u + ROBOT_OFFLINE_PUMP_OFF_MS - 1u, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 1u);

    /* 3. 中途恢复一帧在线信号：离线计时必须清零 */
    assert(feed_remote_frame(&rem, frame, 400u + ROBOT_OFFLINE_PUMP_OFF_MS - 1u) == 1u);
    robot_cmd_step(&cmd, &rem, 400u + ROBOT_OFFLINE_PUMP_OFF_MS, &pump);
    assert(cmd.safety.mode == ROBOT_MODE_RUNNING && pump == 1u && cmd.offline_timer_valid == 0u);

    /* 4. 再次失联并持续超过 ROBOT_OFFLINE_PUMP_OFF_MS：自动关气泵脱困 */
    {
        uint32_t t_off = 400u + ROBOT_OFFLINE_PUMP_OFF_MS + CHASSIS_REMOTE_TIMEOUT_MS + 10u;
        robot_cmd_step(&cmd, &rem, t_off, &pump);
        assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 1u);

        robot_cmd_step(&cmd, &rem, t_off + ROBOT_OFFLINE_PUMP_OFF_MS - 1u, &pump);
        assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 1u);

        robot_cmd_step(&cmd, &rem, t_off + ROBOT_OFFLINE_PUMP_OFF_MS, &pump);
        assert(cmd.safety.mode == ROBOT_MODE_OFFLINE && pump == 0u && cmd.safety.pump_on == 0u);

        /* 5. 干扰解除后收到"气泵关"有效帧：立刻恢复在线控制且气泵保持关 */
        build_remote_frame(frame, 5000u, 6000u, 5000u, 5000u, 50u, 0u, 0u, 50u);
        assert(feed_remote_frame(&rem, frame, t_off + ROBOT_OFFLINE_PUMP_OFF_MS + 20u) == 1u);
        robot_cmd_step(&cmd, &rem, t_off + ROBOT_OFFLINE_PUMP_OFF_MS + 25u, &pump);
        assert(cmd.safety.mode == ROBOT_MODE_RUNNING && pump == 0u && cmd.chassis_cmd.enable == 1u);
        assert(cmd.offline_timer_valid == 0u);
    }
}

static void test_13_chassis_plan_a_heading_hold(void)
{
    chassis_app_t ch;
    chassis_cmd_t cmd;
    imu_data_t imu;
    dji_motor_fb_t fb[4];
    int16_t slots_base[4];
    int16_t slots_rot[4];
    uint8_t i;
    uint32_t t = 100u;

    chassis_app_init(&ch);
    memset(&cmd, 0, sizeof(cmd));
    memset(&imu, 0, sizeof(imu));
    memset(fb, 0, sizeof(fb));
    for (i = 0u; i < 4u; i++)
    {
        fb[i].rx_frames = 10u;
        fb[i].last_rx_ms = t;
    }

    /* 1. 上电 IMU 未有效（yaw_deg=0）：绝不得把 current_yaw_deg 跳成 0° 导致方向翻转 */
    cmd.enable = 1u;
    cmd.heading_enable = 1u;
    cmd.speed_scale = 0.5f;
    cmd.vx_pct = 80.0f;
    imu.valid = 0u;
    imu.yaw_deg = 0.0f;
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_base);
    assert(ch.fb.heading_locked == 0u);
    assert(fabsf(ch.current_yaw_deg - 180.0f) < 1e-3f);

    /* 2. 方案 A 车体系解耦：车转了 90°（yaw=270°），推纯前平移四轮输出与 yaw=180° 完全同向 */
    chassis_app_init(&ch);
    imu.valid = 1u;
    imu.yaw_deg = 270.0f;
    imu.gyro_z_dps = 0.0f;
    imu.last_tick_ms = t;
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
    assert(ch.fb.heading_locked == 1u); /* 从静止直行起步应立即锁角 */
    assert(fabsf(ch.target_yaw_deg - 270.0f) < 1e-3f);
    assert(fabsf(ch.heading_vw_out) < 1e-5f);
    for (i = 0u; i < 4u; i++)
    {
        assert(slots_rot[i] == slots_base[i]);
    }

    /* 3. 软死区与 Z 轴角速度阻尼验证 */
    /* 3a. 0.3° 在 0.5° 软死区内且角速度为 0 -> 无多余修正 */
    t += 2u;
    for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
    imu.last_tick_ms = t;
    imu.yaw_deg = 270.3f;
    imu.gyro_z_dps = 0.0f;
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
    assert(fabsf(ch.heading_vw_out) < 1e-5f);

    /* 3b. 车头偏移 +5°（275° > 目标 270°）-> 产生负向回正角速度，且受 2ms 斜坡限幅；稳态后对比角速度阻尼 */
    {
        float vw_no_d;
        float vw_with_d;
        uint8_t step;
        t += 2u;
        for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
        imu.last_tick_ms = t;
        imu.yaw_deg = 275.0f;
        imu.gyro_z_dps = 0.0f;
        chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
        /* 首拍必须被斜坡限幅在 CHASSIS_YAW_VW_SLEW_PER_STEP 以内 */
        assert(ch.heading_vw_out < 0.0f && fabsf(ch.heading_vw_out) <= CHASSIS_YAW_VW_SLEW_PER_STEP + 1e-4f);
        for (step = 0u; step < 5u; step++)
        {
            t += 2u;
            for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
            imu.last_tick_ms = t;
            chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
        }
        vw_no_d = ch.heading_vw_out;

        /* 同偏差下若车身正以 -40 deg/s 往回转，角速度阻尼必须明显抑制回正力度防过冲 */
        ch.heading_vw_out = 0.0f;
        imu.gyro_z_dps = -40.0f;
        for (step = 0u; step < 6u; step++)
        {
            t += 2u;
            for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
            imu.last_tick_ms = t;
            chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
        }
        vw_with_d = ch.heading_vw_out;
        assert(vw_with_d < 0.0f && vw_with_d > vw_no_d); /* 仍回正但幅度明显减小，证明阻尼生效 */
    }

    /* 4. 防松杆回弹：打旋转杆后松杆，必须等旋转斜坡清零 + 延时 150ms 且车身停稳后才锁新角 */
    cmd.vw_pct = 60.0f;
    for (i = 0u; i < 10u; i++)
    {
        uint8_t w;
        t += 2u;
        for (w = 0u; w < 4u; w++) { fb[w].last_rx_ms = t; }
        imu.last_tick_ms = t;
        imu.yaw_deg = 280.0f;
        imu.gyro_z_dps = 35.0f;
        chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
    }
    assert(ch.fb.heading_locked == 0u && ch.was_turning == 1u);

    /* 松开旋转杆，先让 plan_vw_pct 斜坡归零 */
    cmd.vw_pct = 0.0f;
    while (fabsf(ch.plan_vw_pct) > 1.0f)
    {
        uint8_t w;
        t += 2u;
        for (w = 0u; w < 4u; w++) { fb[w].last_rx_ms = t; }
        imu.last_tick_ms = t;
        imu.yaw_deg = 285.0f;
        imu.gyro_z_dps = 25.0f;
        chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
        assert(ch.fb.heading_locked == 0u);
    }
    /* 进入惯性滑行等待期：车身滑行到 292° 且仍有角速度 20 deg/s -> 绝不抢锁旧角往回拽 */
    {
        uint32_t settle_start = t;
        uint32_t step;
        for (step = 0u; step < 85u; step++) /* 170 ms > 150 ms，但 gyro_z 仍为 20 deg/s */
        {
            uint8_t w;
            t += 2u;
            for (w = 0u; w < 4u; w++) { fb[w].last_rx_ms = t; }
            imu.last_tick_ms = t;
            imu.yaw_deg = 292.0f;
            imu.gyro_z_dps = 20.0f;
            chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
            assert(ch.fb.heading_locked == 0u && fabsf(ch.heading_vw_out) < 1e-5f);
        }
        assert((t - settle_start) >= CHASSIS_YAW_LOCK_DELAY_MS);
    }
    /* 惯性停稳（gyro_z = 3 deg/s <= 8 deg/s）：立刻锁定在最终停稳角 292°（而非旧的 280°/285°） */
    t += 2u;
    for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
    imu.last_tick_ms = t;
    imu.yaw_deg = 292.0f;
    imu.gyro_z_dps = 3.0f;
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
    assert(ch.fb.heading_locked == 1u);
    assert(fabsf(ch.target_yaw_deg - 292.0f) < 1e-3f);

    /* 5. 485 断线超时平滑退化纯车体系 */
    t += CHASSIS_YAW_TIMEOUT_MS + 10u;
    for (i = 0u; i < 4u; i++) { fb[i].last_rx_ms = t; }
    chassis_app_step(&ch, &cmd, &imu, fb, 0u, t, slots_rot);
    assert(ch.fb.heading_locked == 0u && fabsf(ch.heading_vw_out) < 1e-5f);
}

typedef struct
{
    uint32_t tx_cnt;
    uint32_t vel_tx_cnt;
    uint32_t state_tx_cnt;
    uint16_t ids[32];
    uint8_t lens[32];
    uint8_t data[32][8];
    uint32_t last_state_cmd;
    float last_vel_cmd;
    float last_ff_cmd;
} mock_odrv_tx_t;

static uint8_t mock_odrv_tx_fn(bsp_can_bus_t bus,
                               uint16_t std_id,
                               const uint8_t *data,
                               uint8_t len,
                               void *tx_ctx)
{
    mock_odrv_tx_t *tx = (mock_odrv_tx_t *)tx_ctx;
    uint32_t idx = tx->tx_cnt;
    (void)bus;
    if (idx < 32u)
    {
        tx->ids[idx] = std_id;
        tx->lens[idx] = len;
        memset(tx->data[idx], 0, 8u);
        if (len > 0u && len <= 8u && data != NULL)
        {
            memcpy(tx->data[idx], data, len);
        }
    }
    tx->tx_cnt++;
    if ((std_id & 0x1Fu) == ODRIVE_CMD_SET_AXIS_STATE && len == 4u)
    {
        tx->state_tx_cnt++;
        tx->last_state_cmd = (uint32_t)data[0] |
                             ((uint32_t)data[1] << 8) |
                             ((uint32_t)data[2] << 16) |
                             ((uint32_t)data[3] << 24);
    }
    else if ((std_id & 0x1Fu) == ODRIVE_CMD_SET_INPUT_VEL && len == 8u)
    {
        tx->vel_tx_cnt++;
        memcpy(&tx->last_vel_cmd, data, sizeof(float));
        memcpy(&tx->last_ff_cmd, data + 4, sizeof(float));
    }
    return 1u;
}

static void feed_odrv_hb(odrive_motor_t *m, uint8_t node_id, uint32_t err, uint8_t state, uint32_t tick_ms)
{
    bsp_can_rx_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = (uint32_t)(((uint32_t)node_id << 5) | ODRIVE_CMD_HEARTBEAT);
    f.is_ext = 0u;
    f.dlc = 8u;
    f.data[0] = (uint8_t)(err & 0xFFu);
    f.data[1] = (uint8_t)((err >> 8) & 0xFFu);
    f.data[2] = (uint8_t)((err >> 16) & 0xFFu);
    f.data[3] = (uint8_t)((err >> 24) & 0xFFu);
    f.data[4] = state;
    f.tick_ms = tick_ms;
    odrive_motor_on_rx(&f, m);
}

static void test_14_odrive_cansimple_and_single_ctrl(void)
{
    odrive_motor_t m;
    odrive_single_ctrl_t ctrl;
    mock_odrv_tx_t tx;
    daemon_t *d;
    chassis_cmd_t cmd;
    odrive_motor_fb_t fb;
    bsp_can_rx_frame_t enc_f;
    float p_in = 3.25f, v_in = 6.5f;

    robot_bus_init();
    daemon_init_all();
    memset(&tx, 0, sizeof(tx));
    d = daemon_register("odrive_1", ODRIVE_HB_TIMEOUT_MS, NULL, NULL);
    odrive_motor_init(&m, BSP_CAN_BUS_1, 1u, 12.0f, mock_odrv_tx_fn, &tx, d);
    odrive_single_ctrl_init(&ctrl, ODRIVE_STATE_SENSORLESS_CONTROL, 5.0f, 12.0f, 10.0f, 500u);

    /* 1. CANSimple 编码/限幅校验（node_id=1 -> 0x02D / 0x027 / 0x038） */
    assert(odrive_motor_set_vel(&m, 25.0f, 0.0f) == 1u);
    assert(tx.ids[0] == 0x02Du && tx.lens[0] == 8u);
    assert(fabsf(tx.last_vel_cmd - 12.0f) < 1e-4f && fabsf(tx.last_ff_cmd) < 1e-5f);
    assert(odrive_motor_set_state(&m, ODRIVE_STATE_SENSORLESS_CONTROL) == 1u);
    assert(tx.ids[1] == 0x027u && tx.lens[1] == 4u && tx.last_state_cmd == 5u);
    assert(odrive_motor_clear_errors(&m) == 1u);
    assert(tx.ids[2] == 0x038u && tx.lens[2] == 0u);

    /* 2. RX 解析：忽略其他节点 0x041，正确解析本节点心跳 0x021 与编码器 0x029 */
    feed_odrv_hb(&m, 2u, 0x12u, 8u, 100u);
    odrive_motor_read_fb(&m, &fb);
    assert(fb.hb_cnt == 0u);

    feed_odrv_hb(&m, 1u, 0u, ODRIVE_STATE_IDLE, 100u);
    memset(&enc_f, 0, sizeof(enc_f));
    enc_f.id = 0x029u;
    enc_f.dlc = 8u;
    enc_f.tick_ms = 102u;
    memcpy(enc_f.data, &p_in, sizeof(float));
    memcpy(enc_f.data + 4, &v_in, sizeof(float));
    odrive_motor_on_rx(&enc_f, &m);
    odrive_motor_read_fb(&m, &fb);
    assert(fb.hb_cnt == 1u && fb.current_state == ODRIVE_STATE_IDLE && fb.axis_error == 0u);
    assert(fb.enc_cnt == 1u && fabsf(fb.pos_turns - 3.25f) < 1e-4f && fabsf(fb.vel_turns_s - 6.5f) < 1e-4f);
    assert(daemon_is_online(d, 110u) == 1u);

    /* 3. 无感左摇杆状态机：推杆必须先发速度 0x02D 再发状态 0x027(5)，松手立即切 IDLE(1) */
    memset(&tx, 0, sizeof(tx));
    memset(&cmd, 0, sizeof(cmd));
    cmd.enable = 1u;
    cmd.speed_scale = 1.0f;
    cmd.vx_pct = 55.0f; /* (55-10)/(100-10) = 0.5 -> 5.0 + 0.5*7.0 = 8.5 turns/s */
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 110u);
    assert(ctrl.online == 1u && ctrl.active == 1u && fabsf(ctrl.target_vel_turns_s - 8.5f) < 1e-3f);
    assert(tx.tx_cnt == 2u && tx.ids[0] == 0x02Du && tx.ids[1] == 0x027u && tx.last_state_cmd == 5u);

    /* 2ms 后心跳尚未刷新为 state=5：不得重复狂发状态帧 */
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 112u);
    assert(tx.state_tx_cnt == 1u && tx.vel_tx_cnt == 1u);

    /* 收到 state=5 心跳且过 10ms：只发速度，不再发状态帧 */
    feed_odrv_hb(&m, 1u, 0u, ODRIVE_STATE_SENSORLESS_CONTROL, 120u);
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 122u);
    assert(tx.vel_tx_cnt == 2u && tx.state_tx_cnt == 1u);

    /* 摇杆回中（<10%）：首拍立即切 IDLE(1) */
    cmd.vx_pct = 0.0f;
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 124u);
    assert(ctrl.active == 0u && tx.state_tx_cnt == 2u && tx.last_state_cmd == ODRIVE_STATE_IDLE);

    /* 4. ODrive 报错与心跳超时保护 */
    feed_odrv_hb(&m, 1u, 0x0040u, ODRIVE_STATE_IDLE, 130u);
    cmd.vx_pct = 80.0f;
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 132u);
    assert(ctrl.fault == 1u && ctrl.active == 0u);

    /* 清除报错后超 500ms 无心跳 -> 判离线 */
    feed_odrv_hb(&m, 1u, 0u, ODRIVE_STATE_IDLE, 200u);
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 750u);
    assert(ctrl.online == 0u && ctrl.active == 0u);

    /* 5. 有感闭环（state=8）支持负速度反转 */
    odrive_single_ctrl_init(&ctrl, ODRIVE_STATE_CLOSED_LOOP, 0.0f, 12.0f, 10.0f, 500u);
    memset(&tx, 0, sizeof(tx));
    feed_odrv_hb(&m, 1u, 0u, ODRIVE_STATE_CLOSED_LOOP, 800u);
    cmd.vx_pct = -55.0f;
    cmd.speed_scale = 0.5f; /* -0.5 * 12 * 0.5 = -3.0 turns/s */
    odrive_single_ctrl_step(&ctrl, &m, &cmd, 0u, 802u);
    assert(ctrl.active == 1u && fabsf(tx.last_vel_cmd - (-3.0f)) < 1e-3f);

    /* 6. 急停锁存硬拦截：禁止发转速和启动态，强制发 IDLE(1) */
    memset(&tx, 0, sizeof(tx));
    robot_estop_latch();
    assert(odrive_motor_set_vel(&m, 6.0f, 0.0f) == 0u);
    assert(tx.last_state_cmd == ODRIVE_STATE_IDLE && tx.vel_tx_cnt == 0u);
    assert(odrive_motor_set_state(&m, ODRIVE_STATE_SENSORLESS_CONTROL) == 0u);
    assert(tx.last_state_cmd == ODRIVE_STATE_IDLE);
}

int main(void)
{
    test_01_daemon_and_mask();
    test_02_wdt_multitask_health();
    test_03_dji_motor_unwrap_and_estop();
    test_04_dm_motor_and_estop_interlock();
    test_05_remote_proto_resync_deadzone_and_estop();
    test_06_robot_cmd_arbitration();
    test_07_chassis_kinematics_ramp_and_slots();
    test_08_gl_dual_home_speeds_and_safety();
    test_09_gl_soft_stop_preemption_matrix();
    test_10_suction_boot_preemption_and_estop();
    test_11_timestamp_race_and_homing_no_rebound();
    test_12_offline_pump_auto_shutoff();
    test_13_chassis_plan_a_heading_hold();
    test_14_odrive_cansimple_and_single_ctrl();

    printf("ALL 14 V2 ROBOT UNIT TEST SUITES PASSED!\n");
    return 0;
}
