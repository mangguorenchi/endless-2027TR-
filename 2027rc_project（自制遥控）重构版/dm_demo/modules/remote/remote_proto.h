#ifndef MODULES_REMOTE_PROTO_H
#define MODULES_REMOTE_PROTO_H

#include <stdint.h>
#include "daemon.h"
#include "robot_def.h"

#define REMOTE_WIRE_FRAME_LEN 18u

typedef void (*remote_estop_hook_t)(void *ctx);

typedef struct
{
    uint8_t rx_buf[REMOTE_WIRE_FRAME_LEN];
    uint8_t rx_pos;
    float deadzone_pct;

    remote_data_t data;

    /* 深度 8 的一次性按键事件环形队列（中断入队、RobotCmd_Task 消费，零丢键且完全解耦） */
    uint8_t ev_btn[REMOTE_ACTION_QUEUE_CAP];
    uint32_t ev_tick[REMOTE_ACTION_QUEUE_CAP];
    volatile uint8_t ev_head;
    volatile uint8_t ev_tail;
    volatile uint32_t ev_drop_cnt;

    daemon_t *daemon;
    remote_estop_hook_t on_estop_isr;
    void *hook_ctx;
} remote_proto_t;

void remote_proto_init(remote_proto_t *p,
                       daemon_t *daemon,
                       remote_estop_hook_t on_estop_isr,
                       void *hook_ctx);

/* 逐字节解析 18B 无线帧；完整通过帧尾与 CRC-8 校验返回 1 */
uint8_t remote_proto_feed_byte(remote_proto_t *p, uint8_t byte, uint32_t now_ms);

/* 仅清半帧（串口 FE/ORE 时调用，不误清在线标志） */
void remote_proto_reset_parser(remote_proto_t *p);

/* 串口长时间无有效帧停滞恢复时调用：清半帧并置离线 */
void remote_proto_mark_stalled(remote_proto_t *p);

void remote_proto_get_data(const remote_proto_t *p, remote_data_t *out);
uint8_t remote_proto_pop_action(remote_proto_t *p, uint8_t *out_btn, uint32_t *out_tick_ms);
uint8_t remote_proto_is_online(const remote_proto_t *p, uint32_t now_ms, uint32_t timeout_ms);

#endif /* MODULES_REMOTE_PROTO_H */
