#ifndef MODULES_DAEMON_H
#define MODULES_DAEMON_H

#include <stdint.h>

#define DAEMON_MAX_INSTANCES 16u

typedef void (*daemon_offline_cb_t)(void *ctx);

typedef struct
{
    const char *name;
    uint32_t timeout_ms;
    volatile uint32_t last_reload_ms;
    volatile uint8_t ever_seen;
    volatile uint8_t online;
    volatile uint32_t offline_cnt;
    daemon_offline_cb_t on_offline;
    void *ctx;
    uint8_t slot_id;
} daemon_t;

/* Keil Watch 可直接查看所有注册设备的在线位图（bit i = 第 i 个实例在线） */
extern volatile uint32_t g_daemon_online_mask;

void daemon_init_all(void);
daemon_t *daemon_register(const char *name,
                          uint32_t timeout_ms,
                          daemon_offline_cb_t on_offline,
                          void *ctx);
void daemon_reload(daemon_t *d, uint32_t now_ms);
void daemon_force_offline(daemon_t *d);
uint8_t daemon_is_online(const daemon_t *d, uint32_t now_ms);
void daemon_tick(uint32_t now_ms);
uint8_t daemon_get_count(void);

#endif /* MODULES_DAEMON_H */
