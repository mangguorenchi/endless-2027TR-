#include "daemon.h"
#include "robot_crit.h"
#include <stddef.h>
#include <string.h>

static daemon_t s_pool[DAEMON_MAX_INSTANCES];
static uint8_t s_count = 0u;
volatile uint32_t g_daemon_online_mask = 0u;

void daemon_init_all(void)
{
    memset(s_pool, 0, sizeof(s_pool));
    s_count = 0u;
    g_daemon_online_mask = 0u;
}

daemon_t *daemon_register(const char *name,
                          uint32_t timeout_ms,
                          daemon_offline_cb_t on_offline,
                          void *ctx)
{
    daemon_t *d;
    if (s_count >= DAEMON_MAX_INSTANCES || timeout_ms == 0u)
    {
        return NULL;
    }
    d = &s_pool[s_count];
    memset(d, 0, sizeof(*d));
    d->name = (name != NULL) ? name : "unnamed";
    d->timeout_ms = timeout_ms;
    d->on_offline = on_offline;
    d->ctx = ctx;
    d->slot_id = s_count;
    s_count++;
    return d;
}

void daemon_reload(daemon_t *d, uint32_t now_ms)
{
    uint32_t irq;
    if (d == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    d->last_reload_ms = now_ms;
    d->ever_seen = 1u;
    d->online = 1u;
    g_daemon_online_mask |= (1u << d->slot_id);
    robot_irq_restore(irq);
}

void daemon_force_offline(daemon_t *d)
{
    uint32_t irq;
    if (d == NULL)
    {
        return;
    }
    irq = robot_irq_save();
    d->online = 0u;
    g_daemon_online_mask &= ~(1u << d->slot_id);
    robot_irq_restore(irq);
}

uint8_t daemon_is_online(const daemon_t *d, uint32_t now_ms)
{
    uint32_t irq;
    uint8_t ok;
    if (d == NULL)
    {
        return 0u;
    }
    irq = robot_irq_save();
    ok = (uint8_t)(d->ever_seen != 0u &&
                   d->online != 0u &&
                   robot_elapsed_ms(now_ms, d->last_reload_ms) <= d->timeout_ms);
    robot_irq_restore(irq);
    return ok;
}

void daemon_tick(uint32_t now_ms)
{
    uint8_t i;
    uint32_t mask = 0u;

    for (i = 0u; i < s_count; i++)
    {
        daemon_t *d = &s_pool[i];
        uint8_t trigger_cb = 0u;
        uint32_t irq = robot_irq_save();

        if (d->ever_seen != 0u)
        {
            uint8_t alive = (uint8_t)(robot_elapsed_ms(now_ms, d->last_reload_ms) <= d->timeout_ms);
            if (alive != 0u && d->online != 0u)
            {
                mask |= (1u << d->slot_id);
            }
            else if (d->online != 0u)
            {
                d->online = 0u;
                d->offline_cnt++;
                trigger_cb = 1u;
            }
        }
        robot_irq_restore(irq);

        if (trigger_cb != 0u && d->on_offline != NULL)
        {
            d->on_offline(d->ctx);
        }
    }

    g_daemon_online_mask = mask;
}

uint8_t daemon_get_count(void)
{
    return s_count;
}
