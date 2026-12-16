// Exercise the firmware GPIO handlers with a simulated clock, pin and queue.
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/basecmd.h"

#define __COMMAND_H
#define __CTR_H
#define __noreturn
#include "../src/sched.h"
#define DECL_COMMAND(func, msg)
#undef DECL_SHUTDOWN
#define DECL_SHUTDOWN(func)
#define container_of(ptr, type, field) \
    ((type *)((char *)(ptr) - offsetof(type, field)))
static jmp_buf failed;
static const char *reason;
static uint32_t now, ack;
static int level;
#define shutdown(msg) do { reason = msg; longjmp(failed, 1); } while (0)
#define sendf(format, oid, deadline) (ack = (deadline))
#define irq_disable()
#define irq_enable()
#define timer_from_us(us) (us)
static uint32_t timer_read_time(void) { return now; }
#define timer_is_before(a, b) ((int32_t)((a) - (b)) < 0)
struct gpio_out { int pin; };
static struct gpio_out gpio_out_setup(int pin, int value) {
    struct gpio_out result = { pin };
    level = value;
    return result;
}
#define gpio_out_write(pin, value) (level = !!(value))
#define gpio_out_toggle_noirq(pin) (level = !level)
#include "../src/gpiocmds.c"

static struct digital_out_s output;
static struct digital_move moves[16];
static int used, freed;
static struct timer *removed;
void sched_add_timer(struct timer *t) {}
void sched_del_timer(struct timer *t) { removed = t; }
void *alloc_chunk(size_t size) { return calloc(1, size); }
void *oid_alloc(uint8_t id, void *type, uint16_t size) { return &output; }
void *oid_lookup(uint8_t id, void *type) { return &output; }
void *oid_next(uint8_t *id, void *type) {
    return ++*id ? NULL : &output;
}
void *move_alloc(void) { return &moves[used++]; }
void move_free(void *m) { freed++; }
void move_queue_setup(struct move_queue_head *q, int size) {}
void move_queue_clear(struct move_queue_head *q) { q->first = q->last = NULL; }
int move_queue_empty(struct move_queue_head *q) { return !q->first; }
struct move_node *move_queue_first(struct move_queue_head *q) {
    return q->first;
}
int move_queue_push(struct move_node *node, struct move_queue_head *q) {
    int first = !q->first;
    if (first)
        q->first = node;
    else
        q->last->next = node;
    q->last = node;
    return first;
}
struct move_node *move_queue_pop(struct move_queue_head *q) {
    struct move_node *node = q->first;
    q->first = node->next;
    return node;
}

#define EXPECT_SHUTDOWN(action, msg) do {       \
    if (!setjmp(failed)) {                      \
        action;                                 \
        abort();                                \
    }                                           \
    if (strcmp(reason, msg)) {                  \
        fprintf(stderr, "Got %s, expected %s\n", reason, msg); \
        abort();                                \
    }                                           \
    digital_out_shutdown();                     \
    assert(!level);                             \
    assert(!output.watchdog || !output.watchdog->active); \
    assert(move_queue_empty(&output.mq));       \
} while (0)

static void heartbeat(uint32_t deadline) {
    uint32_t msg[] = { 7, deadline };
    command_laser_heartbeat(msg);
    assert(ack == deadline);
}
static void queue(uint32_t when, uint32_t ticks) {
    uint32_t msg[] = { 7, when, ticks };
    command_queue_digital_out(msg);
}
int main(void) {
    uint32_t config[] = { 7, 0, 0, 0, 500000 };
    uint32_t cycle[] = { 7, 1000 };
    command_config_digital_out(config);
    command_set_digital_out_pwm_cycle(cycle);
    // Ordinary outputs still work without a heartbeat.
    queue(100, 1000);
    digital_load_event(&output.timer);
    assert(level);
    digital_out_shutdown();
    uint32_t cancel[] = { 7, 42 };
    EXPECT_SHUTDOWN(command_laser_cancel(cancel), "Invalid laser cancel output");
    command_config_laser_watchdog(config);
    struct timer *expiry = &output.watchdog->timer;
    queue(200, 500);
    EXPECT_SHUTDOWN(digital_load_event(&output.timer),
                    "Laser output without host heartbeat");
    heartbeat(500000);
    // Cancel both scheduled edges before the first one executes.
    int before = freed;
    queue(100000, 500);
    queue(350000, 0);
    command_laser_cancel(cancel);
    assert(removed == &output.timer && !level && !output.flags);
    assert(move_queue_empty(&output.mq) && freed == before + 2);
    assert(ack == 42 && output.watchdog->active);
    // Stop a running pulse and discard the queued end without a delay.
    queue(100000, 500);
    queue(350000, 0);
    now = 100000;
    digital_load_event(&output.timer);
    assert(level);
    removed = NULL;
    command_laser_cancel(cancel);
    assert(removed == &output.timer && !level && !output.flags);
    assert(move_queue_empty(&output.mq) && freed == before + 4);
    command_laser_cancel(cancel);
    assert(!level && freed == before + 4);
    heartbeat(600000);
    queue(200000, 500);
    queue(500000, 500);
    queue(800000, 0);
    now = 200000;
    digital_load_event(&output.timer);
    assert(level && expiry->waketime == 600000);
    // A low phase of software PWM is still an active output.
    digital_toggle_event(&output.timer);
    assert(!level);
    now = 600000;
    EXPECT_SHUTDOWN(expiry->func(expiry), "Laser host watchdog expired");
    heartbeat(1100000);
    queue(1200000, 500);
    now = 1100000;
    EXPECT_SHUTDOWN(expiry->func(expiry), "Laser host watchdog expired");
    EXPECT_SHUTDOWN(heartbeat(now - 1), "Invalid laser heartbeat deadline");
    EXPECT_SHUTDOWN(heartbeat(now + 600000),
                    "Invalid laser heartbeat deadline");
    now = UINT32_MAX - 100000;
    heartbeat(now + 500000);
    assert(expiry->waketime == 399999);
    now = expiry->waketime;
    assert(expiry->func(expiry) == SF_DONE);
    assert(!output.watchdog->active && !level);
    free(output.watchdog);
    return 0;
}
