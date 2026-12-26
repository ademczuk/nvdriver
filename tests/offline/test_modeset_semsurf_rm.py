"""Offline host-compiled tests for RM-backed 0x00da semsurf waiters and signaling."""

from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
MODESET_C = ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"


def extract_function(source: str, signature_prefix: str) -> str:
    pattern = re.compile(
        rf"(?m)^{re.escape(signature_prefix)}[^;]*?\n\{{[\s\S]*?\n\}}$"
    )
    match = pattern.search(source)
    if match is None:
        raise AssertionError(f"function not found: {signature_prefix}")
    return match.group(0)


class ModesetSemSurfRmTests(unittest.TestCase):
    def test_rm_backed_and_local_semsurf_lifecycle(self) -> None:
        source = MODESET_C.read_text(encoding="utf-8")
        fns = "\n\n".join(
            extract_function(source, sig)
            for sig in (
                "static u32 kms_rm_control(",
                "static struct nv_rs_kms_semsurf *kms_semsurf_create(",
                "static void kms_semsurf_waiter_put(",
                "static void kms_semsurf_rm_callback_ex(",
                "static bool kms_semsurf_release(",
                "static void kms_semsurf_defer(",
                "static void kms_semsurf_destroy(",
                "static u64 kms_semsurf_read(",
                "static void kms_semsurf_link_local(",
                "static void kms_semsurf_unlink_local(",
                "static void kms_semsurf_publish_unlock(",
                "static int kms_semsurf_signal(",
                "static int kms_semsurf_arm(",
                "int nv_rs_kms_semsurf_advance(",
                "static int kms_semsurf_register_waiter(",
                "static bool kms_semsurf_cancel_one(",
                "static bool kms_semsurf_cancel_waiter(",
                "static bool kms_semsurf_drain_cancels(",
                "static void kms_semsurf_retire_work(",
                "static void kms_semsurf_wait_retirements(",
                "bool nv_rs_kms_semsurf_cancel_advances(",
            )
            if sig in source
        )

        harness = (
            "\n".join(
                line for line in source.splitlines()
                if line.startswith("#define NVC370_CMD_GET_CHANNEL_INFO ")
            )
            + r"""
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;
typedef void (*nv_rs_kms_semsurf_cb_t)(void *ctx);

#define GFP_KERNEL 0
#define kvcalloc(n, size, gfp) calloc(n, size)
#define PAGE_SIZE 4096
#define min_t(t, a, b) ((a) < (b) ? (a) : (b))
#define spin_lock_init(l) (*(l) = 0)
#define INIT_DELAYED_WORK(dw, fn) ((dw)->work.dummy = 1)
#define NV_KMS_IMP_QUERY 0xc3720101U
#define NV_RM_OP_CONTROL 54
#define NV0073_CMD_DP_CTRL 1
#define NV0073_CMD_DP2X_LINK_TRAINING_CTRL 2
#define NV0073_DP_CTRL_UNSET 3
static size_t plain_warnings;
static char plain_line[128];
#define pr_warn(...) do { \
    ++plain_warnings; \
    snprintf(plain_line, sizeof(plain_line), __VA_ARGS__); \
} while (0)
struct nv_rm_op_control_cmd {
    u32 op, pad, h_client, h_object, cmd, flags;
    u64 params;
    u32 params_size, status;
};
static const char *info;
static const char *last_warning;
static bool keep;
static bool nv_rs_rmapi_semsurf_keep(void) { return keep; }
#define pr_info_once(line) (info = (line))
#define NV_KMS_H_DEVICE    0x00080001U
#define NV_KMS_H_SUBDEVICE 0x00080002U
#define NV_SEMSURF_CMD_REGISTER_WAITER   0x00da0003U
#define NV_SEMSURF_CMD_SET_VALUE         0x00da0004U
#define NV_SEMSURF_CMD_UNREGISTER_WAITER 0x00da0005U
#define NV_ERR_NO_MEMORY 0x51U
#define NV_ERR_BUSY_RETRY                0x00000003U
#define NV_RM_STATUS_ALREADY_SIGNALLED   0x0000007bU

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(name) struct list_head name = { &(name), &(name) }
static inline void INIT_LIST_HEAD(struct list_head *l) { l->next = l; l->prev = l; }
static inline void list_add_tail(struct list_head *n, struct list_head *h) {
    n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n;
}
static inline void list_del_init(struct list_head *e) {
    e->prev->next = e->next; e->next->prev = e->prev; INIT_LIST_HEAD(e);
}
static inline void list_splice_init(struct list_head *l, struct list_head *h) {
    if (l->next == l) return;
    l->next->prev = h; l->prev->next = h->next;
    h->next->prev = l->prev; h->next = l->next;
    INIT_LIST_HEAD(l);
}
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
static unsigned visits;
#define list_for_each_entry_safe(pos, n, head, member) \
    for (pos = container_of((head)->next, typeof(*pos), member), \
         n = container_of(pos->member.next, typeof(*pos), member); \
         &pos->member != (head) && (++visits, 1); \
         pos = n, n = container_of(n->member.next, typeof(*n), member))

typedef int spinlock_t;
#define spin_lock_irqsave(l, f) do { (void)(l); (f) = 0; } while (0)
#define spin_unlock_irqrestore(l, f) do { (void)(l); (void)(f); } while (0)
typedef struct { int v; } refcount_t;
static inline void refcount_set(refcount_t *r, int v) { r->v = v; }
static inline void refcount_inc(refcount_t *r) { r->v++; }
static inline bool refcount_dec_and_test(refcount_t *r) { assert(r->v > 0); return --r->v == 0; }
typedef struct { long v; } atomic_long_t;
#define ATOMIC_LONG_INIT(x) { (x) }
static inline long atomic_long_inc_return(atomic_long_t *a) { return ++a->v; }
static int live_allocs;
static void *kzalloc(size_t sz, int gfp) { (void)gfp; live_allocs++; return calloc(1, sz); }
static void kfree(void *p) { if (p) { live_allocs--; free(p); } }
static void kvfree(void *p) { free(p); }

struct nv_rs_kms_device { int refcount; };
static int modules, warnings, free_status;
static unsigned long now;
static struct delayed_work { struct work_struct { int dummy; } work; } *pending_work;
#define ktime_get() now
#define ktime_add_ms(t, n) ((t) + (n) * 1000)
#define ktime_before(t, end) ((t) < (end))
typedef unsigned long ktime_t;
#define msecs_to_jiffies(n) (n)
#define mutex_lock(l) ((void)0)
#define mutex_unlock(l) ((void)0)
#define __module_get(m) (++modules)
#define module_put(m) assert(--modules >= 0)
#define pr_warn_ratelimited(fmt, ...) (last_warning = (fmt), ++warnings)
#define queue_delayed_work(q, w, d) do { assert(!pending_work && (d)); pending_work = (w); } while (0)
#define atomic_inc(a) (++*(a))
#define atomic_dec_and_test(a) (!--*(a))
#define atomic_read(a) (*(a))
#define wake_up_all(w) ((void)0)
#define wait_event_timeout(q, pred, t) ((pred) ? (t) : 0)
static int kms_semsurf_retirements __attribute__((unused));
static inline __attribute__((unused)) void kms_close_device(struct nv_rs_kms_device *dev) {
    assert(--dev->refcount >= 0);
}

struct nv_rs_rm_kernel_cb_ex {
    void (*func)(void *arg, void *data, u32 h_event, u32 data_val, u32 status);
    void *arg;
};
struct nv_rs_kms_semsurf_waiter {
    struct list_head link;
    struct nv_rs_kms_semsurf *ss;
    struct nv_rs_rm_kernel_cb_ex kcb;
    refcount_t refs;
    unsigned long id;
    u64 index;
    u64 wait_value;
    u64 post;
    nv_rs_kms_semsurf_cb_t cb;
    void *ctx;
    bool armed;
    bool rm_backed;
    bool cancel_pending;
};
static atomic_long_t nv_rs_kms_waiter_id_gen = ATOMIC_LONG_INIT(0);
struct nv_rs_kms_semsurf {
    spinlock_t lock;
    u64 *values;
    u64 count;
    u32 rm_client;
    u32 rm_semsurf_handle;
    u32 rm_sem_mem_handle;
    u32 rm_max_mem_handle;
    struct list_head waiters;
    struct nv_rs_kms_semsurf_waiter *last_advance;
    struct delayed_work retire_work;
    struct nv_rs_kms_device *destroy_dev;
    bool retiring;
    bool cancel_advances;
};

static struct nv_rs_rm_kernel_cb_ex *race;
static u32 next_ctrl_rc;
static unsigned claimed_writes, retry_sleeps;
static void usleep_range(unsigned lo, unsigned hi) { assert(lo && hi >= lo); retry_sleeps++; now += lo; assert(retry_sleeps < 1000); }
static int next_read_rc;
static u64 rm_slots[8];
static u32 last_ctrl_cmd, last_ctrl_size;
static u64 last_ctrl_words[4];
static u32 free_order[8];
static int free_count;

static u32 control(u32 h_client, u32 h_object, u32 cmd, void *params, u32 size)
{
    assert(h_client == 0xc1d00001U && h_object == 0x000b0001U);
    last_ctrl_cmd = cmd;
    last_ctrl_size = size;
    memset(last_ctrl_words, 0, sizeof(last_ctrl_words));
    memcpy(last_ctrl_words, params, size <= sizeof(last_ctrl_words) ? size : sizeof(last_ctrl_words));
    if (cmd == NV_SEMSURF_CMD_SET_VALUE && next_ctrl_rc == 0U && last_ctrl_words[0] < 8ULL)
        rm_slots[last_ctrl_words[0]] = last_ctrl_words[1];
    if (cmd == NV_SEMSURF_CMD_UNREGISTER_WAITER && race) {
        race->func(race->arg, NULL, 0, 0, 0);
        race = NULL;
    }
    if (cmd == NV_SEMSURF_CMD_UNREGISTER_WAITER && claimed_writes) {
        claimed_writes--;
        return NV_ERR_BUSY_RETRY;
    }
    return next_ctrl_rc;
}

static void nv_rs_modeset_op(void *sp, struct nv_rm_op_control_cmd *c)
{
    c->status = control(c->h_client, c->h_object, c->cmd, (void *)(uintptr_t)c->params, c->params_size);
}

static int nv_rs_modeset_read_semsurf(u32 h_client, u32 h_semsurf, u64 index, u64 *out_value)
{
    assert(h_client == 0xc1d00001U && h_semsurf == 0x000b0001U);
    if (next_read_rc != 0)
        return next_read_rc;
    if (index >= 8ULL)
        return -EINVAL;
    *out_value = rm_slots[index];
    return 0;
}

static struct nv_rs_rm_kernel_cb_ex *late;
static void *late_callback(void *arg)
{
    struct nv_rs_rm_kernel_cb_ex *cb = arg;
    assert(live_allocs == 2 && modules == 1);
    cb->func(cb->arg, NULL, 0, 0, 0);
    return NULL;
}
static void kms_rm_free(u32 h_client, u32 h_parent, u32 h_obj)
{
    (void)h_client; (void)h_parent;
    if (late) {
        /* Model the RM barrier while the callback still owns its reference. */
        pthread_t thread;
        assert(h_obj == 0x000b0001U);
        assert(!pthread_create(&thread, NULL, late_callback, late));
        assert(!pthread_join(thread, NULL));
        late = NULL;
    }
    assert(free_count < 8);
    free_order[free_count++] = h_obj;
}

#define kms_rm_free_status(c, p, h) (free_status ? free_status : (kms_rm_free(c, p, h), 0))
"""
            + fns
            + ("""
#define RETIRE_STEP() do { struct delayed_work *dw = pending_work; assert(dw); pending_work = NULL; kms_semsurf_retire_work(&dw->work); } while (0)
#define EXIT_WAIT() kms_semsurf_wait_retirements()
""" if "kms_semsurf_retire_work(" in source else """
#define RETIRE_STEP() abort()
#define EXIT_WAIT() abort()
""")
            + r"""

static int cb_fired;
static void *cb_ctx_seen;
static void test_cb(void *ctx) { cb_fired++; cb_ctx_seen = ctx; }

int main(void)
{
    struct nv_rs_kms_device dev = { 0 };
    struct nv_rs_kms_semsurf *ss = kms_semsurf_create(&dev, 4 * sizeof(u64));
    ss->rm_client = 0xc1d00001U;
    ss->rm_semsurf_handle = 0x000b0001U;
    ss->rm_sem_mem_handle = 0x000b0002U;
    ss->rm_max_mem_handle = 0x000b0003U;
    INIT_LIST_HEAD(&ss->waiters);

    /* 1. REGISTER_WAITER -> NV_OK (0) then simulated GPU IRQ fires kcb.func. */
    struct nv_rs_kms_semsurf_waiter *w = NULL;
    next_ctrl_rc = 0U;
    assert(kms_semsurf_register_waiter(ss, 2, 42, test_cb, (void *)0x1234, &w) == 0);
    assert(w != NULL);
    assert(last_ctrl_cmd == NV_SEMSURF_CMD_REGISTER_WAITER && last_ctrl_size == 32U);
    assert(last_ctrl_words[0] == 2ULL && last_ctrl_words[1] == 42ULL && last_ctrl_words[2] == 0ULL);
    struct nv_rs_rm_kernel_cb_ex *kcb = (struct nv_rs_rm_kernel_cb_ex *)(uintptr_t)last_ctrl_words[3];
    assert(kcb && kcb->func == kms_semsurf_rm_callback_ex);
    kcb->func(kcb->arg, NULL, 0, 0, 0);
    assert(cb_fired == 1 && cb_ctx_seen == (void *)0x1234);

    /* 2. REGISTER_WAITER -> NV_ERR_ALREADY_SIGNALLED (0x7b) returns 1 and frees waiter. */
    w = (void *)0xdead;
    next_ctrl_rc = NV_RM_STATUS_ALREADY_SIGNALLED;
    assert(kms_semsurf_register_waiter(ss, 2, 42, test_cb, NULL, &w) == 1);
    assert(w == NULL);

    if (plain_warnings || warnings) {
        fprintf(stderr, "plain REGISTER_WAITER logged an already signalled wait\n");
        return 1;
    }

    /* A busy reply must not consume the warning for the next refusal. */
    u64 params[4] = { 2, 42, 0, 0 };
    const u32 refused[] = { NV_ERR_BUSY_RETRY, 0x57U, NV_ERR_NO_MEMORY, 0x2cU, 0xffffU };
    for (size_t i = 0; i < sizeof(refused) / sizeof(refused[0]); ++i) {
        char expected[sizeof(plain_line)];
        next_ctrl_rc = refused[i];
        assert(kms_rm_control(ss->rm_client, ss->rm_semsurf_handle,
                              NV_SEMSURF_CMD_REGISTER_WAITER, params, sizeof(params)) == refused[i]);
        snprintf(expected, sizeof(expected),
                 "nvidia_rs_modeset: RM_CONTROL cmd=0xda0003 st=%#x size=32\n", refused[i]);
        if (plain_warnings != i + 1 || warnings || strcmp(plain_line, expected)) {
            fprintf(stderr, "expected ordinary warning %zu: %s", i + 1, expected);
            return 1;
        }
    }
    plain_warnings = 0;
    next_ctrl_rc = NV_RM_STATUS_ALREADY_SIGNALLED;
    params[2] = 43;
    assert(kms_rm_control(ss->rm_client, ss->rm_semsurf_handle,
                          NV_SEMSURF_CMD_REGISTER_WAITER, params, sizeof(params)) == next_ctrl_rc);
    assert(!plain_warnings && !warnings);

    /* Neither a short request nor another command is a plain wait. */
    assert(kms_rm_control(ss->rm_client, ss->rm_semsurf_handle,
                          NV_SEMSURF_CMD_REGISTER_WAITER, params, 16) == next_ctrl_rc);
    assert(kms_rm_control(ss->rm_client, ss->rm_semsurf_handle,
                          NV_SEMSURF_CMD_SET_VALUE, params, 16) == next_ctrl_rc);
    assert(plain_warnings == 2 && !warnings);

    /* 3. REGISTER_WAITER -> NV_OK, then CANCEL succeeds via 0x00da0005. */
    next_ctrl_rc = 0U;
    assert(kms_semsurf_register_waiter(ss, 3, 99, test_cb, (void *)0x5678, &w) == 0);
    assert(kms_semsurf_cancel_waiter(ss, w) == true);
    assert(last_ctrl_cmd == NV_SEMSURF_CMD_UNREGISTER_WAITER && last_ctrl_size == 24U);
    assert(last_ctrl_words[0] == 3ULL && last_ctrl_words[1] == 99ULL);

    /* 4. CANCEL racing with in-flight callback (0x00da0005 returns 0x57): returns false,
     *    waiter stays alive until callback executes without UAF. */
    next_ctrl_rc = 0U;
    assert(kms_semsurf_register_waiter(ss, 1, 7, test_cb, (void *)0x9999, &w) == 0);
    kcb = (struct nv_rs_rm_kernel_cb_ex *)(uintptr_t)last_ctrl_words[3];
    next_ctrl_rc = 0x57U;
    assert(kms_semsurf_cancel_waiter(ss, w) == false);
    kcb->func(kcb->arg, NULL, 0, 0, 0);
    assert(cb_fired == 2 && cb_ctx_seen == (void *)0x9999);

    /* A failed ordinary cancel keeps callback ownership, just like a lost race.
     * Its retry must leave unrelated automatic advances alone until close. */
    next_ctrl_rc = 0;
    assert(nv_rs_kms_semsurf_advance(ss, 1, 21, 22) == 0);
    assert(kms_semsurf_register_waiter(ss, 1, 7, test_cb, (void *)0x8888, &w) == 0);
    next_ctrl_rc = 0x51;
    assert(!kms_semsurf_cancel_waiter(ss, w));
    assert(pending_work && cb_fired == 2);
    next_ctrl_rc = 0;
    RETIRE_STEP();
    assert(!pending_work && cb_fired == 3 && cb_ctx_seen == (void *)0x8888);
    assert(live_allocs == 2 && nv_rs_kms_semsurf_cancel_advances(ss));

    /* 5. SET_VALUE (0x00da0004) forwards to RM, kms_semsurf_read reads RM backing,
     *    and BUSY_RETRY maps to -EAGAIN. */
    next_ctrl_rc = 0U;
    next_read_rc = 0;
    assert(kms_semsurf_signal(ss, 2, 100) == 0);
    assert(last_ctrl_cmd == NV_SEMSURF_CMD_SET_VALUE && last_ctrl_size == 16U);
    assert(last_ctrl_words[0] == 2ULL && last_ctrl_words[1] == 100ULL);
    assert(kms_semsurf_read(ss, 2) == 100ULL);
    assert(kms_semsurf_read(ss, 0) == 0ULL);
    /* RM-backed read consults RM even past local ss->count (ss->count == 4). */
    rm_slots[6] = 777ULL;
    assert(kms_semsurf_read(ss, 6) == 777ULL);
    next_read_rc = -EAGAIN;
    assert(kms_semsurf_read(ss, 2) == 0ULL);
    next_read_rc = 0;
    next_ctrl_rc = NV_ERR_BUSY_RETRY;
    assert(kms_semsurf_signal(ss, 2, 101) == -EAGAIN);

    /* Imported waits must register the pair, even if the input fence is ready. */
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == -EAGAIN);
    next_ctrl_rc = 0U;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == 0);
    assert(last_ctrl_cmd == NV_SEMSURF_CMD_REGISTER_WAITER && last_ctrl_size == 32U);
    assert(last_ctrl_words[0] == 2 && last_ctrl_words[1] == 101);
    assert(last_ctrl_words[2] == 102 && last_ctrl_words[3] != 0);
    assert(info && strstr(info, "advance accepted") && !strstr(info, "held back"));
    u64 cookie = last_ctrl_words[3];
    warnings = 0;
    next_ctrl_rc = NV_ERR_BUSY_RETRY;
    assert(!nv_rs_kms_semsurf_cancel_advances(ss));
    assert(now >= 5000 && now <= 20000 && warnings == 1 && live_allocs == 2);
    assert(pending_work && modules == 1);
    /* Reopen must not run a second unregister while the worker owns retirement. */
    next_ctrl_rc = 0;
    assert(!nv_rs_kms_semsurf_cancel_advances(ss));
    assert(live_allocs == 2);
    RETIRE_STEP();
    assert(!pending_work && !modules && live_allocs == 1);
    retry_sleeps = 0;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == 0);
    cookie = last_ctrl_words[3];
    claimed_writes = 2;
    next_ctrl_rc = 0;
    assert(nv_rs_kms_semsurf_cancel_advances(ss));
    assert(last_ctrl_cmd == NV_SEMSURF_CMD_UNREGISTER_WAITER);
    assert(last_ctrl_words[0] == 2 && last_ctrl_words[1] == 101);
    assert(last_ctrl_words[2] == cookie);
    assert(!claimed_writes && retry_sleeps == 2);

    /* A completed write may still have a callback in flight. */
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == 0);
    kcb = (struct nv_rs_rm_kernel_cb_ex *)(uintptr_t)last_ctrl_words[3];
    claimed_writes = 1;
    next_ctrl_rc = 0x57U;
    assert(nv_rs_kms_semsurf_cancel_advances(ss));
    assert(!claimed_writes && retry_sleeps == 3);
    kcb->func(kcb->arg, NULL, 0, 0, 0);
    assert(ss->waiters.next == &ss->waiters);
    next_ctrl_rc = NV_ERR_NO_MEMORY;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == -ENOMEM);
    for (int enabled = 0; enabled <= 1; enabled++) {
        keep = enabled;
        last_warning = NULL;
        next_ctrl_rc = 0x2c;
        assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == -EIO);
        assert(last_warning && strstr(last_warning, enabled ? "index=" : "cmd="));
    }
    keep = false;
    next_ctrl_rc = NV_RM_STATUS_ALREADY_SIGNALLED;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 101, 102) == 0);
    next_ctrl_rc = 0;
    assert(rm_slots[2] == 100);
    info = NULL;
    unsigned long before = nv_rs_kms_waiter_id_gen.v;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 102, 102) == -EINVAL);
    assert(nv_rs_kms_semsurf_advance(ss, 2, 103, 102) == -EINVAL);

    assert(!info && nv_rs_kms_waiter_id_gen.v == before && live_allocs == 1);

    /* 5b. Non-RM local surface continues to use ss->values directly. */
    struct nv_rs_kms_semsurf *local = kzalloc(sizeof(*local), GFP_KERNEL);
    local->values = calloc(2, sizeof(u64));
    local->count = 2;
    INIT_LIST_HEAD(&local->waiters);
    assert(kms_semsurf_signal(local, 1, 55) == 0);
    assert(kms_semsurf_read(local, 1) == 55ULL);
    assert(kms_semsurf_read(local, 2) == 0ULL);
    assert(nv_rs_kms_semsurf_advance(local, 1, 56, 57) == 0);
    assert(kms_semsurf_read(local, 1) == 55ULL);
    assert(nv_rs_kms_semsurf_advance(local, 1, 55, 56) == 0);
    assert(kms_semsurf_read(local, 1) == 57ULL);
    assert(nv_rs_kms_semsurf_advance(local, 1, 58, 59) == 0);
    assert(nv_rs_kms_semsurf_cancel_advances(local));
    assert(kms_semsurf_signal(local, 1, 58) == 0);
    assert(kms_semsurf_read(local, 1) == 58ULL);
    assert(nv_rs_kms_semsurf_advance(local, 1, 55, 57) == 0);
    assert(kms_semsurf_read(local, 1) == 58ULL);
    visits = 0;
    for (u64 i = 20000; i; --i)
        assert(nv_rs_kms_semsurf_advance(local, 0, i, i + 1) == 0);
    assert(visits <= 20000);
    visits = 0;
    assert(nv_rs_kms_semsurf_advance(local, 0, 0, 1) == 0);
    assert(visits == 40000); /* once to publish and once to release */
    assert(kms_semsurf_read(local, 0) == 20001);
    assert(!local->last_advance);
    visits = 0;
    for (u64 i = 20002; i <= 40001; ++i)
        assert(nv_rs_kms_semsurf_advance(local, 0, i, i + 1) == 0);
    assert(visits == 0);
    assert(kms_semsurf_signal(local, 0, 20002) == 0);
    assert(kms_semsurf_read(local, 0) == 40002 && !local->last_advance);
    assert(nv_rs_kms_semsurf_advance(local, 0, 40003, 40004) == 0);
    assert(nv_rs_kms_semsurf_advance(local, 1, 60, 61) == 0);
    assert(kms_semsurf_signal(local, 0, 40003) == 0);
    assert(local->last_advance && local->last_advance->index == 1);
    assert(nv_rs_kms_semsurf_cancel_advances(local) && !local->last_advance);
    kms_semsurf_destroy(&dev, local);

    warnings = 0;
    /* A hard error takes exactly the same path. Callback can win during retry. */
    assert(nv_rs_kms_semsurf_advance(ss, 1, 7, 9) == 0);
    kcb = (void *)(uintptr_t)last_ctrl_words[3];
    next_ctrl_rc = 0x51;
    assert(!nv_rs_kms_semsurf_cancel_advances(ss));
    RETIRE_STEP();
    assert(pending_work && modules == 1 && warnings == 1);
    race = kcb; /* Callback drops list ref inside unregister, before lookup put. */
    RETIRE_STEP();
    assert(!race);
    assert(!modules && !pending_work && nv_rs_kms_semsurf_cancel_advances(ss));
    next_ctrl_rc = 0;
    assert(nv_rs_kms_semsurf_advance(ss, 2, 9, 10) == 0);
    late = (void *)(uintptr_t)last_ctrl_words[3];
    next_ctrl_rc = 0x57;
    assert(nv_rs_kms_semsurf_cancel_advances(ss));
    next_ctrl_rc = 0;
    assert(nv_rs_kms_semsurf_advance(ss, 1, 9, 10) == 0);
    next_ctrl_rc = 0x51;
    assert(!nv_rs_kms_semsurf_cancel_advances(ss));

    /* 6. Destroy frees rm_semsurf_handle FIRST before memory handles and leaks 0 allocations. */
    kms_semsurf_destroy(&dev, ss);
    assert(dev.refcount == 1 && !free_count && modules == 1);
    RETIRE_STEP();
    assert(pending_work && !free_count && live_allocs == 3);
    EXIT_WAIT();
    assert(warnings == 3 && modules == 1);
    next_ctrl_rc = 0;
    free_status = 0x51;
    RETIRE_STEP();
    assert(pending_work && live_allocs == 2 && !free_count && late);
    free_status = 0;
    RETIRE_STEP();
    assert(!dev.refcount && !pending_work && !modules && !late);
    EXIT_WAIT();
    assert(warnings == 3);
    assert(free_count == 3);
    assert(free_order[0] == 0x000b0001U);
    assert(live_allocs == 0);
    return 0;
}
"""
        )

        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "test_semsurf_rm"
            subprocess.run(
                ["cc", "-Wall", "-Werror", "-pthread", "-x", "c", "-", "-o", str(exe)],
                input=harness,
                text=True,
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
