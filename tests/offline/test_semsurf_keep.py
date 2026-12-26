"""Kept semaphore steps: the real wait request, queue, timer, close and suspend of nvidia_rs_drm.c on a clock of our own.

A program asks "when the counter has reached N-1, write N". RM refuses for a while. With semsurf_keep=1 the number has to be
written once, in order and soon. The kernel, RM and the card are doubles: one thread, one jiffy is 1 ms.
"""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile
import unittest

SOURCE = (Path(__file__).resolve().parents[2] / "kernel-open/nvidia-drm/nvidia_rs_drm.c").read_text()
NAMES = """
static void nv_rs_fence_job_done(
static void nv_rs_semsurf_put_wcb(
static void nv_rs_semsurf_drop_wcb_if_queued(
static void nv_rs_semsurf_wait_handoff(
static bool nv_rs_cancel_pending_waits(
static void nv_rs_semsurf_drop_wait_list(
static void nv_rs_semsurf_disarm(
static void nv_rs_semsurf_drop_queued(
static int nv_rs_semsurf_signal_retry(
static int nv_rs_semsurf_look(
static bool nv_rs_semsurf_index_pending(
static void nv_rs_semsurf_drain_fifo(
static void nv_rs_semsurf_retry_work(
static void nv_rs_semsurf_drain_pending(
static void nv_rs_semsurf_wait_cb_work(
static void nv_rs_semsurf_wait_cb_fn(
static int nv_rs_ioctl_semsurf_fence_wait(
static int nv_rs_gem_open_object(
static void nv_rs_gem_close_object(
static void nv_rs_drm_cb_gpu_suspend(
static void nv_rs_drm_cb_gpu_resume(
""".split("\n")[1:-1]


def function(name: str) -> str:
    """The definition, without its forward declaration. The file closes every function in column 0."""
    found = re.findall(re.escape(name) + r"[^;{]*\)\n\{\n.*?\n\}\n", SOURCE, re.S)
    assert len(found) == 1, (name, len(found))
    return found[0]


STAND = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef u64 ktime_t;
typedef int atomic_t;
typedef struct { int n; } refcount_t;
typedef struct { bool held; } spinlock_t;
struct mutex { bool held; };
struct completion { bool done; };
typedef int wait_queue_head_t;
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define min(a, b) ((a) < (b) ? (a) : (b))

static u64 now = 1000; /* microseconds */
static int spins;
#define ktime_get() now
#define ktime_add_ms(t, n) ((t) + (n) * 1000)
#define ktime_before(a, b) ((a) < (b))
#define msecs_to_jiffies(ms) (ms)
#define might_sleep() assert(!spins)
#define usleep_range(lo, hi) do { might_sleep(); (void)(hi); now += (lo); } while (0)

static void spin_lock(spinlock_t *l) { assert(!l->held); l->held = true; spins++; }
static void spin_unlock(spinlock_t *l) { assert(l->held); l->held = false; spins--; }
#define spin_lock_irqsave(l, f) do { (f) = 0; spin_lock(l); } while (0)
#define spin_unlock_irqrestore(l, f) do { (void)(f); spin_unlock(l); } while (0)
static void mutex_lock(struct mutex *m) { might_sleep(); assert(!m->held); m->held = true; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = false; }
#define lockdep_assert_held(m) assert((m)->held)

#define atomic_read(p) (*(p))
#define atomic_set(p, n) (*(p) = (n))
#define atomic_inc(p) (++*(p))
static void atomic_dec(atomic_t *p) { assert(*p > 0); --*p; }
static bool atomic_dec_and_test(atomic_t *p) { assert(*p > 0); return !--*p; }
static int atomic_xchg(atomic_t *p, int n) { int o = *p; *p = n; return o; }
static int atomic_cmpxchg(atomic_t *p, int o, int n) { int c = *p; *p = c == o ? n : c; return c; }
static bool atomic_add_unless(atomic_t *p, int a, int u) { bool ok = *p != u; *p += ok ? a : 0; return ok; }
#define refcount_set(r, v) ((r)->n = (v))
static void refcount_inc(refcount_t *r) { assert(r->n > 0); r->n++; }
static void refcount_dec(refcount_t *r) { assert(r->n > 1); r->n--; }
static bool refcount_dec_and_test(refcount_t *r) { assert(r->n > 0); return !--r->n; }

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(n) struct list_head n = { &(n), &(n) }
static void INIT_LIST_HEAD(struct list_head *h) { h->next = h->prev = h; }
static bool list_empty(const struct list_head *h) { return h->next == h; }
static void link_between(struct list_head *n, struct list_head *a, struct list_head *b) { b->prev = n; n->next = b; n->prev = a; a->next = n; }
#define list_add(n, h) link_between(n, h, (h)->next)
#define list_add_tail(n, h) link_between(n, (h)->prev, h)
static void list_del_init(struct list_head *e) { e->next->prev = e->prev; e->prev->next = e->next; INIT_LIST_HEAD(e); }
static void list_splice_init(struct list_head *l, struct list_head *h) {
    struct list_head *at = h;
    while (!list_empty(l)) { struct list_head *e = l->next; list_del_init(e); link_between(e, at, at->next); at = e; }
}
#define list_first_entry(h, t, m) container_of((h)->next, t, m)
#define list_for_each_entry(p, h, m) for (p = container_of((h)->next, typeof(*p), m); &p->m != (h); p = container_of(p->m.next, typeof(*p), m))
#define list_for_each_entry_safe(p, n, h, m) for (p = container_of((h)->next, typeof(*p), m), n = container_of(p->m.next, typeof(*p), m); \
    &p->m != (h); p = n, n = container_of(n->m.next, typeof(*n), m))

struct work_struct { void (*fn)(struct work_struct *); bool pending; };
struct delayed_work { struct work_struct work; bool timer; u64 due; };
struct workqueue_struct { int unused; };
static struct workqueue_struct queue, *nv_rs_fence_wq = &queue;
static struct work_struct *works[600];
static struct delayed_work *timers[8];
static int works_n;
#define INIT_WORK(w, f) ((w)->fn = (f), (w)->pending = false)
#define INIT_DELAYED_WORK(d, f) (INIT_WORK(&(d)->work, f), (d)->timer = false)
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
static bool queue_work(struct workqueue_struct *q, struct work_struct *w) {
    (void)q;
    if (w->pending) return false;
    assert(works_n < 600);
    w->pending = true;
    works[works_n++] = w;
    return true;
}
#define schedule_work(w) queue_work(NULL, w)
static bool queue_delayed_work(struct workqueue_struct *q, struct delayed_work *d, unsigned int jiffies) {
    int i = 0;
    if (d->work.pending) return false;
    if (!jiffies) return queue_work(q, &d->work);
    while (timers[i]) assert(++i < 8);
    timers[i] = d;
    d->work.pending = d->timer = true;
    d->due = now + jiffies * 1000;
    return true;
}
static bool cancel_delayed_work(struct delayed_work *d) {
    if (!d->work.pending) return false;
    if (d->timer) {
        for (int i = 0; i < 8; i++) if (timers[i] == d) timers[i] = NULL;
    } else {
        int i = 0;
        while (works[i] != &d->work) i++;
        memmove(works + i, works + i + 1, (--works_n - i) * sizeof(*works));
    }
    d->work.pending = d->timer = false;
    return true;
}
/* Every queued work, then every timer that is due, then 100 us go by. */
static void turn(void) {
    while (works_n) {
        struct work_struct *w = works[0];
        memmove(works, works + 1, --works_n * sizeof(*works));
        w->pending = false;
        w->fn(w);
        assert(!spins);
    }
    for (int i = 0; i < 8; i++) {
        struct delayed_work *d = timers[i];
        if (d && now >= d->due) { timers[i] = NULL; d->work.pending = d->timer = false; queue_work(NULL, &d->work); }
    }
    now += 100;
}
#define wake_up_all(q) ((void)(q))
#define wait_event_timeout(q, cond, j) ({ u64 end_ = now + (j) * 1000; while (!(cond) && now < end_) turn(); cond; })
#define init_completion(c) ((c)->done = false)
#define complete_all(c) ((c)->done = true)
#define wait_for_completion_timeout(c, j) ((void)(j), (c)->done)

static int late, accepted, other_lines;
static void line(const char *text) { *(strstr(text, "accepted late") ? &accepted : strstr(text, "late") ? &late : &other_lines) += 1; }
#define pr_err_ratelimited(f, ...) line(f)
#define pr_warn_ratelimited(f, ...) line(f)
#define pr_info_ratelimited(f, ...) line(f)

static int modules, allocations;
#define THIS_MODULE NULL
#define try_module_get(m) ((void)(m), ++modules)
#define module_put(m) ((void)(m), assert(modules > 0), --modules)
#define GFP_KERNEL 0
static void *kzalloc(size_t n, int g) { (void)g; might_sleep(); allocations++; return calloc(1, n); }
static void kfree(void *p) { allocations--; free(p); }

struct dma_fence;
struct dma_fence_cb { void (*fn)(struct dma_fence *, struct dma_fence_cb *); };
struct dma_fence { int refs; bool ended; struct dma_fence_cb *cb; };
static void dma_fence_put(struct dma_fence *f) { might_sleep(); assert(f->refs > 0); f->refs--; }
static int dma_fence_add_callback(struct dma_fence *f, struct dma_fence_cb *cb, void (*fn)(struct dma_fence *, struct dma_fence_cb *)) {
    if (f->ended) return -ENOENT;
    cb->fn = fn;
    f->cb = cb;
    return 0;
}
static bool dma_fence_remove_callback(struct dma_fence *f, struct dma_fence_cb *cb) { bool had = f->cb == cb; f->cb = NULL; return had; }
static void end_fence(struct dma_fence *f) {
    struct dma_fence_cb *cb = f->cb;
    f->ended = true;
    f->cb = NULL;
    spins++; /* A callback runs under the fence's lock, often in an interrupt. */
    if (cb)
        cb->fn(f, cb);
    spins--;
}

struct nv_rs_kms_semsurf { int unused; };
struct drm_device { bool unplugged; };
struct drm_gem_object { int refs; };
struct drm_file { struct drm_gem_object *obj; struct dma_fence *fence; };
enum nv_rs_gem_kind { NV_RS_GEM_FENCE_CTX = 1, NV_RS_GEM_PRIME_FENCE_CTX = 2 };
struct nv_rs_drm_device { bool semsurf_suspended; struct list_head link; struct drm_device *dev; u32 gpu_id; };
struct nv_rs_gem_object {
    struct drm_gem_object base;
    struct nv_rs_drm_device *nv_dev;
    enum nv_rs_gem_kind kind;
    struct nv_rs_kms_semsurf *semsurf;
    u64 fence_ctx_id, fence_sem_index, fence_ctx_gen;
    spinlock_t fence_signal_lock;
    struct list_head fence_signal_list, retry_link;
    struct mutex fence_signal_mutex, fence_ctx_lifecycle_lock;
    atomic_t fence_signal_err, fence_steps, fence_jobs;
    struct delayed_work fence_retry;
    bool retry_abort, fence_ctx_closing;
    wait_queue_head_t fence_idle;
    unsigned int fence_ctx_open_handles;
};
#define to_nv_gem(o) container_of(o, struct nv_rs_gem_object, base)
struct drm_nvidia_semsurf_fence_wait_params { u32 fence_context_handle; int fd; u64 pre_wait_value, post_wait_value; };
static struct drm_file file;
static void drm_gem_object_get(struct drm_gem_object *o) { assert(o->refs > 0); o->refs++; }
static void drm_gem_object_put(struct drm_gem_object *o) { might_sleep(); assert(o->refs > 0); o->refs--; }
static struct drm_gem_object *drm_gem_object_lookup(struct drm_file *f, u32 h) { (void)h; drm_gem_object_get(f->obj); return f->obj; }
#define sync_file_get_fence(fd) ((void)(fd), file.fence->refs++, file.fence)
static int dev_users;
static bool drm_dev_enter(struct drm_device *d, int *idx) {
    if (d->unplugged) return false;
    *idx = ++dev_users;
    return true;
}
static void drm_dev_exit(int idx) { assert(dev_users-- == idx); }
#define drm_kms_helper_poll_disable(d) ((void)(d))
#define drm_kms_helper_poll_enable(d) ((void)(d))
#define drm_kms_helper_hotplug_event(d) ((void)(d))
#define nv_rs_cancel_active_fences(c) ((void)(c))
static bool nv_rs_kms_semsurf_cancel_advances(struct nv_rs_kms_semsurf *s) { (void)s; return true; }
static bool nv_rs_drm_exiting, modeset;
static spinlock_t nv_rs_retry_lock, nv_rs_pending_waits_lock, nv_rs_active_fences_lock;
static struct mutex nv_rs_drm_list_lock;
static LIST_HEAD(nv_rs_retries);
static LIST_HEAD(nv_rs_pending_waits);
static LIST_HEAD(nv_rs_drm_devices);

/* RM: refuses until a moment, then takes a step and writes it once the counter is there. */
static u64 busy_until, last_ask, last_pause, written_at[600], counter;
static int refusal = -EAGAIN, asks, times_written[600];
static bool waiting[600];
static struct nv_rs_gem_object *close_during_ask;
static int nv_rs_kms_semsurf_advance(struct nv_rs_kms_semsurf *s, u64 index, u64 pre, u64 post) {
    (void)s;
    assert(index == 3 && post == pre + 1 && post < 600);
    might_sleep();
    last_pause = now - last_ask;
    last_ask = now;
    asks++;
    if (close_during_ask) close_during_ask->fence_ctx_closing = true;
    if (now < busy_until) return refusal;
    waiting[post] = true;
    for (u64 v = counter + 1; v < 600 && waiting[v]; v++) { waiting[v] = false; times_written[v]++; written_at[v] = now; counter = v; }
    return 0;
}
"""

CASES = r"""
static struct drm_device drm;
static struct nv_rs_drm_device card = { .gpu_id = 7, .dev = &drm };
static struct nv_rs_kms_semsurf surface;
static struct nv_rs_gem_object ctx;
static struct dma_fence fences[600];

static void fresh(int refuse_with, u64 busy_us) {
    memset(&ctx, 0, sizeof(ctx));
    memset(fences, 0, sizeof(fences));
    memset(times_written, 0, sizeof(times_written));
    memset(waiting, 0, sizeof(waiting));
    drm.unplugged = false;
    counter = asks = late = accepted = other_lines = 0;
    ctx.base.refs = 1;
    ctx.nv_dev = &card;
    ctx.kind = NV_RS_GEM_FENCE_CTX;
    ctx.semsurf = &surface;
    ctx.fence_sem_index = 3;
    INIT_LIST_HEAD(&ctx.fence_signal_list);
    INIT_LIST_HEAD(&ctx.retry_link);
    INIT_DELAYED_WORK(&ctx.fence_retry, nv_rs_semsurf_retry_work);
    file.obj = &ctx.base;
    assert(!nv_rs_gem_open_object(&ctx.base, &file));
    refusal = refuse_with;
    busy_until = now + busy_us;
}
/* The program: wait for this step's fence, then "at n-1 write n". */
static int ask(int n, bool ended) {
    struct drm_nvidia_semsurf_fence_wait_params p = { 1, 9, n - 1, n };
    fences[n].refs = 1;
    fences[n].ended = ended;
    file.fence = &fences[n];
    int rc = nv_rs_ioctl_semsurf_fence_wait(&drm, &p, &file);
    dma_fence_put(&fences[n]);
    return rc;
}
static void run_ms(u64 ms) { u64 end = now + ms * 1000; while (now < end) turn(); }
static void nothing_left(void) {
    for (int i = 0; i < 8; i++) assert(!timers[i]);
    assert(!dev_users);
    assert(!works_n && !ctx.fence_jobs && !ctx.fence_steps && ctx.base.refs == 1 && !modules && !allocations);
    assert(list_empty(&ctx.fence_signal_list) && list_empty(&nv_rs_retries) && list_empty(&nv_rs_pending_waits));
    for (int i = 0; i < 600; i++) assert(!fences[i].refs);
}
static void close_ctx(void) { u64 start = now; nv_rs_gem_close_object(&ctx.base, &file); assert(now - start < 20000); nothing_left(); }

/* Refused for a while: written once, and not much later than it could be. */
static void soon(void) {
    static const int refusals[] = { -EAGAIN, -ENOMEM };
    static const u64 busy[] = { 0, 300, 1000, 1500, 3000, 6000, 10000, 20000, 50000, 250000, 2000000 };
    for (unsigned r = 0; r < sizeof(refusals) / sizeof(*refusals); r++)
        for (unsigned b = 0; b < sizeof(busy) / sizeof(*busy); b++)
            for (int ended = 0; ended < 2; ended++) {
                u64 start, delay, most = 17300;
                fresh(refusals[r], 0);
                if (!ended) { assert(!ask(1, false)); end_fence(&fences[1]); }
                busy_until = now + busy[b];
                start = now;
                if (ended) assert(!ask(1, true));
                assert(now - start < 11000); /* The program is not held. */
                run_ms(busy[b] / 1000 + 30);
                assert(times_written[1] == 1);
                delay = written_at[1] - busy_until;
                if (busy[b] + 2300 < most) most = busy[b] + 2300;
                if (busy[b] && delay > most) { printf("refusal %d for %llu us: written %llu us late\n", refusals[r], (unsigned long long)busy[b], (unsigned long long)delay); abort(); }
                assert(!other_lines && late == !!busy[b] && accepted == late);
                close_ctx();
            }
}
/* Refused inside the request itself. Its successors keep their place and their silence. */
static void in_order(void) {
    fresh(-EAGAIN, 2000000);
    assert(!ask(1, true));
    turn();
    assert(asks == 1); /* The queue does not ask again at once. */
    assert(!ask(2, true) && !ask(3, false));
    end_fence(&fences[3]);
    run_ms(1990);
    assert(!counter && asks <= 1 + 5 + 2000 / 16 && ctx.fence_steps == 3);
    assert(last_pause >= 16000);
    run_ms(60);
    assert(counter == 3 && times_written[1] == 1 && times_written[2] == 1 && times_written[3] == 1);
    if (late != 1 || accepted != 1) { printf("one step was late, the log says late %d, accepted late %d\n", late, accepted); abort(); }
    assert(!other_lines && !ctx.fence_signal_err);
    close_ctx();
}
/* Never accepted: close, suspend and a close in the middle of a look end it at once. */
static void ends(void) {
    fresh(-EAGAIN, UINT64_MAX / 2);
    assert(!ask(1, true) && !ask(2, false));
    run_ms(300);
    close_ctx();

    fresh(-EAGAIN, UINT64_MAX / 2);
    assert(!ask(1, true) && !ask(2, true));
    run_ms(100);
    nv_rs_drm_cb_gpu_suspend(7);
    turn();
    nothing_left();
    asks = 0;
    ask(3, true);
    assert(!ask(4, false));
    end_fence(&fences[4]);
    run_ms(50);
    assert(!asks);
    nothing_left();
    nv_rs_drm_cb_gpu_resume(7);
    counter = 4;
    busy_until = 0;
    assert(!ask(5, true) && counter == 5);
    busy_until = UINT64_MAX / 2;
    assert(!ask(6, true));
    run_ms(100);
    nv_rs_drm_cb_gpu_suspend(7);
    nv_rs_drm_cb_gpu_resume(7); /* Back before the timer has run. */
    turn();
    nothing_left();
    close_ctx();

    fresh(-EAGAIN, UINT64_MAX / 2);
    assert(!ask(1, false));
    end_fence(&fences[1]);
    close_during_ask = &ctx;
    turn();
    close_during_ask = NULL;
    assert(asks == 1);
    nothing_left();
    ctx.fence_ctx_closing = false;
    close_ctx();
}
/* The GEM and timer still exist after unplug, but RM must not be called. */
static void unplug(void) {
    fresh(-EAGAIN, UINT64_MAX / 2);
    assert(!ask(1, true) && !ask(2, false));
    end_fence(&fences[2]);
    turn();
    assert(ctx.fence_retry.work.pending);
    int before = asks;
    drm.unplugged = true;
    busy_until = 0;
    run_ms(20);
    assert(asks == before && counter == 0);
    assert(ctx.fence_signal_err == -ENODEV);
    nothing_left();
    close_ctx();
}

/* A program with many frames in flight is not turned away. */
static void many(void) {
    fresh(-EAGAIN, 0);
    for (int n = 1; n <= 64; n++) assert(!ask(n, false));
    for (int n = 64; n >= 1; n--) end_fence(&fences[n]);
    run_ms(5);
    assert(counter == 64 && !late && !accepted && !other_lines);
    close_ctx();
}
/* Wrong arguments never become right: the step ends with a line and the next one is asked. */
static void hopeless(void) {
    fresh(-EINVAL, 1000);
    assert(!ask(1, false) && !ask(2, false));
    end_fence(&fences[1]);
    turn();
    assert(asks == 1 && other_lines == 1 && ctx.fence_signal_err == -EINVAL && !ctx.fence_retry.work.pending);
    busy_until = 0;
    end_fence(&fences[2]);
    turn();
    assert(asks == 2 && waiting[2]);
    busy_until = now + 1000;
    assert(ask(3, true) == -EINVAL);
    close_ctx();
}
int main(void) {
    assert(!semsurf_keep); /* Off unless somebody asks for it. */
    list_add_tail(&card.link, &nv_rs_drm_devices);
    nv_rs_retry_lock.held = true; /* Off: suspend asks for no lock and stops nothing. */
    nv_rs_drm_cb_gpu_suspend(7);
    nv_rs_retry_lock.held = false;
    assert(!card.semsurf_suspended);
    semsurf_keep = true;
    ONLY();
    return 0;
}
"""


class Keep(unittest.TestCase):
    def run_case(self, name: str) -> None:
        fields = re.search(r"\nstruct nv_rs_semsurf_wait_cb \{\n.*?\n\};\n", SOURCE, re.S).group(0)
        settings = "\n".join(re.findall(r"^#define NV_RS_SEMSURF_MAX_STEPS .*$|^static bool semsurf_keep.*$", SOURCE, re.M))
        text = "\n".join([f"#define ONLY {name}", STAND, settings, fields, *map(function, NAMES), CASES])
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / name
            cc = shlex.split(os.environ.get("CC", "cc"))
            subprocess.run([*cc, "-std=gnu11", "-Wall", "-Wno-unused", "-Werror=implicit-function-declaration", "-Werror=incompatible-pointer-types", "-x", "c", "-", "-o", str(exe)],
                           input=text, text=True, check=True)
            done = subprocess.run([str(exe)], text=True, capture_output=True, timeout=60)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)

    def test_a_short_refusal_gets_an_early_retry(self) -> None:
        self.run_case("soon")

    def test_refused_in_the_request_then_written_in_order(self) -> None:
        self.run_case("in_order")

    def test_close_and_suspend_end_a_refused_step(self) -> None:
        self.run_case("ends")

    def test_no_rm_call_after_unplug(self) -> None:
        self.run_case("unplug")

    def test_many_frames_in_flight(self) -> None:
        self.run_case("many")

    def test_wrong_arguments_end_the_step(self) -> None:
        self.run_case("hopeless")

    def test_a_new_context_can_be_kept(self) -> None:
        create = function("static int nv_rs_ioctl_semsurf_fence_ctx_create(")
        self.assertIn("\tif (semsurf_keep) {\n\t\tatomic_set(&nv_gem->fence_steps, 0);\n", create)
        self.assertIn("INIT_LIST_HEAD(&nv_gem->retry_link);", create)
        self.assertIn("INIT_DELAYED_WORK(&nv_gem->fence_retry, nv_rs_semsurf_retry_work);", create)


if __name__ == "__main__":
    unittest.main()
