"""Replay the actual promotion code against a single-owner pending bit."""
from pathlib import Path
import unittest
import subprocess
import tempfile

D = (Path(__file__).resolve().parents[2] / "kernel-open/nvidia-drm/nvidia_rs_drm.c").read_text()

MODEL = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v)=(x))
#define WQ_HIGHPRI 1
#define WQ_UNBOUND 2
struct drm_device { int dummy; };
struct workqueue_struct { int live; } high;
struct work_struct { int queue, refs, runs, mask; };
typedef struct { bool async_update; struct work_struct commit_work; } nv_rs_drm_atomic_state_t;
static int phase, error, busy, fail, locked, wins, seen[7];
static int nv_rs_drm_list_lock;
static struct work_struct *current_job;
static void finish(struct work_struct *w) {
    assert(w->refs && !w->runs++);
    w->queue = 0;
    w->refs--;
}
static void start(int where) {
    if (phase != where || !current_job->queue) return;
    if (where == 1) current_job->queue = 3; /* running, still owns cleanup */
    else finish(current_job);
}
static int drm_atomic_helper_commit(struct drm_device *d, nv_rs_drm_atomic_state_t *s, bool nb) {
    assert(nb);
    current_job=NULL;
    if (error) return error;
    if (s->async_update) {
        s->commit_work.runs++;
        return 0;
    }
    current_job = &s->commit_work;
    current_job->refs++;
    current_job->queue = 1;
    start(0);
    start(1);
    start(2);
    return 0;
}
static struct workqueue_struct *alloc_workqueue(const char *n, int flags, int max) {
    assert(flags == 3 && !max && !high.live);
    if (fail) return NULL;
    high.live = 1;
    return &high;
}
static bool mutex_trylock(int *m) {
    start(3);
    return locked = !busy;
}
static void mutex_unlock(int *m) { assert(locked); locked = 0; }
static bool cancel_work(struct work_struct *w) {
    assert(locked && w->refs && current_job==w);
    start(4); /* pool wins at the pending-bit race */
    if (w->queue != 1) return false;
    w->queue = 0;
    start(5); /* old worker tries after removal */
    return true;
}
static bool queue_work(struct workqueue_struct *q, struct work_struct *w) {
    assert(locked && q->live && !w->queue && w->refs == 2);
    w->queue = 2;
    wins++;
    start(6);
    return true;
}
static void destroy_workqueue(struct workqueue_struct *q) {
    assert(!locked && q->live);
    q->live = 0;
}
"""
MAIN = r"""
int main(void) {
    srand(275);
    for (int course=0; course<20000; course++) {
        nv_rs_drm_atomic_state_t jobs[16] = {0};
        int prev[2] = {-1,-1};
        nv_rs_flip_wq = NULL;
        nv_rs_flip_closed = false;
        for (int j=0; j<16; j++) {
            nv_rs_drm_atomic_state_t *s = &jobs[j];
            struct work_struct *w = &s->commit_work;
            w->refs = 1;
            w->mask = 1+rand()%3;
            phase = rand()%7;
            busy = rand()%12 == 0;
            fail = rand()%12 == 0;
            error = rand()%10 == 0 ? -1 : 0;
            s->async_update = rand()%10 == 0;
            bool on = rand()%4 != 0;
            if (j==14) nv_rs_flip_closed = true;
            /* Successful swap(true) requires previous hw_done on EACH head.
             * Allow cleanup to overlap. A failed submission cannot advance it. */
            if (!error && !s->async_update) {
                for (int h=0; h<2; h++) {
                    if (!(w->mask & (1<<h))) continue;
                    if (prev[h]>=0) {
                        struct work_struct *old = &jobs[prev[h]].commit_work;
                        if (!old->runs) {
                            assert(old->queue);
                            finish(old);
                        }
                    }
                    prev[h]=j;
                }
            }
            bool can_move = !error && !s->async_update && on && !busy &&
                            (!fail || nv_rs_flip_wq) && j<14;
            int before = wins;
            int rc = on ? nv_rs_commit_high(NULL,s) : drm_atomic_helper_commit(NULL,s,true);
            assert(rc==error && !locked);
            if (can_move) {
                seen[phase]++;
                assert(wins-before == (phase>=5));
            } else assert(wins==before);
            w->refs--; /* submitter drops after return */
            if (error || s->async_update) assert(!w->queue && !w->refs && w->runs==!error);
            else assert(w->runs + !!w->queue == 1 && w->refs == !!w->queue);
        }
        for (int j=0; j<16; j++) {
            struct work_struct *w=&jobs[j].commit_work;
            if (w->queue) finish(w);
            assert(!w->refs);
        }
        if (nv_rs_flip_wq) destroy_workqueue(nv_rs_flip_wq);
        assert(!high.live);
    }
    for (int i=0; i<7; i++) assert(seen[i]>1000);
    printf("20000 courses, 320000 submissions, %d promoted, all seven cuts passed\n", wins);
}
"""


def test_worker():
    submit = D[D.index("static int nv_rs_drm_atomic_commit("):]
    assert "if (nonblock && READ_ONCE(flip_worker_high))" in submit
    assert "else\n\t\tret = drm_atomic_helper_commit(dev, state, nonblock);" in submit
    tail = D[D.index("static void __exit nv_rs_drm_exit"):]
    order = ["nv_rs_flip_closed = true", "mutex_unlock(&nv_rs_drm_list_lock)",
             "destroy_workqueue(nv_rs_flip_wq)", "drm_atomic_helper_shutdown(", "set_drm_callbacks(NULL)"]
    pos = 0
    for marker in order:
        pos = tail.index(marker, pos) + len(marker)
    code = D[D.index("static struct workqueue_struct *nv_rs_flip_wq;"):D.index("static int nv_rs_drm_atomic_commit(")]
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "worker"
        subprocess.run(["cc", "-std=c11", "-x", "c", "-", "-o", str(exe)],
                       input=MODEL + code + MAIN, text=True, check=True)
        subprocess.run([exe], check=True)


class Replay(unittest.TestCase):
    def test_driver(self):
        test_worker()


if __name__ == "__main__":
    unittest.main()
