"""Run the main module's wake checker with a fake clock, workqueue and Rust pumps."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]

HEAD = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <stdlib.h>
#include <pthread.h>
typedef unsigned long long u64;
typedef unsigned int u32, __poll_t;
typedef int poll_table;
struct file { int f_flags; void *private_data; };
struct nv_rs_rmapi_file { bool wait, event_lock, event_queue; unsigned long events; u64 wake_round; };
#define NV_RS_RMAPI_MAX_GPUS 3
static struct nv_rs_rmapi_gpu_node {
    bool live;
    u32 gpu_id, generation;
    void *owner;
} nv_rs_rmapi_gpu_nodes[NV_RS_RMAPI_MAX_GPUS] = {{true,7,1,NULL},{true,8,2,NULL}};
static bool nv_rs_rmapi_gpu_dev_lock, nv_rs_rmapi_lock, nv_rs_rmapi_events_stopping;
static void *nv_rs_rmapi_state = &nv_rs_rmapi_lock;
static bool sleeping, runtime_asleep, resume_failed;
static void *nv_rs_gpu_owner_state(void *p) {return p;}
bool nv_rs_gpu_pm_is_suspended(const void *p) {return p && sleeping;}
bool nv_rs_gpu_pm_is_runtime_suspended(const void *p) {return p && runtime_asleep;}
bool nv_rs_gpu_pm_has_resume_failed(const void *p) {return p && resume_failed;}
static u64 now = 1000000000;
static unsigned delay, drains, nudges, tries, fast_calls, rm_calls, fired;
static char lines[65536];
#define pr_info(...) snprintf(lines+strlen(lines), sizeof(lines)-strlen(lines), __VA_ARGS__)
#define NSEC_PER_MSEC 1000000L
#define NSEC_PER_SEC 1000000000L
static u64 ktime_get_ns(void) {return now;}
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v) = (x))
#define smp_load_acquire(p) (*(p))
#define DEFINE_SPINLOCK(name) bool name
#define spin_lock_irqsave(p,f) do { (f)=0; assert(!*(p)); *(p)=true; } while (0)
#define spin_unlock_irqrestore(p,f) do { (void)(f); assert(*(p)); *(p)=false; } while (0)
#define spin_lock(p) do {assert(!*(p)); *(p)=true;} while(0)
#define spin_unlock(p) do {assert(*(p)); *(p)=false;} while(0)
static bool mutex_trylock(bool *p) {tries++; if (*p) return false; return *p=true;}
static void (*after_unlock)(void);
/* Existing wake cases exercise the default-off path. */
#define lt_try(site) mutex_trylock(&nv_rs_rmapi_lock)
#define lt_finish() ((void)0)
#define mutex_unlock(p) do {spin_unlock(p); if (after_unlock) after_unlock();} while(0)
#define mutex_is_locked(p) (*(p))
#define scnprintf snprintf
#define msecs_to_jiffies(ms) (ms)
#define system_freezable_wq 1
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define min(a,b) ((a)<(b)?(a):(b))
#define max(a,b) ((a)>(b)?(a):(b))
#define U64_MAX (~0ULL)
#define div_u64(n,d) ((n)/(d))
struct work_struct {int unused;};
struct delayed_work {void (*run)(struct work_struct *);};
#define DECLARE_DELAYED_WORK(n,f) struct delayed_work n = {f}
static void queue_delayed_work(int q, struct delayed_work *dw, unsigned ms) {
    assert(q && dw && ms); if (!delay) delay=ms;
}
static void cancel_delayed_work(struct delayed_work *dw) {assert(dw); delay=0;}
/* Park the fake fast pump and release it only from the synchronous join.
 * The condition variable orders the worker and writer, including mock locks. */
static pthread_mutex_t gate=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv=PTHREAD_COND_INITIALIZER;
static pthread_t worker;
static int stage;
static void cancel_delayed_work_sync(struct delayed_work *dw) {
    assert(!nv_rs_rmapi_lock); cancel_delayed_work(dw); drains++;
    if (stage==2) {
        pthread_mutex_lock(&gate);
        stage=3;
        pthread_cond_signal(&cv);
        pthread_mutex_unlock(&gate);
        assert(!pthread_join(worker,NULL));
    }
}
struct kernel_param {void *arg;};
struct kernel_param_ops {int (*set)(const char *,const struct kernel_param *); int get;};
#define param_get_uint 1
#define param_get_bool 2
#define module_param_cb(n,ops,arg,mode) static const struct kernel_param_ops *n##_ops=ops
static int kstrtobool(const char *s, bool *out) {
    if (strcmp(s,"1") && strcmp(s,"0")) return -EINVAL;
    *out=*s=='1';
    return 0;
}
#define MODULE_PARM_DESC(n,s)
#define __MODULE_PARM_TYPE(n,s)
static int kstrtouint(const char *s, int base, unsigned *out) {
    char *end; *out=strtoul(s,&end,base); return end==s || *end ? -EINVAL : 0;
}
#define O_NONBLOCK 4
#define EPOLLPRI 2
#define EPOLLIN 1
#define poll_wait(f,p,w) (*(p)=true)
#define smp_mb() ((void)0)
#define waitqueue_active(p) (*(p))
#define wake_up_interruptible_poll(p,m) do {assert(*(p) && (m)==3); nudges++;} while (0)
#define smp_mb__after_atomic() ((void)0)
#define test_and_set_bit(i,p) ((*(p))?true:(*(p)=1,false))
#define list_empty(p) (!*(p))
#define clear_bit(i,p) (*(p)=0)
#define test_bit(i,p) (*(p)!=0)
#define test_and_clear_bit(i,p) ((*(p))?(*(p)=0,true):false)
"""

CHECKS = r"""
static struct nv_rs_rmapi_file context, other;
static int post(const char *s)
{
    struct kernel_param kp={&wake_check_post};
    return wake_check_post_ops->set(s,&kp);
}
static bool enable_during_round;
static u64 fast_time[3], rm_time[3];
static u64 value;
void nv_rs_gpu_wake_fast(void)
{
    fast_calls++;
    if (stage==1) {
        pthread_mutex_lock(&gate);
        stage=2;
        pthread_cond_signal(&cv);
        while (stage==2) pthread_cond_wait(&cv,&gate);
        pthread_mutex_unlock(&gate);
        assert(!wake_check_ms && !nv_rs_wake_lock);
        return;
    }
    assert(nv_rs_wake_prepare(7, 42, 3));
    if (nv_rs_wake_sample(7, 0, 3, value, 9, fast_time)) {
        fired++;
        nv_rs_wake_waiters(true, false);
    }
}
bool nv_rs_gpu_wake_rm(void *node, bool sem, bool poll)
{
    assert(nv_rs_rmapi_lock && node==nv_rs_rmapi_state);
    rm_calls++;
    if (enable_during_round) {
        enable_during_round=false;
        assert(!post("1"));
    }
    if (sem && nv_rs_wake_prepare(8, 43, 4) && nv_rs_wake_sample(8, 2, 4, value, 10, rm_time)) {
        fired++;
        nv_rs_wake_waiters(false, false);
    }
    if (poll && nv_rs_fast_nonstall_count && nv_rs_wake_file(7, (u64)&context)) {
        if (other.wait)
            assert(nv_rs_wake_file(7, (u64)&other));
        assert(nv_rs_wake_file(7, (u64)&context)); /* two listeners, one fd */
        return true;
    }
    return false;
}
static void tick(unsigned ms)
{
    assert(delay);
    delay=0;
    now+=ms*NSEC_PER_MSEC;
    nv_rs_wake_work.run(NULL);
    assert(!nv_rs_wake_lock);
}
static int set(const char *s)
{
    struct kernel_param kp={&wake_check_ms};
    return wake_check_ms_ops->set(s,&kp);
}
static void *run(void *arg) {tick(2); return NULL;}
static void close_at_unlock(void)
{
    assert(!nv_rs_rmapi_lock && !nv_rs_wake_lock);
    after_unlock=NULL;
    context.wait=false;
    nv_rs_rmapi_fast_nonstall_purge_owner((u64)&context);
}
static void close_test(void)
{
    struct nv_rs_fast_nonstall_entry ent={7,1,(u64)&context};
    nv_rs_rmapi_gpu_nodes[0].owner=&context;
    context.wait=true;
    nv_rs_rmapi_nonstall_fast_sync(&ent,1,NULL,0,false,false);
    assert(!set("2"));
    runtime_asleep=true;
    tick(2);
    assert(!nudges && delay && !nv_rs_wake_prepare(7,42,3));
    assert(nv_rs_wake_prepare(8,43,3)); /* other GPU remains awake */
    runtime_asleep=false;
    resume_failed=true;
    tick(2);
    assert(!nudges && delay);
    resume_failed=false;
    assert(!post("1"));
    after_unlock=close_at_unlock; /* close wins before worker rearm */
    tick(2);
    assert(posts==1 && context.events && nudges==1 && !after_unlock && !nv_rs_fast_nonstall_count);
    assert(!nv_rs_wake_poll && !delay);
}
static void history(void)
{
    u64 a[3]={now}, b[3]={now}, c[3]={now}, d[3]={now};
    unsigned n;
    nv_rs_wake_written(7,42,3,200); /* off */
    assert(!set("10"));
    nv_rs_wake_written(7,42,3,50);
    nv_rs_wake_written(7,42,3,38);
    nv_rs_wake_written(7,43,3,81);
    nv_rs_wake_written(7,42,4,91);
    nv_rs_wake_written(8,42,3,99);
    now+=1999*NSEC_PER_MSEC;
    assert(nv_rs_wake_prepare(7,42,3));
    assert(!nv_rs_wake_sample(7,0,3,40,60,a));
    nv_rs_wake_report();
    assert(!lines[0]);
    now+=NSEC_PER_MSEC;
    assert(nv_rs_wake_prepare(7,42,3));
    assert(!nv_rs_wake_sample(7,0,3,40,60,a));
    assert(!nv_rs_wake_sample(7,1,3,50,70,b));
    assert(nv_rs_wake_prepare(7,43,3));
    nv_rs_wake_written(7,43,3,110); /* after read: must not cause FELL_BACK */
    assert(!nv_rs_wake_sample(7,2,3,90,120,c));
    assert(nv_rs_wake_prepare(8,42,3));
    assert(!nv_rs_wake_sample(8,1,3,100,150,d));
    assert(!lines[0]); /* defer printk until clear of RM and fast metadata locks */
    nv_rs_wake_report();
    assert(strstr(lines,"kind=fence index=3 now=40 wanted=60 highest=50 FELL_BACK"));
    assert(strstr(lines,"kind=advance index=3 now=50 wanted=70 highest=50 "));
    assert(strstr(lines,"kind=program index=3 now=90 wanted=120 highest=81 "));
    assert(strstr(lines,"wanted=150 highest=99 "));
    assert(!strstr(strstr(lines,"FELL_BACK")+1,"FELL_BACK"));
    n=strlen(lines);
    now+=9999ULL*NSEC_PER_MSEC;
    assert(nv_rs_wake_prepare(7,43,3));
    assert(!nv_rs_wake_sample(7,2,3,92,120,c));
    nv_rs_wake_report();
    assert(strlen(lines)==n);
    now+=NSEC_PER_MSEC;
    assert(!nv_rs_wake_sample(7,2,3,92,120,c));
    nv_rs_wake_report();
    assert(strstr(lines+n,"highest=110 FELL_BACK"));
    nv_rs_wake_forget(42);
    n=strlen(lines);
    now+=NSEC_PER_MSEC;
    assert(nv_rs_wake_prepare(7,42,3));
    assert(!nv_rs_wake_sample(7,0,3,1,60,a));
    nv_rs_wake_report();
    assert(strstr(lines+n,"highest=unknown") && !strstr(lines+n,"FELL_BACK"));
    assert(!set("0"));
    nv_rs_wake_written(7,43,3,200);
    now++;
    assert(!set("2"));
    assert(nv_rs_wake_prepare(7,43,3));
    assert(!nv_rs_wake_sample(7,2,3,92,120,c));
    n=strlen(lines);
    now+=2ULL*NSEC_PER_SEC;
    assert(!nv_rs_wake_sample(7,2,3,92,120,c));
    nv_rs_wake_report();
    assert(strstr(lines+n,"highest=unknown") && !strstr(lines+n,"FELL_BACK"));
    for (n=0;n<9;n++) nv_rs_wake_written(7,44,n*64,100+n);
    assert(nv_rs_wake_prepare(7,44,0) && nv_rs_wake_current.high==100);
    assert(nv_rs_wake_prepare(7,44,512) && !nv_rs_wake_current.known);
    assert(!set("0"));
    assert(!nv_rs_wake_prepare(7,44,0));
    assert(!nv_rs_wake_sample(7,1,1,1,1,c));
}
int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1],"close")) { close_test(); return 0; }
    if (argc > 1 && !strcmp(argv[1],"history")) { history(); return 0; }
    if (argc > 1) {
        struct nv_rs_fast_nonstall_entry ent={7,1,(u64)&context};
        context.wait=true;
        nv_rs_rmapi_nonstall_fast_sync(&ent,1,NULL,0,false,false);
        assert(!set("2"));
        nv_rs_rmapi_lock=true;
        tick(2);
        assert(tries==1 && !rm_calls && strstr(lines,"not_looked_at=1 sem=0 poll=1"));
        unsigned n=strlen(lines);
        nv_rs_wake_waiters(false,true);
        nv_rs_wake_waiters(true,true);
        tick(2);
        assert(strlen(lines)==n);
        value=10;
        tick(2001);
        assert(strstr(lines+n,"table_off=no rm_held=yes rm_self=no"));
        nv_rs_fast_nonstall_overflow=true;
        tick(4);
        assert(fired==1 && !rm_calls && tries==4);
        assert(strstr(lines+n,"table_off=yes rm_held=yes rm_self=no fence=1 advance=0 program=0"));
        tick(8000);
        assert(strstr(lines+n,"not_looked_at=5 sem=4 poll=5"));
        return 0;
    }
    struct file file={0,&context};
    poll_table table=0;
    u64 t[3]={0}, many[50][3]={{0}};
    struct nv_rs_fast_nonstall_entry ent={7,1,(u64)&context};
    unsigned n;
    assert(!wake_check_ms && !delay && !nv_rs_wake_begin());
    nv_rs_wake_waiters(true,true);
    assert(!delay && set("1")==-EINVAL && set("1001")==-EINVAL && set("bad")<0);
    assert(!set("1000") && delay==1000);
    assert(set("1")==-EINVAL && wake_check_ms==1000 && delay==1000);
    assert(!set("2") && delay==2);
    nv_rs_wake_waiters(false,true);
    assert(nv_rs_wake_begin()==now);
    nv_rs_rmapi_lock=true;
    tick(2);
    assert(fast_calls==1 && !rm_calls && tries==1 && delay==2);
    assert(strstr(lines,"not_looked_at=1 sem=1 poll=0") && !strstr(lines,"LATE"));
    nv_rs_rmapi_lock=false;
    tick(2);
    tick(2001);
    assert(strstr(lines,"index=3") && strstr(lines,"now=0") && strstr(lines,"wanted=9"));
    assert(!strstr(lines,"LATE"));
    assert(strstr(lines,"table_off=yes rm_held=no rm_self=no"));
    assert(strstr(lines,"table_off=yes rm_held=yes rm_self=yes"));
    n=strlen(lines);
    value=10;
    tick(2);
    tick(3);
    assert(!fired && strlen(lines)==n);
    value=1; tick(2);
    value=10; tick(2);
    tick(4);
    assert(fired==2 && !delay && strstr(lines,"LATE"));
    assert(strstr(lines,"fence=1") && strstr(lines,"program=1"));
    assert(strstr(lines+n,"table_off=yes rm_held=no rm_self=no fence=1 advance=0 program=0"));
    assert(strstr(lines+n,"table_off=yes rm_held=yes rm_self=yes fence=0 advance=0 program=1"));
    assert(nv_rs_wake_cards[0].looks==8 && nv_rs_wake_cards[1].looks==7);
    n=strlen(lines);
    nv_rs_fast_nonstall_ready=true;
    assert(!nv_rs_wake_sample(7,1,1,9,9,t));
    now+=4000000;
    assert(nv_rs_wake_sample(7,1,1,9,9,t));
    nv_rs_wake_report();
    assert(strlen(lines)==n);
    now+=10000000000ULL;
    nv_rs_wake_report();
    assert(strstr(lines+n,"advance=1"));
    assert(strstr(lines+n,"table_off=yes rm_held=no rm_self=no fence=1 advance=0 program=0"));
    assert(strstr(lines+n,"table_off=no rm_held=no rm_self=no fence=0 advance=1 program=0"));
    assert(!nv_rs_wake_sample(7,1,1,8,9,t));
    assert(nv_rs_wake_sample(7,1,1,9,9,t) && nv_rs_wake_cards[0].late[1]==1);
    nv_rs_rmapi_gpu_nodes[0].live=false;
    assert(!nv_rs_wake_sample(7,1,1,9,9,t));
    nv_rs_rmapi_gpu_nodes[0].live=true;
    nv_rs_rmapi_gpu_nodes[0].owner=&file;
    sleeping=true;
    assert(!nv_rs_wake_sample(7,1,1,9,9,t));
    sleeping=false;
    nv_rs_rmapi_gpu_nodes[0].generation++;
    for (n=0;n<50;n++) assert(!nv_rs_wake_sample(7,n%3,n,20,20,many[n]));
    now+=4000000;
    for (n=0;n<50;n++) assert(nv_rs_wake_sample(7,n%3,n,20,20,many[n]));
    assert(nv_rs_wake_cards[0].late[0]==17 && nv_rs_wake_cards[0].late[1]==17);
    assert(nv_rs_wake_cards[0].late[2]==16 && nv_rs_wake_cards[0].oldest==4000000);
    nv_rs_rmapi_nonstall_fast_sync(&ent,1,NULL,0,false,false);
    assert(!delay);
    assert(!nv_rs_rmapi_poll(&file,&table) && delay==2);
    tick(2);
    assert(!wake_check_post && !nudges && delay && !nv_rs_rmapi_poll(&file,NULL));
    context.events=1;
    tick(2);
    assert(nudges==1 && nv_rs_rmapi_poll(&file,NULL)==3 && !nv_rs_rmapi_poll(&file,NULL));
    context.event_queue=true;
    tick(2);
    assert(nudges==2 && !context.event_lock && !context.events);
    assert(nv_rs_rmapi_poll(&file,NULL)==3 && nv_rs_rmapi_poll(&file,NULL)==3);
    context.event_queue=false;
    n=strlen(lines);
    enable_during_round=true;
    tick(2);
    assert(!posts && nudges==2 && !nv_rs_rmapi_poll(&file,NULL));
    assert(!post("1"));
    struct file second={0,&other};
    other.wait=true;
    for (unsigned i=1;i<=2;i++) {
        tick(2);
        assert(posts==2*i && nudges==2+2*i);
        assert(nv_rs_rmapi_poll(&second,NULL)==3 && !nv_rs_rmapi_poll(&second,NULL));
        assert(nv_rs_rmapi_poll(&file,NULL)==3 && !nv_rs_rmapi_poll(&file,NULL));
    }
    other.wait=false;
    assert(!post("0"));
    tick(2);
    assert(posts==4 && nudges==6 && !nv_rs_rmapi_poll(&file,NULL));
    assert(!post("1"));
    assert(!strcmp(lines+n,"nvidia_rs: wake_check_post=1\nnvidia_rs: wake_check_post=1\n"));
    assert(!set("0") && !delay && !nv_rs_rmapi_poll(&file,&table) && !delay && posts==4);
    nv_rs_wake_work.run(NULL); /* stale callback while disabled */
    assert(!delay && posts==4 && nudges==6 && !context.events);
    assert(!set("2"));
    nv_rs_rmapi_lock=true;
    tick(2);
    assert(delay && nudges==6);
    context.wait=false;
    tick(2);
    assert(!delay && nudges==6);
    nv_rs_rmapi_lock=false;
    nv_rs_rmapi_fast_nonstall_purge_owner(ent.owner);
    assert(!nv_rs_rmapi_poll(&file,&table) && !delay);
    nv_rs_rmapi_nonstall_fast_sync(&ent,1,NULL,0,false,false);
    assert(delay==2);
    nv_rs_rmapi_fast_nonstall_purge_owner(ent.owner);
    assert(!delay);
    nv_rs_wake_waiters(true,true);
    nv_rs_wake_waiters(false,true);
    unsigned before_disable=tries;
    stage=1;
    pthread_mutex_lock(&gate);
    assert(!pthread_create(&worker,NULL,run,NULL));
    while (stage==1) pthread_cond_wait(&cv,&gate);
    pthread_mutex_unlock(&gate);
    n=drains;
    assert(!set("0") && stage==3 && drains==n+1 && !delay);
    assert(tries==before_disable);
    nv_rs_wake_waiters(false,true);
    assert(!delay);
    assert(!set("10") && delay==10);
    tick(10);
    assert(delay==4 && fired==2);
    nv_rs_rmapi_events_stopping=true;
    nv_rs_wake_stop();
    nv_rs_wake_waiters(true,true);
    assert(!delay);
}
"""

class WakeCheck(unittest.TestCase):
    def test_driver(self):
        src = (ROOT / 'kernel-open/nvidia/rmapi_node.c').read_text()
        start = src.find('static unsigned int wake_check_ms;')
        self.assertGreaterEqual(start, 0, 'no independent wake checker in this tree')
        self.assertTrue('nv_rs_wake_prepare(' in src,
                      'missing pre-read CPU history')
        end = src.index('static void nv_rs_fast_nonstall_mark_unposted_locked', start)
        poll = src.index('static __poll_t nv_rs_rmapi_poll(')
        table = src.index('#define NV_RS_FAST_NONSTALL_MAX')
        sync = src.index('void nv_rs_rmapi_nonstall_fast_sync(', end)
        reset = src.index('static void nv_rs_rmapi_fast_nonstall_reset(', sync)
        post = src.index('void nv_rs_rmapi_file_post(u64 owner)')
        code = (HEAD + src[post:src.index('\n}', post)+3]
                + src[table:src.index('static struct nv_rs_fast_nonstall_unposted', table)]
                + 'static unsigned posts;\n#define nv_rs_rmapi_file_post(o) (posts++, nv_rs_rmapi_file_post(o))\n'
                + src[start:end] + src[sync:reset] + src[poll:src.index('\n}', poll)+2] + CHECKS)
        with tempfile.TemporaryDirectory() as tmp:
            exe = str(Path(tmp) / 'wake')
            cc = [os.getenv('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                  '-Wno-unused-parameter', '-pthread', '-x', 'c', '-']
            for flags in (['-fsyntax-only'], ['-o', exe]):
                subprocess.run(cc + flags, input=code, text=True, check=True)
            subprocess.run([exe, "close"], check=True, timeout=5)
            subprocess.run([exe], check=True, timeout=5)
            subprocess.run([exe, "history"], check=True, timeout=5)
            subprocess.run([exe, "busy"], check=True, timeout=5)

    def test_wiring(self):
        route = (ROOT / 'src/nvidia/kernel/gsp_route.rs').read_text()
        core = (ROOT / 'src/nvidia/src/rmapi/gpu.rs').read_text()
        c = (ROOT / 'kernel-open/nvidia/rmapi_node.c').read_text()
        make = (ROOT / 'src/nvidia/Makefile').read_text()
        for name in ('gpu_wake_fast', 'gpu_wake_rm'):
            self.assertTrue(name in make, 'missing linker root ' + name)
            self.assertIn('fn nv_rs_' + name, route)
        self.assertIn('nv_rs_wake_waiters(true, true)', route)
        self.assertIn('nv_rs_wake_waiters(true, false)', route)
        self.assertIn('nv_rs_wake_waiters(false, rm_semsurf)', route)
        self.assertIn('module_param_cb(wake_check_ms, &nv_rs_wake_ops, &wake_check_ms, 0644)', c)
        self.assertIn('module_param_cb(wake_check_post, &nv_rs_wake_post_ops, &wake_check_post, 0644)', c)
        fast = route[route.index('fn pump_fast_semsurf_waiters_checked('):]
        self.assertLess(fast.index('nv_rs_wake_sample('), fast.index('if !claimed'))
        self.assertIn('w.active && !w.firing && w.order == order', fast[:fast.index('if !claimed')])
        self.assertIn('new_val != 0 || callback_fn == 0', fast)
        self.assertIn('_w.new_val != 0 || _w.callback_fn == 0', route)
        self.assertIn('wake_prepare(_checking, gpu, pin.rec.semsurf_id, index)', fast)
        self.assertIn('wake_prepare(checking, w.gpu, w.semsurf_id, w.index)', route)
        self.assertEqual(core.count('os.semsurf_written(rec.gpu, rec.id, index, val)'), 2)
        self.assertIn('os.semsurf_released(id)', core)
        self.assertEqual(route.count('wake_written(rec, index, target)'), 2)
        self.assertEqual(route.count('wake_written(&pin.rec, index, new_val)'), 1)
        provider = (ROOT / 'src/nvidia/kernel/rmapi_memory.rs').read_text()
        self.assertIn('nv_rs_wake_written(gpu, id, index, value)', provider)
        self.assertIn('nv_rs_wake_forget(id)', provider)
        self.assertIn('nv_rs_wake_file(e.gpu_id, os.file)', route)
        self.assertIn('if !accept(slot.as_mut().unwrap(), cur)', core)
        self.assertIn('poll_semsurf_waiters_checked(', core)
        self.assertIn('nv_rs_wake_stop();', c[c.index('void nv_rs_rmapi_node_exit('):])

if __name__ == '__main__':
    unittest.main()
