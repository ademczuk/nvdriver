"""Host-only replay of the actual RM meter with deterministic interleavings."""
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(os.getenv("X9_ROOT", Path(__file__).resolve().parents[2]))
NODE = ROOT / "kernel-open/nvidia/rmapi_node.c"
HEAD = r"""
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <errno.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif
#undef assert
#define assert(x) do { if(!(x)){ fprintf(stderr,"Assertion at %d: %s\n",__LINE__,#x); exit(1); } }while(0)
typedef unsigned long long u64;
typedef unsigned int u32;
typedef unsigned char u8;
typedef volatile u64 atomic64_t;
#define smp_rmb() ((void)0)
#define smp_wmb() ((void)0)
struct task_struct { char comm[16]; };
static struct task_struct tasks[3], *current = tasks;
static volatile int nv_rs_rmapi_lock, nv_rs_rmapi_lock_waiters, nv_rs_rmapi_alloc_lock;
#define DEFINE_STATIC_KEY_FALSE(key) bool key
#define static_branch_unlikely(key) (*(key))
#define static_branch_disable(key) (*(key)=false)
#define static_branch_enable(key) do { assert(!lt_config); *(key)=true; } while (0)
static int signal_pending, pending, stop_line, clocks, lines, handoff;
static u64 ticks = 1;
static bool real_time;
static char logbuf[8][201];
static void release_owner(void);
static void write_line(const char *,...);
static u64 timestamp(void)
{
#ifdef _WIN32
    LARGE_INTEGER tick;
    QueryPerformanceCounter(&tick);
    return tick.QuadPart;
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return (u64)t.tv_sec*1000000000+t.tv_nsec;
#endif
}
static u64 ktime_get_ns(void) {
    clocks++;
    return real_time ? timestamp() : ticks;
}
#define atomic64_read(p) (*(p))
#define atomic64_set(p,x) (*(p)=(x))
#define atomic64_read_acquire(p) atomic64_read(p)
#define atomic64_set_release(p,x) atomic64_set(p,x)
static u64 atomic64_xchg(atomic64_t *p,u64 x){u64 prev=*p;*p=x;return prev;}
#define ATOMIC64_INIT(v) (v)
#define atomic_inc(p) (++*(p))
#define atomic_dec(p) (--*(p))
#define READ_ONCE(p) (p)
#define WRITE_ONCE(p,x) ((p)=(x))
#define in_task() 1
#define likely(x) (x)
#define unlikely(x) (x)
#define lower_32_bits(x) ((u32)(x))
#define upper_32_bits(x) ((u32)((x)>>32))
#define pr_info write_line
#define pr_warn_once(...) abort()
#define HZ 1000
#define NSEC_PER_SEC 1000000000ULL
#define nsecs_to_jiffies(n) ((unsigned long)((n) / 1000000ULL))
#define min(a,b) ((a)<(b)?(a):(b))
#define msecs_to_jiffies(ms) (ms)
struct work_struct { int unused; };
#include <limits.h>
static unsigned long jiffies;
#define time_after(a,b) ((long)((b)-(a))<0)
#ifndef TEST_SLEEP_GUARD
static bool refuse_sleep, sleep_check, sleep_refused;
#define atomic_long_read(x) 0
#define notifier_from_errno(x) 0
#define nv_rs_sleep_complete() ((void)0)
#endif
struct notifier_block { int priority; int (*notifier_call)(struct notifier_block *,unsigned long,void *); };
struct kernel_param {int unused;};
struct kernel_param_ops {int (*set)(const char*,const struct kernel_param*);int get;};
#define param_get_uint 0
#define module_param_cb(a,b,c,d)
#define MODULE_PARM_DESC(a,b)
#define kernel_param_lock(x) ((void)0)
#define kernel_param_unlock(x) ((void)0)
#define register_pm_notifier(x) 0
#define unregister_pm_notifier(x) ((void)0)
#define PM_SUSPEND_PREPARE 1
#define PM_POST_SUSPEND 2
#define PM_HIBERNATION_PREPARE 3
#define PM_POST_HIBERNATION 4
#define PM_RESTORE_PREPARE 5
#define PM_POST_RESTORE 6
#define NOTIFY_OK 1
#define NOTIFY_DONE 0
#define DECLARE_DELAYED_WORK(a,b) int a
#define schedule_delayed_work(w,d) (pending=(d))
#define cancel_delayed_work_sync(w) (pending=0)
static int kstrtouint(const char *v,int base,unsigned int *out) {
    char *tail;
    *out=strtoul(v,&tail,base);
    return *tail ? -EINVAL : 0;
}
static bool mutex_trylock(volatile int *p) {
    if (*p) return false;
    *p=1;
    return true;
}
static unsigned alloc_wait_steps;
static bool alloc_elsewhere; /* another task holds the page-list mutex while the report prints */
static void release_alloc_owner(void);
static void mutex_lock(volatile int *p) {
    if (p == &nv_rs_rmapi_alloc_lock) {
        if (*p) {
            assert(handoff);
            alloc_wait_steps += handoff;
            ticks += handoff;
            release_alloc_owner();
        }
        *p = 1;
        return;
    }
    assert(nv_rs_rmapi_lock_waiters==1 && *p && handoff);
    ticks+=handoff;
    current=tasks;
    release_owner();
    current=tasks+1;
    *p=1;
}
static int mutex_lock_interruptible(volatile int *p) {
    if(signal_pending) return -EINTR;
    mutex_lock(p);
    return 0;
}
static void mutex_unlock(volatile int *p) {assert(*p);*p=0;}
"""
TAIL = r"""
static void release_owner(void)
{
    lt_finish();
    mutex_unlock(&nv_rs_rmapi_lock);
}
static void release_alloc_owner(void)
{
    nv_rs_rmapi_alloc_lock_release();
}
static void write_line(const char *fmt,...) {
    va_list ap;
    assert(!nv_rs_rmapi_lock && (!nv_rs_rmapi_alloc_lock || alloc_elsewhere) && lines<8 && lt_config);
    va_start(ap,fmt);
    int n=vsnprintf(logbuf[lines++],201,fmt,ap);
    va_end(ap);
    assert(n>0 && n<200);
    if(lines==stop_line)assert(lt_set("0",NULL)==0);
}
static u64 dma_epoch;
void nv_rs_lt_dma_epoch(u64 epoch) { dma_epoch = epoch; }
void nv_rs_lt_dma_snapshot(u64 epoch, u64 *out) {
    assert(nv_rs_rmapi_lock && epoch && epoch == dma_epoch);
    out[0]=6; out[1]=9; out[2]=4; out[3]=3;
}
static void tick(void) {pending=0;lt_report(NULL);}
static void exercise(void)
{
    u32 alloc[4]={0xdeadbeef,0xdeadbeef,0xdeadbeef,0xabcd};
    u32 ctrl[3]={0xdeadbeef,0xdeadbeef,0x20800123};
    lt_online();
    assert(!lt_config && !pending);
    nv_rs_rmapi_lock_acquire();
    nv_rs_lt_rpc(true);
    nv_rs_lt_rpc(false);
    lt_ioctl(0x2b,(u8 *)alloc,16);
    assert(!lt_wipe_begin());
    release_owner();
    assert(!clocks && !lt_live.turns && !lines);
    assert(!lt_rm_id.serial);
    tasks[0] = (struct task_struct){ "worker \n\377" };
    tasks[1] = (struct task_struct){ "123456789012345X" };
    nv_rs_rmapi_lock_acquire();
    assert(!lt_set("10",NULL) && pending==10000);
    release_owner();
    assert(!lt_live.turns);
    assert(lt_set("61",NULL)==-EINVAL && lock_times==10);
    nv_rs_rmapi_lock_acquire();
    lt_ioctl(0x2b,(u8 *)alloc,16);
    ticks+=100;
    nv_rs_lt_rpc(true);
    ticks+=30;
    nv_rs_lt_rpc(true);
    ticks+=20;
    nv_rs_lt_rpc(false);
    nv_rs_lt_rpc(false);
    u64 t=lt_wipe_begin();
    ticks+=40;
    lt_wipe_end(t);
    assert(nv_rs_rmapi_os_pages_uc(NULL,1));
    assert(!nv_rs_rmapi_os_pages_wb(NULL,1));
    assert(!nv_rs_rmapi_os_pages_uc(NULL,(u64)INT_MAX+1));
    assert(nv_rs_rmapi_os_pages_wb(NULL,(u64)INT_MAX+1));
    current=tasks+1;
    nv_rs_lt_rpc(true);
    assert(!lt_try(11934));
    tick();
    assert(!lines && pending==20);
    signal_pending=1;
    assert(nv_rs_rmapi_lock_acquire_interruptible()==-EINTR);
    assert(!nv_rs_rmapi_lock_waiters && !lt_live.turns && lt_owner==tasks);
    signal_pending=0;
    handoff=80;
    assert(nv_rs_rmapi_lock_acquire_interruptible()==0);
    lt_ioctl(0x2a,(u8 *)ctrl,12);
    ticks+=12;
    release_owner();
    assert(lt_live.turns==2 && lt_live.waits==1 && lt_live.held==284);
    assert(lt_live.longest==LT_KEY(3,0xabcd) && lt_live.rpc==50 && lt_live.wipe==40 && lt_live.cache==2);
    assert(lt_live.max_wait==80 && lt_live.blocker==LT_KEY(3,0xabcd));
    assert(lt_live.waiter==LT_KEY(2,0x20800123));
    tick();
    assert(lines==5 && !lt_live.turns && pending==10000);
    assert(strstr(logbuf[2], " waiter=123456789012345 sampled=worker___\n"));
    {
        struct lt_identity changing = { .serial = ATOMIC64_INIT(1) };
        struct lt_comm name;
        atomic64_t label = ATOMIC64_INIT(7);

        assert(!lt_sample(&changing, &label, &name));
    }
    assert(strstr(logbuf[0],"held_ns=284") && strstr(logbuf[1],"rpc_ns=50 wipe_ns=40 cache_ns=2"));
    assert(strstr(logbuf[0],"dma_live=6 dma_peak=9 dma_placed=4 dma_freed=3"));
    assert(strstr(logbuf[2],"seen=alloc/0000abcd") && strstr(logbuf[3],"total_ns=272"));
    for(int i=0;i<lines;i++)assert(!strstr(logbuf[i],"deadbeef"));
    lines=0;
    tick();
    assert(!lines);
    current=tasks;
    nv_rs_rmapi_lock_acquire();
    current=tasks+1;
    handoff=91;
    nv_rs_gpu_nice_set_drm_master(1,2,3);
    assert(!nv_rs_rmapi_lock && !nv_rs_rmapi_lock_waiters && master_updates==1);
    assert(lt_live.turns==2 && lt_live.waits==1);
    assert(lt_live.waiter==LT_KEY(4,662) && lt_live.max_wait==91);
    current=tasks;
    tick();
    lines=0;
    for(unsigned i=1;i<=70;i++) {
        assert(lt_try(i));
        ticks+=i;
        release_owner();
    }
    assert(lt_live.used==64 && lt_live.row[64].turns==6 && lt_live.row[64].total==405);
    tick();
    assert(lines==8 && strstr(logbuf[3],"others/00000000") && strstr(logbuf[4],"peak_ns=64"));
    lines=0;
    for(unsigned i=0;i<6000000;i++) {
        nv_rs_rmapi_lock_acquire_at(643);
        ticks+=10000;
        release_owner();
    }
    assert(lt_live.held==60000000000ULL && lt_live.row[0].turns==6000000);
    assert(lt_live.row[0].total==lt_live.held);
    stop_line=1;
    tick();
    assert(lines==1 && !pending && !lt_config);
    lines=stop_line=0;
    assert(!lt_set("1",NULL));
    assert(!lt_set("0",NULL));
    int no_clock=clocks;
    nv_rs_rmapi_lock_acquire_at(643);
    lt_ioctl(0x2a, (u8 *)ctrl, 12);
    nv_rs_lt_rpc(true);
    nv_rs_lt_rpc(false);
    assert(!lt_wipe_begin());
    release_owner();
    assert(clocks==no_clock && !pending && !lt_config && !dma_epoch);
    current=tasks;
    nv_rs_rmapi_lock_acquire();
    current=tasks+1;
    handoff=91;
    nv_rs_gpu_nice_set_drm_master(1,2,3);
    assert(!nv_rs_rmapi_lock && !nv_rs_rmapi_lock_waiters && master_updates==2);
    assert(clocks==no_clock && !lt_live.turns);
    assert(!lt_set("1",NULL));
    nv_rs_rmapi_lock_acquire();
    assert(!lt_set("0",NULL) && !lt_set("60",NULL));
    release_owner();
    tick();
    assert(!lines && pending==60000);
    assert(lt_try(11962));
    nv_rs_lt_tag(7,0x1234);
    ticks+=33;
    release_owner();
    assert(lt_live.longest==LT_KEY(7,0x1234));
    lt_pm(&lt_pm_hook,PM_SUSPEND_PREPARE,NULL);
    assert(!pending && !lt_config && !dma_epoch);
    lt_pm(&lt_pm_hook,PM_POST_SUSPEND,NULL);
    assert(pending==60000);
    tick();
    assert(!lines);
    assert(!lt_set("1",NULL));
    current=tasks;
    nv_rs_rmapi_lock_acquire_at(643);
    u64 key=atomic64_read(&lt_label);
    current=tasks+1;
    nv_rs_lt_tag(3,0xdeadbeef);
    assert(!lt_wipe_begin() && atomic64_read(&lt_label)==key);
    handoff=100;
    nv_rs_rmapi_lock_acquire_at(662);
    ticks+=50;
    release_owner();
    assert(lt_live.turns==2 && lt_live.waits==1 && lt_live.max_wait==100);
    assert(!lt_set("1",NULL));
    assert(lt_try(0));
    ticks+=7;
    release_owner();
    assert(lt_live.turns==1 && lt_live.held==7);
    assert(!strcmp(lt_kind(lt_live.longest),"unknown"));
    assert(!lt_set("1",NULL));
    assert(lt_try(11962));
    lt_ioctl(0x2a,NULL,0);
    ticks+=7;
    release_owner();
    assert(lt_live.longest==LT_KEY(1,0x2a));
    lt_offline();
    assert(!pending && !lt_config && !dma_epoch);
    puts("PASS off, contention, signal, parts, 64+other, 6M turns, switch, summary stop, PM, exit");
}
static void exercise_page_list(void)
{
    lt_online();
    nv_rs_rmapi_alloc_lock_acquire_at(10);
    nv_rs_rmapi_alloc_lock_release();
    /* Switched off, a trylock still takes the mutex and still fails on a busy one. */
    assert(!nv_rs_rmapi_alloc_lock && nv_rs_rmapi_alloc_lock_try_at(11) && nv_rs_rmapi_alloc_lock);
    assert(!nv_rs_rmapi_alloc_lock_try_at(12));
    nv_rs_rmapi_alloc_lock_release();
    assert(!nv_rs_rmapi_alloc_lock);
    assert(!clocks && !lt_alloc_live.turns);
    assert(!lt_page_id.serial);
    current = tasks;
    tasks[0] = (struct task_struct){ "map-owner" };
    tasks[1] = (struct task_struct){ "map+wait" };
    assert(!lt_set("1", NULL));
    nv_rs_rmapi_alloc_lock_acquire_at(20);
    assert(!nv_rs_rmapi_alloc_lock_try_at(99));
    assert(!lt_alloc_report(lt_config, 1));
    assert(!lines);
    ticks += 65536;
    handoff = 8;
    current = tasks + 1;
    nv_rs_rmapi_alloc_lock_acquire_at(30);
    assert(alloc_wait_steps == 8);
    ticks += 2;
    nv_rs_rmapi_alloc_lock_release();
    ticks += NSEC_PER_SEC;
    tick();
    assert(lines == 2);
    assert(strstr(logbuf[0], "lock=page_list") &&
           strstr(logbuf[0], "turns=2 hold_ns=65544 who=node/00000014"));
    assert(strstr(logbuf[1], "wait_ns=8 who=node/0000001e seen=node/00000014"));
    assert(strstr(logbuf[1], " waiter=map+wait sampled=map-owner\n"));
    assert(nv_rs_rmapi_alloc_lock_try_at(40));
    ticks += 1;
    nv_rs_rmapi_alloc_lock_release();
    lines = 0;
    ticks += NSEC_PER_SEC;
    tick();
    assert(lines == 2 && strstr(logbuf[0], "turns=1 hold_ns=1 who=node/00000028"));
    assert(strstr(logbuf[1], "wait_ns=0 who=unknown/00000000 seen=unknown/00000000"));
    assert(strstr(logbuf[1], " waiter=? sampled=?\n"));
    assert(nv_rs_rmapi_alloc_lock_try_at(50));
    assert(!lt_set("0", NULL) && !lt_set("1", NULL));
    nv_rs_rmapi_alloc_lock_release();
    lines = 0;
    ticks += NSEC_PER_SEC;
    tick();
    assert(!lines);
    /* Busy at the moment of the report: the RM lines keep their period and
     * nothing measured on the page-list mutex is lost. */
    assert(!lt_set("1", NULL));
    assert(lt_try(643));
    ticks += 5;
    release_owner();
    nv_rs_rmapi_alloc_lock_acquire_at(60);
    ticks += 700;
    nv_rs_rmapi_alloc_lock_release();
    nv_rs_rmapi_alloc_lock_acquire_at(61);
    alloc_elsewhere = true;
    ticks += NSEC_PER_SEC;
    tick();
    assert(lines == 4 && pending == 1000 && strstr(logbuf[0], "period_ns=1000000705 held_ns=5 turns=1"));
    alloc_elsewhere = false;
    ticks += 9;
    nv_rs_rmapi_alloc_lock_release();
    lines = 0;
    ticks += NSEC_PER_SEC;
    tick();
    assert(lines == 2 && pending == 1000);
    assert(strstr(logbuf[0], "period_ns=2000000714 turns=2 hold_ns=1000000009 who=node/0000003d"));
    lt_offline();
    puts("PASS page list, 65536 map steps, hold=65544, wait=8, sites, reset, busy report, off");
}

static void bench(void) {
    real_time=true;
    u64 frequency=1000000000ULL;
#ifdef _WIN32
    LARGE_INTEGER hz;
    QueryPerformanceFrequency(&hz);
    frequency=hz.QuadPart;
#endif
    for(int mode=0;mode<3;mode++) {
        double best=1e15, sum=0;
        lt_online();
        assert(!lt_set(mode==2?"60":"0",NULL));
        for(int run=0;run<5;run++) {
            u64 begin=timestamp();
            for(unsigned i=0;i<1000000;i++) {
                if(mode==0) {
                    assert(mutex_trylock(&nv_rs_rmapi_lock));
                    mutex_unlock(&nv_rs_rmapi_lock);
                } else {
                    nv_rs_rmapi_lock_acquire_at(643);
                    lt_finish();
                    mutex_unlock(&nv_rs_rmapi_lock);
                }
            }
            double ns=(double)(timestamp()-begin)*1000.0/frequency;
            if(ns<best)best=ns;
            sum+=ns;
        }
        printf("mode=%d min=%.2f mean=%.2f ns/turn\n",mode,best,sum/5);
        lt_offline();
    }
}
int main(int argc,char **argv) {
    if (argc > 1 && !strcmp(argv[1], "page-list")) exercise_page_list();
    else if (argc > 1) bench();
    else exercise();
    return 0;
}
"""


def extract(root):
    source = (root / "kernel-open/nvidia/rmapi_node.c").read_text(encoding="utf-8")
    assert "/* X9 begin" in source, "lock_times absent from this tree"
    start = source.index("/* X9 begin")
    end = source.index("/* X9 locks end")
    pages = source.index("bool nv_rs_rmapi_os_pages_uc(struct page **pages, u64 count)\n{")
    stop = source.index("void *nv_rs_rmapi_kvzalloc", pages)
    stubs = """
#include <limits.h>
#define CONFIG_X86 1
struct page;
static int set_pages_array_uc(struct page **p, int n) { ticks++; return 0; }
static int set_pages_array_wb(struct page **p, int n) { ticks++; return -1; }
"""
    master = source.index("void nv_rs_gpu_nice_set_drm_master(u32 gpu_id, u32 pid, u64 start_time)\n{")
    master_end = source.index("\nEXPORT_SYMBOL_GPL(nv_rs_gpu_nice_set_drm_master);", master)
    return (source[start:end] + stubs + source[pages:stop] + """
#define nv_rs_rmapi_state 1
#define atomic_read(p) 0
static int master_updates;
static void nv_rs_gpu_nice_apply_params_locked(bool force) {
    assert(!force && nv_rs_rmapi_lock);
}
static int nv_rs_gpu_nice_drm_master(int state, u32 gpu, u32 pid, u64 start) {
    assert(state && gpu==1 && pid==2 && start==3 && nv_rs_rmapi_lock);
    master_updates++;
    return 0;
}
static bool nv_rs_gpu_nice_has_tracked(int state) { return state != 0; }
static void nv_rs_gpu_nice_schedule_if_active(bool tracked) {
    assert(tracked && !nv_rs_rmapi_lock);
}
""" + source[master:master_end] + "\n")


def run(root, mutate=False, bench=False, page_list=False, mutate_page_list=False):
    code = extract(root)
    assert "lock_times lock=page_list" in code, "page-list measurements are absent"
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / ("meter.exe" if os.name=="nt" else "meter")
        def compile_run(body, args=()):
            subprocess.run([os.environ.get("CC","gcc"), "-O2","-std=gnu11","-Wall","-Werror",
                            "-Wno-unused-variable","-x","c","-","-o",str(exe)],
                           input=HEAD+body+TAIL, text=True, timeout=40, check=True)
            return subprocess.run([exe,*args],text=True,capture_output=True,timeout=30)
        result=compile_run(code)
        assert not result.returncode,result.stderr
        print(result.stdout.strip())
        if mutate:
            for a,b in [
                ("win->turns++;","win->turns+=2;"),
                ("now - since","now + since"),
                ("i < LT_SLOTS) {","i < LT_SLOTS - 1) {"),
                ("if (!rc)","if (1)"),
                ("lt_turn.rpc +=","lt_turn.rpc = 1 +"),
                ("seconds > 60","seconds > 59"),
                ("if (likely(!generation)","if (likely(!generation && ktime_get_ns())"),
                ("lt_print(&lt_copy, gen, elapsed);","lt_print(&lt_copy, gen, elapsed); lt_print(&lt_copy, gen, elapsed);"),
            ]:
                assert a in code,a
                result=compile_run(code.replace(a,b,1))
                assert result.returncode!=0 and "Assertion" in result.stderr,(a,result.stderr)
                print("caught",a)
        if page_list or mutate_page_list:
            result = compile_run(code, ["page-list"])
            assert not result.returncode, result.stderr
            print(result.stdout.strip())
        if mutate_page_list:
            for old, new in [
                ("since = ktime_get_ns();", "since = 0;"),
                ("seen = lt_sample(&lt_page_id, &lt_alloc_site, &sample);", "seen = 0;"),
                ("win->holder = site;", "win->holder = 0;"),
                ("if (!win->turns++ || hold > win->max_hold)", "if (win->turns++ || hold > win->max_hold)"),
                ("lt_alloc_live.turns = 0;", "lt_alloc_live.turns = 1;"),
                ("static_branch_enable(&lt_alloc_enabled);\n        atomic64_set(&lt_config, gen);",
                 "atomic64_set(&lt_config, gen);\n        static_branch_enable(&lt_alloc_enabled);"),
            ]:
                assert old in code
                result = compile_run(code.replace(old, new, 1), ["page-list"])
                assert result.returncode and "Assertion" in result.stderr, result.stderr
                print("caught", old)
        if bench:
            result=compile_run(code,["bench"])
            assert not result.returncode,result.stderr
            print(result.stdout.strip())


def check_page_list_wrappers(source):
    unmeasured = re.compile(
        r"\bnv_rs_rmapi_alloc_lock_(?:try_at\s*\(\s*0|release_measured\s*\(\s*false)\s*\)"
    )
    reporter = re.search(r"^static bool lt_alloc_report\([^\n]*\)\n\{.*?^\}", source, re.M | re.S)
    assert reporter is not None, "page-list reporter missing"
    sites = [source.count("\n", 0, m.start()) + 1 for m in unmeasured.finditer(source)
             if not reporter.start() <= m.start() < reporter.end()]
    assert not sites, f"page-list mutex bypass at lines {sites}"

    raw = re.compile(r"\bmutex_(?:lock\w*|trylock|unlock)\s*\(\s*&\s*nv_rs_rmapi_alloc_lock\b")
    wrappers = {
        "nv_rs_rmapi_alloc_lock_acquire_at": 3,
        "nv_rs_rmapi_alloc_lock_try_at": 1,
        "nv_rs_rmapi_alloc_lock_release_measured": 1,
    }
    for name, count in wrappers.items():
        body = re.search(rf"^static inline [^\n]+\b{name}\([^\n]*\)\n\{{.*?^\}}",
                         source, re.M | re.S)
        assert body is not None, name
        assert len(raw.findall(body[0])) == count, name
        source = source.replace(body[0], "\n" * body[0].count("\n"), 1)
    sites = [source.count("\n", 0, m.start()) + 1 for m in raw.finditer(source)]
    assert not sites, f"page-list mutex bypass at lines {sites}"


def mutate_page_list_wrappers(source):
    for site, old, new in (
        ("nv_rs_rmapi_claim_sysmem", "nv_rs_rmapi_alloc_lock_acquire();",
         "mutex_lock(&nv_rs_rmapi_alloc_lock);"),
        ("nv_rs_rmapi_try_whole_map_locked", "nv_rs_rmapi_alloc_lock_release();",
         "mutex_unlock(&nv_rs_rmapi_alloc_lock);"),
        ("nv_rs_pat_shrinker_scan", "nv_rs_rmapi_alloc_lock_try()",
         "mutex_trylock(&nv_rs_rmapi_alloc_lock)"),
        ("nv_rs_pat_shrinker_scan", "nv_rs_rmapi_alloc_lock_try()",
         "nv_rs_rmapi_alloc_lock_try_at( 0 )"),
        ("nv_rs_rmapi_try_whole_map_locked", "nv_rs_rmapi_alloc_lock_release();",
         "nv_rs_rmapi_alloc_lock_release_measured (false);"),
    ):
        before, body = source.split(f" {site}(", 1)
        body, after = body.split("\n}", 1)
        assert old in body, site
        try:
            check_page_list_wrappers(before + f" {site}(" + body.replace(old, new, 1) + "\n}" + after)
        except AssertionError as error:
            assert "mutex bypass" in str(error), error
            print(f"caught {site} with {new}: {error}")
        else:
            raise AssertionError(f"survived: {site}")


class TestLockTimes(unittest.TestCase):
    def test_owner(self):
        run(ROOT, page_list=True)

    def test_coverage(self):
        src=(ROOT/"kernel-open/nvidia/rmapi_node.c").read_text(encoding="utf-8")
        check_page_list_wrappers(src)
        driver=src[src.index("/* X9 locks end */"):]
        assert driver.count("lt_finish();")==driver.count("mutex_unlock(&nv_rs_rmapi_lock);")
        for where in re.finditer(r"mutex_unlock\(&nv_rs_rmapi_lock\);",driver):
            assert driver[:where.start()].rstrip().endswith("lt_finish();")
        assert "mutex_trylock(&nv_rs_rmapi_lock)" not in driver
        assert sorted(re.findall(r"lt_try\((\d+)\)",driver)) == ["0","11934","11962","12417"]
        assert "if ((rm || poll) && lt_try(12417))" in driver
        preflight = driver.split("static int nv_rs_rmapi_preflight_sysmem(", 1)[1]
        preflight = preflight.split("static long nv_rs_rmapi_ioctl(", 1)[0]
        assert driver.count("lt_ioctl(") - preflight.count("lt_ioctl(") == 3
        assert len(re.findall(
            r"nv_rs_rmapi_lock_acquire_interruptible\(\)\)\n"
            r"\s+return -ERESTARTSYS;\n\s+lt_ioctl\(cmd, top, size\);",
            preflight,
        )) == 1
        assert len(re.findall(
            r"nv_rs_rmapi_lock_acquire\(\);\n\s+lt_ioctl\(cmd, top, size\);", preflight)) == 1
        assert driver.count("lt_wipe_end(wipe_start);")==2
        transport = (ROOT/"src/nvidia/kernel/ga10x_gsp.rs").read_text()
        for name in ("wait", "wait_gmc_record"):
            body = transport.split("    fn "+name+"(", 1)[1].split("        loop {", 1)[0]
            assert "let _reply_timer = reply_time::begin();" in body
        assert driver.count("lt_online();")==driver.count("lt_offline();")==1
        # The driver and the guest test module link the Rust object with a list of names each.
        for path in ("src/nvidia/Makefile", "tools/vm/build_guest_test.sh"):
            kept = (ROOT/path).read_text(encoding="utf-8")
            for name in ("lt_dma_epoch", "lt_dma_snapshot"):
                assert re.search(rf"\b(?:nv_rs_)?{name}\b", kept), (path, name)
        assert "fn nv_rs_lt_rpc" in (ROOT/"src/nvidia/kernel/gsp_bringup.rs").read_text(encoding="utf-8")
        assert (ROOT/"src/nvidia/kernel/modeset_ffi.rs").read_text(encoding="utf-8").count("note_kms_turn(")==19


if __name__=="__main__":
    if "--mutate-wrappers" in sys.argv:
        mutate_page_list_wrappers((ROOT / "kernel-open/nvidia/rmapi_node.c").read_text())
    elif any(arg in sys.argv for arg in ("--mutate", "--bench", "--mutate-page-list")):
        run(ROOT, "--mutate" in sys.argv, "--bench" in sys.argv,
            mutate_page_list="--mutate-page-list" in sys.argv)
    else:
        unittest.main()
