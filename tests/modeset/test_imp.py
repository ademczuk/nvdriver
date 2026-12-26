"""Host replay of the CA probe. Set IMP_SDK to the 580 SDK include root for a live ABI check."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "kernel-open"
M = (ROOT / "nvidia-modeset/nvidia_rs_modeset.c").read_text()
D = (ROOT / "nvidia-drm/nvidia_rs_drm.c").read_text()
A = (ROOT / "nvidia-modeset/nv_rs_kms_abi.h").read_text()
CC = [os.getenv("CLANG", "clang"), "-std=gnu11", "-x", "c", "-"]
TYPES = """
#include <stdint.h>
#include <string.h>
#define BIT(i) (1U << (i))
#include <stddef.h>
#include <stdbool.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define NV_RS_KMS_MAX_HEADS 4
""" + A[A.index("struct nv_rs_kms_mode_timings {"):A.index("/* Must match Rust #[repr(C)] NvRsModesetVramAlloc")]
WIRE = (ROOT / "nvidia-modeset/kms_imp.h").read_text()


def function(src, name):
    return re.search(r"^static [^;{}]*?\b" + name + r"\([^;{}]*\)\n\{.*?^\}",
                     src, re.M | re.S)[0]


# Independent LP64 reference offsets, including nested fields and tail padding.
LAYOUT = {
    "imp_raster": (92, [0, *range(4, 64, 4), 64, 65, 66, 67, 68, 70, 72, 73,
                        74, 75, 76, 80, 84, 88, 89, 90, 91]),
    "imp_plane": (36, [0, 4, 8, 12, 16, 20, 24, 28, 29, 30, 31, 32, 33]),
    "imp_group": (1, [0]),
    "imp_tile": (2, [0, 1]),
    "imp_wire": (2048, [0, 4, 5, 8, 744, 1896, 1900, 1904, 1905, 1916, 1920,
                       1924, 1928, 1932, 1936, 1968, 2000, 2004, 2008, 2012, 2020, 2036, 2044])
}


def layouts(code, names, flags=()):
    # Compare scalar leaves in declaration order. Keep array bases, then check
    # element layouts independently. No driver build needs any SDK includes.
    dump = subprocess.run(CC + list(flags) + ["-Xclang", "-fdump-record-layouts", "-c", "-o", os.devnull],
                          input=code, text=True, capture_output=True, check=False)
    assert dump.returncode == 0, dump.stderr
    dump = dump.stdout
    result = {}
    for key, name in zip(LAYOUT, names):
        start = dump.index("| struct " + name + "\n")
        part = dump[start:dump.index("[sizeof=", start)]
        size = int(re.search(r"\[sizeof=(\d+)", dump[start:])[1])
        offsets = [int(n) for n, field in re.findall(r"^\s*(\d+) \| +(.+)$", part, re.M)
                   if "[" in field or not field.startswith("struct ")]
        result[key] = (size, offsets)
    return result


STUB = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#define GFP_KERNEL 0
#include <pthread.h>
#include <errno.h>
#define kzalloc(n, f) (allocations++,calloc(1,n))
#define kfree free
""" + "\n".join(re.findall(r"^#define NV_KMS_(?:H_DEVICE|H_IMP|IMP_QUERY) .*", M, re.M)) + r"""

static int calls, lines, result, skipped_lines, allocations, armed, refs;
#include <stdatomic.h>
static atomic_int locks;
static char logline[300];
static unsigned long jiffies;
#define HZ 100
#define time_before(a,b) ((long)((a)-(b)) < 0)
#define container_of(p,t,f) ((t *)((char *)(p)-offsetof(t,f)))
#define to_delayed_work(w) container_of(w,struct delayed_work,work)
#define DEFINE_MUTEX(n) pthread_mutex_t n = PTHREAD_MUTEX_INITIALIZER
#define mutex_trylock(p) (pthread_mutex_trylock(p)==0)
#define mutex_unlock(p) assert(!pthread_mutex_unlock(p))
#define spinlock_t pthread_mutex_t
#define spin_lock_init(p) assert(!pthread_mutex_init(p,NULL))
#define spin_lock(p) do { assert(!pthread_mutex_lock(p)); locks++; } while(0)
#define spin_unlock(p) mutex_unlock(p)
#define spin_lock_irqsave(p,f) do { (f)=0; spin_lock(p); } while(0)
#define spin_unlock_irqrestore(p,f) do { (void)(f); spin_unlock(p); } while(0)
static DEFINE_MUTEX(nv_rs_rates_lock);
#define pr_info(...) do { lines++; snprintf(logline,sizeof(logline),__VA_ARGS__); \
    skipped_lines += !!strstr(logline,"skipped=1"); } while (0)
static bool nv_rs_sleep_get(void) { refs++; return true; }
static void nv_rs_sleep_put(void) { refs--; }
struct work_struct { void (*fn)(struct work_struct *); };
struct delayed_work { struct work_struct work; };
#define INIT_DELAYED_WORK(w,f) ((w)->work.fn=(f))
#define mod_delayed_work(q,w,t) do { assert((t)==5*HZ); armed++; } while(0)
static pthread_t worker;
static DEFINE_MUTEX(gate);
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static bool waiting, draining, released, joined;
static void cancel_delayed_work_sync(struct delayed_work *dw)
{
    assert(dw->work.fn);
    pthread_mutex_lock(&gate);
    draining = true;
    pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&gate);
    if (waiting) {
        assert(!pthread_join(worker,NULL));
        joined = true;
    }
}
static u32 kms_rm_alloc(u32 client, u32 parent, u32 object, u32 cls, void *p)
{
    assert(client==5 && parent==0x80001 && object==0x80007 && cls==0xc372 && !p);
    return 0;
}
struct nv_rs_kms_head_state {
    bool hw_active;
    u32 hw_dpy_id;
    struct nv_rs_kms_mode_timings hw_mode;
};
struct nv_rs_kms_device {
    struct imp_job *imp;
    pthread_mutex_t commit_lock;
    u32 h_client, num_heads;
    bool rm_disp_ready;
    struct nv_rs_kms_head_state heads[4];
};
static struct nv_rs_kms_device *device;
static u64 kms_imp_probe(struct nv_rs_kms_device *, enum nv_rs_imp_event, u64,
                        const struct nv_rs_imp_head *);
static bool both;
static u32 sampled[8];
static u32 kms_rm_control(u32 client, u32 object, u32 cmd, struct imp_wire *q, u32 size)
{
    assert(refs==2 && mutex_trylock(&device->commit_lock));
    mutex_unlock(&device->commit_lock);
    assert(mutex_trylock(&nv_rs_rates_lock));
    mutex_unlock(&nv_rs_rates_lock);
    assert(client == 5 && object == 0x80007 && cmd == 0xc3720101 && size == 2048);
    assert(q->heads == 2 && q->windows == 2 && !q->options);
    assert(q->raster[0].khz == 148500);
    assert(q->raster[0].width == 2200 && q->raster[0].height == 1125);
    assert(q->plane[0].pixels == 1942 && q->plane[0].owner == 0);
    assert(q->raster[0].fixed == (both || calls == 10 || calls == 11 ? 0 : 1));
    assert(q->plane[1].id == 2 && q->plane[1].owner == 1 && q->plane[1].pixels == 3462);
    assert(q->raster[1].id == 1 && !q->raster[1].fixed && !q->groups);
    if (!calls) {
        struct imp_raster *r = q->raster + 1;
        assert(r->khz == 639790 && r->start_x == 3551 && r->end_x == 111);
        assert(r->start_y == 1477 && r->end_y == 37 && r->lead == 38 && r->trail == 3);
    }
    if (calls < 8)
        sampled[calls] = q->raster[1].khz;
    calls++;
    if (result == 6) {
        kms_imp_probe(device,NV_IMP_BEGIN,0,NULL);
        kms_imp_probe(device,NV_IMP_END,0,NULL);
    }
    if (result == 7) {
        pthread_mutex_lock(&gate);
        waiting = true;
        pthread_cond_broadcast(&cv);
        while (!released) pthread_cond_wait(&cv,&gate);
        pthread_mutex_unlock(&gate);
        return 31;
    }
    if (result == 1)
        return 31;
    if (result == 2)
        return 0;
    q->possible = result != 3;
    q->groups = 2;
    q->group[0].count = result == 4 ? 9 : 3;
    q->group[1].count = 1;
    q->tile[1].slot = q->tile[2].slot = q->tile[3].slot = 1;
    if (result != 5)
        q->clock_khz = 123456;
    q->floor = 42;
    return 0;
}
"""

DRM = r"""
#define drm_device nv_rs_drm_device
struct drm_crtc { int index; };
struct drm_display_mode {
    struct nv_rs_kms_mode_timings tm;
    int clock;
    u16 hdisplay, vdisplay;
    u32 flags, type;
#define DRM_MODE_TYPE_PREFERRED 8
    struct drm_display_mode *next;
};
struct drm_connector { int index; struct drm_display_mode *probed_modes; };
#define list_for_each_entry(m,ptr,member) for (m=*(ptr); m; m=m->next)
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define DRM_MODE_FLAG_INTERLACE 16
#define DRM_MODE_FLAG_DBLSCAN 32
struct drm_crtc_state {
    bool active, modeset;
    struct drm_display_mode adjusted_mode;
};
struct drm_connector_state { struct drm_crtc *crtc; };
struct nv_rs_drm_connector {
    struct drm_connector base;
    struct { u32 type, dpy_id; } info;
    struct nv_rs_imp_rates *rates;
};
struct nv_rs_drm_device {
    struct nv_rs_kms_device *kms_dev;
    u32 num_heads, num_connectors;
    struct { struct drm_crtc base; } crtcs[4];
    struct nv_rs_drm_connector connectors[4];
};
typedef struct {
    struct nv_rs_drm_device *dev;
    struct drm_crtc_state *crtcs[4];
    struct drm_connector_state *conns[4];
} nv_rs_drm_atomic_state_t;
#define NV_RS_KMS_CONN_DP 1
#define to_nv_drm_dev(dev) (dev)
#define drm_atomic_get_new_crtc_state(s,c) ((s)->crtcs[(c)->index])
#define drm_atomic_get_new_connector_state(s,c) ((s)->conns[(c)->index])
#define drm_atomic_crtc_needs_modeset(s) ((s)->modeset)
#define nv_rs_drm_mode_to_kms_timings(m,out) (*(out) = (m)->tm)
static struct {
    u64 (*probe_modes)(struct nv_rs_kms_device *, enum nv_rs_imp_event, u64,
                       const struct nv_rs_imp_head *);
} nv_kms;
static int pictures, stage;
static void nv_rs_atomic_commit_tail(nv_rs_drm_atomic_state_t *);
static int helper_result;
static int drm_atomic_helper_commit(struct drm_device *dev, nv_rs_drm_atomic_state_t *s, bool nonblock)
{
    assert(dev==s->dev);
    if (!nonblock && !helper_result)
        nv_rs_atomic_commit_tail(s);
    return helper_result;
}
#define nv_rs_atomic_state_default_clear(s) ((void)0)
static void step(int n)
{
    assert(n == stage+1);
    stage = n % 7;
    pictures += !stage;
}
#define DRM_PLANE_COMMIT_ACTIVE_ONLY 1
#define drm_atomic_helper_commit_modeset_disables(d,s) do { assert(d == (s)->dev); step(1); } while(0)
#define drm_atomic_helper_commit_modeset_enables(d,s) step(2)
#define drm_atomic_helper_commit_planes(d,s,f) step(3)
#define drm_atomic_helper_fake_vblank(s) step(4)
#define drm_atomic_helper_commit_hw_done(s) step(5)
#define drm_atomic_helper_wait_for_flip_done(d,s) step(6)
#define drm_atomic_helper_cleanup_planes(d,s) step(7)
"""

MAIN = r"""
static void *fire(void *ptr)
{
    struct imp_job *job = ptr;
    job->work.work.fn(&job->work.work);
    return NULL;
}
static void *stop(void *ptr)
{
    kms_imp_probe(ptr,NV_IMP_STOP,0,NULL);
    return NULL;
}
static void tick(struct imp_job *job)
{
    jiffies += 5*HZ;
    fire(job);
    assert(refs==1);
}
int main(int argc, char **argv)
{
    struct nv_rs_kms_device d = {.num_heads=2, .rm_disp_ready=true, .h_client=5};
    device = &d;
    spin_lock_init(&d.commit_lock);
    struct imp_snapshot u = {.enable=2, .dp=2, .dpy={0,2048}};
    const u32 clocks[] = {268200,319890,533160,639790,767750,881500,962280};
    const u32 totals[] = {1490,1481,1481,1481,1481,1484,1485};
    struct imp_batch sparse = {.active=2, .changed=2};
    d.heads[0].hw_active = true;
    d.heads[0].hw_dpy_id = 4;
    d.heads[0].hw_mode = (struct nv_rs_kms_mode_timings)
        {148500,1920,2008,2052,2200,1080,1084,1089,1125,0};
    u.rates[1].n = 7;
    for (int i=0; i<7; ++i)
        u.rates[1].list[i] = (struct nv_rs_kms_mode_timings)
            {clocks[i],3440,3488,3520,3600,1440,1443,1448,totals[i],0};
    u.mode[1] = u.rates[1].list[3];
    sparse.mode[1] = u.mode[1];
    imp_pack(&sparse);
    assert(sparse.wire.heads == 1 && sparse.wire.raster[0].id == 1);
    sparse.wire.possible = sparse.wire.groups = sparse.wire.group[0].count = 1;
    assert(imp_required(&sparse.wire,2,1) == 1);
    sparse.wire.tile[0].slot = 1;
    assert(imp_required(&sparse.wire,2,1) < 0);
    struct nv_rs_drm_device drm = {.kms_dev=&d, .num_heads=2, .num_connectors=1};
    drm.crtcs[1].base.index = 1;
    drm.connectors[0].info.type = 1;
    drm.connectors[0].info.dpy_id = 2048;
    /* edid.hex, base and CTA DTDs followed by the four native DisplayID
     * type I clocks. Put 32 distinct smaller timings before DisplayID. */
    struct drm_display_mode modes[39] = {0};
    for (int i=0; i<7; ++i) {
        modes[i].tm = u.rates[1].list[i];
        modes[i].clock = clocks[i];
        modes[i].hdisplay = 3440;
        modes[i].vdisplay = 1440;
        modes[i].flags = 0;
        modes[i].next = i == 6 ? NULL : &modes[i+1];
    }
    if (!strcmp(argv[1], "edid")) {
        modes[1].type = DRM_MODE_TYPE_PREFERRED;
        modes[2].next = &modes[7];
        for (int i=7; i<39; ++i) {
            modes[i].clock = 65000+i;
            modes[i].hdisplay = modes[i].tm.hdisplay = 1280;
            modes[i].vdisplay = modes[i].tm.vdisplay = 720;
            modes[i].tm.pixel_clock_khz = modes[i].clock;
            modes[i].next = i == 38 ? &modes[3] : &modes[i+1];
        }
    }
    drm.connectors[0].base.probed_modes = modes;
    struct drm_crtc_state dp = {true,true,{.tm=u.mode[1]}};
    struct drm_connector_state cs = {&drm.crtcs[1].base};
    struct nv_rs_atomic_state submission = {.base={.dev=&drm, .crtcs={NULL,&dp}, .conns={&cs}}};
#define state submission.base
    assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
    assert(!d.imp && !calls && !lines && !allocations && !locks && !armed && pictures==1);
    nv_kms.probe_modes = kms_imp_probe;
    imp_init(&d,5);
    nv_rs_save_rates(&drm.connectors[0]);
    assert(drm.connectors[0].rates->n == (!strcmp(argv[1], "edid") ? 32 : 7));
    struct imp_job *job = d.imp;
    const char *test = argv[1];
    assert(argc == 2);
    struct drm_crtc_state upper = {true,true,{.tm=d.heads[0].hw_mode}};
    if (!strcmp(test,"edid")) {
        both = true;
        state.crtcs[0] = &upper;
    }
    assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
    assert(pictures==2 && !stage && !calls && !lines && armed==1 && allocations==2);
    if (!strcmp(test,"edid")) {
        tick(job);
        assert(calls == 8 && lines == 8);
        for (int i=0; i<7; ++i) {
            int j = 1;
            while (j < 8 && sampled[j] != clocks[i])
                ++j;
            assert(j < 8);
        }
    } else if (!strcmp(test,"order")) {
        free(drm.connectors[0].rates);
        drm.connectors[0].rates = NULL;
        dp.adjusted_mode.tm.pixel_clock_khz = 1;
        jiffies += 5*HZ-1;
        fire(job);
        assert(!calls);
        jiffies++;
        fire(job);
        assert(calls==7 && lines==7);
    } else if (!strcmp(test,"queued")) {
        assert(!nv_rs_drm_atomic_commit(&drm,&state,true));
        tick(job);
        assert(!calls && job->committing==1);
        nv_rs_atomic_commit_tail(&state);
        assert(!job->committing);
        // Earlier modeset queued, later plane update overtakes it.
        struct nv_rs_atomic_state plane = {.base={.dev=&drm}};
        assert(!nv_rs_drm_atomic_commit(&drm,&state,true));
        assert(!nv_rs_drm_atomic_commit(&drm,&plane.base,false));
        nv_rs_atomic_state_clear(&plane.base);
        nv_rs_atomic_commit_tail(&state);
        tick(job);
        assert(!calls && !job->committing);
        helper_result=-1;
        assert(nv_rs_drm_atomic_commit(&drm,&state,true)==-1 && !job->committing);
        helper_result=0;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,true));
        nv_rs_atomic_state_clear(&state);
        assert(!job->committing && !refs);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==7);
    } else if (!strcmp(test,"commit")) {
        jiffies += 4*HZ;
        dp.modeset = false;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        assert(armed==2 && pictures==3);
        jiffies += HZ;
        fire(job);
        assert(!calls);
        // A callback that became runnable just before a new tail started.
        jiffies += 4*HZ;
        kms_imp_probe(&d,NV_IMP_BEGIN,0,NULL);
        fire(job);
        assert(!calls);
        kms_imp_probe(&d,NV_IMP_END,0,NULL);
        tick(job);
        assert(calls==7);
        dp.modeset = true;
        kms_imp_probe(&d,NV_IMP_HPD,0,NULL);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        result=6;
        tick(job);
        assert(calls==8 && lines==7 && !job->seen);
    } else if (!strcmp(test,"sleep")) {
        kms_imp_probe(&d,NV_IMP_SLEEP,0,NULL);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(!calls && armed==1 && !job->committing);
        kms_imp_probe(&d,NV_IMP_WAKE,0,NULL);
        tick(job);
        assert(!calls && !lines && draining);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==7);
    } else if (!strcmp(test,"unplug")) {
        u64 gen = kms_imp_probe(&d,NV_IMP_BEGIN,0,NULL);
        kms_imp_probe(&d,NV_IMP_HPD,0,NULL);
        struct nv_rs_imp_head stale = {.index=1, .active=true, .mode=u.mode[1]};
        kms_imp_probe(&d,NV_IMP_HEAD,gen,&stale);
        kms_imp_probe(&d,NV_IMP_END,0,NULL);
        tick(job);
        assert(!calls && !lines && !draining);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==7);
        kms_imp_probe(&d,NV_IMP_HPD,0,NULL);
        assert(!job->seen);
    } else if (!strcmp(test,"unload")) {
        stop(&d);
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(!calls && !lines && draining && armed==1);
    } else if (!strcmp(test,"failure")) {
        result=1;
        tick(job);
        assert(calls==1 && lines==7 && skipped_lines==6 && strstr(logline,"ok=unknown"));
        result=0;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==1 && lines==8 && skipped_lines==7);
    } else if (!strcmp(test,"inflight")) {
        result=7;
        jiffies += 5*HZ;
        assert(!pthread_create(&worker,NULL,fire,job));
        pthread_mutex_lock(&gate);
        while (!waiting) pthread_cond_wait(&cv,&gate);
        // A real submission must finish before the reply is released.
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        assert(pictures==3 && !lines && calls==1 && armed==2);
        released = true;
        pthread_cond_broadcast(&cv);
        pthread_mutex_unlock(&gate);
        assert(!pthread_join(worker,NULL));
        assert(calls==1 && !lines && !job->seen && imp_failure==31);
        tick(job);
        assert(calls==1 && lines==7 && skipped_lines==7);
    } else if (!strcmp(test,"drain")) {
        pthread_t unload;
        result=7;
        jiffies += 5*HZ;
        assert(!pthread_create(&worker,NULL,fire,job));
        pthread_mutex_lock(&gate);
        while (!waiting) pthread_cond_wait(&cv,&gate);
        assert(!pthread_create(&unload,NULL,stop,&d));
        while (!draining) pthread_cond_wait(&cv,&gate);
        assert(!joined && calls==1 && refs==2);
        released = true;
        pthread_cond_broadcast(&cv);
        pthread_mutex_unlock(&gate);
        assert(!pthread_join(unload,NULL));
        assert(joined && calls==1 && !lines && !job->seen && imp_failure==31);
    } else if (!strcmp(test,"clock")) {
        result=5;
        tick(job);
        assert(calls==7 && strstr(logline,"ok=1 tiles=2 dispclk_khz=unknown floor=n/a "));
    } else {
        assert(!strcmp(test,"replay"));
        tick(job);
        assert(calls==7 && lines==7 && strstr(logline,"pclk=962280"));
        assert(strstr(logline,"ok=1 tiles=2 dispclk_khz=123456 floor=n/a"));
        dp.modeset=false;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==7);
        dp.modeset=true;
        dp.adjusted_mode.tm.htotal++;
        for (result=2; result<=4; result++) {
            assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
            tick(job);
            assert(pictures==2+result && calls==6+result && lines==calls);
            assert(strstr(logline,result==3 ? "ok=0" : "ok=unknown"));
        }
        struct drm_crtc_state lg = {true,true,{.tm=d.heads[0].hw_mode}};
        d.heads[0].hw_mode.pixel_clock_khz = 74250;
        state.crtcs[0] = &lg;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==12 && lines==12 && pictures==7);
        state.crtcs[0] = NULL;
        d.heads[0].hw_mode = lg.adjusted_mode.tm;
        kms_imp_probe(&d,NV_IMP_HPD,0,NULL);
        struct nv_rs_imp_rates *rates = drm.connectors[0].rates;
        rates->n = 32;
        for (int i=7; i<32; ++i) {
            rates->list[i] = u.mode[1];
            rates->list[i].pixel_clock_khz += i;
        }
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==20 && lines==20);
        job->status = 31;
        assert(!nv_rs_drm_atomic_commit(&drm,&state,false));
        tick(job);
        assert(calls==20 && lines==21 && strstr(logline,"ok=unknown"));
    }
    nv_rs_atomic_state_clear(&state);
    assert(!refs);
    free(drm.connectors[0].rates);
    free(job);
    return 0;
}
"""


class ModeProbe(unittest.TestCase):
    def test_wire(self):
        own = layouts(TYPES + WIRE + "\nstruct imp_wire data;", LAYOUT)
        self.assertEqual(own, LAYOUT)
        if os.getenv("IMP_SDK"):
            include = Path(os.environ["IMP_SDK"]).resolve()
            sdk = '#include <ctrl/ctrlc372/ctrlc372chnc.h>\nNVC372_CTRL_IS_MODE_POSSIBLE_PARAMS data;'
            names = ["CTRL_IMP_HEAD", "CTRL_IMP_WINDOW", "TILING_ASSIGNMENT",
                     "TILE_ENTRY", "CTRL_IS_MODE_POSSIBLE_PARAMS"]
            target = ["-target", "x86_64-unknown-linux-gnu", "-ffreestanding"]
            request = TYPES.replace("#include <string.h>", "#define memset __builtin_memset")
            request += WIRE + "\nstruct imp_wire data;"
            self.assertEqual(layouts(request, LAYOUT, target), own)
            reference = layouts(sdk, ["NVC372_" + n for n in names],
                                target + ["-I", str(include)])
            self.assertEqual(reference, own)

    def test_gate_and_order(self):
        self.assertIn("static bool ask_mode_possible;", M)
        self.assertIn("module_param(ask_mode_possible, bool, 0444)", M)
        self.assertIn("if (ask_mode_possible && nvdisp_core_is_ca7d(dev))", M)
        session = M[M.index("static void kms_init_rm_display_session("):M.index("#undef KMS_MARK")]
        self.assertRegex(session, r"if \(ask_mode_possible && nvdisp_core_is_ca7d\(dev\)\)\s+"
                         r"imp_init\(dev, h_client\);")
        self.assertIn("if (ctrl_cmd == NV_KMS_IMP_QUERY)", M)
        self.assertRegex(M, r"if \(ask_mode_possible\)\s+out_ops->probe_modes = kms_imp_probe;")
        tail = function(D, "nv_rs_atomic_commit_tail")
        self.assertRegex(tail, r"if \(nv_kms.probe_modes\)\s+nv_rs_probe_modes\(old_state\);")
        self.assertLess(tail.index("nv_rs_probe_modes"), tail.index("commit_modeset_disables"))
        self.assertGreater(tail.index("nv_rs_imp_end"), tail.index("cleanup_planes"))
        self.assertIn("drm_atomic_get_new_crtc_state", function(D, "nv_rs_probe_modes"))

    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.binary = Path(tmp.name) / "imp"
        job = M[M.index("struct imp_snapshot {"):M.index("/* Pin through the drain")]
        # Exercise the real submission path, excluding unrelated task/master accounting.
        submit = function(D, "nv_rs_drm_atomic_commit")
        submit = submit[:submit.index("/* DRM core enforces")] + submit[submit.index("ret = drm_atomic_helper_commit("):]
        state = D[D.index("struct nv_rs_atomic_state {"):D.index("#ifdef NV_RS_HAVE_DRM_ATOMIC_COMMIT", D.index("struct nv_rs_atomic_state {"))]
        program = "\n".join([TYPES, WIRE, STUB, job, DRM, state, submit,
                             function(D, "nv_rs_atomic_state_clear"), function(D, "nv_rs_save_rates"),
                             function(D, "nv_rs_probe_modes"), function(D, "nv_rs_atomic_commit_tail"), MAIN])
        subprocess.run(CC + ["-pthread", "-Wall", "-Wextra", "-Werror", "-o", cls.binary],
                       input=program, text=True, check=True)

    def replay(self, case):
        subprocess.run([self.binary, case], check=True, timeout=5)

    def test_replay(self):
        self.replay("replay")

    def test_edid(self):
        self.replay("edid")

    def test_order(self):
        self.replay("order")

    def test_queued(self):
        self.replay("queued")

    def test_commit(self):
        self.replay("commit")

    def test_sleep(self):
        self.assertIn("NV_IMP_SLEEP", function(M, "nv_rs_ms_cb_suspend"))
        self.assertIn("NV_IMP_WAKE", function(M, "nv_rs_ms_cb_resume"))
        self.replay("sleep")

    def test_unplug(self):
        self.assertIn("NV_IMP_HPD", function(M, "kms_hotplug_irq_trampoline"))
        self.assertIn("NV_IMP_HPD", function(D, "nv_rs_conn_detect"))
        self.replay("unplug")

    def test_unload(self):
        close = function(M, "kms_close_device")
        self.assertLess(close.index("NV_IMP_STOP"), close.index("kfree(dev->imp)"))
        self.assertIn("NV_IMP_STOP", function(M, "nv_rs_ms_cb_remove"))
        for name in ("nv_rs_drm_exit", "nv_rs_drm_unplug_locked", "nv_rs_drm_destroy_device",
                     "nv_rs_drm_release"):
            self.assertIn("NV_IMP_STOP", function(D, name))
        self.replay("unload")

    def test_failure(self):
        self.replay("failure")

    def test_inflight(self):
        self.replay("inflight")

    def test_drain(self):
        self.replay("drain")

    def test_clock(self):
        self.replay("clock")

    def test_mixed_pair(self):
        self.assertRegex(A, r"#define NV_RS_KMS_ABI_VERSION\s+9U")
        self.assertRegex(D, r"nv_rs_kms_get_ops_v2\(&nv_kms, NV_RS_KMS_ABI_VERSION,\s+"
                         r"sizeof\(nv_kms\),\s+sizeof\(struct nv_rs_kms_head_commit\)\);\s+"
                         r"if \(ret\)\s+return ret;")
        guard = M[M.index("int nv_rs_kms_get_ops_v2("):M.index("memset(out_ops, 0, sizeof(*out_ops));")]
        pre = TYPES[:TYPES.index("#define NV_RS_KMS_MAX_HEADS")] + r"""
#include <assert.h>
#include <errno.h>
typedef int32_t s32;
typedef int atomic_t, wait_queue_head_t;
struct list_head { void *p, *q; };
struct mutex { int value; };
#define __aligned(x) __attribute__((aligned(x)))
#define pr_err(...) ((void)0)
"""
        header = re.sub(r"^#include .*", "", A, flags=re.M)
        # v8 used the same guard, with no trailing probe pointer.
        for version in (8, 9):
            h = header
            if version == 8:
                h = re.sub(r"u64 \(\*probe_modes\).*?;", "", h, flags=re.S)
                h = re.sub(r"(#define NV_RS_KMS_ABI_VERSION\s+)9U", r"\g<1>8U", h)
            prog = pre + h + guard + r"""
    return 0;
}
int main(void)
{
    struct nv_rs_kms_ops ops, untouched;
    const unsigned v = NV_RS_KMS_ABI_VERSION;
    size_t bytes = sizeof(ops), other = v == 9 ? 288 : 296;
    size_t head = sizeof(struct nv_rs_kms_head_commit);
    assert(bytes == (v == 9 ? 296 : 288) && head == 272);
    memset(&ops,0xa5,bytes);
    memcpy(&untouched,&ops,bytes);
    assert(nv_rs_kms_get_ops_v2(&ops,v,bytes,head)==0);
    assert(nv_rs_kms_get_ops_v2(&ops,17-v,other,head)==-EINVAL);
    assert(nv_rs_kms_get_ops_v2(&ops,17-v,bytes,head)==-EINVAL);
    assert(nv_rs_kms_get_ops_v2(&ops,v,other,head)==-EINVAL);
    assert(nv_rs_kms_get_ops_v2(&ops,v,bytes,head+1)==-EINVAL);
    assert(!memcmp(&ops,&untouched,bytes));
}
"""
            binary = self.binary.with_name("abi")
            subprocess.run(CC + ["-o", binary], input=prog, text=True, check=True)
            subprocess.run([binary], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
