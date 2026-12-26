"""Replay the source observer on the host. No driver, device access or interrupts."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

M = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"


def block(source, name):
    start = source.index(name)
    return source[start:source.index("\n}", start) + 2]


def program(source):
    assert "module_param_cb(latch_probe, &latch_ops, &latch_probe, 0644)" in source, "missing latch_probe"
    assert "cancel_delayed_work_sync(&latch_end)" in block(source, "static void __exit nv_rs_modeset_exit")
    submit = block(source, "static int kms_hw_commit_head(")
    assert submit.index("u32 old_lo = hs->c9.lo;") < submit.index("hs->c9.lo = lo;")
    assert submit.index("latch_begin(") < submit.index("nvdisp_pb_kickoff(win_ctrl, dev->win_put[head]);", submit.index("latch_begin("))
    arm = submit[submit.rindex("if (c9_window && !paired", 0, submit.index("latch_begin(")):
                 submit.index(";", submit.index("latch_begin(")) + 1]
    assert "hs->c9.latched" in arm and "!commit->tearing" in arm and "!needs_modeset" in arm
    defines = [re.search("^#define " + name + " .*$", source, re.M)[0] for name in (
        "NV_UDISP_CHANNEL_STRIDE", "NVDISP_C9_WIN_ARMED", "NVDISP_WIN_SET_SURF_HI_ISO0",
        "NVDISP_WIN_SET_SURF_LO_ISO0", "NVDISP_C9_ADDR_VALID")]
    return "\n".join([HEADER, *defines, block(source, "struct latch_sample {")+";",
        block(source, "struct nv_rs_c9_scanout {")+";", STUB,
        block(source, "static inline bool nvdisp_core_is_ca7d("),
        block(source, "static u32 nvdisp_primary_window("),
        source[re.search("^#define LATCH_", source, re.M).start():source.index("/* C9+ Window user area:")],
        block(source, "static bool kms_c9_armed("),
        block(source, "static bool kms_c9_finish_primary("),
        block(source, "static bool kms_c9_wait_primary("),
        MODEL.replace("BEGIN_HOOK", arm)])


HEADER = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <stdbool.h>
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#define __iomem
#define U32_MAX UINT32_MAX
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v)=(x))
#define time_before(x,y) ((long)((x)-(y))<0)
#define HZ 1000
#define NV_RS_KMS_MAX_HEADS 2
#define DRM_MODE_FLAG_INTERLACE 16
#define DRM_MODE_FLAG_DBLSCAN 32
#define div_u64(a,b) ((a)/(b))
#define div_s64(a,b) ((a)/(b))
#define sort(a,n,s,c,t) qsort(a,n,s,c)
typedef u64 atomic64_t;
static u64 seal(u64 *p) { u64 old=*p; *p=0; return old; }
#define atomic64_xchg(p,v) seal(p)
#define atomic64_set(p,v) (*(p)=(v))
#define atomic64_inc_return(p) (++(*(p)))
#define GFP_KERNEL 0
static unsigned allocations, freed;
static bool fail_alloc;
static void *kvcalloc(size_t n,size_t size,int flags) {
    allocations++;
    return fail_alloc?NULL:calloc(n,size);
}
static void kvfree(void *p) { if (p) freed++; free(p); }
#define DEFINE_MUTEX(x) int x
#define mutex_lock(p) CHECK(!(*(p))++)
#define mutex_unlock(p) CHECK((*(p))--==1)
static unsigned deny_on;
static bool take(int *p) {
    if (deny_on && !--deny_on) return false;
    return !*p && ++*p;
}
#define mutex_trylock(p) take(p)
struct work_struct { int dummy; };
struct kernel_param { void *arg; };
struct kernel_param_ops { int (*set)(const char *,const struct kernel_param *); int (*get)(char *,const struct kernel_param *); };
#define param_get_uint NULL
#define module_param_cb(...)
#define MODULE_PARM_DESC(...)
#define DECLARE_DELAYED_WORK(a,b) unsigned a
#define schedule_delayed_work(p,n) (*(p)=(n))
#define cancel_delayed_work_sync(p) (*(p)=0)
static int kstrtouint(const char *v,int base,unsigned *out) {
    char *end; unsigned long n=strtoul(v,&end,base);
    if (*end || n>UINT32_MAX) return -EINVAL;
    *out=n; return 0;
}
static unsigned long jiffies;
static u64 irq_due, irq_stamp, irq_count;
static u64 now, transition, step, edge, origin, line_ns, last_io;
static u64 ahead; /* the memory reader (GET_LINE) runs this far ahead of the raster */
static bool from_picture; /* the raster's count starts at the picture, not at vsync */
static bool stuck; /* the raster's count stands still 60 lines before the blanking */
static u64 held_up; /* the task loses the processor between the raster and the doorbell */
static u64 last_get;
static bool wide; /* 3440x1440 instead of 1920x1080 */
static u32 old_addr=0x10005,new_addr=0x20005,reads,misses,put,which,releases;
static bool never,broken,drifting;
static char output[2][300];
static unsigned logs;
static u64 ktime_get_ns(void) { return now; }
#define pr_info(...) do { CHECK(logs<2); snprintf(output[logs++],300,__VA_ARGS__); } while (0)
#define pr_warn_ratelimited(...) ((void)0)
#define kms_trace_update(...) ((void)0)
"""
STUB = r"""
struct nv_rs_kms_memory { int token; };
struct nv_rs_kms_mode_timings { u32 htotal,vtotal,vdisplay,vsync_start,pixel_clock_khz,flags; };
struct nv_rs_kms_device {
    unsigned char *disp_bar0, *disp_fe;
    u32 gpu_id;
    int commit_lock;
    struct { u32 core_channel_class, window_channel_class; } caps;
    struct { struct nv_rs_c9_scanout c9; struct nv_rs_kms_mode_timings hw_mode; } heads[2];
};
static struct nv_rs_kms_device gpu;
static unsigned char bar[0x20000], fe[0x40000];
#define kms_free_memory(d,p) do { CHECK((p)!=NULL); releases++; } while(0)
/* A sleep normally lasts to its upper limit. The wait's own one lasts "step". */
static void sleep_step(unsigned long max) {
    CHECK(!gpu.commit_lock);
    now+=max<200?max*1000+12000:step;
    if (now>=irq_due && !irq_stamp) {
        irq_stamp=now;
        irq_count++;
    }
}
#define usleep_range(a,b) sleep_step(b)
/* NV_PDISP_RG_DPCA: frame 31:16, line 15:0 */
static u32 raster(void) {
    const struct nv_rs_kms_mode_timings *m=&gpu.heads[which].hw_mode;
    CHECK(gpu.commit_lock && (!last_io || now-last_io>=50000));
    last_io=now; reads++;
    if (broken) return ~0U;
    u64 lines=(stuck?m->vdisplay-60:(now-origin)/line_ns)+m->vtotal+
              (from_picture?0:m->vtotal-m->vsync_start);
    return (u32)(lines/m->vtotal<<16 | lines%m->vtotal);
}
static u32 readl(void *p) {
    unsigned off=(unsigned)((unsigned char *)p-bar);
    if ((unsigned char *)p==fe+0x16330+0x800*which) return raster();
    CHECK(off/4096==16+(gpu.caps.core_channel_class==0xca7d?2:1)*which);
    off%=4096;
    /* Without the lock only a look at the address, while others are kept out. */
    CHECK(gpu.commit_lock || (off==0x800+0x670 && gpu.heads[which].c9.waiting));
    if (off==0x208) { /* GET_LINE: the line the memory reader is at, not the raster's */
        const struct nv_rs_kms_mode_timings *m=&gpu.heads[which].hw_mode;
        u64 line=(now+ahead-origin)/line_ns%m->vtotal;
        CHECK(!last_io || now-last_io>=50000);
        last_io=now; reads++;
        return broken?~0U:line<m->vdisplay?(u32)line:0x8000;
    }
    if (off==4) { /* the wait itself asks no more often than without the probe */
        CHECK(now==last_get || now-last_get>=(step<200000?step:200000));
        last_get=now;
        return (!never && now>=transition)?put:0;
    }
    if (off==0x800+0x658) return 0;
    CHECK(off==0x800+0x670);
    if (never || now<transition) {
        CHECK(!last_io || now-last_io>=50000);
        last_io=now; misses++;
        return old_addr;
    }
    return new_addr;
}
"""
MODEL = r"""
static void flip(unsigned head, int hz, int phase, int latch, int irq_lag) {
    struct nv_rs_kms_device *dev=&gpu;
    typeof(dev->heads[0]) *hs=&dev->heads[head];
    struct nv_rs_kms_memory mem[2];
    struct { bool tearing; } c={false}, *commit=&c;
    bool c9_window=true, paired=false, needs_modeset=false;
    u32 old_lo=old_addr;
    void *win_ctrl=bar+0x10000+nvdisp_primary_window(dev,head)*4096; (void)win_ctrl;
    which=head; reads=misses=last_io=last_get=releases=0;
    hs->hw_mode=wide?(struct nv_rs_kms_mode_timings){3600,hz==60?1481:1543,1440,1443,hz==60?319750:799500,0}:
                     (struct nv_rs_kms_mode_timings){2200,1125,1080,1084,hz==60?148500:356400,0};
    line_ns=hs->hw_mode.htotal*1000000ULL/hs->hw_mode.pixel_clock_khz;
    origin=now;
    if (drifting) {
        u64 period=hs->hw_mode.vtotal*line_ns;
        origin=now-(now%period);
        if (origin+hs->hw_mode.vdisplay*line_ns<now+(u64)phase*1000)
            origin+=period;
    }
    edge=origin+hs->hw_mode.vdisplay*line_ns;
    /* Independent phase offsets and refresh periods. No IRQ feeds the observer. */
    now=edge-phase*1000ULL;
    hs->c9.latched=&mem[0]; hs->c9.pending=&mem[1];
    hs->c9.lo=new_addr; hs->c9.put=put=12;
    mutex_lock(&dev->commit_lock);
    BEGIN_HOOK
    now+=held_up; /* the doorbell rings here */
    transition=latch==1?now:edge+(s64)latch*1000;
    irq_due=edge+irq_lag*1000ULL;
    irq_stamp=irq_count=0;
    bool ok=kms_c9_wait_primary(dev,head,true);
    if (irq_lag && latch==0 && !never && step==260000)
        CHECK(!irq_count && now<irq_due && now>=edge);
    CHECK(ok==!never && releases==(unsigned)ok && !hs->c9.waiting);
    CHECK(reads+misses<=40);
    if (ok) CHECK(!hs->c9.pending && hs->c9.latched==&mem[1]);
    mutex_unlock(&dev->commit_lock);
    if (!irq_count) {
        now=irq_due;
        irq_stamp=now;
        irq_count++;
    }
    CHECK(irq_count==1 && irq_stamp>=edge);
    now+=20000000;
}
static void start(void) {
    logs=0; step=260000; never=broken=from_picture=stuck=wide=false; ahead=held_up=0; now=1000000000;
    gpu.caps.core_channel_class=0xca7d; gpu.caps.window_channel_class=0xca7e;
    CHECK(!latch_ops.set("60",NULL) && latch_probe==60 && latch_end==60000);
}
static void finish(unsigned n) {
    jiffies=latch_until;
    latch_report(NULL);
    CHECK(logs==n && !latch_probe && !latch_run && !latch_heads);
    for (unsigned i=0;i<logs;i++) fputs(output[i],stdout);
}
int main(void) {
    gpu.disp_bar0=bar; gpu.disp_fe=fe;
    CHECK(!latch_probe && !latch_run);
    flip(0,60,900,1,0); CHECK(!reads && !misses);
    CHECK(latch_ops.set("1",NULL)==-EBUSY);
    latch_ready=true;
    CHECK(latch_ops.set("301",NULL)==-EINVAL && latch_ops.set("-1",NULL)==-EINVAL);
    fail_alloc=true;
    CHECK(latch_ops.set("1",NULL)==-ENOMEM && !latch_run && !latch_heads && !latch_probe);
    fail_alloc=false;
    CHECK(!latch_ops.set("300",NULL) && !latch_ops.set("0",NULL));
    CHECK(allocations==2 && freed==1);
    for (int h=0;h<2;h++) {
        int hz=h?144:60;
        for (int k=0;k<4;k++) {
            start();
            for (int i=0;i<12;i++)
                flip(h,hz,390+260*(i%9), k==1 || (k==2 && (i&1)) ? 1:0, k==3?4000:0);
            printf("%d Hz %s ",hz,((const char*[]){"edge","immediate","mixed","IRQ+4ms"})[k]);
            finish(1);
            CHECK(strstr(output[0], k==1?"early=12":k==2?"early=6 at=6":"at=12"));
            CHECK(strstr(output[0], k==1?"EARLY":k==2?"MIXED":"AT-REFRESH"));
        }
    }
    for (int k=0;k<2;k++) {
        start(); if (k) step=412000;
        drifting=true;
        for (int i=0;i<13;i++) {
            flip(0,60,390+260*(i%8),1,0);
            flip(1,144,390+260*((5*i)%13),0,4500);
        }
        drifting=false;
        finish(2);
        CHECK(strstr(output[0],"head=0") && strstr(output[0],"EARLY"));
        CHECK(strstr(output[1],"head=1") && strstr(output[1],"AT-REFRESH"));
    }
    /* A sleep of the wait normally lasts 400 us and a bit, and pictures come
     * at any time before the refresh. The right word for each card, both
     * sizes, 60 and 144 Hz. */
    for (int k=0;k<4;k++)
        for (int c=0;c<3;c++) {
            start(); step=412000; wide=k&2;
            for (int i=0;i<24;i++)
                flip(k&1,k&1?144:60,700+137*(i%12),c==1 || (c==2 && (i&1)) ? 1:0,0);
            printf("%s %d Hz, sleeps of 412 us, %s ",wide?"3440x1440":"1920x1080",k&1?144:60,
                   ((const char*[]){"edge","immediate","mixed"})[c]);
            finish(1);
            CHECK(strstr(output[0],c==0?"at=24":c==1?"early=24":"early=12 at=12"));
            CHECK(strstr(output[0],c==0?"AT-REFRESH":c==1?"EARLY":"MIXED"));
        }
    start(); step=400000; flip(0,60,1000,0,5000);
    broken=true; flip(0,144,1200,1,0); broken=false;
    gpu.caps.core_channel_class=0xc97d; gpu.caps.window_channel_class=0xc97e;
    flip(1,144,1200,1,0); CHECK(!reads && !misses);
    never=true; flip(0,60,1000,1,0); CHECK(misses==38 && reads==1);
    finish(2); CHECK(strstr(output[0],"at=1 late=0 unknown=1 dropped=1") && strstr(output[1],"unknown=1 dropped=0") && strstr(output[1],"UNKNOWN"));
    start();
    flip(0,60,1040,0,0);
    CHECK(latch_heads[0].at==1);
    flip(0,60,390,1,0); CHECK(latch_heads[0].known==2);
    finish(1); CHECK(strstr(output[0],"MIXED")); /* one waited, one did not */
    start(); /* seven judged pictures, then eight of seventeen, are too few */
    for (int i=0;i<7;i++) flip(0,60,1200,1,0);
    finish(1); CHECK(strstr(output[0],"early=7") && strstr(output[0],"UNKNOWN"));
    start();
    for (int i=0;i<17;i++) flip(0,60,i<8?1200:100,1,0);
    finish(1); CHECK(strstr(output[0],"early=8 at=0 late=0 unknown=9") && strstr(output[0],"UNKNOWN"));
    start(); step=50000;
    flip(0,60,1200,350,0); CHECK(latch_heads[0].late==1);
    flip(0,60,1200,-200,0); CHECK(latch_heads[0].known==1);
    flip(0,60,1200,160,0); CHECK(latch_heads[0].known==1); /* the margin reaches out of the band */
    finish(1); CHECK(strstr(output[0],"UNKNOWN"));
    start();
    unsigned reserved=allocations, old_freed=freed;
    for(int i=0;i<2003;i++) flip(0,60,1200,1,0);
    CHECK(allocations==reserved && freed==old_freed);
    CHECK(!reads && latch_heads[0].known==2000);
    finish(1); CHECK(strstr(output[0],"flips=2003 sampled=2000"));
    CHECK(strstr(output[0],"dropped=3") && strstr(output[0],"UNKNOWN"));
    start();
    for(int i=0;i<120;i++) flip(0,60,1200,1,0);
    mutex_lock(&latch_lock);
    for(int i=0;i<120;i++) flip(0,60,1200,1,0);
    mutex_unlock(&latch_lock);
    CHECK(!reads && !misses);
    finish(1);
    CHECK(strstr(output[0],"flips=240 sampled=120") && strstr(output[0],"dropped=120"));
    CHECK(strstr(output[0],"UNKNOWN"));
    start();
    for (int i=0;i<10;i++) flip(0,60,1200,1,0);
    deny_on=2; /* admit, then lose the result at completion */
    flip(0,60,1200,1,0);
    CHECK(!deny_on && latch_heads[0].known==10);
    finish(1);
    CHECK(strstr(output[0],"flips=11 sampled=11") && strstr(output[0],"dropped=1"));
    CHECK(strstr(output[0],"UNKNOWN"));
    start();
    for(int i=0;i<12;i++) flip(0,60,1200,i%2,0);
    never=true; flip(0,60,1200,1,0);
    finish(1); CHECK(strstr(output[0],"dropped=1") && strstr(output[0],"UNKNOWN"));
    start();
    struct latch_sample *p=&gpu.heads[0].c9.probe;
    p->run=latch_run; p->reads=1; p->last=now;
    CHECK(!latch_ops.set("45",NULL) && !latch_live(p));
    CHECK(!latch_ops.set("0",NULL) && !latch_end);
    start(); jiffies=latch_until; flip(0,60,1200,1,0); CHECK(!reads); finish(0);
    /* The order names the raster's own counter. The memory reader may be 1.5 ms
     * ahead of it: a card that waits for the refresh still waits. */
    for (int h=0;h<2;h++) {
        start(); ahead=1500000;
        for (int i=0;i<12;i++) flip(h,h?144:60,390+260*(i&1),0,0);
        printf("reader 1.5 ms ahead "); finish(1);
        CHECK(strstr(output[0],"at=12") && strstr(output[0],"AT-REFRESH"));
    }
    /* Nobody says for sure where the raster's count starts. If it is the
     * picture, a waiting card seems early by the lines of sync and porch. */
    for (int k=0;k<2;k++) {
        start(); from_picture=true;
        for (int i=0;i<12;i++) flip(0,60,k?1500+137*(i%5):150,k,0);
        printf("count starts at the picture "); finish(1);
        CHECK(strstr(output[0],k?"EARLY":"UNKNOWN"));
    }
    start(); stuck=true; for (int i=0;i<12;i++) flip(0,60,910,0,0);
    finish(1); CHECK(strstr(output[0],"unknown=12") && strstr(output[0],"UNKNOWN"));
    /* A picture handed in just before the refresh is in the band even if the
     * card takes it at once. That is no proof that the card waited. */
    for (int h=0;h<2;h++) {
        start();
        for (int i=0;i<12;i++) flip(h,h?144:60,100+20*(i%3),1,0);
        printf("at once, just before the refresh "); finish(1);
        CHECK(strstr(output[0],"unknown=12") && strstr(output[0],"UNKNOWN"));
        start(); held_up=890000;
        for (int i=0;i<12;i++) flip(h,h?144:60,990,-99,0);
        printf("at once, doorbell 890 us late "); finish(1);
        CHECK(strstr(output[0],"unknown=12") && strstr(output[0],"UNKNOWN"));
        start(); step=60000; /* the first look after the doorbell comes too soon */
        for (int i=0;i<12;i++) flip(h,h?144:60,150,-30,0);
        printf("at once, but 120 us after the doorbell "); finish(1);
        CHECK(strstr(output[0],"unknown=12") && strstr(output[0],"UNKNOWN"));
    }
    /* A card that does both. The pictures of one kind can't be judged: taken
     * 170 us after the refresh, broken raster, or handed in 300 us before the
     * refresh. They still speak against a uniform word. */
    for (int h=0;h<2;h++) {
        start();
        for (int i=0;i<8;i++) {
            flip(h,h?144:60,1200,1,0);
            broken=h; flip(h,h?144:60,1200,h?0:170,0); broken=false;
        }
        printf("both, waiting ones not judged "); finish(1);
        CHECK(strstr(output[0],"early=8 at=0 late=0 unknown=8") && strstr(output[0],"MIXED"));
        start();
        for (int i=0;i<8;i++) {
            flip(h,h?144:60,390+260*(i%3),0,0);
            flip(h,h?144:60,300,-280,0);
        }
        printf("both, immediate ones not judged "); finish(1);
        CHECK(strstr(output[0],"early=0 at=8 late=0 unknown=8") && strstr(output[0],"MIXED"));
    }
    start(); for (int i=0;i<8;i++) flip(0,60,390+260*(i%3),0,0);
    step=50000; flip(0,60,1200,350,0); /* one picture is taken later */
    finish(1); CHECK(strstr(output[0],"early=0 at=8 late=1") && strstr(output[0],"MIXED"));
    start(); gpu.disp_fe=NULL; flip(0,60,1200,1,0); gpu.disp_fe=fe;
    CHECK(!reads && !misses);
    finish(1); CHECK(strstr(output[0],"unknown=1 dropped=0") && strstr(output[0],"UNKNOWN"));
    CHECK(allocations==freed+1); /* one forced allocation failure */
    puts("PASS");
}
"""


def replay(source):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / ("probe.exe" if os.name == "nt" else "probe")
        subprocess.run([os.environ.get("CC","cc"), "-std=gnu11", "-Wall", "-Werror",
                        "-x","c","-","-o",str(exe)],input=program(source),
                       text=True,check=True,timeout=30)
        run=subprocess.run([exe],capture_output=True,text=True,timeout=5)
        assert not run.returncode, run.stdout+run.stderr
        print(run.stdout,end="")


if __name__=="__main__":
    replay(M.read_text(encoding="utf-8"))
