"""Replay a two-output TEST_ONLY and blocking modeset against extracted C."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2] / "kernel-open"
D = (ROOT / "nvidia-drm/nvidia_rs_drm.c").read_text()
M = (ROOT / "nvidia-modeset/nvidia_rs_modeset.c").read_text()
H = (ROOT / "nvidia-modeset/nv_rs_kms_abi.h").read_text()


def block(src, start, end="\n}"):
    pos = src.index(start)
    return src[pos:src.index(end, pos) + len(end)]


def fn(src, name):
    return re.search(r"^static [^;{}]*?\b" + name + r"\([^;{}]*\)\n\{.*?^\}",
                     src, re.M | re.S)[0]


PRE = r"""
#include <errno.h>
#include <limits.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned long long u64;
typedef long long s64, ktime_t;
static ktime_t now_us;
#define ktime_get() now_us
#define ktime_before(a, b) ((a) < (b))
#define ktime_add_ms(a, b) ((a) + (b) * 1000)
#define ktime_us_delta(a, b) ((a) - (b))
#define min(a, b) min_t(__typeof__(a), a, b)
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define clamp_t(t, v, lo, hi) ((t)(v) < (t)(lo) ? (t)(lo) : min_t(t, v, hi))
#define usleep_range(lo, hi) (now_us += (hi))
#define atomic_read(p) (*(p))
typedef int atomic_t;
#define is_power_of_2(x) ((x) && !((x) & ((x) - 1)))
#define __ffs(x) (__builtin_ffs(x) - 1)
struct ratelimit_state { ktime_t stamp; };
#define RATELIMIT_MSG_ON_RELEASE 1
#define RATELIMIT_STATE_INIT_FLAGS(name, interval, burst, flags) { -(interval) * 1000 }
#define DEFINE_RATELIMIT_STATE(name, interval, burst) \
    struct ratelimit_state name = RATELIMIT_STATE_INIT_FLAGS(name, interval, burst, 0)
static __attribute__((unused)) bool __ratelimit(struct ratelimit_state *state) {
    ktime_t *stamp = &state->stamp;
    if (now_us - *stamp < 10000000) return false;
    *stamp = now_us;
    return true;
}
#define U64_MAX ULLONG_MAX
#define U32_MAX UINT_MAX
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,y) ((x)=(y))
#define msleep(ms) ((void)(ms))
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p, v) (*(p) = (v))
#define container_of(p, t, f) ((t *)((char *)(p) - offsetof(t, f)))
#define kzalloc(n, f) calloc(1, n)
#define kfree free
#define div_u64(n, d) ((n) / (d))
#define mutex_lock(p) ((void)0)
#define mutex_unlock(p) ((void)0)
#define NV_RS_KMS_MAX_HEADS 4
#define NV_RS_KMS_CONN_DP 1
#define NV_RS_KMS_CONN_EDP 3
#define NV_RS_GEM_NVKMS 0
#define NV_RS_GEM_DMABUF 1
#define DRM_PLANE_TYPE_PRIMARY 1
#define DRM_PLANE_TYPE_CURSOR 2
#define DRM_PLANE_NO_SCALING 65536
#define DRM_MODE_ATOMIC_TEST_ONLY 0x100
#define DRM_MODE_ATOMIC_ALLOW_MODESET 0x400
#define DRM_IOCTL_MODE_ATOMIC 0xbc
#define CHECK(c) do { if (!(c)) { fprintf(stderr,"FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
/* SLEEP GUARD */
#define HZ 1000
static unsigned long jiffies;
#define time_before(x,y) ((long)((x)-(y)) < 0)
#define __user
#define __printf(a,b) __attribute__((format(printf,a,b)))
#define copy_from_user_nofault(d,s,n) (memcpy(d,s,n), 0)
#define scnprintf snprintf
#define vscnprintf vsnprintf
#define ARRAY_SIZE(x) (sizeof(x)/sizeof(*(x)))
static int lines;
static char last[1024];
static void __printf(1, 2) pr_info(const char *format, ...) {
    va_list ap;
    va_start(ap, format);
    vsnprintf(last, sizeof(last), format, ap);
    va_end(ap);
    lines++;
    fputs(last, stdout);
}
#define pr_warn pr_info
#define pr_warn_ratelimited pr_warn
typedef int spinlock_t;
#define spin_lock(l) CHECK(!(*(l))++)
#define spin_unlock(l) CHECK((*(l))-- == 1)
struct list_head { struct list_head *next, *prev; };
#define INIT_LIST_HEAD(l) ((l)->prev = (l)->next = (l))
#define list_add(n,l) do { (n)->next=(l)->next; (n)->prev=(l); (l)->next->prev=n; (l)->next=n; } while (0)
#define list_del(n) do { (n)->next->prev=(n)->prev; (n)->prev->next=(n)->next; } while (0)
#define list_for_each_entry(p,h,f) for (struct list_head *i=(h)->next; i!=(h) && ((p)=container_of(i,__typeof__(*p),f)); i=i->next)
struct task_struct { int task; };
static struct task_struct task __attribute__((unused));
#define current (&task)
static bool debug_atomic;
struct nv_rs_kms_memory {
    u64 size, vram_offset;
    bool is_vidmem, no_scanout, bar1_revoked;
    u32 rm_ctxdma_handle;
};
struct nv_rs_kms_mem_entry { struct nv_rs_kms_memory mem; u8 scanout_vram_valid; };
struct caps { u32 window_channel_class, core_channel_class, max_sors; bool display_present; };
/* No connector look is open here, so every mode check asks afresh. */
static bool fast_link;
struct kms_look {
    char omitted[320];
    u32 omitted_len;
    struct task_struct *task;
    u32 dpy_id, modes, dp_sor_proto, dp_sors_known, dp_sor_caps_len[4];
    bool dp_sink_known;
    u8 dp_rx_caps[2], dp_sor_caps[4][64];
};
#define kms_look_clock(dev) 0ULL
#define kms_look_sharing(dev, dpy) ((struct kms_look *)NULL)
#define kms_look_add(dev, step, start) ((void)(start))
/* HOTPLUG TYPES */
/* WAKE TYPES */
struct nv_rs_kms_device {
    struct kms_dp_wake_state dp_wake[4];
    struct { bool active; } heads[4];
    int dp_wake_seq;
    /* WAKE PORTS */
    struct caps caps;
    struct kms_look look;
    struct task_struct *drm_validator; int drm_validation_error;
    u32 h_client, ca_boot_dpy[4];
    bool has_physical_connectors, rm_disp_ready, dp_manual_enabled, dp_uhbr_capable;
};
static int rx = 1, queries;
static u32 or_status, or_wire = 8;
static u32 kms_read_or_gsp(struct nv_rs_kms_device *dev, u32 dpy_id,
                          u32 *index, u32 *type, u32 *wire) {
    *type = 2;
    *wire = or_wire;
    return or_status;
}
static u8 rate = 0x14, lanes = 4;
struct kms_dp_aux_reply { u32 st,size,type,retry_ms; };
static bool kms_dp_aux_once_gsp(struct nv_rs_kms_device *dev, u32 dpy, u32 addr, u8 *p,
                                u32 n, bool write, struct kms_dp_aux_reply *reply) {
    CHECK(dpy == 0x800 && !write);
    *reply=(struct kms_dp_aux_reply){.size=n};
    if (addr==0xe) { queries++; *p=rx<0?128:0; return true; }
    if (addr==1 && n==2) { p[0]=rate; p[1]=lanes; return true; }
    reply->st=rx==-2 ? 0x65 : 0x42;
    return false;
}
#define kms_query_or_protocol_gsp(...) ((void)tmds_hz, NVDISP_SOR_PROTO_DP_A)
#define kms_query_dp_caps_gsp(...) false
#define kms_dp_select_sst_rate(...) false
#define kms_dp_read_rx_uhbr_mask_gsp(...) (-EIO)
#define kms_dp2x_uhbr_has_rate(m,l,r) ((void)(m),(void)(r),false)
#define nv_rs_modeset_plan_dp_dsc(...) ((void)dpcd_60,(void)sor_caps_len,-EINVAL)
"""

DRM = r"""
struct drm_device { struct nv_rs_drm_device *dev_private; };
struct drm_minor { struct drm_device *dev; };
struct drm_file { struct drm_minor *minor; };
struct file { struct drm_file *private_data; };
struct drm_mode_atomic { u32 flags, count_objs; };
static long drm_ioctl(struct file *, unsigned int, unsigned long);
struct drm_mode_object { u32 id; };
struct drm_display_mode {
    int clock; u32 hdisplay, hsync_start, hsync_end, htotal, vdisplay, vsync_start, vsync_end, vtotal, flags;
};
typedef const struct drm_display_mode nv_rs_drm_mode_valid_t;
enum drm_mode_status { MODE_OK, MODE_CLOCK_LOW, MODE_CLOCK_HIGH };
struct drm_format_info { u32 format; };
struct drm_framebuffer { struct drm_mode_object base; u32 width,height,offsets[1],pitches[1]; struct drm_format_info *format; };
struct dma_buf { void *ops, *priv; };
struct dma_buf_attachment { struct dma_buf *dmabuf; };
struct drm_gem_object { struct drm_device *dev; void *funcs; struct dma_buf_attachment *import_attach; };
static int nv_rs_vidmem_dmabuf_ops, nv_rs_gem_object_funcs;
struct nv_rs_gem_object { struct drm_gem_object base; struct nv_rs_drm_device *nv_dev; int kind; struct nv_rs_kms_memory *kms_mem; };
struct nv_rs_drm_fb { struct drm_framebuffer base; struct nv_rs_gem_object *nv_gem,*checked_primary; bool has_unscannable_import; };
struct drm_plane_state {
    struct drm_crtc *crtc; struct drm_framebuffer *fb;
    int crtc_x, crtc_y; u32 crtc_w,crtc_h,src_x,src_y,src_w,src_h;
    void *fence;
};
struct drm_plane { struct drm_device *dev; struct drm_plane_state *state; int type; struct drm_mode_object base; };
struct drm_crtc { struct drm_device *dev; struct drm_plane *primary; struct drm_mode_object base; };
struct nv_rs_drm_crtc { struct drm_crtc base; u32 head; };
struct drm_crtc_state { bool async_flip, enable, active, needs_modeset; struct drm_display_mode adjusted_mode, mode; };
struct drm_connector_state { struct drm_crtc *crtc; u32 content_type, colorspace; };
struct drm_connector { struct drm_device *dev; struct drm_connector_state *state; struct drm_mode_object base; };
struct drm_encoder { u32 possible_crtcs; struct drm_mode_object base; };
struct nv_rs_drm_connector { struct drm_connector base; struct drm_encoder encoder; struct { u32 dpy_id,type,sor_index; } info; };
struct nv_rs_drm_device {
    struct drm_device *dev; u32 gpu_id,num_connectors,num_heads;
    struct caps caps; struct nv_rs_kms_device *kms_dev;
    struct nv_rs_drm_connector connectors[2];
    struct nv_rs_drm_crtc crtcs[2];
    /* LOG */
};
typedef struct { struct drm_crtc_state c[2]; struct drm_plane_state p[2]; } nv_rs_drm_atomic_state_t;
#define to_nv_drm_dev(d) ((d)->dev_private)
#define to_nv_crtc(c) ((struct nv_rs_drm_crtc *)(c))
#define to_nv_conn(c) ((struct nv_rs_drm_connector *)(c))
#define to_nv_fb(f) ((struct nv_rs_drm_fb *)(f))
#define to_nv_gem(g) ((struct nv_rs_gem_object *)(g))
#define drm_atomic_get_new_crtc_state(s,c_) (&(s)->c[to_nv_crtc(c_)->head])
#define drm_atomic_get_new_plane_state(s,p_) (&(s)->p[(p_)->base.id - 10])
#define drm_atomic_get_old_plane_state(s,p_) ((p_)->state)
#define drm_atomic_get_new_connector_state(s,co) ((co)->state)
#define drm_atomic_crtc_needs_modeset(c_) ((c_)->needs_modeset)
#define drm_crtc_mask(c_) (1U << to_nv_crtc(c_)->head)
static int drm_atomic_helper_check(struct drm_device *, nv_rs_drm_atomic_state_t *);
static int drm_atomic_helper_check_plane_state(struct drm_plane_state *p, struct drm_crtc_state *c,
                                              int min, int max, bool position, bool disabled) {
    CHECK(min == 65536 && max == 65536 && disabled);
    if (p->src_w != p->crtc_w * 65536 || p->src_h != p->crtc_h * 65536) return -ERANGE;
    return !position && (p->crtc_x || p->crtc_y || p->crtc_w != c->mode.hdisplay ||
                         p->crtc_h != c->mode.vdisplay) ? -EINVAL : 0;
}
static struct {
    __typeof__(&kms_scanout_vram_valid) scanout_vram_valid;
    __typeof__(&kms_validate_mode) validate_mode;
} nv_kms = {kms_scanout_vram_valid,kms_validate_mode};
"""

RUN = r"""
static struct nv_rs_kms_device kms = {.h_client=1, .has_physical_connectors=true, .rm_disp_ready=true,
                                      .ca_boot_dpy={0x800}};
static struct nv_rs_drm_device gpu = {.gpu_id=42,.num_heads=2,.num_connectors=2,.kms_dev=&kms};
static struct drm_device dev = {&gpu};
static struct drm_minor minor = {&dev};
static struct drm_file priv = {&minor};
static struct file file = {&priv};
static struct drm_plane plane[2];
static struct drm_connector_state conn[2];
static struct nv_rs_kms_mem_entry entry[4];
static struct nv_rs_gem_object gem[4];
static struct nv_rs_drm_fb fb[4];
static struct drm_format_info fmt = {0x34325258};
static nv_rs_drm_atomic_state_t state;
static int fence, commits;
static int drm_atomic_helper_check(struct drm_device *d, nv_rs_drm_atomic_state_t *s) {
    for (int i=0;i<2;++i)
        if (!(gpu.connectors[i].encoder.possible_crtcs & drm_crtc_mask(conn[i].crtc))) return -EINVAL;
    for (int i=0;i<2;++i) {
        int rc=nv_rs_plane_atomic_check(&plane[i],s);
        if (rc) return rc;
    }
    for (int i=0;i<2;++i) {
        int rc=nv_rs_crtc_atomic_check(&gpu.crtcs[i].base,s);
        if (rc) return rc;
    }
    return 0;
}
static long drm_ioctl(struct file *f, unsigned cmd, unsigned long arg) {
    if (cmd!=DRM_IOCTL_MODE_ATOMIC) return 17;
    struct drm_mode_atomic *a=(void *)arg;
    /* Model a bad sync_file before any driver callback. */
    if (fence >= 0 && fence != 7) return -EINVAL;
    int rc=CHECK_DRIVER(f->private_data->minor->dev,&state);
    if (!rc && !(a->flags & DRM_MODE_ATOMIC_TEST_ONLY)) commits++;
    return rc;
}
static int submit(bool test) {
    struct drm_mode_atomic req={DRM_MODE_ATOMIC_ALLOW_MODESET | (test ? DRM_MODE_ATOMIC_TEST_ONLY : 0),6};
    return IOCTL(&file,DRM_IOCTL_MODE_ATOMIC,(unsigned long)&req);
}
static void prepare(bool test) {
    fence=test ? -1 : 7;
    for (int i=0;i<2;i++) {
        struct drm_crtc *crtc=&gpu.crtcs[i].base;
        struct drm_display_mode m={.hdisplay=i?3440:1920,.vdisplay=i?1440:1080,
                                   .clock=i?319750:148500,.htotal=i?3600:2200};
        state.c[i]=(struct drm_crtc_state){.active=true,.enable=true,.needs_modeset=true,.mode=m,.adjusted_mode=m};
        state.p[i]=(struct drm_plane_state){.crtc=crtc,.fb=&fb[i+(test?0:2)].base,
            .src_w=m.hdisplay<<16,.src_h=m.vdisplay<<16,.crtc_w=m.hdisplay,.crtc_h=m.vdisplay,
            .fence=test?NULL:&fence};
        conn[1-i]=(struct drm_connector_state){crtc,test?0:2,test?0:1};
    }
}
static void setup(void) {
    /* INIT */
    gpu.dev=&dev; gpu.caps=kms.caps=(struct caps){0xca7e,0xca7d,4,true};
    for (int i=0;i<2;i++) {
        plane[i]=(struct drm_plane){.dev=&dev,.type=DRM_PLANE_TYPE_PRIMARY,.base.id=10+i};
        gpu.crtcs[i]=(struct nv_rs_drm_crtc){{&dev,&plane[i],{20+i}},i};
        gpu.connectors[i]=(struct nv_rs_drm_connector){.base={&dev,&conn[i],{30+i}},
            .encoder={3,{40+i}},.info={i?0x100:0x800,i?2:1,1}};
    }
    for (int i=0;i<4;i++) {
        entry[i]=(struct nv_rs_kms_mem_entry){{.size=32U<<20,.is_vidmem=true},1};
        gem[i]=(struct nv_rs_gem_object){.nv_dev=&gpu,.kms_mem=&entry[i].mem};
        fb[i]=(struct nv_rs_drm_fb){.base={.base.id=50+i,.width=i%2?3440:1920,
                                        .height=i%2?1440:1080,.pitches={i%2?13760:7680},.format=&fmt},.nv_gem=&gem[i]};
    }
}
#define HAS(s) CHECK(strstr(last,s)!=NULL)
int main(int argc, char **argv) {
    setup();
    CHECK(IOCTL(&file,123,0)==17);
    prepare(true);
    CHECK(submit(true)==0 && !lines && !commits && fb[1].checked_primary==&gem[1]);
    prepare(false);
    CHECK(submit(false)==0 && !lines && commits==1 && fb[3].checked_primary==&gem[3]);
    CHECK(queries==2 && kms.ca_boot_dpy[0]==0x800);
    /* The next KWin test can reuse the drawn FB and a valid sync_file.
       A fresh test buffer may also have an exported sync_file. */
    CHECK(!submit(true) && !lines && commits==1);
    prepare(true);
    fence=7;
    state.p[0].fence=state.p[1].fence=&fence;
    CHECK(!submit(true) && !lines && commits==1);
    if (argc>1) {
        for(int i=0;i<58;++i) {
            prepare(true);
            CHECK(!submit(true));
            prepare(false);
            state.p[1].crtc_w--; state.p[1].src_w-=65536;
            CHECK(submit(false)==-EINVAL);
            jiffies+=270;
        }
        prepare(true);
        CHECK(!submit(true));
        prepare(false);
        CHECK(!submit(false));
        CHECK(lines==5);
        HAS("accepted"); HAS("real=58");
        return 0;
    }
    prepare(true);
    entry[1].mem.bar1_revoked=true;
    CHECK(submit(true)==-EINVAL && !lines);
    entry[1].mem.bar1_revoked=false;
    CHECK(!submit(true));
    prepare(false);
    entry[3].mem.bar1_revoked=true;
    CHECK(submit(false)==-EINVAL);
    CHECK(lines==1);
    HAS("head=1"); HAS("revoked"); HAS("fb=53");
    CHECK(submit(false)==-EINVAL && lines==1);
    jiffies=4999;
    CHECK(submit(false)==-EINVAL && lines==1);
    entry[2].mem.bar1_revoked=true;
    CHECK(submit(false)==-EINVAL && lines==2); HAS("head=0");
    entry[2].mem.bar1_revoked=false;
    jiffies=5000;
    CHECK(submit(false)==-EINVAL && lines==3); HAS("repeats=2");
    entry[3].mem.bar1_revoked=false;
    CHECK(!submit(true) && lines==3);
    CHECK(!submit(false) && lines==4);
    HAS("accepted"); HAS("real=5"); HAS("test=1");
    CHECK(!submit(false) && lines==4);

    prepare(true);
    debug_atomic=true;
    fb[1].has_unscannable_import=true;
    CHECK(submit(true)==-EINVAL && lines==5); HAS("test=1"); HAS("import");
    fb[1].has_unscannable_import=false;
    debug_atomic=false;
    CHECK(!submit(true));
    prepare(false);
    entry[3].scanout_vram_valid=0;
    CHECK(submit(false)==-EINVAL); HAS("unresolved");
    entry[3].scanout_vram_valid=1;
    fb[3].base.offsets[0]=1;
    CHECK(submit(false)==-EINVAL); HAS("align");
    fb[3].base.offsets[0]=0;
    fb[3].checked_primary=NULL; gem[3].kind=NV_RS_GEM_DMABUF;
    CHECK(submit(false)==-EINVAL); HAS("source"); HAS("kind=1");
    gem[3].kind=NV_RS_GEM_NVKMS;
    state.p[1].crtc_x=1;
    CHECK(submit(false)==-EINVAL); HAS("cover"); HAS("dst=1,0"); HAS("3440x1440");
    state.p[1].crtc_x=0; state.p[1].src_w-=65536;
    CHECK(submit(false)==-ERANGE); HAS("scal");
    prepare(false);
    int q=queries;
    fence=42;
    CHECK(submit(false)==-EINVAL && queries==q); HAS("drm-core");
    fence=7;
    gpu.connectors[0].encoder.possible_crtcs=1;
    CHECK(submit(false)==-EINVAL); HAS("encoder"); HAS("head=1"); HAS("dpy=0x800");
    gpu.connectors[0].encoder.possible_crtcs=3;
    lanes=1; rate=6;
    CHECK(submit(false)==-EINVAL); HAS("mode-no-sor"); HAS("dpy=0x800"); HAS("319750");
    lanes=4; rate=0x14;
    CHECK(!submit(false));
    int n=lines;
    rx=-1;
    CHECK(submit(true)==-EINVAL && lines==n);
    rx=-2;
    CHECK(submit(false)==-EINVAL && lines==n+1); HAS("mode-ext-caps");
    CHECK(!kms.drm_validator);
    rx=1;
    CHECK(!submit(false) && lines==n+1);
    state.c[1].async_flip=true;
    CHECK(submit(false)==-EINVAL); HAS("async");
    state.c[1].async_flip=false; state.c[1].adjusted_mode.clock=0;
    CHECK(submit(false)==-EINVAL); HAS("clock=0");
    struct drm_connector *c=&gpu.connectors[0].base;
    CHECK(nv_rs_conn_mode_valid(c,&state.c[1].adjusted_mode)==MODE_CLOCK_LOW);
    prepare(false);
    CHECK(nv_rs_conn_mode_valid(c,&state.c[1].adjusted_mode)==MODE_OK);
    CHECK(!submit(false));
    jiffies+=5000;
    CHECK(!submit(false)); HAS("accepted"); HAS("test=2");
    struct nv_rs_kms_memory *mem=&entry[3].mem;
    mem->no_scanout=true;
    CHECK(submit(false)==-EINVAL); HAS("no-scanout");
    mem->no_scanout=false; mem->is_vidmem=false;
    CHECK(submit(false)==-EINVAL); HAS("not-vidmem");
    mem->is_vidmem=true; fb[3].base.offsets[0]=mem->size;
    CHECK(submit(false)==-EINVAL); HAS("offset=33554432");
    fb[3].base.offsets[0]=0; mem->vram_offset=U64_MAX-15;
    CHECK(submit(false)==-EINVAL); HAS("overflow");
    mem->vram_offset=0;
    fb[3].checked_primary=NULL; gem[3].nv_dev=NULL;
    CHECK(submit(false)==-EINVAL); HAS("source-owner"); HAS("head=1");
    struct dma_buf db={.ops=&nv_rs_vidmem_dmabuf_ops};
    struct dma_buf_attachment att={&db};
    gem[3].nv_dev=&gpu; gem[3].kind=NV_RS_GEM_DMABUF; gem[3].base.import_attach=&att;
    CHECK(submit(false)==-EINVAL); HAS("source-export");
    gem[1].base.funcs=&nv_rs_gem_object_funcs; gem[1].base.dev=&dev; db.priv=&gem[1].base;
    CHECK(!submit(false) && fb[3].checked_primary==&gem[1]);
    plane[1].type=DRM_PLANE_TYPE_CURSOR;
    CHECK(submit(false)==-EINVAL); HAS("cursor-disabled");
    gpu.caps.core_channel_class=0xc77d;
    CHECK(submit(false)==-EINVAL); HAS("cursor-size");
    plane[1].type=DRM_PLANE_TYPE_PRIMARY;
    state.c[1].adjusted_mode.clock=2200000;
    CHECK(submit(false)==-EINVAL); HAS("clock-31bit");
    CHECK(nv_rs_conn_mode_valid(c,&state.c[1].adjusted_mode)==MODE_CLOCK_HIGH);
    prepare(false);
    state.p[1].crtc=NULL;
    CHECK(submit(false)==-EINVAL); HAS("primary-pair");
    state.p[1].fb=NULL;
    state.c[1].needs_modeset=false; state.c[1].async_flip=true;
    CHECK(submit(false)==-EINVAL); HAS("async-fb");
    prepare(false);
    CHECK(!submit(false));
    puts("PASS");
    return 0;
}
"""


def program(sleep_guard=None):
    if sleep_guard is None:
        sleep_guard = "#define nv_rs_sleep_get() true\n#define nv_rs_sleep_put() ((void)0)"

    defs = "\n".join(line for line in M.splitlines() if line.startswith((
        "#define NV_ERR_BUSY_RETRY", "#define NV_ERR_TIMEOUT", "#define NV_DPCD_MAX_",
        "#define NV0073_DP_GET_CAPS_SIZE_", "#define NV_DPCD14_", "#define KMS_DP_RX_CAPS_",
        "#define NVDISP_SOR_PROTO_", "#define NV_DRM_FMT_", "#define KMS_DP_WAKE_MS")))
    fourcc = M[M.index("#define NV_FOURCC"):M.index("#define NV_DRM_FMT_RGB565")]
    wake_types = "\n".join(block(src, name + " {", "\n};") for src, name in (
        (H, "struct nv_rs_kms_mode_timings"), (M, "struct kms_dp_rx_caps"),
        (M, "struct kms_dp_wake_state")))
    pause = "struct kms_dp_wake_pause {" in M
    if pause:
        wake_types += "\n" + block(M, "struct kms_dp_wake_pause {", "\n};")
    replug = "struct kms_dp_wake_port {" in M
    if replug:
        wake_types += "\n" + block(M, "struct kms_dp_wake_port {", "\n};")
    pre = PRE.replace("/* WAKE PORTS */",
                      "struct kms_dp_wake_port dp_wake_port[32];" if replug else "u32 edid_crc[32];")
    if replug:
        pre = pre.replace("/* HOTPLUG TYPES */",
                          "struct work_struct { int unused; };\n"
                          "struct delayed_work { struct work_struct work; bool pending; };")
        pre = pre.replace("int dp_wake_seq;", "int dp_wake_seq, hotplug_pending; struct delayed_work hotplug_work;")
    if "kms_queue_wake_retry(" in M:
        head = block(M, "struct nv_rs_kms_head_state {", "\n};")
        fields = head[head.index("\n"):head.index("\n\tstruct kms_picture_state")]
        pre = pre.replace("struct { bool active; } heads[4];",
                          "struct nv_rs_kms_head_state { bool active; "
                          "struct nv_rs_kms_device *dev;" + fields + " } heads[4];")
        pre = pre.replace("bool pending; };", "bool pending; unsigned long due; };")
    parts = [pre.replace("/* WAKE TYPES */", wake_types).replace("/* SLEEP GUARD */", sleep_guard),
             fourcc, defs,
             block(M, "struct nv_rs_dp_dsc_mode {", "\n};"),
             block(M, "struct nv_rs_dp_dsc_plan {", "\n};")]
    parts.extend(fn(M, name) for name in (
        "kms_scanout_vram_valid", "nvdisp_fourcc_is_10bpc", "kms_dp14_norm_link_bw",
        "kms_dp14_norm_lanes", "kms_dp14_uncomp_cap_mbps", "kms_dp14_uncomp_cap_bps_margin",
        "kms_dp_aux_transfer_until_gsp", "kms_dp_read_rx_link_caps_gsp",
        "kms_validate_mode_locked")
    )
    if replug:
        parts.append(fn(M, "kms_dp_wake_current"))
    if pause:
        parts.extend(fn(M, name) for name in ("kms_dp_native_proto", "kms_dp_pause_matches"))
    parts.extend(fn(M, name) for name in ("kms_dp_wake_mode", "kms_validate_mode"))
    parts.append("#define wake_mode(...) kms_dp_wake_mode(__VA_ARGS__"
                 + (", true)" if pause else ")"))
    patched = "nv_rs_atomic_ioctl(" in D
    if patched:
        parts.append(block(D, "enum nv_rs_reject {", "\n};\n#endif\n\nstruct nv_rs_drm_device {")
                     .split("#endif")[0])
        parts.append(DRM.replace("/* LOG */", "struct nv_rs_atomic_log log;"))
        parts.append(D[D.index("static __printf(4, 5) void nv_rs_reject("):D.index("#else\n#define nv_rs_reject")])
        parts.append(fn(D, "nv_rs_primary_reject"))
    else:
        parts.append(DRM)
    if "static bool nv_rs_pitch_valid(" in D:
        parts.append(fn(D, "nv_rs_pitch_valid"))
    parts.extend(fn(D, name) for name in (
        "nv_rs_primary_source", "nv_rs_c9_primary", "nv_rs_plane_atomic_check",
        "nv_rs_drm_mode_to_kms_timings", "nv_rs_drm_pclk_exceeds_31bit_limit",
        "nv_rs_async_flip_fb_programmable", "nv_rs_crtc_atomic_check", "nv_rs_conn_mode_valid"))
    parts.append(RUN.replace("/* INIT */", "INIT_LIST_HEAD(&gpu.log.pending);" if patched else "")
                 .replace("CHECK_DRIVER(", "nv_rs_drm_atomic_check(" if patched else "drm_atomic_helper_check(")
                 .replace("IOCTL(", "nv_rs_atomic_ioctl(" if patched else "drm_ioctl("))
    return "\n".join(parts)


# Compile the complete init and registration functions against inert stand-ins.
WIRING = r"""
#define __init
#define __ro_after_init
#define NV_RS_KMS_MAX_GPUS 32
#define DRIVER_MODESET 1
#define DRIVER_ATOMIC 2
#define DEFINE_DRM_GEM_FOPS(name) static const struct file_operations name = {drm_ioctl,drm_compat_ioctl,77}
#define compat_ptr(x) ((void *)(x))
#define spin_lock_init(p) (*(p)=0)
#define mutex_init(p) ((void)0)
#define atomic_set(p,v) ((void)0)
#define atomic64_set(p,v) ((void)0)
#define IS_ERR(p) false
#define PTR_ERR(p) (-EINVAL)
#define pci_dev_get(p) (p)
#define pci_dev_put(p) ((void)0)
#define to_pci_dev(p) ((struct pci_dev *)(p))
#define pci_domain_nr(b) 0
#define PCI_SLOT(n) 0
#define nv_rs_drm_find_gpu_pci() NULL
#define nv_rs_drm_unplug_locked(...) ((void)0)
#define nv_rs_drm_destroy_device(...) ((void)0)
#define drm_dev_get(p) ((void)0)
#define drm_dev_put(p) ((void)0)
#define nv_rs_setup_kms_objects(p) 0
#define nv_rs_drm_remove_conflicting_fb(p) ((void)0)
#define nv_rs_drm_setup_fbdev(p) ((void)0)
#define platform_device_unregister(p) ((void)0)
#define platform_device_register_simple(...) (&platform)
#define list_add_tail list_add
#define drm_dev_alloc(d,p) ((void)(p), &mock_dev)
#define drm_dev_register(d,f) 0
#define nv_rs_kms_get_ops_v2(...) 0
#define alloc_workqueue(...) ((void *)1)
#define destroy_workqueue(p) ((void)0)
static struct device { int *bus; } device;
struct pci_dev { struct device dev; struct { int number; } *bus; };
static struct platform_device { struct device dev; } platform;
static int pci_bus_type;
static bool nv_rs_drm_exiting, modeset=true, fbdev, compat_drm_name;
static bool semsurf_keep, rm_keep, broken;
static void nv_rs_rmapi_set_semsurf_keep(bool enabled) { CHECK(semsurf_keep && rm_keep != enabled); rm_keep = enabled; }
static void *nv_rs_fence_wq;
static int nv_rs_drm_kms_callbacks;
static struct list_head nv_rs_drm_devices;
static struct drm_device mock_dev;
static int open_dev(u32 id, struct nv_rs_kms_device **out) { *out=NULL; return broken ? -EIO : 0; }
static int caps_dev(struct nv_rs_kms_device *d, struct caps *c) { c->os_device_ptr=&device; return 0; }
static void close_dev(struct nv_rs_kms_device *d) {}
static int enumerate(u32 *out, u32 count) {return 0;}
static void callbacks(void *cb) { CHECK(rm_keep == semsurf_keep); }
static struct { __typeof__(&open_dev) open_device; __typeof__(&caps_dev) get_gpu_caps;
    __typeof__(&close_dev) close_device; __typeof__(&enumerate) enumerate_gpus;
    __typeof__(&callbacks) set_drm_callbacks; } nv_kms = {open_dev,caps_dev,close_dev,enumerate,callbacks};
typedef long (*io)(struct file *,unsigned,unsigned long);
struct file_operations { io unlocked_ioctl,compat_ioctl; int other; };
static long drm_ioctl(struct file *f,unsigned cmd,unsigned long arg) { return -EINVAL; }
static long drm_compat_ioctl(struct file *f,unsigned cmd,unsigned long arg) { return cmd == DRM_IOCTL_MODE_ATOMIC ? drm_ioctl(f,cmd,arg) : 53; }
static struct { const struct file_operations *fops; const char *name; int driver_features; } nv_rs_drm_driver;
"""
WIRE_MAIN = r"""
int main(int argc, char **argv) {
    semsurf_keep = argc > 1;
    INIT_LIST_HEAD(&nv_rs_drm_devices);
    nv_rs_drm_driver.fops=&nv_rs_drm_fops;
    broken = true;
    CHECK(nv_rs_drm_init() == -EIO && !rm_keep);
    broken = false;
    CHECK(!nv_rs_drm_init() && rm_keep == semsurf_keep);
    struct drm_minor minor={&mock_dev};
    struct drm_file priv={&minor};
    struct file file={&priv};
    const struct file_operations *ops=nv_rs_drm_driver.fops;
    CHECK(ops->other==77 && ops->compat_ioctl(&file,0,0)==53);
    struct drm_mode_atomic a={.flags=DRM_MODE_ATOMIC_TEST_ONLY};
    lines=0;
    CHECK(ops->compat_ioctl(&file,DRM_IOCTL_MODE_ATOMIC,(unsigned long)&a)==-EINVAL && !lines);
    a.flags=DRM_MODE_ATOMIC_ALLOW_MODESET;
    CHECK(ops->unlocked_ioctl(&file,DRM_IOCTL_MODE_ATOMIC,(unsigned long)&a)==-EINVAL);
#ifdef CONFIG_PRINTK
    CHECK(lines==1 && mock_dev.dev_private->log.tests==1);
    CHECK(mock_dev.dev_private->log.pending.next==&mock_dev.dev_private->log.pending);
#else
    CHECK(!lines);
#endif
    kfree(mock_dev.dev_private);
    return 0;
}
"""


def wiring():
    fields = """struct list_head link; struct pci_dev *pdev; struct platform_device *plat_dev;
        bool removing,is_placeholder;
#ifdef CONFIG_PRINTK
        struct nv_rs_atomic_log log;
#endif"""
    return "\n".join((
        PRE.split("static int rx =")[0].replace("/* WAKE TYPES */", "struct kms_dp_wake_state { int unused; };")
        .replace("bool display_present;", "bool display_present; void *os_device_ptr;"),
        block(D, "#ifdef CONFIG_PRINTK\nenum nv_rs_reject {", "\n#endif"),
        DRM.split("static int drm_atomic_helper_check(")[0].replace("/* LOG */", fields),
        WIRING, "#ifdef CONFIG_PRINTK", fn(D, "nv_rs_log_due"), fn(D, "nv_rs_atomic_ioctl"), "#endif",
        block(D, "DEFINE_DRM_GEM_FOPS(", "\n#endif\n#endif"),
        fn(D, "nv_rs_drm_register_gpu"), fn(D, "nv_rs_drm_init"), WIRE_MAIN))


class AtomicRefusal(unittest.TestCase):
    @unittest.skipUnless("nv_rs_atomic_ioctl(" in D, "diagnostic fops absent")
    def test_registration(self):
        for config in ([], ["-DCONFIG_PRINTK"]):
            with self.subTest(config=config), tempfile.TemporaryDirectory() as tmp:
                exe = Path(tmp) / "wire"
                cc = [os.getenv("CC", "cc"), "-std=gnu11", "-Wall", "-Werror",
                      "-Wno-unused-variable", "-DCONFIG_COMPAT", *config, "-x", "c", "-"]
                subprocess.run(cc + ["-o", exe], input=wiring(), text=True, check=True)
                subprocess.run([exe], check=True, timeout=10)
                subprocess.run([exe, "semsurf_keep=1"], check=True, timeout=10)
        # Unloading: the RM keeps the setting until the last worker is gone.
        self.assertRegex(fn(D, "nv_rs_drm_exit"), r"rcu_barrier\(\);\n\tif \(semsurf_keep\)\n\t\tnv_rs_rmapi_set_semsurf_keep\(false\);")

    @unittest.skipUnless("nv_rs_atomic_ioctl(" in D, "diagnostic fops absent")
    def test_unclassified_stage(self):
        # Same errno before and after the driver's check. No real DRM dispatch.
        start = program().split("int main(")[0]
        anchor = "if (!rc && !(a->flags & DRM_MODE_ATOMIC_TEST_ONLY)) commits++;"
        self.assertEqual(start.count(anchor), 1)
        start = start.replace(anchor, "if (!rc && a->count_objs == 6) return -EINVAL; " + anchor)
        probe = start + r"""
int main(void) {
    setup();
    prepare(false);
    fence = 42;
    CHECK(submit(false) == -EINVAL && !queries && lines == 1);
    HAS("drm-core helper_ok=0");
    fence = 7;
    CHECK(submit(false) == -EINVAL && queries == 1 && lines == 2);
    HAS("drm-core helper_ok=1");
    CHECK(submit(false) == -EINVAL && lines == 2);
    fence = 42;
    CHECK(submit(false) == -EINVAL && lines == 2 && gpu.log.real == 4);
    CHECK(gpu.log.pending.next == &gpu.log.pending && !gpu.log.lock);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "stage"
            cc = [os.getenv("CC", "cc"), "-std=gnu11", "-DCONFIG_PRINTK", "-x", "c", "-"]
            subprocess.run(cc + ["-o", exe], input=probe, text=True, check=True)
            subprocess.run([exe], check=True, timeout=10)

    def test_kwin(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "probe"
            cc = [os.getenv("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                  "-Wno-unused-parameter", "-DCONFIG_PRINTK", "-x", "c", "-"]
            subprocess.run(cc + ["-o", exe], input=program(), text=True, check=True)
            for args in ([], ["retry"]):
                with self.subTest(args=args):
                    self.assertEqual(subprocess.run([exe, *args], timeout=10).returncode, 0)


if __name__ == "__main__":
    unittest.main()
