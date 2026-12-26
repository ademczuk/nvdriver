"""Replay the C9 submission and observation paths. Optional args: LIST_E_ROOT --mutate."""
from pathlib import Path
import os
import sys
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
M = ROOT / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
D = ROOT / "kernel-open/nvidia-drm/nvidia_rs_drm.c"
H = ROOT / "kernel-open/nvidia-modeset/nv_rs_kms_abi.h"


def item(src, token):
    i = src.index(token)
    return src[i:src.index("\n}", i)+2]


def between(s, start, end):
    return s[s.index(start):s.index(end, s.index(start))]


def source(m, d):
    common = PRE
    if "static void kms_picture_words(" in m:
        common += item(m, "struct kms_picture_state {")+";\n"
    if "struct latch_sample {" in m:
        common += item(m, "struct latch_sample {")+";\n"
    common += item(m, "struct nv_rs_c9_scanout {")+";\n"+item(m, "static bool kms_c9_armed(")+FAKES

    primary = between(m, "/* 2. Window geometry", "} else if (commit->primary_mem && commit->primary_mem->rm_ctxdma_handle")
    common += r"""
static int write_image(struct nv_rs_kms_device *dev, const struct nv_rs_kms_head_commit *commit, bool needs_modeset) {
 u32 head=commit->head;
 struct nv_rs_kms_head_state *hs=&dev->heads[head];
 bool c9_window=true,will_flip=true,paired=true;
 u32 win=head*2;
 (void)needs_modeset;
""" + primary + "\n}" + between(m,"\n\t\tif (nvdisp_core_is_ca7d(dev))\n\t\t\tnvdisp_pb_push1(&dev->win_pb[head]", "\t\tif (paired)\n\t\t\tkms_route_update(dev, true, 1U << win);") + "\n}\nreturn 0;\n}\n"
    if "static void kms_picture_words(" not in m:
        return common+OFF
    words = item(m, "static void kms_picture_words(")
    common = common.replace("static int write_image(", words+"\nstatic int write_image(")
    common += item(d,"static void nv_rs_picture_input(")
    common += between(m, "struct kms_picture_line {", "static int kms_commit_head(")
    common += r"""
static void takeover(struct nv_rs_kms_device *dev, u32 head, u32 sample) {
 u32 lo;
""" + between(m,"\t\tlo = kms_ca_primary_armed_lo(dev, head);","\t\tif (!kms_sor_word_valid(lo))") + "\n}\n"
    common += r"""
static void publish(struct nv_rs_kms_device *dev,const struct nv_rs_kms_head_commit *commit,int ret) {
 struct nv_rs_kms_head_state *hs=&dev->heads[commit->head];
 struct kms_picture_line picture={0};
 u32 boot[NV_RS_KMS_MAX_HEADS],boot_mask=0,h;
 locked=1;
""" + between(m,"\tif (commit->picture_limit && kms_picture_available()) {","\tif (ret == 0 && wait_win_ctrl) {")+"\n}\n"
    return common+RUN


PRE = r"""
#include <stdint.h>
#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <stdarg.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define NV_RS_KMS_MAX_HEADS 4
#define NV_RS_GEM_DMABUF 1
#define NVDISP_C9_ADDR_APERTURE_VIDMEM 4U
#define NVDISP_C9_ADDR_VALID 1U
#define DMA_FENCE_FLAG_SIGNALED_BIT 0
#define test_bit(bit,ptr) ((*(ptr) >> (bit)) & 1)
#define READ_ONCE(v) (v)
static u32 readl(void *p);
#define __iomem
#define NVDISP_C9_WIN_ARMED 32
#define NVDISP_WIN_SET_SURF_HI_ISO0 0
#define NVDISP_WIN_SET_SURF_LO_ISO0 4
#define NVDISP_WIN_SET_SIZE 1
#define NVDISP_CA_WIN_POINT_IN0 8
#define NVDISP_WIN_SET_CROPPED_SIZE_IN 9
#define NVDISP_WIN_SET_SIZE_OUT 10
#define NVDISP_WIN_SET_CONTROL 11
#define NVDISP_WIN_PRESENT_CTRL_IMMEDIATE 16U
#define NVDISP_WIN_PRESENT_CTRL_NON_TEARING 1U
#define NVDISP_C9_WIN_INTERLOCK 12
#define NVDISP_C9_WIN_WIN_LOCK 13
#define NVDISP_WIN_UPDATE 14
#define nvdisp_core_is_ca7d(d) true
#define NVDISP_WIN_SET_STORAGE 2
#define NVDISP_WIN_SET_PARAMS 3
#define NVDISP_WIN_SET_PLANAR_STRG0 4
#define nvdisp_fourcc_to_hw_fmt(c,f) (f)
#define div_u64(n,d) ((n)/(d))
#define ktime_to_ns(t) (t)
static u64 ticks=1000;
#define ktime_get() (ticks)
/* Single-threaded stand-in for the shared kernel counter. */
typedef u32 atomic_t;
#define ATOMIC_INIT(n) (n)
#define atomic_read(p) (*(p))
#define atomic_add_unless(p,n,stop) (*(p) != (stop) && ((*(p) += (n)) != 0))
struct nv_rs_kms_memory {u64 vram_offset; u8 block_linear,is_vidmem,picture_kind,picture_kind_known,picture_bl_inferred;};
struct nv_rs_kms_head_commit {
 u32 head, dpy_id, enable, fb_width,fb_height,fb_pitch,fb_format,fb_offset,tearing;
 u64 fb_modifier;
 struct nv_rs_kms_memory *primary_mem;
 u32 picture_limit,picture_fb,picture_connector,picture_cpp;
 u8 picture_import,picture_explicit,picture_reset,picture_fence;
};
struct fence {unsigned long flags;};
struct gem {u32 kind;bool nvkms_import;};
struct fmt {u8 cpp[1];};
struct nv_rs_drm_fb {struct {u32 id;} base;struct fmt *format;struct gem *nv_gem;bool has_modifier;};
#define to_nv_fb(f) (f)
struct drm_plane_state {struct nv_rs_drm_fb *fb;struct fence *fence;};
"""

FAKES = r"""
struct nv_rs_kms_head_state {
 struct nv_rs_c9_scanout c9;
#ifdef TRACING
 struct kms_picture_state picture;
#endif
};
struct nv_rs_kms_device {
 struct nv_rs_kms_head_state heads[4];
 u32 win_pb[4],win_put[4],picture_limit;
 struct {u32 window_channel_class;} caps;
 bool route_interlocks;
};
static int locked,logs;
static u32 regs[16];
static unsigned reads;
static u32 readl(void *p){reads++;return *(u32 *)p;}
static void nvdisp_pb_push1(u32 *pb,u32 *put,u32 word,u32 data){
 (void)pb; *put+=8;printf("write %u %u\n",word,data);
}
#define kms_c9_pin_primary(...) true
#define kms_ca_primary_armed_lo(d,h) sample
#define kms_sor_word_valid(w) ((w)!=~0U)
#define mutex_unlock(m) do {assert(locked);locked=0;} while(0)
static void __attribute__((format(printf,1,2))) printlog(const char *fmt,...) {
 va_list ap;assert(!locked);logs++;va_start(ap,fmt);vprintf(fmt,ap);va_end(ap);
}
#define pr_info printlog
static struct nv_rs_kms_memory mem={0x100000000ULL,1,1,6,1};
static struct nv_rs_kms_head_commit c={
 .primary_mem=&mem,.enable=1,.fb_width=1920,.fb_height=1080,.fb_pitch=7680,
 .fb_format=0x34325258,.fb_offset=256,.fb_modifier=0x0300000000006014ULL,.dpy_id=256,
 .picture_explicit=1,.picture_cpp=4,.picture_fb=42,.picture_connector=81
};
static struct nv_rs_kms_device dev={.caps={0xca7e}};
static void latch(void){
 struct nv_rs_c9_scanout *s=&dev.heads[c.head].c9;
 assert(s->put==dev.win_put[c.head]);regs[1]=s->put;regs[8]=s->hi;regs[9]=s->lo;
 reads=0;
 assert(kms_c9_armed(regs,s)&&reads==6);
 s->latched=c.primary_mem;
}
"""
OFF = r"""
int main(void){write_image(&dev,&c,true);latch();assert(logs==0);return 0;}
"""
RUN = r"""
static void show(bool reset) {
 struct kms_picture_line line={0};
 struct nv_rs_kms_head_state *hs=&dev.heads[c.head];
 hs->picture.begin_ns=ticks;
 write_image(&dev,&c,reset);
 latch();
 ticks+=7000;
 kms_picture_latched(&line,hs,&c);
 kms_picture_print(&line,c.picture_cpp);
 assert(reads==6);
}
int main(void){
 struct gem gem={1};
 struct fmt fmt={{4}};
 struct nv_rs_drm_fb fb={{42},&fmt,&gem,true};
 struct fence f={1};
 struct drm_plane_state ps={&fb,&f};
 struct nv_rs_kms_head_state *hs=&dev.heads[0];
 struct nv_rs_c9_scanout *s=&hs->c9;
 u32 i;
 nv_rs_picture_input(&c,&ps,true);
 assert(c.picture_import&&c.picture_fb==42&&c.picture_fence==1);
 c.picture_limit=0;
 takeover(&dev,0,5);
 assert(!hs->picture.boot_seen);
 show(true);
 assert(!logs&&!atomic_read(&kms_picture_lines));
 puts("END-OFF");
 c.picture_limit=dev.picture_limit=8;
 takeover(&dev,0,~0U);
 assert(!hs->picture.boot_seen);
 takeover(&dev,0,0x1005);
 takeover(&dev,0,0);
 assert(hs->picture.boot_lo==0x1005);
 publish(&dev,&c,-1);
 assert(logs==1);
 kms_picture_boot(1,0x1234500d);
 kms_picture_boot(1,0);
 puts("healthy");
 show(true);
 assert(hs->picture.number==1);
 puts("stride");
 c.fb_pitch++;show(false);c.fb_pitch--;
 puts("blocks");
 c.fb_modifier+=2;
 show(false);
 c.fb_modifier-=2;
 puts("fence");
 f.flags=0;
 nv_rs_picture_input(&c,&ps,true);
 show(false);
 c.picture_fence=0;
 c.picture_explicit=0;
 show(false);
 c.picture_explicit=1;
 mem.picture_kind=7;
 show(false);
 mem.picture_kind=6;
 c.fb_offset+=1;
 show(false);
 c.fb_offset--;
 hs->c9.pending=&mem;
 i=atomic_read(&kms_picture_lines);
 publish(&dev,&c,-1);
 assert(i==atomic_read(&kms_picture_lines));
 hs->c9.pending=NULL;
 mem.is_vidmem=0;
 publish(&dev,&c,0);
 assert(i==atomic_read(&kms_picture_lines));
 mem.is_vidmem=1;
 hs->c9.latched=NULL;
 publish(&dev,&c,0);
 assert(i==atomic_read(&kms_picture_lines));
 hs->c9.latched=&mem;
 regs[9]^=16;
 assert(!kms_c9_armed(regs,s));
 hs->picture.sent=false;
 publish(&dev,&c,0);
 assert(i==atomic_read(&kms_picture_lines));
 c.head=1;
 for(i=0;i<70;i++)show(i==0);
 assert(dev.heads[1].picture.number==8 && hs->picture.number==7);
 c.picture_limit=64;
 for(i=0;i<70;i++)show(i==0);
 assert(dev.heads[1].picture.number==64);
 for(i=0;i<210;i++)show(true);
 assert(atomic_read(&kms_picture_lines)==200 && logs==202);
 puts("CAP");
 show(true);
 assert(logs==202);
 c.picture_limit=0;
 show(true);
 assert(logs==202);
 return 0;
}
"""


def run(m, d):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp)/("probe.exe" if os.name == "nt" else "probe")
        cmd = [os.environ.get("CC", "gcc" if os.name=="nt" else "cc"), "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function", "-Wno-unused-variable", "-x", "c","-", "-o", str(exe)]
        if "static void kms_picture_words(" in m:
            cmd.insert(1, "-DTRACING")
        subprocess.run(cmd, input=source(m,d),text=True,check=True,timeout=30)
        return subprocess.check_output([exe],text=True,timeout=6)


def check():
    m, d = (f.read_text(encoding="utf-8") for f in (M,D))
    result=run(m,d)
    assert "first_pictures" in result, "List E has no first_pictures record"
    assert "module_param(first_pictures, uint, 0644)" in d
    assert "READ_ONCE(first_pictures), 64U" in d
    assert "picture_limit" in H.read_text(encoding="utf-8")
    assert result.split("END-OFF")[0].count("first_pictures")==0
    logs=[l for l in result.splitlines() if l.startswith("first_pictures")]
    for l,end in zip(logs,["OLDPICTURE","OLDPICTURE","OK","OK","STRIDE","BLOCKS","FENCE","NOMOD","KIND","ADDRESS"]):
        assert l.endswith(" "+end),(l,end)
    assert len(logs)==202
    assert "12345000" not in result and "reusable=?" in logs[0]
    assert "expected=100000100 armed=100000100" in logs[3]
    assert "source=import" in logs[3]
    assert "n=1 " in logs[3] and "n=2 " in logs[4]
    assert result.split("CAP")[-1].count("first_pictures")==0
    assert "bhlog=6" in logs[5]
    assert "n=1 " in logs[10] and "head=1 " in logs[10]
    assert len([l for l in result.split("END-OFF")[0].splitlines() if l.startswith("write ")])==11
    print("\n".join(logs[:10]))
    print("first pictures replay passed")


def test_first_pictures():
    check()


def replay(baseline, mutations=False):
    """Compare the exact C9 push extract, then change production strings in memory only."""
    original = (Path(baseline)/M.relative_to(ROOT)).read_text(encoding="utf-8")
    m = M.read_text(encoding="utf-8")
    d = D.read_text(encoding="utf-8")
    before = run(original, d).splitlines()
    result = run(m, d)
    off = result.split("END-OFF")[0].splitlines()
    assert before == off and len(off)==11
    print("List E = off. All",len(off),"Window method/data pairs match through UPDATE")
    for line in off:
        print(line)
    assert off == [x for x in result.split("END-OFF")[1].splitlines() if x.startswith("write ")][:11]
    print("List E = healthy enabled for the same C9 submission")
    if not mutations:
        return
    cases = [
        ('pitch', 'l->pitch_word << 6','l->pitch_word << 5'),
        ('height', '(l->modifier & 15U) > 5U', '(l->modifier & 15U) > 7U'),
        ('pending', 'l->fence == 2)', 'l->fence == 3)'),
        ('kind', '255U) != l->kind', '255U) == l->kind'),
        ('address', 'l->expected != l->armed', 'l->expected == l->armed'),
        ('redaction', 'if (local)', 'if (valid || local)'),
        ('submission','NVDISP_WIN_SET_STORAGE, storage);','NVDISP_WIN_SET_STORAGE, storage ^ 1U);'),
    ]
    for name, old, bad in cases:
        assert m.count(old)==1, old
        mutated=run(m.replace(old,bad),d)
        if name=="submission":
            assert mutated.split("END-OFF")[0].splitlines()!=off
        elif name=="redaction":
            assert "12345000" in mutated
        else:
            assert [x.split()[-1] for x in mutated.splitlines() if x.startswith("first_pictures")][:10] != [
                x.split()[-1] for x in result.splitlines() if x.startswith("first_pictures")][:10]
        print("caught",name)

if __name__=="__main__":
    check()
    if len(sys.argv)>1:
        replay(sys.argv[1], "--mutate" in sys.argv[2:])
