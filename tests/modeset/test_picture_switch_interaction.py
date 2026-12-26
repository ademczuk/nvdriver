"""Run the joined DRM and KMS submission blocks for all three picture switches."""

import argparse
from pathlib import Path
import re
import subprocess
import tempfile

from test_flip_word_at_latch import ABI, DRM, MODESET, MODEL, TYPES, block

ROOT = Path(__file__).resolve().parents[2]


def program(root, plant):
    drm = (root / DRM).read_text()
    kms = (root / MODESET).read_text()
    abi = (root / ABI).read_text()
    tail = block(drm, "static void nv_rs_crtc_atomic_flush(")
    if plant:
        old = "if (commit.picture_limit && ps && ps->fb)"
        assert tail.count(old) == 1
        tail = tail.replace(old, "if (flip_word_at_latch && commit.picture_limit && ps && ps->fb)")
    setup = tail[tail.index("if (!commit_rc) {"):tail.index("\n\t\t\tif (commit_rc == 0)")]
    tail = tail[tail.index("\n\tif (crtc_state && crtc_state->event) {"):]
    push = block(kms, "if (will_flip) {\n\t\tu32 fmt", "\n\t\tif (paired) {")
    push = push[:push.rindex("\n\t\tif (paired) {")]
    names = set(re.findall(r"\bNVDISP_[A-Z0-9_]+\b", push))
    defines = [re.search("^#define " + name + " .*$", kms, re.M)[0] for name in sorted(names)]
    return "\n".join((
        TYPES.replace(
            "struct nv_rs_kms_memory { int dummy; };",
            "struct nv_rs_kms_memory { u64 vram_offset; u32 block_linear, rm_ctxdma_handle; };",
        ),
        "#include <string.h>", *defines,
        block(abi, "struct nv_rs_kms_head_commit {", "\n};"),
        block(kms, "struct latch_sample {", "\n};"),
        block(kms, "struct nv_rs_c9_scanout {", "\n};"),
        block(kms, "struct kms_picture_state {", "\n};"),
        MODEL.replace("struct drm_device *dev; };", "struct drm_device *dev; void *primary; };")
             .replace("static void submit_hook", "static int submit_hook")
             .replace("    submit_hook(commit);", "    CHECK(submit_hook(commit) == 0);"),
        STUBS,
        block(drm, "static void nv_rs_picture_input("),
        block(drm, "struct nv_rs_flip_vblank {", "\n};"),
        block(drm, "static void nv_rs_flip_before_put("),
        block(kms, "static void kms_picture_words("),
        PUT + push + "\n}\nreturn 0;\n}\n",
        FLUSH + setup + tail,
        CASES,
    ))


STUBS = r"""
#define NV_RS_GEM_DMABUF 1
#define DMA_FENCE_FLAG_SIGNALED_BIT 0
struct drm_framebuffer { struct { unsigned int id; } base; const struct { u8 cpp[1]; } *format; };
struct nv_rs_gem_object { int kind; bool nvkms_import; };
struct nv_rs_drm_fb {
    struct drm_framebuffer base;
    struct nv_rs_gem_object *nv_gem;
    bool has_modifier;
};
struct drm_plane_state { struct drm_framebuffer *fb; struct { unsigned long flags; } *fence; };
static struct drm_plane_state primary;
#define to_nv_fb(fb) ((struct nv_rs_drm_fb *)(fb))
#define drm_atomic_get_new_plane_state(state, plane) (&primary)
struct nv_rs_kms_head_state { struct nv_rs_c9_scanout c9; struct kms_picture_state picture; };
struct nv_rs_kms_device {
    struct nv_rs_kms_head_state heads[2];
    struct { u32 window_channel_class; } caps;
    u32 win_pb[2], win_put[2];
    bool route_interlocks;
};
static struct nv_rs_kms_device kms_dev;
static struct { u32 method, value; } trace[20], reference[2][20];
static unsigned int writes, observed, active_head;
static bool latch_probe;
static u32 nvdisp_fourcc_to_hw_fmt(u32 class, u32 format) { return format; }
static bool nvdisp_core_is_ca7d(struct nv_rs_kms_device *dev) { return true; }
static bool kms_c9_pin_primary(struct nv_rs_kms_head_state *hs, struct nv_rs_kms_memory *mem, u32 off)
{
    CHECK(!hs->c9.pending);
    hs->c9.pending = mem;
    return true;
}
static void nvdisp_pb_push1(u32 *pb, u32 *put, u32 method, u32 value)
{
    CHECK(*put == writes * 8 && writes < 19);
    trace[writes].method = method;
    trace[writes].value = value;
    writes++;
    *put += 8;
}
static void nvdisp_pb_kickoff(void *unused, u32 put)
{
    trace[writes].method = UINT32_MAX;
    trace[writes++].value = put;
}
static void kms_route_update(struct nv_rs_kms_device *dev, bool update, u32 mask) { CHECK(false); }
static void latch_begin(struct nv_rs_kms_device *dev, u32 head, u32 old_lo)
{
    if (latch_probe) {
        CHECK(head == active_head && old_lo == 0x10005);
        CHECK(trace[writes - 1].method == NVDISP_WIN_UPDATE);
        CHECK(dev->heads[head].c9.put == dev->win_put[head]);
        observed++;
    }
}
"""

PUT = r"""
static int submit_hook(const struct nv_rs_kms_head_commit *commit)
{
    struct nv_rs_kms_device *dev = &kms_dev;
    u32 head = commit->head, win = 2 * head;
    struct nv_rs_kms_head_state *hs = &dev->heads[head];
    struct nv_rs_kms_memory old;
    void *win_ctrl = NULL;
    bool will_flip = true;

    CHECK(commit->picture_fb == (commit->picture_limit ? 73 : 0));
    CHECK(commit->picture_explicit == (bool)commit->picture_limit);
    hs->c9.pending = NULL;
    hs->c9.latched = &old;
    hs->c9.lo = 0x10005;
    hs->c9.hi = 0;
    hs->picture.begin_ns = 2000 + head;
"""

FLUSH = r"""
static void deliver(struct drm_crtc_state *crtc_state, struct nv_rs_kms_head_commit commit)
{
    struct drm_crtc *crtc = &test_crtc;
    typeof(gpu) *nv_dev = &gpu;
    struct nv_rs_flip_vblank flip = { .crtc = crtc };
    struct drm_plane_state *ps = &primary;
    int commit_rc = 0, tries;
    unsigned long flags;
"""

CASES = r"""
int main(void)
{
    struct nv_rs_drm_fb fb = { .base.base.id = 73, .has_modifier = true };
    struct nv_rs_kms_memory mem = { .vram_offset = 0x20000 };
    unsigned int length[2];
    primary.fb = &fb.base;
    gpu.caps.window_channel_class = kms_dev.caps.window_channel_class = 0xca7e;
    kms_dev.route_interlocks = true;
    c9_window = true;
    tick = 1;
    for (unsigned int mask = 0; mask < 8; mask++) {
        for (u32 head = 0; head < 2; head++) {
            int word;
            struct drm_crtc_state state = { .event = &word };
            struct nv_rs_kms_head_commit commit = {
                .head = head, .picture_limit = mask & 1, .primary_mem = &mem,
                .fb_width = 1920 + head * 640, .fb_height = 1080, .fb_pitch = 7680 + 2560 * head,
                .fb_format = 0x42,
            };
            struct kms_picture_state *picture = &kms_dev.heads[head].picture;
            memset(picture, 0, sizeof(*picture));
            memset(trace, 0, sizeof(trace));
            kms_dev.win_put[head] = 0;
            active_head = head;
            writes = observed = sent = armed = refs = calls = get_calls = 0;
            latch_probe = mask & 2;
            flip_word_at_latch = mask & 4;
            name = "picture and event switches";
            deliver(&state, commit);
            CHECK(observed == latch_probe);
            CHECK(picture->sent == (bool)(mask & 1));
            if (mask & 1) {
                CHECK(picture->start_ns == 2000 + head);
                CHECK(picture->storage == 0 && picture->pitch == commit.fb_pitch / 64);
            }
            CHECK(!state.event && calls == 1 && get_calls == 1);
            CHECK(sent == flip_word_at_latch && armed == !sent && refs == armed);
            if (armed) {
                spin_lock_irqsave(&dev.event_lock, word);
                drm_crtc_vblank_put(&test_crtc);
                spin_unlock_irqrestore(&dev.event_lock, word);
            }
            CHECK(!refs);
            if (!mask) {
                length[head] = writes;
                memcpy(reference[head], trace, sizeof(trace));
            } else {
                CHECK(length[head] == writes && !memcmp(reference[head], trace, sizeof(trace)));
            }
        }
    }
    puts("Pictures: eight switch combinations on two heads preserve the Window write trace");
    return 0;
}
"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant", action="store_true", help="gate picture inputs on the flip switch")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "pictures"
        subprocess.run(["cc", "-std=gnu11", "-Werror", "-x", "c", "-", "-o", str(exe)],
                       input=program(ROOT, args.plant), text=True, check=True, timeout=30)
        raise SystemExit(subprocess.run([exe], timeout=5).returncode)
