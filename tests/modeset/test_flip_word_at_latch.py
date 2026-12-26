"""Run the real submission hook, retry loop and event block against a DRM model."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRM = "kernel-open/nvidia-drm/nvidia_rs_drm.c"
MODESET = "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"
ABI = "kernel-open/nvidia-modeset/nv_rs_kms_abi.h"


def block(source, start, end="\n}"):
    at = source.index(start)
    return source[at:source.index(end, at) + len(end)]


def program(root, plant=None):
    drm = (root / DRM).read_text()
    kms = (root / MODESET).read_text()
    abi = (root / ABI).read_text()
    if plant:
        old, new = PLANTS[plant]
        assert drm.count(old) == 1
        drm = drm.replace(old, new)
    flush = block(drm, "static void nv_rs_crtc_atomic_flush(")
    tail = flush[flush.index("\n\tif (crtc_state && crtc_state->event) {"):]
    commit = block(abi, "struct nv_rs_kms_head_commit {", "\n};")
    setup = ""
    if "static bool flip_word_at_latch;" in drm:
        put = block(kms, "if (commit->before_flip &&", "commit->before_flip(commit->before_flip_data);")
        assert put + "\n\t\tnvdisp_pb_kickoff(win_ctrl, dev->win_put[head]);" in kms
        body = block(flush, "if (READ_ONCE(flip_word_at_latch)", "\n\t\t\tif (commit_rc == 0)")
        setup = (block(drm, "struct nv_rs_flip_vblank {", "\n};") + "\n" +
                 block(drm, "static void nv_rs_flip_before_put("))
        setup += """
static void submit_hook(const struct nv_rs_kms_head_commit *commit)
{
    struct { struct { unsigned hi, lo; bool latched; } c9; } head = {
        { new_hi, new_lo, latched }
    }, *hs = &head;
    """ + put + """
}
"""
        at = body.rindex("\n\t\t\tif (commit_rc == 0)")
        setup += (FLUSH_START + "\nstruct nv_rs_flip_vblank flip = { .crtc = crtc };\n"
                  + "if (!commit_rc) {\n" + body[:at] + tail)
    else:
        setup = "static void submit_hook(const struct nv_rs_kms_head_commit *commit) {}\n"
        setup += FLUSH_START + block(flush, "for (tries = 0;", "\n\t\t\t\t}") + tail
    return TYPES + commit + MODEL + setup + CASES


TYPES = r"""
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
#define NV_RS_KMS_ELD_MAX_BYTES 128
struct nv_rs_kms_mode_timings { int dummy; };
struct nv_rs_kms_memory { int dummy; };
"""

MODEL = r"""
struct drm_device { bool event_lock; };
struct drm_crtc { struct drm_device *dev; };
struct drm_crtc_state { bool async_flip, modeset; int *event; };
static struct drm_device dev;
static struct drm_crtc test_crtc = { &dev };
static struct { struct { unsigned window_channel_class; } caps; void *kms_dev; } gpu;
static const char *name;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s: %s\n", name, #x); exit(1); } } while (0)
#define READ_ONCE(v) (v)
#define pr_info(...) ((void)0)
static bool test_bit(int n, const unsigned long *bits) { return (*bits >> n) & 1; }
static bool test_and_set_bit(int n, unsigned long *bits)
{
    bool was_set = test_bit(n, bits);
    *bits |= 1UL << n;
    return was_set;
}
static bool flip_word_at_latch, submitted, confirmed, competing_write, get_fails;
static bool c9_window, paired, needs_modeset, latched;
static unsigned old_hi, old_lo, new_hi, new_lo;
static int get_calls, refs, sent, armed, calls, retry, result, tick;
static u64 count, sequence;
static void submit_hook(const struct nv_rs_kms_head_commit *commit);
static int do_commit(void *ignored, const struct nv_rs_kms_head_commit *commit)
{
    calls++;
    submitted = false;
    submit_hook(commit);
    if (competing_write)
        flip_word_at_latch = !flip_word_at_latch;
    count += tick;
    submitted = true;
    if (calls <= retry)
        return -EBUSY;
    confirmed = result == 0;
    return result;
}
static struct {
    int (*commit_head)(void *, const struct nv_rs_kms_head_commit *);
} nv_kms = { do_commit };

#define usleep_range(a, b) ((void)0)
#define spin_lock_irqsave(lock, flags) do { flags = 0; CHECK(!*(lock)); *(lock) = true; } while (0)
#define spin_unlock_irqrestore(lock, flags) do { (void)(flags); CHECK(*(lock)); *(lock) = false; } while (0)
static bool drm_atomic_crtc_needs_modeset(struct drm_crtc_state *s) { return s->modeset; }
static u64 drm_crtc_vblank_count(struct drm_crtc *crtc)
{
    if (submitted)
        CHECK(crtc->dev->event_lock);
    return count;
}
static int drm_crtc_vblank_get(struct drm_crtc *crtc)
{
    CHECK(crtc->dev->event_lock);
    get_calls++;
    if (get_fails)
        return -EINVAL;
    refs++;
    return 0;
}
static void drm_crtc_vblank_put(struct drm_crtc *crtc)
{
    CHECK(crtc->dev->event_lock && refs == 1);
    refs--;
}
static void drm_crtc_send_vblank_event(struct drm_crtc *crtc, int *event)
{
    CHECK(crtc->dev->event_lock && event && !sent && !armed);
    CHECK(confirmed || (submitted && (get_fails || result == -ENOLINK)));
    sequence = count;
    sent++;
}
static void drm_crtc_arm_vblank_event(struct drm_crtc *crtc, int *event)
{
    CHECK(crtc->dev->event_lock && refs == 1 && event && !sent && !armed);
    armed++;
}
"""

FLUSH_START = r"""
static void deliver(struct drm_crtc_state *crtc_state, struct nv_rs_kms_head_commit commit)
{
    struct drm_crtc *crtc = &test_crtc;
    typeof(gpu) *nv_dev = &gpu;
    int commit_rc = 0, tries;
    unsigned long flags;
"""

CASES = r"""
static void run(const char *test, bool enabled, int advance, bool async, bool modeset,
                bool surface, bool event, int rc, bool should_send)
{
    int word;
    struct drm_crtc_state state = { async, modeset, event ? &word : NULL };
    struct nv_rs_kms_memory mem;
    struct nv_rs_kms_head_commit commit = { .tearing = async, .primary_mem = surface ? &mem : NULL };

    name = test;
    flip_word_at_latch = enabled;
    tick = advance;
    result = rc;
    count = 42;
    sent = armed = refs = calls = get_calls = 0;
    submitted = confirmed = false;
    deliver(&state, commit);
    CHECK(!state.event && !dev.event_lock);
    CHECK(sent == should_send);
    CHECK(armed == (event && !should_send));
    CHECK(refs == armed);
    CHECK(get_calls == (event && !(rc == -ENOLINK || (async && rc == 0))));
    if (armed) {
        spin_lock_irqsave(&dev.event_lock, word);
        drm_crtc_vblank_put(&test_crtc);
        spin_unlock_irqrestore(&dev.event_lock, word);
    }
    if (should_send)
        CHECK(sequence == count);
    CHECK(!refs);
    printf("%s: sent=%d armed=%d refs=%d\n", test, sent, armed, refs);
}

int main(void)
{
    gpu.caps.window_channel_class = 0xc97e;
    c9_window = latched = true;
    old_lo = 0x11;
    new_lo = 0x21;
    run("count advanced after confirmation", true, 1, false, false, true, true, 0, true);
    run("count advanced by two", true, 2, false, false, true, true, 0, true);
    run("count unchanged", true, 0, false, false, true, true, 0, false);
    run("count went backwards", true, -1, false, false, true, true, 0, false);
    run("switch off", false, 1, false, false, true, true, 0, false);
    run("confirmation timed out", true, 1, false, false, true, true, -ETIMEDOUT, false);
    run("DP recheck refused", true, 1, false, true, true, true, -ENOLINK, true);
    run("commit failed", true, 1, false, false, true, true, -EINVAL, false);
    run("tearing", true, 1, true, false, true, true, 0, true);
    run("modeset", true, 1, false, true, true, true, 0, false);
    run("no primary", true, 1, false, false, false, true, 0, false);
    run("no event", true, 1, false, false, true, false, 0, false);
    new_lo = old_lo;
    run("same address", true, 1, false, false, true, true, 0, false);
    new_lo ^= 2;
    run("same address with different layout", true, 1, false, false, true, true, 0, false);
    new_hi = 1;
    run("new high address", true, 1, false, false, true, true, 0, true);
    latched = false;
    run("first image", true, 1, false, false, true, true, 0, false);
    latched = true;
    paired = needs_modeset = true;
    run("paired first image", true, 1, false, false, true, true, 0, false);
    paired = needs_modeset = false;
    gpu.caps.window_channel_class = 0xc67e;
    run("older card", true, 1, false, false, true, true, 0, false);
    gpu.caps.window_channel_class = 0xc97e;
    get_fails = true;
    run("vblank unavailable", true, 1, false, false, true, true, 0, true);
    get_fails = false;
    competing_write = true;
    run("disabled while in flight", true, 1, false, false, true, true, 0, true);
    run("enabled while in flight", false, 1, false, false, true, true, 0, false);
    competing_write = false;
    retry = 1;
    run("busy retry", true, 1, false, false, true, true, 0, true);
    CHECK(calls == 2);
    return 0;
}
"""

PLANTS = {
    "before-confirmation": (
        "commit_rc = nv_kms.commit_head(nv_dev->kms_dev, &commit);",
        """spin_lock_irqsave(&crtc->dev->event_lock, flags);
        drm_crtc_send_vblank_event(crtc, crtc_state->event);
        spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
        commit_rc = nv_kms.commit_head(nv_dev->kms_dev, &commit);""",
    ),
    "always-at-once": (
        "direct = sampled && drm_crtc_vblank_count(crtc) > flip.before;",
        "direct = sampled;",
    ),
    "double-put": ("drm_crtc_vblank_put(crtc);\n\t\t} else {\n\t\t\tdrm_crtc_arm",
                   "drm_crtc_vblank_put(crtc);\n\t\t\tdrm_crtc_vblank_put(crtc);\n\t\t} else {\n\t\t\tdrm_crtc_arm"),
    "missing-put": ("drm_crtc_vblank_put(crtc);\n\t\t} else {\n\t\t\tdrm_crtc_arm",
                    "\n\t\t} else {\n\t\t\tdrm_crtc_arm"),
    "outside-lock": (
        "spin_lock_irqsave(&crtc->dev->event_lock, flags);\n\t\tdirect = sampled && drm_crtc_vblank_count(crtc) > flip.before;",
        "direct = sampled && drm_crtc_vblank_count(crtc) > flip.before;\n\t\tspin_lock_irqsave(&crtc->dev->event_lock, flags);",
    ),
}


def run(root, plant=None):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "flip"
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=gnu11", "-Werror", "-x", "c", "-", "-o", str(exe)],
            input=program(root, plant), text=True, check=True, timeout=30,
        )
        return subprocess.run([exe], timeout=5).returncode


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree", type=Path, default=ROOT)
    parser.add_argument("--plant", choices=PLANTS)
    args = parser.parse_args()
    raise SystemExit(run(args.tree, args.plant))
