"""Replay a two-head DPMS wake through the extracted DRM check and KMS wake path."""
from pathlib import Path
import argparse
import os
import runpy
import subprocess
import tempfile
import unittest

KIT = runpy.run_path(str(Path(__file__).with_name("test_atomic_refusal.py")))
M, fn, block = (KIT[name] for name in ("M", "fn", "block"))


RM = (Path(__file__).resolve().parents[2] / "kernel-open/nvidia/rmapi_node.c").read_text()
GUARD_STUBS = r"""
typedef long atomic_long_t;
#define ATOMIC_LONG_INIT(v) (v)
#define atomic_long_read(p) (*(p))
#define atomic_long_dec(p) do { CHECK(*(p)>0); --*(p); } while (0)
#define module_param(...)
#define MODULE_PARM_DESC(...)
#define EXPORT_SYMBOL_GPL(...)
#define ktime_get_boottime_ns() 0ULL
#define NSEC_PER_SEC 1000000000ULL
#define pr_info(...) ((void)0)
static long atomic_long_cmpxchg(long *p, long old, long val) {
    long prev = *p;
    if (prev == old)
        *p = val;
    return prev;
}
static bool atomic_long_add_unless(long *p, long n, long unless) {
    if (*p == unless)
        return false;
    *p += n;
    return true;
}
"""

SINKS = r"""
struct sink {
    bool awake, never, partial, unplug_on_read, power_error;
    ktime_t ready_at;
    u8 rate, lanes;
    unsigned reads, wakes, writes, ack_after;
    u32 hint, delay_us, write_size;
    bool fail_train;
    struct kms_dp_rx_caps trained;
};
static struct sink sinks[2] = {
    {.awake = true, .rate = 0x14, .lanes = 4},
    {.awake = true, .rate = 0x14, .lanes = 4},
};
static unsigned total_reads, train_count[2];
static unsigned index_of(u32 dpy)
{
    CHECK(dpy == 0x800 || dpy == 0x100);
    return dpy == 0x800 ? 1 : 0;
}
static void cable_event(struct nv_rs_kms_device *dev, u32 dpy);
static bool kms_dp_aux_once_gsp(struct nv_rs_kms_device *dev, u32 dpy, u32 addr, u8 *p,
                               u32 len, bool write, struct kms_dp_aux_reply *reply)
{
    struct sink *sink = &sinks[index_of(dpy)];
    if (write) {
        CHECK(addr == 0x600 && len == 1 && *p == 1);
        sink->wakes++;
        sink->writes++;
        *reply = (struct kms_dp_aux_reply){ .size = sink->write_size ?: len,
                                           .retry_ms = sink->hint };
        if (sink->never || sink->writes <= sink->ack_after)
            return false;
        sink->awake = true;
        return !sink->power_error;
    }
    sink->reads++;
    total_reads++;
    *reply = (struct kms_dp_aux_reply){ .size = len };
    if (sink->unplug_on_read) {
        sink->unplug_on_read = false;
        cable_event(dev, dpy);
    }
    if (now_us < sink->ready_at || (sink->never && !sink->partial) || (addr != 0xe && (!sink->awake || sink->partial))) {
        reply->retry_ms = sink->hint ?: 80;
        reply->type = 2;
        return false;
    }
    if (addr == 0xe)
        *p = 0x80;
    else {
        CHECK(addr == 0x2201 || addr == 0x2202);
        *p = addr == 0x2201 ? sink->rate : sink->lanes;
        if (len == 2) p[1] = sink->lanes;
    }
    now_us += sink->delay_us;
    return true;
}
"""

HOTPLUG = r"""
#define atomic_inc(p) (++*(p))
#define pr_info_ratelimited(...) ((void)0)
static bool atomic_try_cmpxchg(atomic_t *v, int *old, int new_value)
{
    if (*v != *old) {
        *old = *v;
        return false;
    }
    *v = new_value;
    return true;
}
#if REPLUG
static unsigned hotplug_notifications;
static u32 sent_mask;
#define atomic_or(v, p) (*(p) |= (v))
#define atomic_xchg(p, v) ({ int old = *(p); *(p) = (v); old; })
#define to_delayed_work(p) container_of(p, struct delayed_work, work)
#define msecs_to_jiffies(ms) (ms)
#if WAKE_RETRY
static bool queue_delayed_work_test(struct delayed_work *work, unsigned long delay)
{
    if (work->pending) return false;
    work->pending = true;
    work->due = jiffies + delay;
    return true;
}
#define queue_delayed_work(q, w, ms) queue_delayed_work_test(w, ms)
#define cancel_delayed_work(w) ((w)->pending = false)
#define mod_delayed_work(q, w, ms) ((w)->pending = false, queue_delayed_work_test(w, ms))
#else
#define queue_delayed_work(q, w, ms) ((void)((w)->pending = true))
#endif
#endif
#define down_read(s) ((void)0)
#define up_read(s) ((void)0)
static bool nv_rs_drm_cbs_set;
static struct list_head nv_rs_kms_devices;
static struct { void (*hotplug)(u32, u32); void (*gpu_resume)(u32); } nv_rs_drm_cbs;
static void nv_rs_modeset_broadcast_hotplug_event(u32 gpu_id, u32 dpy_mask)
{
#if REPLUG
    CHECK(sleep_users > 0);
    hotplug_notifications++;
    sent_mask = dpy_mask;
#endif
}
static void cable_event(struct nv_rs_kms_device *dev, u32 dpy);
"""

EDID = r"""
#define is_power_of_2(x) ((x) && !((x) & ((x) - 1)))
#define __ffs(x) (__builtin_ffs(x) - 1)
#define BIT(i) (1U << (i))
#define NV_KMS_H_DISP_COMMON 1
#define NV0073_CMD_SPECIFIC_GET_EDID_V2 2
#define NV_RS_KMS_EDID_MAX_BYTES 2048
static const u8 nv_rs_virtual_edid[128] = {0};
#define kms_virtual_connector_count(...) 0
static u8 identity[2] = {1, 2};
static bool edid_silent, edid_extension, bad_extension;
static unsigned edid_reads;
static u32 crc32_le(u32 seed, const u8 *edid, u32 len) {
    return edid[8];
}
/* EDID identity is the only connector observation provided by this stand-in. */
static u32 kms_rm_control(u32 client, u32 object, u32 cmd, void *p, u32 len) {
    struct nv0073_specific_get_edid_v2_params *reply = p;
    CHECK(client && cmd == NV0073_CMD_SPECIFIC_GET_EDID_V2 && len == sizeof(*reply));
    CHECK(reply->flags == 0);
    edid_reads++;
    if (edid_silent) return 1;
    memset(reply->edid_buffer + 1, 0xff, 6);
    u8 id = identity[index_of(reply->display_id)];
    reply->edid_buffer[8] = id;
    reply->edid_buffer[126] = edid_extension;
    reply->edid_buffer[127] = 6 - id - edid_extension;
    reply->buffer_size = edid_extension ? 256 : 128;
    if (edid_extension) {
        reply->edid_buffer[128] = 0x02;
        reply->edid_buffer[255] = bad_extension ? 0xff : 0xfe;
    }
    return 0;
}
"""

COMMIT = r"""
#define NV_RS_KMS_CONN_HDMI 2
struct nv_rs_kms_head_commit {
    u32 head, dpy_id, connector_type, sor_index, fb_format;
    struct nv_rs_kms_mode_timings mode;
};
static int kms_set_head_power_gsp(struct nv_rs_kms_device *dev, u32 head, u32 dpy, bool on)
{
    struct sink *sink = &sinks[index_of(dpy)];
    sink->wakes++;
    sink->awake = on && !sink->never;
    return sink->power_error ? -EIO : 0;
}
static bool kms_train_dp_link_gsp(struct nv_rs_kms_device *dev, u32 dpy, u32 sor, u32 head,
                                 u32 proto, const struct nv_rs_kms_mode_timings *mode,
                                 u64 pclk, bool ten, bool dsc, struct nv_rs_dp_dsc_plan *plan,
                                 struct kms_dp_rx_caps *rx, bool rx_checked)
{
    CHECK(sinks[index_of(dpy)].wakes > 0);
    if (!rx_checked)
        rx->status = kms_dp_read_rx_link_caps_gsp(dev, dpy, rx->bytes, 0);
    sinks[index_of(dpy)].trained = *rx;
    train_count[index_of(dpy)]++;
    /* Stand-in for RM: a wholly silent sink cannot complete training. */
    return !sinks[index_of(dpy)].fail_train && sinks[index_of(dpy)].awake &&
           rx->status != KMS_DP_RX_CAPS_EXT_FAILED;
}
#define kms_enable_hdmi_gsp(...) ((void)0)
#define kms_train_hdmi_frl_gsp(...) true

/* Stand-ins for route assignment and raster programming around the real wake code. */
static u32 route_wire = NVDISP_SOR_PROTO_DP_A;
static void kms_dp_record_rollback_cleanup(struct nv_rs_kms_device *dev,
                                           struct nv_rs_kms_head_state *hs, u32 dpy) {}
#define delayed_work_pending(work) ((work)->pending)
static int program_head(struct nv_rs_kms_device *dev, const struct nv_rs_kms_head_commit *commit)
{
    u32 head = commit->head, sor = commit->sor_index, sor_proto = route_wire;
    int wake_rc = 0;
    bool native_dp;
    bool link_ok = true, dp_trained = false, will_flip = true, is_10bpc = false;
    struct nv_rs_kms_head_state *hs = &dev->heads[head];
    const struct nv_rs_kms_mode_timings *m = &commit->mode;
    u64 pclk_hz = (u64)m->pixel_clock_khz * 1000;
    struct kms_dp_wake_state last = {0};
    struct kms_dp_rx_caps rx = {0};
    int wake_seq;
#if REPLUG
    int wake_hpd_seq = 0;
    u32 wake_edid_gen = 0;
    bool wake_edid_seen = false;
#endif
    /* PREFLIGHT */
    /* WAKE_AND_TRAIN */
    /* LINK_RESULT */
    /* POWER */
    /* LEARN */
    dev->heads[head].active = true;
    return 0;
}
"""

MAIN = r"""
int main(void)
{
    setup();
    prepare(true);
#if WAKE_PATCH
    struct nv_rs_kms_head_commit dp = {
        .head = 1, .dpy_id = 0x800, .connector_type = NV_RS_KMS_CONN_DP,
        .sor_index = 1, .fb_format = fmt.format
    };
    u8 edid[128];
    u32 edid_len;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &edid_len) == 0);
    nv_rs_drm_mode_to_kms_timings(&state.c[1].adjusted_mode, &dp.mode);
    CHECK(program_head(&kms, &dp) == 0);
    CHECK(kms.dp_wake[1].dpy_id == dp.dpy_id && kms.dp_wake[1].rx.status == KMS_DP_RX_CAPS_OK);
    kms.heads[1].active = false;
    struct kms_dp_wake_state saved = kms.dp_wake[1];
    unsigned reads = sinks[1].reads, wakes = sinks[1].wakes;
    or_status = 0x57;  /* No OR assignment while off. */
#endif
    sinks[1].awake = false;
    CHECK(submit(true) == 0 && !commits);
    puts("PASS sleeping DP and awake second head accepted together by TEST_ONLY");
#if WAKE_PATCH
    CHECK(sinks[1].reads == reads && sinks[1].wakes == wakes && !lines);
    CHECK(!memcmp(&saved, &kms.dp_wake[1], sizeof(saved)));
    CHECK(nv_rs_conn_mode_valid(&gpu.connectors[0].base, &state.c[1].adjusted_mode) == MODE_CLOCK_HIGH);
    CHECK(!sinks[1].awake);
    CHECK(nv_rs_conn_mode_valid(&gpu.connectors[1].base, &state.c[0].adjusted_mode) == MODE_OK);
    CHECK(program_head(&kms, &dp) == 0 && sinks[1].wakes == wakes + (TIMED_WAKE ? 1 : 2));
    puts("PASS TEST_ONLY leaves state alone, mode list and HDMI unchanged, same caps wake");
    gpu.connectors[1].info.type = NV_RS_KMS_CONN_DP;

    kms.heads[1].active = false;
    sinks[1].awake = false;
    kms.dp_wake[1].rx.status = KMS_DP_RX_CAPS_UNAVAILABLE;
    CHECK(submit(true) == 0 && program_head(&kms, &dp) == 0);
    puts("PASS wake after prior scanout with no complete learned pair");

    kms.heads[1].active = false;
    sinks[1].awake = false;
    sinks[1].rate = 6;
    sinks[1].lanes = 1;
    unsigned trained = train_count[1];
    CHECK(program_head(&kms, &dp) == -ENOLINK && train_count[1] == trained);
    HAS("DP wake receiver caps changed");
    int n = lines;
    CHECK(program_head(&kms, &dp) == -ENOLINK && lines == n);
    puts("PASS weaker fresh caps rerun full validation and the change is logged once");

    sinks[1].rate = 0x1e;
    sinks[1].lanes = 4;
    CHECK(program_head(&kms, &dp) == 0 && train_count[1] == trained + 1);

    kms.heads[1].active = false;
    sinks[1].awake = false;
    sinks[1].never = true;
    reads = sinks[1].reads;
    ktime_t start = now_us;
    /* Entirely silent receives the existing cold fallback, which attempts RM training. */
    CHECK(program_head(&kms, &dp) == -ENOLINK && train_count[1] == trained + 2);
    CHECK(now_us - start <= KMS_DP_WAKE_MS * 1000 && sinks[1].reads > reads);
    struct nv_rs_kms_head_commit second = dp;
    second.head = 0;
    second.dpy_id = 0x100;
    nv_rs_drm_mode_to_kms_timings(&state.c[0].adjusted_mode, &second.mode);
    CHECK(program_head(&kms, &second) == 0 && train_count[0] == 1);
    puts("PASS silent head uses cold fallback within 40 ms and the second head proceeds");

    sinks[1].partial = true;
    CHECK(program_head(&kms, &dp) == -ENOLINK &&
          train_count[1] == trained + 2 + TIMED_WAKE);
    puts("PASS failed training refuses the picture when the extended pair is incomplete");

    sinks[1].never = false;
    sinks[1].partial = false;
    wakes = sinks[1].wakes;
    cable_event(&kms, dp.dpy_id);
    CHECK(submit(true) == -EINVAL);
    CHECK(program_head(&kms, &dp) == -EINVAL && sinks[1].wakes == wakes);
    puts("PASS cable event discards history, preserves cold refusal");

    sinks[1].awake = true;
    CHECK(program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    sinks[1].awake = false;
    sinks[1].unplug_on_read = true;
    CHECK(program_head(&kms, &dp) == -ENOLINK);
    puts("PASS plug event during post-wake read stops that commit");

    CHECK(program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    sinks[1].awake = false;
    or_status = 0;
    or_wire = 1;
    CHECK(!wake_mode(&kms, 1, dp.dpy_id, dp.connector_type, dp.sor_index, &dp.mode, dp.fb_format));
    CHECK(!wake_mode(&kms, 1, dp.dpy_id, NV_RS_KMS_CONN_HDMI, dp.sor_index, &dp.mode, dp.fb_format));
    puts("PASS changed connector or link type excludes the old answer");

    or_wire = NVDISP_SOR_PROTO_DP_A;
    edid_silent = true;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &edid_len) == -ENODATA);
    CHECK(submit(true) == 0);
    edid_silent = false;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &edid_len) == 0);
    CHECK(submit(true) == 0);
    identity[1]++;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &edid_len) == 0);
    CHECK(submit(true) == -EINVAL);
    puts("PASS new EDID identity discards history, an unavailable or identical EDID preserves it");

    sinks[1].awake = true;
    CHECK(program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    sinks[1].awake = false;
    INIT_LIST_HEAD(&nv_rs_kms_devices);
    list_add(&kms.link, &nv_rs_kms_devices);
    nv_rs_ms_cb_resume(kms.gpu_id);
    CHECK(submit(true) == -EINVAL);
    puts("PASS GPU resume discards history before callbacks");

    kms.heads[0].active = false;
    /* Put the same route back to sleep. The second system-sleep check
       can run before a kernel client's TEST_ONLY or during its OR read. */
    sinks[1].awake = true;
    CHECK(program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    sinks[1].awake = false;
    reads = total_reads;
    wakes = sinks[1].wakes;
    sleep_check = true;
    CHECK(nv_rs_sleep_prepare() == 0 && sleep_users == -1);
    CHECK(submit(true) == -EBUSY && !commits);
    CHECK(total_reads == reads && sinks[1].wakes == wakes);
    nv_rs_sleep_complete();
    reads = sinks[1].reads;
    race_sleep = true;
    CHECK(submit(true) == 0 && sleep_users == 0 && !race_sleep);
    CHECK(sleep_refused && sinks[1].reads == reads && sinks[1].wakes == wakes);
    CHECK(nv_rs_sleep_prepare() == 0 && sleep_users == -1);
    nv_rs_sleep_complete();
    puts("PASS system sleep and provisional DP validation exclude each other");
#endif
    return 0;
}
"""

PLANTS = {
    "stale-cable": (
        "atomic_inc(&dev->dp_wake_seq);\n\tnv_rs_modeset_broadcast_hotplug_event",
        "nv_rs_modeset_broadcast_hotplug_event",
    ),
    "skip-validation": (
        "commit->dpy_id);\n\treturn rc;\n}",
        "commit->dpy_id);\n\treturn 0;\n}",
    ),
    "over-deadline": (
        "if (deadline && !ktime_before(ktime_get(), deadline))", "if (false)",
    ),
}


def program(plant=None, main=MAIN):
    replug = "struct kms_dp_wake_port {" in M
    patched = "static int kms_dp_wake_recheck(" in M
    retry = "kms_queue_wake_retry(" in M
    edid_retry = "kms_edid_retry_update(" in M
    if patched:
        start = RM.index("static bool refuse_sleep")
        end = RM.index("/* End sleep guard. */")
        guard = GUARD_STUBS + RM[start:end] + "#undef pr_info"
        code = KIT["program"](guard)
        # Interleave the real final check with a simulated OR control.
        or_read = block(code, "static u32 kms_read_or_gsp(", "\n}")
        raced_read = "static bool race_sleep;\n" + or_read.replace(
            "{", "{\n    if (race_sleep && dpy_id == 0x800) {\n"
                 "        CHECK(nv_rs_sleep_prepare() == -EBUSY);\n"
                 "        race_sleep = false;\n    }", 1)
        code = code.replace(or_read, raced_read)
    else:
        code = KIT["program"]()
    code = code.replace(block(code, "static bool kms_dp_aux_once_gsp("), SINKS)
    code = code[:code.index("int main(")]
    if not patched:
        return "#define WAKE_PATCH 0\n" + code + r"""
static void cable_event(struct nv_rs_kms_device *dev, u32 dpy) {}
""" + main
    param = next(line for line in M.splitlines() if line.startswith("static bool plug_events"))
    code = code.replace("struct nv_rs_kms_device {",
                        param + "\nstatic u32 dp_floor;\n#define READ_ONCE(x) (x)\nstruct nv_rs_kms_device { void *imp; u32 gpu_id, refcount;"
                        " int hotplug_seq; struct list_head link;")
    hw = fn(M, "kms_hw_commit_head")
    preflight = hw[hw.index("\t\t{\n\t\t\tint vrc;"):hw.index("\n\t\tif (nvdisp_core_is_ca7d(dev) && (!m->")]
    link = hw[hw.index("\t\tif (sor_proto == U32_MAX)"):hw.index("\n\t\tif (!link_ok)")]
    learn_at = hw.index("\t\tdev->dp_wake[head] =")
    learn = hw[hw.rindex("\t\tmutex_lock(&nv_rs_kms_lock);", 0, learn_at):hw.index("\n\t\ths->hw_mode = commit->mode;", learn_at)]
    code = code.replace("bool active; struct nv_rs_kms_device *dev;",
                        "bool active, hw_active, hw_dsc_enabled; struct nv_rs_dp_dsc_plan"
                        " pending_dsc_plan, hw_dsc_plan; struct nv_rs_kms_device *dev;")
    plan = block(M, "struct nv_rs_dp_dsc_plan {", "\n};")
    code = code.replace(plan, "", 1)
    code = code.replace("struct nv_rs_kms_device {", plan + "\nstruct nv_rs_kms_device {", 1)
    result_at = hw.index("\n\t\tif (!link_ok)", hw.index(link))
    link_result = hw[result_at:hw.index("\n\t\tif (!hs->pending_dsc_plan", result_at)]
    power_at = hw.index("kms_set_head_power_gsp(dev, head, commit->dpy_id, true);",
                        result_at)
    power = hw[hw.rfind("\n", 0, power_at):hw.index("\n", power_at)]
    if "\n\t\tif (!native_dp)" in hw:
        power = "\n\t\tif (!native_dp)" + power
    commit = COMMIT.replace("/* PREFLIGHT */", preflight)
    commit = commit.replace("/* WAKE_AND_TRAIN */", link).replace("/* LEARN */", learn)
    commit = commit.replace("/* LINK_RESULT */", link_result).replace("/* POWER */", power)
    at = commit.index("static int kms_set_head_power_gsp")
    edid = EDID[:EDID.index("static u32 kms_rm_control")] + (
        block(M, "struct nv0073_specific_get_edid_v2_params {", "\n};") + "\n"
    ) + EDID[EDID.index("static u32 kms_rm_control"):]
    edid_helpers = ("\n".join(fn(M, name) for name in
                              ("kms_edid_identity_valid", "kms_edid_retry_update")) + "\n"
                    if edid_retry else "")
    code += (HOTPLUG + edid + edid_helpers + fn(M, "kms_get_edid") + r"""
static int read_edid_as(struct nv_rs_kms_device *dev, u32 dpy, u32 type,
                        u8 *buf, u32 size, u32 *len)
{
#if EDID_RETRY
    return kms_get_edid(dev, dpy, type, buf, size, len);
#else
    return kms_get_edid(dev, dpy, buf, size, len);
#endif
}
#define kms_imp_probe(...) ((void)0) /* optional diagnostic disabled */
#define kms_get_edid(dev, dpy, buf, size, len) read_edid_as(dev, dpy, NV_RS_KMS_CONN_DP, buf, size, len)
"""
             + fn(M, "nv_rs_ms_cb_resume") + "\n"
             + ("\n".join(fn(M, name) for name in
                            ("kms_notify_hotplug", "kms_wake_retry_work_fn", "kms_queue_wake_retry")) + "\n"
                if retry else "")
             + (fn(M, "kms_edid_retry_work_fn") + "\n" if edid_retry else "")
             + (fn(M, "kms_hotplug_work_fn") + "\n" if replug else "")
             + fn(M, "kms_hotplug_irq_trampoline")) + r"""
static void cable_change(struct nv_rs_kms_device *dev, u32 dpy, bool plug)
{
#if EDID_RETRY
    kms_hotplug_irq_trampoline((unsigned long)dev, dpy, plug ? dpy : 0);
#else
    kms_hotplug_irq_trampoline((unsigned long)dev, dpy);
#endif
}
static void cable_event(struct nv_rs_kms_device *dev, u32 dpy)
{
    cable_change(dev, dpy, true);
}
""" + commit[:at] + fn(M, "kms_dp_wake_recheck") + "\n" + commit[at:] + main
    if plant:
        changes = PLANTS[plant]
        if edid_retry and plant == "stale-cable":
            changes = ("atomic_try_cmpxchg(seq, &old,", "test_skip_hpd(seq, &old,")
            code = code.replace("static bool atomic_try_cmpxchg",
                                "#define test_skip_hpd(...) true\nstatic bool atomic_try_cmpxchg")
        elif replug and plant == "stale-cable":
            changes = ("atomic_inc(&dev->dp_wake_port[__ffs(pending)].hpd_seq);", "(void)pending;")
        for old, new in zip(changes[::2], changes[1::2]):
            assert code.count(old) == 1, old
            code = code.replace(old, new)
    return (f"#define WAKE_PATCH 1\n#define REPLUG {int(replug)}\n"
            f"#define WAKE_RETRY {int(retry)}\n#define EDID_RETRY {int(edid_retry)}\n"
            f"#define TIMED_WAKE {int('struct kms_dp_wake_pause {' in M)}\n" + code)


def run_probe(plant=None, main=MAIN):
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "dpms-wake"
        cc = [os.getenv("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
              "-Wno-unused-parameter", "-Wno-unused-variable", "-Wno-unused-function",
              "-DCONFIG_PRINTK", "-x", "c", "-"]
        subprocess.run(cc + ["-o", exe], input=program(plant, main), check=True, text=True)
        return subprocess.run([exe], timeout=10).returncode


class DpmsWake(unittest.TestCase):
    def test_two_head_wake(self):
        self.assertEqual(run_probe(), 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant", choices=PLANTS)
    raise SystemExit(run_probe(parser.parse_args().plant))
