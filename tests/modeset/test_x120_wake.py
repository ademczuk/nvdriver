"""Replay the wake and pause through the actual AUX, validation, and commit code."""
from pathlib import Path
import argparse
import runpy
import unittest

WAKE = runpy.run_path(str(Path(__file__).with_name("test_dpms_wake.py")))
M, fn = WAKE["M"], WAKE["fn"]

TRACE = r"""
static char trace[4096];
static unsigned count;
static ktime_t starts[4096], origin;
static u32 write_us, interval_us, pair_us;
static bool check_waits;
static unsigned waits;
static void record(char call)
{
    CHECK(count < sizeof(trace) - 1);
    starts[count] = now_us - origin;
    trace[count++] = call;
    trace[count] = 0;
}
static void reset_trace(void)
{
    count = waits = 0;
    trace[0] = 0;
    origin = now_us;
}
static unsigned occurrences(char call)
{
    unsigned n = 0;
    for (unsigned i = 0; i < count; ++i)
        n += trace[i] == call;
    return n;
}
static void wait_us(u32 lo, u32 hi)
{
    if (check_waits)
        CHECK(lo >= 1000 && hi >= lo && hi <= 10000);
    ++waits;
    now_us += lo;
}
"""

MAIN = r"""
static struct nv_rs_kms_head_commit dp, other;
static unsigned first_train, old_rate;

static void identify(void)
{
    u8 edid[128];
    u32 len;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
}

static void learn(void)
{
    identify();
    CHECK(picture(&kms, &dp) == 0);
    kms.heads[1].active = false;
    old_rate = kms.dp_wake[1].rx.bytes[0];
    first_train = train_count[1];
    reset_trace();
}

static void third_then_fresh(void)
{
    learn();
    sinks[1].ack_after = sinks[1].writes + 2;
    sinks[1].rate = 0x1e;
    sinks[1].awake = false;
    check_waits = true;
    CHECK(picture(&kms, &dp) == 0);
    CHECK(occurrences('W') == 3 && occurrences('P') == 0);
    CHECK(train_count[1] == first_train + 1 && sinks[1].trained.bytes[0] == 0x1e);
    CHECK(now_us - origin < 40000);
    puts("PASS third AUX write ACK, fresh caps, one window");
}

static void no_write_ack(void)
{
    for (unsigned replug = 0; replug < 2; replug++) {
        learn();
        if (replug) {
            cable_event(&kms, dp.dpy_id);
            identify();
        }
        sinks[1].power_error = true;
        sinks[1].rate = 0x1e;
        check_waits = true;
        CHECK(picture(&kms, &dp) == 0 && train_count[1] == first_train + 1);
        CHECK(sinks[1].trained.bytes[0] == 0x1e && occurrences('W') > 5);
        for (unsigned i = 0; i < count; i++) {
            if (trace[i] == 'W') CHECK(starts[i] < 20000);
            if (trace[i] == 'R') CHECK(starts[i] < 40000);
        }
        sinks[1].power_error = false;
    }
    puts("PASS unacknowledged writes leave time for fresh caps with and without replug");
}

static void late_and_hint(void)
{
    learn();
    write_us = 19000;
    interval_us = 20000;
    pair_us = 5000;
    sinks[1].rate = 0x1e;
    CHECK(picture(&kms, &dp) == 0 && sinks[1].trained.bytes[0] == 0x1e);
    CHECK(occurrences('R') == 2 && now_us - origin == 44000);
    for (unsigned i = 0; i < count; i++)
        if (trace[i] == 'R') CHECK(starts[i] == 19000 || starts[i] == 39000);

    kms.heads[1].active = false;
    interval_us = 22000;
    reset_trace();
    CHECK(picture(&kms, &dp) == 0 && occurrences('R') == 1);
    write_us = interval_us = pair_us = 0;
    const u32 hints[] = {0, 3, 40, 200};
    check_waits = true;
    for (unsigned i = 0; i < ARRAY_SIZE(hints); i++) {
        kms.heads[1].active = false;
        sinks[1].hint = hints[i];
        sinks[1].power_error = sinks[1].never = true;
        reset_trace();
        CHECK(picture(&kms, &dp) == 0 && waits > 0);
        unsigned delay = clamp_t(u32, hints[i], 1, 10) * 1000;
        ktime_t last_write = -1, last_read = -1;
        for (unsigned j = 0; j < count; j++) {
            if (trace[j] == 'W') {
                CHECK(starts[j] < 20000);
                if (last_write >= 0) CHECK(starts[j] - last_write == delay);
                last_write = starts[j];
            }
            if (trace[j] == 'R') {
                CHECK(starts[j] < 40000);
                if (last_read >= 0) CHECK(starts[j] - last_read == delay);
                last_read = starts[j];
            }
        }
        CHECK(last_write >= 0 && last_read >= 0);
    }
    puts("PASS late completion, no late starts, 0/3/40/200 ms hints bounded on reads and writes");
}

static void exact_write(void)
{
    learn();
    sinks[1].write_size = 2;
    CHECK(picture(&kms, &dp) == 0 && occurrences('W') > 1);
    puts("PASS a two-byte ACK cannot complete a one-byte write");
}

static void fallback(void)
{
    plug_events = true;
    learn();
    sinks[1].never = true;
    CHECK(picture(&kms, &dp) == 0 && train_count[1] == first_train + 1);
    CHECK(sinks[1].trained.bytes[0] == old_rate);
    kms.heads[1].active = false;
    cable_event(&kms, dp.dpy_id);
    identify();
    first_train = train_count[1];
    for (unsigned i = 0; i < 3; i++) {
        reset_trace();
        CHECK(picture(&kms, &dp) == -ENOLINK && occurrences('W') > 0);
        CHECK(train_count[1] == first_train);
        struct delayed_work *work = &kms.heads[1].wake_retry_work;
        CHECK(work->pending && work->due == jiffies + HZ);
        unsigned calls = count;
        CHECK(picture(&kms, &dp) == -ENOLINK && count == calls);
        jiffies += HZ - 1;
        kms_wake_retry_work_fn(&work->work);
        CHECK(hotplug_notifications == i);
        jiffies++;
        now_us += 1000000;
        work->pending = false;
        kms_wake_retry_work_fn(&work->work);
        CHECK(hotplug_notifications == i + 1);
    }
    reset_trace();
    CHECK(picture(&kms, &dp) == 0 && occurrences('W') > 0);
    CHECK(train_count[1] == first_train + 1 && sinks[1].trained.bytes[0] == old_rate);
    CHECK(!kms.heads[1].wake_retry_work.pending);
    puts("PASS cached caps for the same screen and after three timed reprobes");
}

static void pause(void)
{
    plug_events = true;
    learn();
    sinks[1].fail_train = true;
    CHECK(picture(&kms, &dp) == -ENOLINK);
    unsigned calls = count;
    ktime_t failed = now_us;
    for (unsigned i = 0; i < 100; i++) {
        now_us = failed + i * 10000;
        CHECK(picture(&kms, &dp) == -ENOLINK && count == calls);
    }
    CHECK(kms_validate_mode(&kms, dp.dpy_id, dp.connector_type, dp.sor_index,
                            &dp.mode, dp.fb_format, dp.head) == -ENOLINK);
    CHECK(count == calls);
    CHECK(picture(&kms, &other) == 0 && train_count[0] == 1);
    const u32 seconds[] = {1, 2, 4, 8, 16, 16};
    for (unsigned i = 0; i < ARRAY_SIZE(seconds); i++) {
        calls = count;
        now_us = failed + seconds[i] * 1000000 - 1;
        CHECK(picture(&kms, &dp) == -ENOLINK && count == calls);
        ++now_us;
        CHECK(picture(&kms, &dp) == -ENOLINK && count > calls);
        CHECK(train_count[1] == first_train + 2 + i);
        failed = now_us;
    }
    for (unsigned reset = 0; reset < 7; reset++) {
        struct nv_rs_kms_head_commit next = dp;
        switch (reset) {
        case 0:
            dp.enable = false;
            CHECK(picture(&kms, &dp) == 0);
            dp.enable = true;
            break;
        case 1:
            cable_event(&kms, dp.dpy_id);
            identify();
            break;
        case 2:
            INIT_LIST_HEAD(&nv_rs_kms_devices);
            list_add(&kms.link, &nv_rs_kms_devices);
            nv_rs_ms_cb_resume(kms.gpu_id);
            break;
        case 3: next.mode.pixel_clock_khz++; break;
        case 4: identity[1]++; identify(); break;
        case 5: next.connector_type = NV_RS_KMS_CONN_EDP; break;
        case 6: next.dpy_id = other.dpy_id; sinks[0].fail_train = true; break;
        }
        reset_trace();
        int rc = picture(&kms, &next);
        if (rc >= 0 || occurrences('W') != 1)
            fprintf(stderr, "reset %u: rc=%d firmware trace=%s\n", reset, rc, trace);
        CHECK(rc < 0 && occurrences('W') == 1);
        CHECK(picture(&kms, &dp) < 0);
    }
    puts("PASS 100 suppressed pictures, 1/2/4/8/16/16 s, other head and seven invalidations");
}

static void protocol(void)
{
    CHECK(picture(&kms, &other) == 0);
    learn();
    kms.heads[0].active = false;
    route_wire = or_wire = NVDISP_SOR_PROTO_DP_B;
    CHECK(wake_mode(&kms, 1, dp.dpy_id, dp.connector_type, dp.sor_index,
                    &dp.mode, dp.fb_format));
    CHECK(occurrences('W') == 0);
    CHECK(picture(&kms, &dp) == 0 && train_count[1] == first_train + 1);
    CHECK(picture(&kms, &other) == 0);
    kms.heads[1].active = false;
    route_wire = or_wire = NVDISP_SOR_PROTO_SINGLE_TMDS_A;
    CHECK(!wake_mode(&kms, 1, dp.dpy_id, dp.connector_type, dp.sor_index,
                     &dp.mode, dp.fb_format));
    reset_trace();
    CHECK(picture(&kms, &dp) == -ENOLINK && !kms.dp_wake[1].dpy_id);
    CHECK(picture(&kms, &dp) == 0 && occurrences('P') == 1 && occurrences('W') == 0);
    puts("PASS DP_A to DP_B at first try, DP to TMDS refused once");
}

static void cold_retry(void)
{
    CHECK(!kms.dp_wake[1].dpy_id);
    sinks[1].fail_train = true;
    CHECK(picture(&kms, &dp) == -EIO && train_count[1] == 1);
    sinks[1].fail_train = false;
    CHECK(kms_validate_mode(&kms, dp.dpy_id, dp.connector_type, dp.sor_index,
                            &dp.mode, dp.fb_format, dp.head) == 0);
    CHECK(picture(&kms, &dp) == 0 && train_count[1] == 2);
    puts("PASS cold training can be retried immediately after a transient failure");
}

static void sequence(void)
{
    CHECK(picture(&kms, &dp) == 0);
    printf("ordinary DP: %s\n", trace);
    CHECK(!strcmp(trace, TIMED_WAKE ? "ORRAOWTRR" : "ORRAOPTRRP"));
    reset_trace();
    dp.connector_type = NV_RS_KMS_CONN_HDMI;
    route_wire = or_wire = NVDISP_SOR_PROTO_SINGLE_TMDS_A;
    CHECK(picture(&kms, &dp) == 0);
    printf("HDMI: %s\n", trace);
    CHECK(!strcmp(trace, "AOHP"));
    reset_trace();
    dp.connector_type = NV_RS_KMS_CONN_DP;
    CHECK(picture(&kms, &dp) == 0);
    printf("passive adapter: %s\n", trace);
    CHECK(!strcmp(trace, "OAOP"));
    puts("O protocol, R AUX read, A assignment, P monitor power, W AUX write, T training, H HDMI enable");
}

int main(int argc, char **argv)
{
    setup();
    prepare(true);
    kms.heads[0].dev = kms.heads[1].dev = &kms;
    dp = (struct nv_rs_kms_head_commit){
        .enable = true, .head = 1, .dpy_id = 0x800, .connector_type = NV_RS_KMS_CONN_DP,
        .sor_index = 1, .fb_format = fmt.format
    };
    other = dp;
    other.head = 0;
    other.dpy_id = 0x100;
    other.sor_index = 0;
    nv_rs_drm_mode_to_kms_timings(&state.c[1].adjusted_mode, &dp.mode);
    nv_rs_drm_mode_to_kms_timings(&state.c[0].adjusted_mode, &other.mode);
    CHECK(argc == 2);
    if (!strcmp(argv[1], "third")) third_then_fresh();
    else if (!strcmp(argv[1], "no-ack")) no_write_ack();
    else if (!strcmp(argv[1], "late")) late_and_hint();
    else if (!strcmp(argv[1], "exact")) exact_write();
    else if (!strcmp(argv[1], "fallback")) fallback();
    else if (!strcmp(argv[1], "pause")) pause();
    else if (!strcmp(argv[1], "protocol")) protocol();
    else if (!strcmp(argv[1], "sequence")) sequence();
    else if (!strcmp(argv[1], "cold-retry")) cold_retry();
    else CHECK(false);
    return 0;
}
"""

CASES = ("third", "no-ack", "late", "exact", "fallback", "pause", "protocol", "sequence", "cold-retry")


def program():
    source = WAKE["program"](main=MAIN)
    hw = fn(M, "kms_commit_head")
    start = hw.index("\ths = &dev->heads[commit->head];")
    stop = hw.index("\n\tdev->picture_limit", start)
    # Execute the real pause gate and the success reset around the stand-in
    # raster and window work. Track entry to the pre-hardware cleanup.
    gate = hw[start:stop]
    result = hw[hw.index("\tif (ret == 0) {"):hw.index("\n\t/* The submitting commit")]
    picture = """
#define kms_dp_adopt_retained_cleanups_locked(dev) ((void)0)
static int picture(struct nv_rs_kms_device *dev, const struct nv_rs_kms_head_commit *commit)
{
    struct nv_rs_kms_head_state *hs;
    int ret;
""" + gate + """
    ret = commit->enable ? program_head(dev, commit) : 0;
""" + result + """
    mutex_unlock(&dev->commit_lock);
    return ret;
}
"""
    replacements = (
        ("#define HZ 1000", "#define HZ 1000\n" + TRACE),
        ("(now_us += (hi))", "wait_us(lo, hi)"),
        ("    *type = 2;", "    record('O');\n    *type = 2;"),
        ("((void)tmds_hz, NVDISP_SOR_PROTO_DP_A)", "((void)tmds_hz, record('O'), or_wire)"),
        ("    if (write) {\n        CHECK(addr", "    if (write) {\n        record('W'); now_us += write_us;\n        CHECK(addr"),
        ("    sink->reads++;", "    record('R');\n    sink->reads++;"),
        ("reply->retry_ms = sink->hint ?: 80;", "reply->retry_ms = sink->hint;"),
        ("    now_us += sink->delay_us;", "    now_us += addr == 0xe ? interval_us : pair_us;"),
        ("    sink->wakes++;\n    sink->awake = on", "    record('P');\n    sink->wakes++;\n    sink->awake = on"),
        ("    CHECK(sinks[index_of(dpy)].wakes > 0);", "    record('T');"),
        ("#define kms_enable_hdmi_gsp(...) ((void)0)", "#define kms_enable_hdmi_gsp(...) record('H')"),
        ("\t\tif (sor_proto == U32_MAX)", "    record('A'); record('O');\n\t\tif (sor_proto == U32_MAX)"),
        ("struct nv_rs_kms_head_commit {", "struct nv_rs_kms_head_commit { bool enable;"),
        ("bool active, hw_active, hw_dsc_enabled;", "bool active, hw_active, hw_dsc_enabled; u32 flip_seq, dpy_id;"
         " struct nv_rs_kms_mode_timings mode;"),
        (MAIN, picture + MAIN),
    )
    for old, new in replacements:
        assert source.count(old) == 1, old
        source = source.replace(old, new)
    return source


def run_cases(cases, source=None):
    import os
    import subprocess
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "x120"
        subprocess.run(
            [os.getenv("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-parameter", "-Wno-unused-variable", "-Wno-unused-function",
             "-DCONFIG_PRINTK", "-x", "c", "-", "-o", exe],
            input=program() if source is None else source, check=True, text=True,
        )
        return [subprocess.run([exe, case], timeout=10).returncode for case in cases]


class Wake(unittest.TestCase):
    def test_wake(self):
        for case, rc in zip(CASES, run_cases(CASES)):
            with self.subTest(case=case):
                self.assertEqual(rc, 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", metavar="CASE")
    chosen = parser.parse_args().cases
    if set(chosen) - set(CASES):
        parser.error(f"cases are {', '.join(CASES)}")
    raise SystemExit(any(run_cases(chosen or CASES)))
