"""Run the sink power failure and delayed reprobe through the extracted commit path."""
from pathlib import Path
import runpy
import unittest

WAKE = runpy.run_path(str(Path(__file__).with_name("test_dpms_wake.py")))

MAIN = r"""
static void retry(unsigned head)
{
#if WAKE_RETRY
    struct delayed_work *work = &kms.heads[head].wake_retry_work;
    CHECK(work->pending && jiffies >= work->due);
    work->pending = false;
    kms_wake_retry_work_fn(&work->work);
#endif
}

int main(void)
{
    setup();
    prepare(true);
#if WAKE_RETRY
    kms.heads[0].dev = kms.heads[1].dev = &kms;
#endif
    struct nv_rs_kms_head_commit dp = {
        .head = 1, .dpy_id = 0x800, .connector_type = NV_RS_KMS_CONN_DP,
        .sor_index = 1, .fb_format = fmt.format
    };
    struct nv_rs_kms_head_commit second = dp;
    second.head = 0;
    second.dpy_id = 0x100;
    second.sor_index = 0;
    u8 edid[128];
    u32 len;
    nv_rs_drm_mode_to_kms_timings(&state.c[1].adjusted_mode, &dp.mode);
    nv_rs_drm_mode_to_kms_timings(&state.c[0].adjusted_mode, &second.mode);
    CHECK(dp.mode.pixel_clock_khz != second.mode.pixel_clock_khz);
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    sinks[1].power_error = true;
    CHECK(program_head(&kms, &second) == 0 && program_head(&kms, &dp) == 0);
    CHECK(train_count[0] == 1 && train_count[1] == 1);
    puts("PASS cold start trains both outputs once, including a failed wake command");

    kms.heads[1].active = false;
    sinks[1].awake = false;
    cable_event(&kms, dp.dpy_id);
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    CHECK(program_head(&kms, &dp) == 0 && train_count[1] == 2);
    puts("PASS wake command failed on replug, fresh capabilities allow full training");

    kms.heads[1].active = false;
    sinks[1].awake = false;
    cable_event(&kms, dp.dpy_id);
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    sinks[1].ready_at = now_us + 300000;
    ktime_t start = now_us;
    CHECK(program_head(&kms, &dp) == -ENOLINK && train_count[1] == 2);
    CHECK(now_us - start <= 40000);
#if WAKE_RETRY
    CHECK(kms.heads[1].wake_retry_work.due == jiffies + HZ);
    CHECK(hotplug_notifications == 0);
    unsigned reads = sinks[1].reads;
    CHECK(kms_validate_mode(&kms, second.dpy_id, second.connector_type,
                            second.sor_index, &second.mode, second.fb_format, 0) == 0);
    CHECK(sinks[1].reads == reads && train_count[0] == 1);
    jiffies += HZ;
    now_us = start + 1000000;
    retry(1);
    CHECK(hotplug_notifications == 1 && sent_mask == dp.dpy_id);
    CHECK(program_head(&kms, &dp) == 0 && train_count[1] == 3);
    CHECK(!kms.heads[1].wake_retry_work.pending);
    puts("PASS 300 ms of silence, one notification after 1 s, second head checked meanwhile");

    cable_event(&kms, dp.dpy_id);
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    kms.heads[1].active = false;
    sinks[1].partial = true;
    for (unsigned n = 0; n < 3; n++) {
        CHECK(program_head(&kms, &dp) == -ENOLINK);
        jiffies += HZ;
        now_us += 1000000;
        retry(1);
    }
    if (TIMED_WAKE)
        CHECK(program_head(&kms, &dp) == 0 && train_count[1] == 4);
    else
        CHECK(program_head(&kms, &dp) == -ENOLINK && train_count[1] == 3);
    CHECK(!kms.heads[1].wake_retry_work.pending && hotplug_notifications == 4);
    puts("PASS three deferred notifications for persistent silence, then quiet");
#else
    CHECK(false && "capability timeout must schedule a bounded reprobe");
#endif
    return 0;
}
"""


class DisplayPortButtonRetry(unittest.TestCase):
    def test_returning_sink(self):
        self.assertEqual(WAKE["run_probe"](main=MAIN), 0)


if __name__ == "__main__":
    unittest.main()
