"""Replay a DisplayPort button cycle through the extracted DRM and KMS checks."""
from pathlib import Path
import runpy
import unittest

WAKE = runpy.run_path(str(Path(__file__).with_name("test_dpms_wake.py")))

MAIN = r"""
static void finish_hotplug(void)
{
#if REPLUG
    if (kms.hotplug_work.pending) {
        kms.hotplug_work.pending = false;
        kms_hotplug_work_fn(&kms.hotplug_work.work);
    }
#endif
}

int main(void)
{
    setup();
    prepare(true);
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
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    CHECK(kms_get_edid(&kms, second.dpy_id, edid, sizeof(edid), &len) == 0);
    nv_rs_drm_mode_to_kms_timings(&state.c[1].adjusted_mode, &dp.mode);
    nv_rs_drm_mode_to_kms_timings(&state.c[0].adjusted_mode, &second.mode);
    CHECK(dp.mode.pixel_clock_khz != second.mode.pixel_clock_khz);
    CHECK(program_head(&kms, &second) == 0 && program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    sinks[1].awake = false;
    or_status = 0x57;  /* A sleeping sink can answer EDID with no assigned SOR. */
    unsigned wakes = sinks[1].wakes, trains = train_count[1];
    unsigned other_wakes = sinks[0].wakes, other_trains = train_count[0];

    for (unsigned n = 0; n < 5; n++) {
        cable_event(&kms, dp.dpy_id);
        CHECK(kms_validate_mode(&kms, second.dpy_id, second.connector_type,
                                second.sor_index, &second.mode, second.fb_format, 0) == 0);
    }
    CHECK(submit(true) == -EINVAL);
    finish_hotplug();
#if REPLUG
    CHECK(hotplug_notifications == 1 && sent_mask == dp.dpy_id);
#endif
    CHECK(sinks[0].wakes == other_wakes && train_count[0] == other_trains);
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    CHECK(nv_rs_conn_mode_valid(&gpu.connectors[0].base, &state.c[1].adjusted_mode) == MODE_OK);
    CHECK(submit(true) == 0 && !commits);
    CHECK(sinks[1].wakes == wakes && train_count[1] == trains);
    puts("PASS five messages, one notification, second head checks proceed, no wake during check");

    sinks[1].partial = true;
    CHECK(program_head(&kms, &dp) == -ENOLINK && train_count[1] == trains);
    sinks[1].partial = false;
    sinks[1].awake = false;
    CHECK(program_head(&kms, &dp) == 0 && train_count[1] == trains + 1);
    puts("PASS commit wakes, reads full capabilities and trains only after fresh validation");

    kms.heads[1].active = false;
    sinks[1].awake = false;
    cable_event(&kms, dp.dpy_id);
    edid_silent = true;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == -ENODATA);
    CHECK(submit(true) == -EINVAL);
    edid_silent = false;
    identity[1]++;
    CHECK(kms_get_edid(&kms, dp.dpy_id, edid, sizeof(edid), &len) == 0);
    CHECK(submit(true) == -EINVAL);
    puts("PASS missing EDID and replacement screen cannot use the old mode");

    /* A cable event on the first route must also leave the other route's
       ordinary DPMS wake history alone. */
    kms.heads[0].active = false;
    sinks[0].awake = false;
    CHECK(kms_validate_mode(&kms, second.dpy_id, second.connector_type,
                            second.sor_index, &second.mode, second.fb_format, 0) == 0);
    CHECK(sinks[0].wakes == other_wakes && train_count[0] == other_trains);
    puts("PASS another route's DPMS history survives the cable events");
#if REPLUG
    unsigned notified = hotplug_notifications;
    sleep_check = true;
    CHECK(nv_rs_sleep_prepare() == 0 && sleep_users == -1);
    cable_event(&kms, dp.dpy_id);
    finish_hotplug();
    CHECK(hotplug_notifications == notified);
    nv_rs_sleep_complete();
    puts("PASS hotplug reprobe does not run during system sleep");
#endif
    return 0;
}
"""


class DisplayPortButton(unittest.TestCase):
    def test_long_pulse(self):
        self.assertEqual(WAKE["run_probe"](main=MAIN), 0)


if __name__ == "__main__":
    unittest.main()
