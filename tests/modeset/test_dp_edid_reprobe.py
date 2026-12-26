"""Exercise EDID identity and HPD retries through the real modeset functions."""
from pathlib import Path
import runpy
import unittest

WAKE = runpy.run_path(str(Path(__file__).with_name("test_dpms_wake.py")))

CASES = r"""
#define DP 0x800U
#define OTHER 0x100U

static u8 bytes[256];
static u32 length, last_connector;

static void drm_hotplug(u32 gpu_id, u32 connector)
{
    CHECK(sleep_users > 0);
    last_connector = connector;
}

static int read_identity(u32 dpy, u32 type)
{
    return read_edid_as(&kms, dpy, type, bytes, sizeof(bytes), &length);
}

static void advance(unsigned long when)
{
    jiffies = when;
    if (kms.hotplug_work.pending && !time_before(when, kms.hotplug_work.due)) {
        kms.hotplug_work.pending = false;
        kms_hotplug_work_fn(&kms.hotplug_work.work);
    }
#if EDID_RETRY
    for (unsigned i = 0; i < 32; i++) {
        struct delayed_work *work = &kms.dp_wake_port[i].edid_retry_work;
        if (work->pending && !time_before(when, work->due)) {
            work->pending = false;
            kms_edid_retry_work_fn(&work->work);
        }
    }
#endif
}

static void check_notification(unsigned expected)
{
    CHECK(hotplug_notifications == expected);
    CHECK(sent_mask == DP && last_connector == DP);
}

static void bad_extension_identity(void)
{
    struct kms_dp_wake_port *port = &kms.dp_wake_port[__ffs(DP)];
    struct nv_rs_kms_head_commit dp = {
        .head = 1, .dpy_id = DP, .connector_type = NV_RS_KMS_CONN_DP,
        .sor_index = 1, .fb_format = fmt.format
    };
    edid_extension = bad_extension = true;
    CHECK(kms_get_edid(&kms, DP, bytes, sizeof(bytes), &length) == 0);
    CHECK(length == 256 && bytes[255] == 0xff);
    nv_rs_drm_mode_to_kms_timings(&state.c[1].adjusted_mode, &dp.mode);
    CHECK(program_head(&kms, &dp) == 0);
    kms.heads[1].active = false;
    cable_event(&kms, DP);
    CHECK(kms_get_edid(&kms, DP, bytes, sizeof(bytes), &length) == 0);
    CHECK(length == 256 && bytes[255] == 0xff);
    CHECK(!wake_mode(&kms, 1, DP, dp.connector_type, dp.sor_index,
                            &dp.mode, dp.fb_format));
    CHECK(!port->edid && !port->edid_valid);
    advance(50);
    advance(HZ);
    check_notification(2);
    bad_extension = false;
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == 0 && port->edid_valid);
    advance(3 * HZ);
    check_notification(2);
}

static void late_identity(void)
{
    cable_event(&kms, DP);
    advance(50);
    edid_silent = true;
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(50 + HZ - 1);
    CHECK(hotplug_notifications == 1 && edid_reads == 1);
    advance(50 + HZ);
    check_notification(2);
    CHECK(edid_reads == 1);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(50 + 3 * HZ - 1);
    CHECK(hotplug_notifications == 2 && edid_reads == 2);
    advance(50 + 3 * HZ);
    check_notification(3);
    CHECK(edid_reads == 2);
    edid_silent = false;
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == 0 && length == 128);
    CHECK(kms.dp_wake_port[__ffs(DP)].edid_valid && edid_reads == 3);
    advance(10 * HZ);
    check_notification(3);
}

static void unplug(void)
{
    cable_event(&kms, DP);
    advance(50);
    edid_silent = true;
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(50 + HZ);
    check_notification(2);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    cable_change(&kms, DP, false);
    advance(100 + HZ);
    CHECK(hotplug_notifications == 3);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(10 * HZ);
    CHECK(hotplug_notifications == 3 && edid_reads == 3);
}

static void five_plugs(void)
{
    edid_silent = true;
    for (unsigned i = 0; i < 5; i++) {
        advance(10 * i);
        cable_event(&kms, DP);
        CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    }
    advance(50);
    CHECK(hotplug_notifications == 1);
    advance(HZ + 39);
    CHECK(hotplug_notifications == 1);
    advance(HZ + 40);
    check_notification(2);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(3 * HZ + 40);
    check_notification(3);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(4 * HZ);
    check_notification(3);

    cable_event(&kms, DP);
    advance(4 * HZ + 50);
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(5 * HZ + 50);
    check_notification(5);
    advance(7 * HZ + 50);
    check_notification(6);
    advance(20 * HZ);
    check_notification(6);
}

static void hdmi(void)
{
    cable_event(&kms, OTHER);
    advance(50);
    edid_silent = true;
    CHECK(read_identity(OTHER, NV_RS_KMS_CONN_HDMI) == -ENODATA);
    advance(10 * HZ);
    CHECK(hotplug_notifications == 1 && sent_mask == OTHER && edid_reads == 1);
}

static void cold_start(void)
{
    edid_silent = true;
    CHECK(read_identity(DP, NV_RS_KMS_CONN_DP) == -ENODATA);
    advance(10 * HZ);
    CHECK(hotplug_notifications == 0 && edid_reads == 1);
}

int main(void)
{
    setup();
    prepare(true);
    kms.refcount = 1;
    nv_rs_drm_cbs.hotplug = drm_hotplug;
    nv_rs_drm_cbs_set = true;
#if EDID_RETRY
    for (unsigned i = 0; i < 32; i++)
        kms.dp_wake_port[i].dev = &kms;
#endif
    CASE();
    CHECK(sleep_users == 0);
    puts("PASS " CASE_NAME);
    return 0;
}
"""


class DisplayPortEdidReprobe(unittest.TestCase):
    def run_case(self, name):
        main = f'#define CASE {name}\n#define CASE_NAME "{name}"\n' + CASES
        self.assertEqual(WAKE["run_probe"](main=main), 0)

    def test_bad_extension_identity(self):
        self.run_case("bad_extension_identity")

    def test_late_identity(self):
        self.run_case("late_identity")

    def test_unplug(self):
        self.run_case("unplug")

    def test_five_plugs(self):
        self.run_case("five_plugs")

    def test_hdmi(self):
        self.run_case("hdmi")

    def test_cold_start(self):
        self.run_case("cold_start")


if __name__ == "__main__":
    unittest.main()
