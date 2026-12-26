"""Check the DP wake pause through the actual validation and commit gates."""
import unittest

from test_x120_wake import M, fn, program, run_cases

SCENARIOS = ("same-mode", "resume", "new-timing", "new-depth", "new-edid", "cold")

# The native fixture already substitutes hardware around wake and training.
# Exercise the real disable branch as well, including its head-state writes.
DISABLE_STUBS = r"""
#define kms_route_dpy(hs) ((hs)->dpy_id)
#define kms_route_dsc(hs) ((hs)->hw_dsc_enabled)
#define kms_audio_disable_head(...) ((void)0)
#define kms_dp_drain_head_pending_mask(...) true
#define kms_route_failure(dev, head, dpy, reason, error) (error)
#define kms_hw_detach_head_core(...) true
#define nvdisp_core_is_c9_plus(...) true
#define kms_dp_mark_dsc_cleanup(...) ((void)0)
#define kms_dp_pending_dsc_mask(...) 0U
#define kms_dp_teardown_dsc_gsp(...) true
#define kms_dp_is_disconnected(...) false
#define kms_dp_clear_pending_power_off(...) ((void)0)
#define kms_route_detached(...) ((void)0)
#define kms_dp_set_pending_power_off(...) ((void)0)
#define kms_dp_has_pending_power_off(...) false
#define kms_dp_finish_detached_power_off(dev, hs, dpy) \
    (kms_set_head_power_gsp(dev, head, dpy, false) == 0)
"""

IRQ_STUBS = r"""
static unsigned cable_slots, subscriptions, vblank_slots;

static int nv_rs_modeset_register_irq_callback(u32 kind, u32 gpu_id, u32 display,
                                              u32 line, unsigned long fn,
                                              unsigned long data)
{
    CHECK(gpu_id == kms.gpu_id && line == 0 && data == (unsigned long)&kms);
    if (kind == 1) {
        CHECK(display == 0xffffffffU && fn == (unsigned long)kms_hotplug_irq_trampoline);
        return (int)++cable_slots;
    }
    CHECK(kind == 2 && display == vblank_slots);
    return (int)++vblank_slots;
}

#define kms_vblank_irq_trampoline 1UL
static void kms_subscribe_hotplug(struct nv_rs_kms_device *dev)
{
    CHECK(dev->hotplug_irq_slot > 0);
    ++subscriptions;
}
"""

TABLE = r"""
static int validate(const struct nv_rs_kms_head_commit *c)
{
    return kms_validate_mode(&kms, c->dpy_id, c->connector_type, c->sor_index,
                             &c->mode, c->fb_format, c->head);
}

static void wake_case(const char *scenario, bool ten_bpc)
{
    bool cold = !strcmp(scenario, "cold");
    struct nv_rs_kms_head_commit fallback = dp;
    const u32 format = ten_bpc ? NV_DRM_FMT_XBGR2101010 : dp.fb_format;
    fallback.fb_format = ten_bpc ? dp.fb_format : NV_DRM_FMT_XBGR2101010;

    CHECK(picture(&kms, &other) == 0 && train_count[0] == 1);
    if (!cold) {
        dp.fb_format = !strcmp(scenario, "new-depth") ? fallback.fb_format : format;
        identify();
        CHECK(picture(&kms, &dp) == 0);
        dp.enable = false;
        CHECK(picture(&kms, &dp) == 0 && !sinks[1].awake);
        dp.enable = true;

        if (!strcmp(scenario, "resume")) {
            INIT_LIST_HEAD(&nv_rs_kms_devices);
            list_add(&kms.link, &nv_rs_kms_devices);
            nv_rs_ms_cb_resume(kms.gpu_id);
        } else if (!strcmp(scenario, "new-timing")) {
            dp.mode.pixel_clock_khz++;
        } else if (!strcmp(scenario, "new-edid")) {
            identity[1]++;
            identify();
        }
    }

    dp.fb_format = format;
    fallback.mode = dp.mode;
    unsigned trained = train_count[1];
    /* This sink answers capability reads before training, even after DPMS. */
    sinks[1].awake = true;
    CHECK(validate(&dp) == 0);
    reset_trace();
    sinks[1].fail_train = true;
    int error = !strcmp(scenario, "same-mode") ? -ENOLINK : -EIO;
    CHECK(picture(&kms, &dp) == error && train_count[1] == ++trained);
    CHECK(occurrences('W') > 0);
    puts("  first: trained and failed");

    reset_trace();
    ktime_t failed = now_us;
    if (!plug_events || cold) {
        for (unsigned i = 0; i < 3; i++) {
            CHECK(validate(&dp) == 0);
            CHECK(picture(&kms, &dp) == error && train_count[1] == ++trained);
            CHECK(!kms.heads[1].wake_pause.error && now_us < failed + 1000000);
        }
        puts("  same depth: three retries validated and trained immediately");
    } else {
        CHECK(kms.heads[1].wake_pause.until == failed + 1000000);
        CHECK(validate(&dp) == error);
        CHECK(picture(&kms, &dp) == error && train_count[1] == trained);
        CHECK(count == 0 && now_us == failed);
        CHECK(picture(&kms, &other) == 0);
        puts("  same depth: validation and commit suppressed without waiting in place");
    }

    sinks[1].fail_train = false;
    const struct nv_rs_kms_head_commit *recovery = plug_events ? &fallback : &dp;
    CHECK(validate(recovery) == 0);
    CHECK(picture(&kms, recovery) == 0 && train_count[1] == ++trained);
    CHECK(now_us < failed + 1000000);
    CHECK(picture(&kms, &other) == 0 && !kms.heads[1].wake_pause.error);
    puts(plug_events ? "  fallback: validated and trained at 8 bpc" :
                       "  recovery: validated and trained at the same depth");
}
"""


def table_program():
    hw = fn(M, "kms_hw_commit_head")
    start = hw.index("\tif (!commit->enable) {")
    disable = hw[start:hw.index("\n\tcur_handle_id =", start)]
    open_device = fn(M, "kms_open_device")
    start = open_device.index("\tif (dev->rm_open) {", open_device.index("mapping is idempotent"))
    irqs = open_device[start:open_device.index("\n\tmutex_lock(&nv_rs_kms_lock);", start)]
    entry = r"""
    if (argv[1][1] == ':') {
        bool ten_bpc = argv[1][2] == '1';
        const char *scenario = strchr(argv[1] + 2, ':') + 1;
        plug_events = argv[1][0] == '1';
        kms.rm_open = true;
        kms.num_heads = 2;
        open_irqs(&kms, kms.gpu_id);
        CHECK(cable_slots == plug_events && subscriptions == plug_events && vblank_slots == 2);
        printf("%s plug_events=%u bpc=%u\n", scenario, (unsigned)plug_events, ten_bpc ? 10U : 8U);
        wake_case(scenario, ten_bpc);
        return 0;
    }
"""
    open_irqs = IRQ_STUBS + r"""
static void open_irqs(struct nv_rs_kms_device *dev, u32 gpu_id)
{
    int i;
""" + irqs + "}\n"
    source = program()
    replacements = (
        ("struct nv_rs_kms_device {",
         "struct nv_rs_kms_device { bool rm_open; u32 num_heads; int hotplug_irq_slot;"),
        ("struct nv_rs_kms_head_state {",
         "struct nv_rs_kms_head_state { int vblank_irq_slot;"
         " bool hw_detach_pending, hw_disable_cleanup_pending;"
         " u32 hw_dpy_id, hw_pending_cleanup_dpy_mask, hw_cursor_w, hw_fb_format, submitted_dpy_id;"
         " u64 hw_cursor_handle_id; struct nv_rs_kms_mode_timings hw_mode;"),
        ("static int program_head(", DISABLE_STUBS + "\nstatic int program_head("),
        ("is_10bpc = false;", "is_10bpc = nvdisp_fourcc_is_10bpc(commit->fb_format);"),
        ("\t\t{\n\t\t\tint vrc;", disable + "\t\t{\n\t\t\tint vrc;"),
        ("commit->enable ? program_head(dev, commit) : 0", "program_head(dev, commit)"),
        ("int main(", open_irqs + TABLE + "\nint main("),
        ("    CHECK(argc == 2);", "    CHECK(argc == 2);\n" + entry),
    )
    for old, new in replacements:
        assert source.count(old) == 1, old
        source = source.replace(old, new)
    return source


class WakePause(unittest.TestCase):
    def test_returning_and_cold_heads(self):
        cases = tuple(f"{switch}:{depth}:{scenario}" for switch, depth in ((0, 8), (0, 10), (1, 10))
                      for scenario in SCENARIOS)
        for case, rc in zip(cases, run_cases(cases, table_program())):
            with self.subTest(case=case):
                self.assertEqual(rc, 0)


if __name__ == "__main__":
    unittest.main()
