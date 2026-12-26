"""A DisplayPort pause applies to the failed color depth."""
import unittest

from test_x120_wake import program, run_cases

CASE = r"""
static void format_fallback(void)
{
    struct nv_rs_kms_head_commit fallback = dp;
    plug_events = true;
    dp.fb_format = NV_DRM_FMT_XBGR2101010;
    learn();
    cable_change(&kms, dp.dpy_id, false);
    cable_change(&kms, dp.dpy_id, true);
    identify();
    sinks[1].fail_train = true;
    CHECK(picture(&kms, &dp) == -ENOLINK);
    sinks[1].fail_train = false;
    CHECK(kms_validate_mode(&kms, dp.dpy_id, dp.connector_type, dp.sor_index,
                            &dp.mode, dp.fb_format, dp.head) == -ENOLINK);
    CHECK(kms_validate_mode(&kms, fallback.dpy_id, fallback.connector_type,
                            fallback.sor_index, &fallback.mode, fallback.fb_format,
                            fallback.head) == 0);
    CHECK(picture(&kms, &fallback) == 0 && train_count[1] == first_train + 2);
    puts("PASS failed 10 bpc replug does not block a same-timing 8 bpc modeset");
}

"""


class PauseDepth(unittest.TestCase):
    def test_returning_screen_can_fall_back_to_8_bpc(self):
        main = "int main(int argc, char **argv)"
        source = program().replace(main, CASE + main, 1)
        source = source.replace("is_10bpc = false;",
                                "is_10bpc = nvdisp_fourcc_is_10bpc(commit->fb_format);", 1)
        source = source.replace('if (!strcmp(argv[1], "third")) third_then_fresh();',
                                'if (!strcmp(argv[1], "format")) format_fallback();'
                                '\n    else if (!strcmp(argv[1], "third")) third_then_fresh();', 1)
        self.assertEqual(run_cases(("format",), source), [0])


if __name__ == "__main__":
    unittest.main()
