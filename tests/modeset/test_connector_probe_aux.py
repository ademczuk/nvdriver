"""A DisplayPort screen whose AUX channel is silent: a probe names it, a refused request stays folded."""
from pathlib import Path
import os
import re
import runpy
import subprocess
import tempfile
import unittest

# Stand-ins and extraction of the atomic request test. Its AUX stub cannot
# answer DEFER, so the driver's own transfer and control call replace it here.
KIT = runpy.run_path(str(Path(__file__).with_name("test_atomic_refusal.py")))
D, M, block, fn = (KIT[name] for name in ("D", "M", "block", "fn"))

RM = r"""
#define pr_warn_ratelimited pr_warn
static bool nv_rs_rmapi_semsurf_keep(void) { return true; }
/* Every DPCD address from dead_from on is silent, with this status and reply. */
static u32 dead_from = U32_MAX, dead_st, dead_reply;
static void nv_rs_modeset_op(void *sp, void *p) {
    struct nv_rm_op_control_cmd *c = p;
    u8 *a = (u8 *)(uintptr_t)c->params;
    u32 dpy, addr, n;
    CHECK(c->cmd == NV0073_CMD_DP_AUXCH_CTRL && c->params_size == 48);
    memcpy(&dpy, a + 0x04, 4);
    memcpy(&addr, a + 0x10, 4);
    memcpy(&n, a + 0x24, 4);
    CHECK(dpy == 0x800 && n < 2);
    n = addr < dead_from ? n + 1 : 0;
    for (u32 i = 0; i < n; ++i)
        a[0x14 + i] = addr + i == 0xe ? 0x80 : addr + i == 0x2201 ? rate : lanes;
    memcpy(a + 0x24, &n, 4);
    if (!n) memcpy(a + 0x28, &dead_reply, 4);
    c->status = n ? 0 : dead_st;
}
"""

MAIN = r"""
int main(int argc, char **argv) {
    struct drm_connector *dp = &gpu.connectors[0].base;
    struct drm_display_mode mode;
    struct nv_rs_kms_mode_timings tm;
    setup();
    prepare(true);
    mode = state.c[1].adjusted_mode;
    nv_rs_drm_mode_to_kms_timings(&mode, &tm);
    CHECK(nv_rs_conn_mode_valid(dp, &mode) == MODE_OK && !submit(true) && !lines);
    dead_from = strtoul(argv[1], NULL, 0);
    dead_st = strtoul(argv[2], NULL, 0);
    dead_reply = strtoul(argv[3], NULL, 0);
    int rc = dead_from ? -EINVAL : 0;
    puts("== probe");
    CHECK(nv_rs_conn_mode_valid(dp, &mode) == (rc ? MODE_CLOCK_HIGH : MODE_OK));
    puts("== test");
    CHECK(submit(true) == rc);
    puts("== setting");
    prepare(false);
    CHECK(submit(false) == rc);
    /* kms_hw_commit_head() asks the same question again, on the same task. */
    puts("== commit");
    CHECK(kms_validate_mode_locked(&kms, 0x800, NV_RS_KMS_CONN_DP, 1, &tm, fmt.format, NULL, 0, false) == rc);
    puts("== probe again");
    CHECK(nv_rs_conn_mode_valid(dp, &mode) == (rc ? MODE_CLOCK_HIGH : MODE_OK));
    return 0;
}
"""

CONTROL = "nvidia_rs_modeset: RM_CONTROL cmd=0x731341 st=%#x size=48"
READ = "nvidia_rs_modeset: DP AUX rd addr=%#x len=%d dpy=0x800 %s"
GIVES_UP = "nvidia_rs_modeset: DP extended caps unavailable dpy=0x800 addr=0x2201..0x2202, aborting"
# How it is silent: first silent address, status, reply type, tries per read, end of the line.
WAYS = {
    "defer": (0x2201, 0, 2, 5, "exhausted retries"),
    "error": (0x2201, 0x42, 0, 1, "failed st=0x42 reply=0x0 sz=0"),
    "time-out": (0x2201, 0x65, 0, 5, "exhausted retries"),
    "all silent": (0, 0, 2, 5, "exhausted retries"),
}


def program():
    text = KIT["program"]()
    names = "NV_ERR_BUSY_RETRY|NV_ERR_NO_MEMORY|NV_SEMSURF_CMD_|NV_RM_STATUS_|NV_RM_OP_CONTROL|NV_KMS_H_DISP_COMMON|NV_KMS_IMP_QUERY|NV0073_CMD_|NV0073_DP_|NVC370_CMD_GET_CHANNEL_INFO"
    real = [*re.findall(r"^#define (?:%s)\w* .*$" % names, M, re.M),
            block(M, "struct nv_rm_op_control_cmd {", "\n};"), RM,
            fn(M, "kms_rm_control"), fn(M, "kms_dp_aux_once_gsp")]
    text = text.replace(block(text, "static bool kms_dp_aux_once_gsp("), "\n".join(real))
    return text[:text.index("int main(")] + MAIN


class ConnectorProbe(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        exe = Path(tmp.name) / "probe"
        cc = [os.getenv("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
              "-Wno-unused-variable", "-DCONFIG_PRINTK", "-x", "c", "-"]
        subprocess.run(cc + ["-o", exe], input=program(), text=True, check=True)
        cls.log = {}
        for way, (dead_from, status, reply, _, _) in WAYS.items():
            out = subprocess.run([exe, str(dead_from), str(status), str(reply)], check=True,
                                 stdout=subprocess.PIPE, text=True, timeout=10).stdout
            parts = re.split(r"^== (.*)\n", out, flags=re.M)
            cls.log[way] = {name: text.splitlines() for name, text in zip(parts[1::2], parts[2::2])}

    def test_a_probe_names_the_silent_screen(self):
        """The driver's own probe, GETCONNECTOR and the hardware commit print no verdict, so every AUX line stays."""
        for way, (dead_from, status, _, tries, end) in WAYS.items():
            control = [CONTROL % status] * tries if status else []
            want = [READ % (0xe, 1, end)] if not dead_from else [
                *control, READ % (0x2201, 2, end), *control, READ % (0x2201, 1, end), GIVES_UP]
            for step in ("probe", "commit", "probe again"):
                with self.subTest(way=way, step=step):
                    self.assertEqual(self.log[way][step], want)

    @unittest.skipUnless("nv_rs_atomic_ioctl(" in D, "no verdict for atomic requests")
    def test_a_refused_request_stays_folded(self):
        """No AUX line for a test or a setting. The setting's one verdict names the screen and the read."""
        for way, (dead_from, status, _, tries, _) in WAYS.items():
            control = [CONTROL % status] * (2 * tries) if status else []
            with self.subTest(way=way):
                self.assertEqual(self.log[way]["test"], control)
                setting = self.log[way]["setting"]
                self.assertEqual(setting[:len(control)], control)
                verdict = setting[len(control):]
                self.assertEqual(len(verdict), 1 if dead_from else 0, verdict)
                for line in verdict:
                    self.assertRegex(line, r"^nvidia_rs_drm: atomic refused .* mode-ext-caps-0x2201 dpy=0x800 ")


if __name__ == "__main__":
    unittest.main()
