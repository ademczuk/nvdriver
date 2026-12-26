"""Compile the scrub pause and the real RM lock meter with a deterministic handoff."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from test_lock_times import HEAD, TAIL, extract

ROOT = Path(os.environ.get("X170_ROOT", Path(__file__).resolve().parents[2]))
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"


def definition(source, name):
    return re.search(rf"^\w[^;{{\n]*\b{name}\([^;{{]*\)\n\{{.*?^\}}",
                     source, re.M | re.S).group()


PAUSE_FIXTURE = r"""
static int killed;
#define fatal_signal_pending(t) (killed)
static void usleep_range(unsigned lo, unsigned hi)
{
    assert(lo == 25 && hi == 30);
    assert(!nv_rs_rmapi_lock && !lt_owner);
    assert(lt_live.turns == 1 && lt_live.held == 7);
    current = tasks + 1;
    nv_rs_rmapi_node_lock();
    nv_rs_lt_tag(2, 0x20800123);
    ticks += 11;
    nv_rs_rmapi_node_unlock();
    current = tasks;
    ticks += 9000;
    signal_pending = 1;
    killed = 1;
}
"""
PAUSE_MAIN = r"""
int main(void)
{
    lt_online();
    assert(!lt_set("2", NULL));
    nv_rs_rmapi_node_lock();
    nv_rs_lt_tag(3, 0x40);
    ticks += 7;
    assert(!nv_rs_rmapi_scrub_pause(25));

    assert(nv_rs_rmapi_lock && lt_owner == tasks);
    assert(atomic64_read(&lt_label) == LT_KEY(3, 0x40));
    ticks += 13;
    nv_rs_rmapi_node_unlock();
    assert(!nv_rs_rmapi_lock && !lt_owner && !nv_rs_rmapi_lock_waiters);
    assert(lt_live.turns == 3 && lt_live.held == 31);
    assert(!lt_live.rpc && !lt_live.wipe);
    signal_pending = 0;
    nv_rs_rmapi_node_lock();
    assert(!nv_rs_rmapi_scrub_pause(50));
    nv_rs_rmapi_node_unlock();
    puts("PASS three balanced turns, competitor runs, no sleep charged, signal preserves reply");
}
"""


class ScrubWait(unittest.TestCase):
    def test_default_and_ioctl_gate(self):
        src = SOURCE.read_text()
        self.assertIsNotNone(re.search(r"static bool unlocked_scrub_wait\s*;", src), "missing default-off module switch")
        self.assertIn("module_param(unlocked_scrub_wait, bool, 0644);", src)
        self.assertRegex(
            definition(src, "nv_rs_rmapi_ioctl"),
            r"request.command == 0x2b && READ_ONCE\(unlocked_scrub_wait\),\s+&build_major, sysmem\);",
        )

    def test_pause_meters_each_turn(self):
        src = SOURCE.read_text()
        self.assertTrue("nv_rs_rmapi_scrub_pause" in src, "missing measured scrub pause")
        pause = definition(src, "nv_rs_rmapi_scrub_pause")
        self.assertIn("pr_warn_ratelimited", definition(src, "nv_rs_rmapi_scrub_timeout"))
        helpers = "\n".join(definition(src, name) for name in
                            ("nv_rs_rmapi_node_lock", "nv_rs_rmapi_node_unlock"))
        body = (HEAD + extract(ROOT).replace("lt_publish(&lt_rm_id, &lt_label, key);",
                    "if (signal_pending && current == tasks) assert(key == LT_KEY(3, 0x40));\n    lt_publish(&lt_rm_id, &lt_label, key);") + "#define main existing_main\n" + TAIL +
                "\n#undef main\n" + helpers + PAUSE_FIXTURE + pause + PAUSE_MAIN)
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "scrub-meter"
            subprocess.run([os.environ.get("CC", "cc"), "-O2", "-std=gnu11", "-Wall",
                            "-Werror", "-Wno-unused-variable", "-x", "c", "-", "-o", str(exe)],
                           input=body, text=True, timeout=40, check=True)
            result = subprocess.run([exe], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        print(result.stdout.strip())


if __name__ == "__main__":
    unittest.main(verbosity=2)
